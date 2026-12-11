"""실제 로봇과 연결하는 부분 (ROS 2). mission.Mission이 쓰는 robot 인터페이스의 구현.

쓰는 것:
  /joint_states                                   팔과 그리퍼의 현재 값
  /arm_controller/follow_joint_trajectory (액션)   팔
  /gripper_controller/gripper_cmd         (액션)   그리퍼
  /cmd_vel                                        바퀴 (정렬, 후진, 제자리 회전)
  navigate_to_pose                        (액션)   Nav2 이동
  /initialpose                                    AMCL 초기 위치
  /aruco/markers, /person/point                   Orin의 인식 결과
  /perception/mode                                Orin에 인식 모드 지시 (1초마다 반복 전송)
  /order (std_msgs/Int32), /mission/cancel (std_msgs/Empty), /mission/state (std_msgs/String)
  /handover/release (std_msgs/Empty)              건넬 때 그리퍼를 열라는 신호 (앱 버튼, tool release)
  TF: map -> base_footprint, base_link, link1, link5 -> 카메라

콜백은 뒤에서 도는 실행기가 처리하고, 미션 코드는 메인 스레드에서 순서대로 실행된다.
"""
import collections
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, Int32, String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

from . import config, core

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINT = 'gripper_left_joint'
MAX_V = 0.10        # cmd_vel로 직접 낼 때의 상한 (m/s)
MAX_W = 0.60        # (rad/s)


class MissionAbort(Exception):
    """취소 요청(/mission/cancel)이나 종료 신호가 들어왔을 때 미션을 끊는다."""


class Robot(Node):

    def __init__(self, cfg=None, node_name='pill_mission', listen_orders=True):
        super().__init__(node_name)
        if cfg is None:
            path = self.declare_parameter('config', '').value
            cfg = config.load(path or None)
            self.get_logger().info('설정 파일: %s' % (path or config.default_path()))
        self.cfg = cfg
        self.camera_frame = cfg['camera']['frame']
        self.goal_tol = float(cfg['arm'].get('goal_tol', 0.10))
        self.grip_invert = bool(cfg['gripper'].get('invert', False))   # 그리퍼 방향이 반대로 달렸으면 true
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.abort = threading.Event()
        self._release = threading.Event()     # /handover/release 수신

        self._joints = {}
        self._efforts = {}
        self._joints_time = 0.0
        self._markers = {}            # 번호 -> ((x, y, z) 카메라 좌표, 받은 시각)
        self._person = None
        self._perception_status = ''
        self._perception_time = 0.0
        self._mode = None             # set_mode를 부르기 전에는 인식 모드에 손대지 않는다
        self._orders = collections.deque()
        self._active = None           # 진행 중인 액션 목표
        self.state = 'IDLE'

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_mode = self.create_publisher(String, '/perception/mode', 10)
        self.pub_state = self.create_publisher(String, '/mission/state', latched)
        self.pub_initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_grip_current = self.create_publisher(
            Float64MultiArray, '/gripper_current_controller/commands', 10)

        g = self.cb
        self.create_subscription(JointState, '/joint_states', self._on_joints, 20, callback_group=g)
        self.create_subscription(MarkerArray, '/aruco/markers', self._on_markers, 10, callback_group=g)
        self.create_subscription(PointStamped, '/person/point', self._on_person, 10, callback_group=g)
        self.create_subscription(String, '/perception/status', self._on_status, 10, callback_group=g)
        if listen_orders:
            self.create_subscription(Int32, '/order', self._on_order, 10, callback_group=g)
            self.create_subscription(Empty, '/mission/cancel', self._on_cancel, 10, callback_group=g)
            self.create_subscription(Empty, '/handover/release', self._on_release, 10, callback_group=g)
        self.create_timer(1.0, self._send_mode, callback_group=g)

        self.arm_client = ActionClient(self, FollowJointTrajectory,
                                       '/arm_controller/follow_joint_trajectory', callback_group=g)
        self.grip_client = ActionClient(self, GripperCommand,
                                        '/gripper_controller/gripper_cmd', callback_group=g)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=g)
        self.clear_clients = [self.create_client(ClearEntireCostmap, name, callback_group=g) for name in (
            '/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap')]

        self._exec = MultiThreadedExecutor(num_threads=4)
        self._exec.add_node(self)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        try:
            self._exec.spin()
        except Exception:      # 종료 중에 나는 예외는 무시
            pass

    def close(self):
        """정지 명령을 보내고 실행기를 멈춘다. (진행 중인 액션은 _run_action이 나가면서 취소한다)"""
        try:
            if self._mode is not None:
                self.pub_mode.publish(String(data='idle'))
            for _ in range(5):
                self.pub_cmd.publish(Twist())
                time.sleep(0.05)
        except Exception:
            pass
        self._exec.shutdown(timeout_sec=1.0)

    # ---- 구독 콜백 ------------------------------------------------------------
    def _on_joints(self, msg):
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos
            for name, eff in zip(msg.name, msg.effort):
                self._efforts[name] = eff
            self._joints_time = time.monotonic()

    def _on_markers(self, msg):
        now = time.monotonic()
        with self.lock:
            for m in msg.markers:
                if m.header.frame_id and m.header.frame_id != self.camera_frame:
                    self.get_logger().warn(
                        '마커의 좌표계 이름이 %s 인데 설정(camera.frame)은 %s 이다. 무시한다'
                        % (m.header.frame_id, self.camera_frame), throttle_duration_sec=5.0)
                    continue
                p = m.pose.position
                self._markers[m.id] = ((p.x, p.y, p.z), now)

    def _on_person(self, msg):
        with self.lock:
            self._person = ((msg.point.x, msg.point.y, msg.point.z), time.monotonic())

    def _on_status(self, msg):
        self._perception_status = msg.data
        self._perception_time = time.monotonic()

    def _on_order(self, msg):
        self._orders.append(int(msg.data))
        self.get_logger().info('요청 수신: %d번' % msg.data)

    def _on_cancel(self, _msg):
        self.get_logger().warn('취소 요청 수신')
        self.abort.set()

    def _on_release(self, _msg):
        self.get_logger().info('놓기 신호 수신 (/handover/release)')
        self._release.set()

    def release_requested(self):
        return self._release.is_set()

    def clear_release(self):
        self._release.clear()

    def _send_mode(self):
        if self._mode is not None:
            self.pub_mode.publish(String(data=self._mode))

    # ---- 시간, 기록 -----------------------------------------------------------
    def _check_abort(self):
        if self.abort.is_set() or not rclpy.ok():
            raise MissionAbort()

    def sleep(self, dt):
        end = time.monotonic() + dt
        while True:
            self._check_abort()
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(0.02, left))

    def now(self):
        return time.monotonic()

    def log(self, msg):
        self.get_logger().info(msg)

    def set_state(self, name):
        self.state = name
        self.pub_state.publish(String(data=name))

    def set_mode(self, mode):
        self._mode = mode
        self._send_mode()

    def next_order(self, timeout=0.5):
        """대기 중인 요청 번호. 없으면 None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy.ok():
            if self._orders:
                return self._orders.popleft()
            time.sleep(0.05)
        return None

    def clear_orders(self):
        self._orders.clear()

    # ---- 액션 공통 ------------------------------------------------------------
    def _wait(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if self.abort.is_set() or not rclpy.ok():
                return 'abort'
            if time.monotonic() > end:
                return 'timeout'
            time.sleep(0.02)
        return 'ok'

    def _run_action(self, client, goal, timeout, name):
        """목표를 보내고 결과를 기다린다. (status, result) 또는 (None, None)."""
        if not client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('%s 액션 서버가 없다' % name)
            return None, None
        send = client.send_goal_async(goal)
        if self._wait(send, 5.0) != 'ok':
            self._check_abort()
            self.get_logger().error('%s: 목표 전송에 응답이 없다' % name)
            return None, None
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('%s: 목표가 거절됐다' % name)
            return None, None
        self._active = handle
        try:
            res = handle.get_result_async()
            why = self._wait(res, timeout)
            if why == 'abort':
                raise MissionAbort()
            if why == 'timeout':
                handle.cancel_goal_async()
                self.get_logger().error('%s: %.0f초 안에 끝나지 않아 취소했다' % (name, timeout))
                return None, None
            out = res.result()
            return out.status, out.result
        except BaseException:
            # 취소 요청이나 Ctrl-C: 로봇이 하던 이동을 계속하지 않게 목표를 취소하고 나간다
            try:
                handle.cancel_goal_async()
                time.sleep(0.2)
            except Exception:
                pass
            raise
        finally:
            self._active = None

    # ---- 팔, 그리퍼 -----------------------------------------------------------
    def arm_joints(self):
        with self.lock:
            if time.monotonic() - self._joints_time > 1.0:
                return None
            try:
                return [self._joints[n] for n in ARM_JOINTS]
            except KeyError:
                return None

    def move_joints(self, path, durations):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        t = 0.0
        for q, dur in zip(path, durations):
            t += max(0.2, float(dur))
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start = Duration(seconds=t).to_msg()
            goal.trajectory.points.append(pt)
        status, result = self._run_action(self.arm_client, goal, t + 8.0, '팔')
        if status is None:
            return False
        if status != GoalStatus.STATUS_SUCCEEDED or result.error_code != 0:
            self.get_logger().error('팔 이동 실패: status=%s error_code=%s %s'
                                    % (status, result.error_code, getattr(result, 'error_string', '')))
            return False
        # 모터가 실제로 따라왔는지 확인한다
        target = [float(v) for v in path[-1]]
        end = time.monotonic() + 3.0
        err = None
        while time.monotonic() < end:
            cur = self.arm_joints()
            if cur is not None:
                err = max(abs(a - b) for a, b in zip(cur, target))
                if err < self.goal_tol:
                    return True
            self.sleep(0.05)
        self.get_logger().error('팔이 목표에 못 미쳤다 (최대 오차 %s rad). 무언가에 걸렸을 수 있다'
                                % ('?' if err is None else '%.3f' % err))
        return False

    def gripper(self, pos):
        """그리퍼 명령. 물체를 잡고 멈추면 제어기는 '실패(stalled)'로 답하므로 결과 코드는 보지 않는다."""
        goal = GripperCommand.Goal()
        goal.command.position = float(core.gripper_to_hw(pos, self.grip_invert))
        goal.command.max_effort = 1.0      # 위치 제어기라 쓰이지 않는다. 힘은 OpenCR 쪽 전류 제한이 정한다
        if not self.grip_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('그리퍼 액션 서버가 없다')
            return False
        send = self.grip_client.send_goal_async(goal)
        if self._wait(send, 5.0) != 'ok':
            self._check_abort()
            return False
        handle = send.result()
        if handle is None or not handle.accepted:
            return False
        if self._wait(handle.get_result_async(), 4.0) == 'abort':
            raise MissionAbort()
        return True

    def gripper_pos(self):
        with self.lock:
            if time.monotonic() - self._joints_time > 1.0:
                return None
            return core.gripper_from_hw(self._joints.get(GRIPPER_JOINT), self.grip_invert)

    def gripper_current_ready(self):
        """라즈베리파이 드라이버가 그리퍼 전류 조절을 지원하는지 (gripper_current_controller가 듣고 있는지)."""
        return self.pub_grip_current.get_subscription_count() > 0

    def set_gripper_current(self, value):
        """그리퍼 전류 상한 (원시 단위 약 2.69 mA, 0 ~ 80). 0이면 힘이 없다. 기본 80."""
        msg = Float64MultiArray()
        msg.data = [float(max(0.0, min(80.0, value)))]
        self.pub_grip_current.publish(msg)

    def gripper_current(self):
        """그리퍼 실제 전류 (원시 단위). 지원하지 않는 드라이버면 None."""
        with self.lock:
            v = self._efforts.get(GRIPPER_JOINT)
        return None if v is None or v != v else v

    # ---- 바퀴 -----------------------------------------------------------------
    def drive(self, v, w):
        self._check_abort()
        msg = Twist()
        msg.linear.x = float(max(-MAX_V, min(MAX_V, v)))
        msg.angular.z = float(max(-MAX_W, min(MAX_W, w)))
        self.pub_cmd.publish(msg)

    def stop(self):
        self.pub_cmd.publish(Twist())

    # ---- 좌표 변환 ------------------------------------------------------------
    def _lookup(self, target, source):
        """target <- source 변환 (translation, quaternion). 없으면 None."""
        try:
            tf = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException as e:
            self.get_logger().warn('TF %s <- %s 를 못 구했다: %s' % (target, source, e),
                                   throttle_duration_sec=3.0)
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        return (t.x, t.y, t.z), (r.x, r.y, r.z, r.w)

    def _in_frame(self, frame, det, max_age):
        if det is None or (time.monotonic() - det[1]) > max_age:
            return None
        tf = self._lookup(frame, self.camera_frame)
        if tf is None:
            return None
        return core.transform_point(tf[0], tf[1], det[0])

    def marker(self, frame, marker_id, max_age):
        with self.lock:
            det = self._markers.get(marker_id)
        return self._in_frame(frame, det, max_age)

    def markers_seen(self, max_age=1.0):
        now = time.monotonic()
        with self.lock:
            return sorted(k for k, (_, t) in self._markers.items() if now - t <= max_age)

    def person(self, frame, max_age):
        with self.lock:
            det = self._person
        return self._in_frame(frame, det, max_age)

    def clear_person(self):
        with self.lock:
            self._person = None

    def pose_in_map(self):
        tf = self._lookup('map', 'base_footprint')
        if tf is None:
            return None
        return (tf[0][0], tf[0][1], core.yaw_from_quat(tf[1]))

    def pose_in_odom(self):
        """주행거리(odom) 기준 위치. 지도 없이(no_nav) 시험할 때 쓴다."""
        tf = self._lookup('odom', 'base_footprint')
        if tf is None:
            return None
        return (tf[0][0], tf[0][1], core.yaw_from_quat(tf[1]))

    # ---- Nav2 -----------------------------------------------------------------
    def clear_costmaps(self):
        """Nav2 장애물 지도(global/local costmap)를 비운다. 지나간 사람 등 남은 장애물 때문에 경로가 막혔을 때."""
        n = 0
        for cli in self.clear_clients:
            if not cli.wait_for_service(timeout_sec=2.0):
                continue
            fut = cli.call_async(ClearEntireCostmap.Request())
            if self._wait(fut, 3.0) == 'ok':
                n += 1
        self.get_logger().warn('Nav2 장애물 지도를 비웠다 (%d/2)' % n)
        return n > 0

    def goto(self, x, y, yaw, timeout):
        """Nav2로 이동. 실패하면 장애물 지도를 비우고 한 번 더 해 본다 (2026-11-26: 남은 장애물 표시로 목표가 막혔다)."""
        if self._goto_once(x, y, yaw, timeout):
            return True
        self._check_abort()
        if not self.clear_costmaps():
            return False
        time.sleep(1.0)
        self.get_logger().warn('다시 이동해 본다')
        return self._goto_once(x, y, yaw, timeout)

    def _goto_once(self, x, y, yaw, timeout):
        self.stop()
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        q = core.quat_from_yaw(float(yaw))
        (goal.pose.pose.orientation.x, goal.pose.pose.orientation.y,
         goal.pose.pose.orientation.z, goal.pose.pose.orientation.w) = q
        self.get_logger().info('이동: (%.2f, %.2f) 방향 %.2f rad' % (x, y, yaw))
        status, _ = self._run_action(self.nav_client, goal, float(timeout), 'Nav2 이동')
        if status != GoalStatus.STATUS_SUCCEEDED:
            if status is not None:
                self.get_logger().error('Nav2가 이동을 끝내지 못했다 (status=%s)' % status)
            return False
        return True

    def set_initial_pose(self, x, y, yaw):
        """AMCL 초기 위치를 보내고 map -> base_footprint 가 생길 때까지 기다린다."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        q = core.quat_from_yaw(float(yaw))
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = q
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.068
        for _ in range(20):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_initial.publish(msg)
            self.sleep(0.5)
            if self.tf_buffer.can_transform('map', 'base_footprint', Time()):
                return True
        return False

    # ---- 준비 상태 점검 --------------------------------------------------------
    def problems(self, need_nav=True, need_perception=True):
        """지금 미션을 시작하면 안 되는 이유의 목록. 비어 있으면 준비 완료."""
        out = []
        if self.arm_joints() is None:
            out.append('/joint_states 가 안 들어온다 (라즈베리파이에서 bringup 실행 여부, ROS_DOMAIN_ID)')
        if not self.arm_client.server_is_ready():
            out.append('arm_controller 액션 서버가 없다')
        if not self.grip_client.server_is_ready():
            out.append('gripper_controller 액션 서버가 없다')
        if not self.tf_buffer.can_transform('link1', 'link5', Time()):
            out.append('TF link1 <- link5 가 없다 (robot_state_publisher)')
        elif not self.tf_buffer.can_transform('link1', self.camera_frame, Time()):
            out.append('TF link5 <- %s 가 없다 (camera_tf 노드 실행 여부)' % self.camera_frame)
        if need_perception and time.monotonic() - self._perception_time > 3.0:
            out.append('/perception/status 가 안 들어온다 (Orin에서 인식 노드 실행 여부)')
        if need_nav:
            if not self.nav_client.server_is_ready():
                out.append('Nav2 navigate_to_pose 액션 서버가 없다')
        return out

    def perception_status(self):
        if time.monotonic() - self._perception_time > 3.0:
            return None
        return self._perception_status

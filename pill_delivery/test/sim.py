"""미션 로직 시험용 가짜 로봇.

실제 로봇의 물리나 Nav2를 흉내 내는 것이 아니라, 미션 코드가 쓰는 인터페이스를
기하 계산으로만 채운 것이다. 좌표계 연결(map -> base -> link1 -> link5 -> 카메라),
카메라 시야, 그리퍼가 약통에 닿았는지, 팔이 금지 영역에 들어갔는지를 계산한다.
"""
import math
import random

import numpy as np

from pill_delivery import core

BASE_Z = 0.010                      # base_footprint -> base_link
LINK1_IN_BASE = (-0.092, 0.0, 0.091)
FRONT_EDGE = 0.069                  # base_link 원점에서 상판 앞 가장자리까지
HFOV_HALF = math.radians(69.0 / 2)  # D435 컬러 16:9
VFOV_HALF = math.radians(42.0 / 2)


def _T(xyz=(0, 0, 0), R=None):
    T = np.eye(4)
    T[:3, 3] = xyz
    if R is not None:
        T[:3, :3] = R
    return T


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


# 카메라 몸체 좌표계(x 앞, y 왼쪽, z 위) <- 광학 좌표계(x 오른쪽, y 아래, z 앞)
R_BODY_OPTICAL = np.array([[0, 0, 1.0], [-1.0, 0, 0], [0, -1.0, 0]])


class SimRobot:

    def __init__(self, cfg, bottles=None, person=None, shelf_x=None, start=(0.0, 0.0, 0.0),
                 bottle_radius=0.02, seed=0):
        self.cfg = cfg
        self.t = 0.0
        self.base = list(start)
        self.q = list(cfg['arm']['poses']['home'])
        self.grip = 0.0
        self.mode = 'idle'
        self.cmd = (0.0, 0.0)
        self.cmd_time = -10.0
        self.bottles = {k: np.array(v, dtype=float) for k, v in (bottles or {}).items()}  # 약통 중심(map)
        self.bottle_radius = bottle_radius
        self.shelf_dir = np.array([1.0, 0.0, 0.0])     # 로봇 쪽에서 선반을 바라보는 방향
        self.shelf_x = shelf_x
        # 사람은 한 명 (x, y, z) 또는 여러 명 [(x, y, z), ...]. 인식 노드처럼 화면 안에서 가장 가까운 사람만 알린다
        self.people = ([] if person is None else
                       [np.array(q, dtype=float) for q in (person if hasattr(person[0], '__len__') else [person])])
        self.held = None
        self.det_marker = {}
        self.det_person = None
        self.violations = []
        self.logs = []
        self.states = []
        self.nav_fail = []          # goto가 실패해야 하는 (x, y) 목록
        self.goto_calls = []
        self.grip_closed_on = []
        self.grip_stuck = False     # True면 여는 명령을 받아도 그리퍼가 움직이지 않는다
        self.grip_target = 0.0
        self.takes_after = None     # 약하게 잡힌 지 이만큼(초) 지나면 사람이 약통을 빼 간다. None이면 아무도 안 가져간다
        self.soft_since = None      # 약하게 잡기 시작한 시각 (꽉 잡으면 None)
        self.release_after = None   # HANDOVER_WAIT가 된 뒤 이만큼(초) 지나면 놓기 신호가 온다
        self.wait_since = None
        self.released_by = None     # 약통이 손에서 떠난 이유: 'taken' | 'opened'
        # 그리퍼 전류 (pulse 건네기). 라즈베리파이 드라이버의 gripper_current_controller를 흉내 낸다
        self.grip_current = 80.0
        self.current_ok = True      # False면 드라이버에 전류 조절이 없는 로봇
        self.current_log = []
        self.weak_since = None      # 전류가 약해진(20 미만) 시각. 이만큼 takes_after가 지나면 사람이 빼 간다
        self.rng = random.Random(seed)
        self._frame_t = 0.0

    # ---- 좌표계 ---------------------------------------------------------------
    def T_map_base(self):
        return _T((self.base[0], self.base[1], BASE_Z), _rz(self.base[2]))

    def T_base_link1(self):
        return _T(LINK1_IN_BASE)

    def T_link1_link5(self):
        p = core.fk_plane(self.q)
        r4, z4 = p['j4']
        q1 = self.q[0]
        xyz = (core.J1_X + r4 * math.cos(q1), r4 * math.sin(q1), z4)
        return _T(xyz, _rz(q1) @ _ry(p['pitch']))

    def T_link5_optical(self):
        cam = self.cfg['camera']
        roll, pitch, yaw = cam['rpy']
        R = _rz(yaw) @ _ry(pitch) @ _rx(roll) @ R_BODY_OPTICAL
        return _T(cam['xyz'], R)

    def T_map_optical(self):
        return self.T_map_base() @ self.T_base_link1() @ self.T_link1_link5() @ self.T_link5_optical()

    def _T_map(self, frame):
        if frame in ('map', 'odom'):        # 가짜 로봇에서는 주행 오차가 없어 같다
            return np.eye(4)
        if frame in ('base_link', 'base_footprint'):
            return self.T_map_base()
        if frame == 'link1':
            return self.T_map_base() @ self.T_base_link1()
        raise ValueError(frame)

    def ee_map(self):
        (x, y, z), _ = core.fk(self.q)
        return (self.T_map_base() @ self.T_base_link1() @ np.array([x, y, z, 1.0]))[:3]

    def marker_map(self, marker_id):
        """마커는 약통의 로봇 쪽 면에 붙어 있다."""
        return self.bottles[marker_id] - self.shelf_dir * self.bottle_radius

    # ---- 시간 진행 ------------------------------------------------------------
    def now(self):
        return self.t

    def sleep(self, dt):
        end = self.t + dt
        while self.t < end - 1e-9:
            self._step(min(0.02, end - self.t))

    def _step(self, dt):
        v, w = self.cmd if (self.t - self.cmd_time) < 0.5 else (0.0, 0.0)   # cmd_vel_timeout 0.5 s
        self.base[0] += v * math.cos(self.base[2]) * dt
        self.base[1] += v * math.sin(self.base[2]) * dt
        self.base[2] = core.wrap(self.base[2] + w * dt)
        self.t += dt
        self._after_motion()

    def _after_motion(self):
        if (self.held is not None and self.takes_after is not None and self.soft_since is not None
                and self.t - self.soft_since >= self.takes_after):
            self.held = None                    # 사람이 빼 갔다. 손가락은 목표까지 더 닫힌다
            self.grip = self.grip_target
            self.soft_since = None
            self.released_by = 'taken'
        if (self.held is not None and self.takes_after is not None and self.weak_since is not None
                and self.t - self.weak_since >= self.takes_after):
            self.held = None                    # 힘이 빠진 약통을 사람이 빼 갔다
            self.weak_since = None
            self.released_by = 'taken'
        # 빈손이면 손가락은 닫기 목표 쪽으로 움직인다 (전류가 조금이라도 있을 때)
        if self.held is None and self.grip_current > 0.5 and self.grip_target < self.grip:
            self.grip = self.grip_target
        if self.held is not None:
            self.bottles[self.held] = self.ee_map()
        if self.shelf_x is not None:
            front = self.base[0] + FRONT_EDGE * math.cos(self.base[2])
            if front > self.shelf_x:
                self._violate('로봇 몸체가 선반에 닿음')
        if self.t - self._frame_t >= 1.0 / 15.0:
            self._frame_t = self.t
            self._camera_frame()

    def _violate(self, msg):
        if msg not in self.violations:
            self.violations.append(msg)

    def _in_view(self, p_opt, vmargin=0.0):
        if p_opt[2] <= 0.05:
            return False
        return (abs(math.atan2(p_opt[0], p_opt[2])) < HFOV_HALF
                and abs(math.atan2(p_opt[1], p_opt[2])) < VFOV_HALF + vmargin)

    def _camera_frame(self):
        T = np.linalg.inv(self.T_map_optical())
        if self.mode in ('aruco', 'both'):
            for marker_id in self.bottles:
                if marker_id == self.held:
                    continue
                p = (T @ np.append(self.marker_map(marker_id), 1.0))[:3]
                if self._in_view(p) and 0.10 < p[2] < 1.2:
                    noise = np.array([self.rng.gauss(0, 0.0008) for _ in range(3)])
                    self.det_marker[marker_id] = (p + noise, self.t)
        if self.mode in ('person', 'both'):
            seen = [(T @ np.append(q, 1.0))[:3] for q in self.people]
            seen = [p for p in seen if self._in_view(p) and 0.4 < p[2] < 5.0]
            if seen:
                p = min(seen, key=lambda v: v[2])
                noise = np.array([self.rng.gauss(0, 0.01) for _ in range(3)])
                self.det_person = (p + noise, self.t)

    # ---- 미션이 쓰는 인터페이스 ------------------------------------------------
    def log(self, msg):
        self.logs.append('[%7.2f] %s' % (self.t, msg))

    def set_state(self, name):
        self.states.append(name)
        if name == 'HANDOVER_WAIT':
            self.wait_since = self.t

    def release_requested(self):
        return (self.release_after is not None and self.wait_since is not None
                and self.t - self.wait_since >= self.release_after)

    def clear_release(self):
        self.wait_since = None

    def set_mode(self, mode):
        self.mode = mode

    def arm_joints(self):
        return list(self.q)

    def move_joints(self, path, durations):
        prev = list(self.q)
        for q, dur in zip(path, durations):
            if not core.within_limits(q, 0.0):
                self._violate('관절 한계 초과 명령')
            hit = core.path_collision(prev, q, self.cfg['keepout'])
            if hit:
                self._violate('팔이 %s 영역을 지남' % hit)
            steps = max(1, int(dur / 0.05))
            for i in range(1, steps + 1):
                self.q = [a + (b - a) * i / steps for a, b in zip(prev, q)]
                self._step(dur / steps)
            prev = list(q)
        return True

    def gripper(self, pos):
        pos = max(core.GRIPPER_MIN, min(core.GRIPPER_MAX, pos))
        self.grip_target = pos
        self.soft_since = None
        if pos >= self.grip:                      # 여는 중
            if not self.grip_stuck:
                if self.held is not None:
                    self.released_by = 'opened'
                self.held = None
                self.grip = pos
        else:                                     # 닫는 중
            contact = self.bottle_radius - 0.020 - 0.002      # 약통에 닿아 멈추는 값
            caught = None
            if self.held is None:
                ee = self.ee_map()
                for marker_id, c in self.bottles.items():
                    horiz = math.hypot(ee[0] - c[0], ee[1] - c[1])
                    if horiz < 0.012 and abs(ee[2] - c[2]) < 0.035:
                        caught = marker_id
                    elif horiz < 0.035 and abs(ee[2] - c[2]) < 0.05:
                        self._violate('그리퍼가 약통을 빗겨 닫힘 (오차 %.3f m)' % horiz)
            else:
                caught = self.held
            if caught is not None and pos < contact:
                if self.held is None:
                    self.grip_closed_on.append(caught)
                self.held = caught
                self.grip = contact
                if contact - pos <= 0.002:        # 목표가 접촉값 바로 아래면 약하게 잡은 것 (당기면 빠진다)
                    self.soft_since = self.t
            else:
                self.grip = pos
        self.sleep(0.5)
        return True

    def gripper_pos(self):
        return self.grip

    def gripper_current_ready(self):
        return self.current_ok

    def set_gripper_current(self, value):
        self.grip_current = float(value)
        self.current_log.append(self.grip_current)
        if self.grip_current < 20.0:
            self.weak_since = self.t if self.weak_since is None else self.weak_since
        else:
            self.weak_since = None

    def drive(self, v, w):
        self.cmd = (v, w)
        self.cmd_time = self.t

    def stop(self):
        self.cmd = (0.0, 0.0)
        self.cmd_time = self.t

    def _detection_in(self, frame, det, max_age):
        if det is None or (self.t - det[1]) > max_age:
            return None
        p_map = self.T_map_optical() @ np.append(det[0], 1.0)
        p = np.linalg.inv(self._T_map(frame)) @ p_map
        return (float(p[0]), float(p[1]), float(p[2]))

    def marker(self, frame, marker_id, max_age):
        return self._detection_in(frame, self.det_marker.get(marker_id), max_age)

    def person(self, frame, max_age):
        return self._detection_in(frame, self.det_person, max_age)

    def clear_person(self):
        self.det_person = None

    def pose_in_map(self):
        return tuple(self.base)


    def pose_in_odom(self):
        return tuple(self.base)

    def set_initial_pose(self, x, y, yaw):
        self.initial_pose = (x, y, yaw)

    def goto(self, x, y, yaw, timeout):
        self.goto_calls.append((x, y, yaw))
        self.stop()
        for fx, fy in self.nav_fail:
            if math.hypot(fx - x, fy - y) < 0.05:
                self.sleep(2.0)
                return False
        t_end = self.t + timeout
        gx = x + self.rng.uniform(-0.03, 0.03)       # Nav2 도착 오차 흉내
        gy = y + self.rng.uniform(-0.03, 0.03)
        gyaw = yaw + self.rng.uniform(-0.06, 0.06)
        heading = math.atan2(gy - self.base[1], gx - self.base[0])
        dist = math.hypot(gx - self.base[0], gy - self.base[1])
        legs = []
        if dist > 0.05:
            legs.append(('turn', heading))
            legs.append(('go', (gx, gy)))
        legs.append(('turn', gyaw))
        for kind, target in legs:
            while self.t < t_end:
                if kind == 'turn':
                    err = core.wrap(target - self.base[2])
                    if abs(err) < 0.02:
                        self.base[2] = target
                        break
                    self.base[2] = core.wrap(self.base[2] + math.copysign(min(abs(err), 1.0 * 0.05), err))
                else:
                    dx, dy = target[0] - self.base[0], target[1] - self.base[1]
                    d = math.hypot(dx, dy)
                    if d < 0.01:
                        break
                    step = min(d, 0.2 * 0.05)
                    self.base[0] += dx / d * step
                    self.base[1] += dy / d * step
                self.t += 0.05
                self._after_motion()
            else:
                return False
        return True

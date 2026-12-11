"""인식 노드 (Jetson Orin Nano에서 실행).

입력 : D435i 컬러 영상, 컬러에 맞춘 뎁스 영상, 카메라 정보
출력 : /aruco/markers   (visualization_msgs/MarkerArray)  마커 번호와 위치
       /person/point    (geometry_msgs/PointStamped)      가장 가까운 사람의 위치
       /perception/status          (std_msgs/String)      동작 상태 요약
       /perception/debug/compressed (sensor_msgs/CompressedImage) 확인용 영상(구독자가 있을 때만)
제어 : /perception/mode (std_msgs/String)  idle | aruco | person | both

모든 위치는 camera_frame 파라미터 이름의 좌표계(카메라 광학 좌표계: x 오른쪽, y 아래, z 앞)로 낸다.
영상은 이 노드 안에서만 쓰고 Wi-Fi로는 결과만 나간다.
"""
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from . import vision

MODES = ('idle', 'aruco', 'person', 'both')


def parse_classes(value):
    """'0' 또는 '0,1,2' 또는 숫자 -> [0, 1, 2]. 잘못된 값이면 ValueError."""
    if isinstance(value, (list, tuple)):
        parts = list(value)
    else:
        parts = [v for v in str(value).replace(' ', '').split(',') if v != '']
    out = [int(v) for v in parts]
    if not out or min(out) < 0:
        raise ValueError('person_class 값이 잘못됐다: %r' % (value,))
    return out


class Perception(Node):

    def __init__(self):
        super().__init__('perception')
        p = self.declare_parameter
        self.color_topic = p('color_topic', '/d435/color/image_raw').value
        self.depth_topic = p('depth_topic', '/d435/aligned_depth_to_color/image_raw').value
        self.info_topic = p('info_topic', '/d435/color/camera_info').value
        self.camera_frame = p('camera_frame', 'd435_optical').value
        self.marker_size = float(p('marker_size', 0.025).value)
        self.dictionary = p('dictionary', 'DICT_4X4_50').value
        self.use_depth_for_marker = bool(p('use_depth_for_marker', True).value)
        self.yolo_model = p('yolo_model', 'yolov8n.pt').value
        self.yolo_conf = float(p('yolo_conf', 0.5).value)
        self.yolo_imgsz = int(p('yolo_imgsz', 416).value)
        self.yolo_device = str(p('yolo_device', '', ParameterDescriptor(dynamic_typing=True)).value)   # '' 자동, 'cpu', '0'(GPU)
        # 사람으로 볼 클래스 번호. 여러 개면 쉼표로 ('0,1,2'). COCO 모델은 0
        self.person_classes = parse_classes(
            p('person_class', '0', ParameterDescriptor(dynamic_typing=True)).value)   # 0 또는 '0,1,2'
        self.person_stable = int(p('person_stable_frames', 3).value)
        self.person_min = float(p('person_min_range', 0.4).value)
        self.person_max = float(p('person_max_range', 5.0).value)
        self.debug_period = 1.0 / max(0.2, float(p('debug_rate', 3.0).value))
        self.mode = p('mode', 'both').value
        if self.mode not in MODES:
            self.mode = 'both'

        self.finder = vision.ArucoFinder(self.dictionary, self.marker_size)
        self.K = None
        self.dist = None
        self.depth = None
        self.depth_time = 0.0
        self.model = None
        self.model_failed = False
        self.person_streak = 0
        self.frames = 0
        self.last_fps_time = time.monotonic()
        self.fps = 0.0
        self.last_debug = 0.0
        self.last_ids = []
        self.last_person = None

        qos = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos)
        self.create_subscription(Image, self.depth_topic, self.on_depth, qos)
        self.create_subscription(Image, self.color_topic, self.on_color, qos)
        self.create_subscription(String, '/perception/mode', self.on_mode, 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/aruco/markers', 10)
        self.pub_person = self.create_publisher(PointStamped, '/person/point', 10)
        self.pub_status = self.create_publisher(String, '/perception/status', 10)
        self.pub_debug = self.create_publisher(CompressedImage, '/perception/debug/compressed', 1)
        self.create_timer(1.0, self.on_status)
        self.get_logger().info(
            '인식 노드 시작. 컬러=%s 뎁스=%s 마커 %.0f mm 모드=%s 사람 클래스=%s'
            % (self.color_topic, self.depth_topic, self.marker_size * 1000, self.mode, self.person_classes))

    # ---- 구독 콜백 ----------------------------------------------------------
    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist = np.array(msg.d, dtype=np.float64) if len(msg.d) >= 4 else np.zeros(5)
            self.get_logger().info('카메라 정보 수신: fx=%.1f fy=%.1f %dx%d'
                                   % (self.K[0, 0], self.K[1, 1], msg.width, msg.height))

    def on_depth(self, msg):
        try:
            self.depth = vision.depth_to_meters(msg)
            self.depth_time = time.monotonic()
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)

    def on_mode(self, msg):
        m = msg.data.strip().lower()
        if m in MODES and m != self.mode:
            self.mode = m
            self.person_streak = 0
            self.get_logger().info('모드 변경: %s' % m)

    def on_color(self, msg):
        if self.K is None or self.mode == 'idle':
            return
        try:
            bgr = vision.image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        depth = self.depth if (time.monotonic() - self.depth_time) < 0.5 else None
        if depth is not None and depth.shape[:2] != bgr.shape[:2]:
            depth = None      # 컬러와 크기가 다르면 정렬된 뎁스가 아니다
        stamp = msg.header.stamp
        found, boxes = [], []
        if self.mode in ('aruco', 'both'):
            found = self.do_aruco(bgr, depth, stamp)
        if self.mode in ('person', 'both'):
            boxes = self.do_person(bgr, depth, stamp)
        self.frames += 1
        self.maybe_debug(bgr, found, boxes)

    # ---- ArUco --------------------------------------------------------------
    def do_aruco(self, bgr, depth, stamp):
        found = self.finder.detect(bgr)
        arr = MarkerArray()
        ids = []
        for marker_id, corners in found:
            pose = self.finder.pose(corners, self.K, self.dist)
            if pose is None:
                continue
            tvec, quat = pose
            if self.use_depth_for_marker and depth is not None:
                tvec, _ = vision.refine_with_depth(tvec, corners, depth)
            m = Marker()
            m.header.frame_id = self.camera_frame
            m.header.stamp = stamp
            m.ns = 'aruco'
            m.id = marker_id
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in tvec)
            (m.pose.orientation.x, m.pose.orientation.y,
             m.pose.orientation.z, m.pose.orientation.w) = quat
            m.scale.x = m.scale.y = self.marker_size
            m.scale.z = 0.002
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.9
            m.lifetime.nanosec = 500000000
            arr.markers.append(m)
            ids.append(marker_id)
        self.last_ids = ids
        if arr.markers:
            self.pub_markers.publish(arr)
        return found

    # ---- 사람 ---------------------------------------------------------------
    def load_model(self):
        if self.model is not None or self.model_failed:
            return
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.yolo_model)
            names = dict(self.model.names)
            used = {c: names.get(c, '없음') for c in self.person_classes}
            self.get_logger().info('YOLO 모델 로드: %s, 사람으로 보는 클래스 %s' % (self.yolo_model, used))
            missing = [c for c in self.person_classes if c not in names]
            if missing:
                self.get_logger().error('person_class %s 번이 모델에 없다. 모델의 클래스: %s' % (missing, names))
        except Exception as e:      # ultralytics 미설치, 모델 파일 없음 등
            self.model_failed = True
            self.get_logger().error('YOLO를 쓸 수 없다: %s (ArUco는 계속 동작)' % e)

    def do_person(self, bgr, depth, stamp):
        self.load_model()
        if self.model is None:
            return []
        kwargs = dict(classes=self.person_classes, conf=self.yolo_conf, imgsz=self.yolo_imgsz, verbose=False)
        if self.yolo_device:
            kwargs['device'] = self.yolo_device
        res = self.model.predict(bgr, **kwargs)[0]
        boxes = []
        if res.boxes is not None and len(res.boxes) > 0:
            xyxy = res.boxes.xyxy.cpu().numpy()
            conf = res.boxes.conf.cpu().numpy()
            boxes = [(tuple(float(v) for v in b), float(c)) for b, c in zip(xyxy, conf)]
        best = None
        if depth is not None:
            for box, c in boxes:          # 거리가 재지는 사람 가운데 가장 가까운 사람
                pt = vision.person_point(box, depth, self.K, self.person_min, self.person_max)
                if pt is not None and (best is None or pt[2] < best[2]):
                    best = pt
        if best is None:
            self.person_streak = 0
            self.last_person = None
            return boxes
        self.person_streak += 1
        self.last_person = best
        if self.person_streak >= self.person_stable:
            msg = PointStamped()
            msg.header.frame_id = self.camera_frame
            msg.header.stamp = stamp
            msg.point.x, msg.point.y, msg.point.z = (float(v) for v in best)
            self.pub_person.publish(msg)
        return boxes

    # ---- 상태, 확인용 영상 ---------------------------------------------------
    def on_status(self):
        now = time.monotonic()
        self.fps = self.frames / max(1e-3, now - self.last_fps_time)
        self.frames = 0
        self.last_fps_time = now
        depth_ok = (now - self.depth_time) < 1.0
        person = 'none' if self.last_person is None else '%.2fm' % self.last_person[2]
        yolo = 'off' if self.model_failed else ('ready' if self.model is not None else 'not loaded')
        msg = String()
        msg.data = ('mode=%s fps=%.1f camera_info=%s depth=%s markers=%s person=%s yolo=%s'
                    % (self.mode, self.fps, 'ok' if self.K is not None else 'waiting',
                       'ok' if depth_ok else 'no', self.last_ids, person, yolo))
        self.pub_status.publish(msg)
        if self.K is None:
            self.get_logger().warn('카메라 정보를 기다리는 중: %s' % self.info_topic,
                                   throttle_duration_sec=5.0)

    def maybe_debug(self, bgr, found, boxes):
        now = time.monotonic()
        if now - self.last_debug < self.debug_period or self.pub_debug.get_subscription_count() == 0:
            return
        self.last_debug = now
        img = bgr.copy()
        for marker_id, corners in found:
            pts = corners.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [pts], True, (0, 255, 0), 2)
            c = corners.mean(axis=0).astype(int)
            cv2.putText(img, str(marker_id), (int(c[0]) - 6, int(c[1]) + 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        for (x1, y1, x2, y2), c in boxes:
            cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), (255, 160, 0), 2)
            cv2.putText(img, 'person %.2f' % c, (int(x1), max(12, int(y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 160, 0), 1)
        if img.shape[1] > 480:
            s = 480.0 / img.shape[1]
            img = cv2.resize(img, (480, int(img.shape[0] * s)))
        ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 60])
        if ok:
            out = CompressedImage()
            out.header.frame_id = self.camera_frame
            out.header.stamp = self.get_clock().now().to_msg()
            out.format = 'jpeg'
            out.data = enc.tobytes()
            self.pub_debug.publish(out)


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""영상 처리 모듈 (ROS 없이 동작).

- sensor_msgs/Image -> numpy 변환 (cv_bridge를 쓰지 않는다. Jetson에서 numpy 버전 충돌을 피하려고)
- ArUco 검출과 위치 추정 (OpenCV 4.5 ~ 5.x API 모두 지원)
- 뎁스 영상에서 거리 읽기
"""
import math

import cv2
import numpy as np


# ---- ROS 영상 메시지 -> numpy ------------------------------------------------
def image_to_bgr(msg):
    """sensor_msgs/Image(rgb8, bgr8, mono8) -> BGR numpy 배열."""
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(h, step)[:, :w * 4].reshape(h, w, 4)
        code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    if enc in ('mono8', '8uc1'):
        img = buf.reshape(h, step)[:, :w]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError('지원하지 않는 영상 형식: %s' % msg.encoding)


def depth_to_meters(msg):
    """sensor_msgs/Image(16UC1 mm 또는 32FC1 m) -> float32 미터 배열. 0은 측정 실패."""
    h, w = msg.height, msg.width
    enc = msg.encoding.lower()
    if enc in ('16uc1', 'mono16'):
        dt = np.dtype(np.uint16).newbyteorder('>' if msg.is_bigendian else '<')
        d = np.frombuffer(msg.data, dtype=dt).reshape(h, msg.step // 2)[:, :w]
        return d.astype(np.float32) * 0.001
    if enc == '32fc1':
        d = np.frombuffer(msg.data, dtype=np.float32).reshape(h, msg.step // 4)[:, :w]
        return np.nan_to_num(d, nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
    raise ValueError('지원하지 않는 뎁스 형식: %s' % msg.encoding)


# ---- ArUco ------------------------------------------------------------------
def _dictionary(name):
    code = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, 'getPredefinedDictionary'):
        return cv2.aruco.getPredefinedDictionary(code)
    return cv2.aruco.Dictionary_get(code)          # OpenCV 4.5 이하


class ArucoFinder:
    """ArUco 마커를 찾아 카메라 광학 좌표계(x 오른쪽, y 아래, z 앞)에서의 위치를 구한다."""

    def __init__(self, dictionary='DICT_4X4_50', marker_size=0.025):
        self.size = float(marker_size)
        self.dictionary = _dictionary(dictionary)
        if hasattr(cv2.aruco, 'ArucoDetector'):      # OpenCV 4.7 이상
            params = cv2.aruco.DetectorParameters()
            self._tune(params)
            self._detector = cv2.aruco.ArucoDetector(self.dictionary, params)
            self._params = None
        else:
            self._detector = None
            self._params = cv2.aruco.DetectorParameters_create()
            self._tune(self._params)
        s = self.size / 2.0
        # 마커 좌표계: 중심 원점, x 오른쪽, y 위, z 마커 면에서 카메라 쪽
        self._obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)

    @staticmethod
    def _tune(params):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.adaptiveThreshWinSizeMin = 3
        params.adaptiveThreshWinSizeMax = 33
        params.adaptiveThreshWinSizeStep = 6
        params.minMarkerPerimeterRate = 0.02

    def detect(self, bgr):
        """반환: [(id, corners(4x2 float))]"""
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self._params)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float64)) for i, c in zip(ids.flatten(), corners)]

    def pose(self, corners, K, dist=None):
        """마커 중심의 위치 tvec(3,)과 자세 쿼터니언(x, y, z, w). 실패하면 None."""
        dist = np.zeros(5) if dist is None else np.asarray(dist, dtype=np.float64)
        flag = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
        ok, rvec, tvec = cv2.solvePnP(self._obj, corners, np.asarray(K, dtype=np.float64), dist, flags=flag)
        if not ok:
            return None
        R, _ = cv2.Rodrigues(rvec)
        return tvec.reshape(3), mat_to_quat(R)


def mat_to_quat(R):
    """회전행렬 -> 쿼터니언 (x, y, z, w)."""
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return (float(x), float(y), float(z), float(w))


# ---- 뎁스 -------------------------------------------------------------------
def depth_median(depth_m, u0, v0, u1, v1, d_min=0.1, d_max=6.0):
    """사각 영역 안 유효 뎁스의 중앙값(m). 유효 화소가 부족하면 None."""
    h, w = depth_m.shape[:2]
    u0, u1 = max(0, int(u0)), min(w, int(u1))
    v0, v1 = max(0, int(v0)), min(h, int(v1))
    if u1 - u0 < 1 or v1 - v0 < 1:
        return None
    roi = depth_m[v0:v1, u0:u1]
    vals = roi[(roi > d_min) & (roi < d_max)]
    if vals.size < max(4, 0.15 * roi.size):
        return None
    return float(np.median(vals))


def refine_with_depth(tvec, corners, depth_m, max_ratio=0.3):
    """PnP로 구한 마커 위치의 거리를 뎁스 값으로 보정한다.

    뎁스가 없거나 PnP와 30% 넘게 다르면 PnP 값을 그대로 쓴다.
    반환: (tvec, 뎁스를 썼는지)
    """
    c = corners.mean(axis=0)
    half = max(2.0, 0.25 * float(np.linalg.norm(corners[0] - corners[2])) / math.sqrt(2))
    d = depth_median(depth_m, c[0] - half, c[1] - half, c[0] + half + 1, c[1] + half + 1)
    if d is None or tvec[2] <= 0:
        return tvec, False
    if abs(d - tvec[2]) > max_ratio * tvec[2]:
        return tvec, False
    return tvec * (d / tvec[2]), True


def backproject(u, v, depth, K):
    """화소 (u, v)와 거리 -> 카메라 광학 좌표계의 점 (x, y, z)."""
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    return ((u - cx) * depth / fx, (v - cy) * depth / fy, depth)


def person_point(box, depth_m, K, d_min=0.4, d_max=5.0):
    """사람 박스(x1, y1, x2, y2)에서 몸통 부근의 3D 위치. 뎁스가 없으면 None."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    u0, u1 = x1 + 0.3 * w, x2 - 0.3 * w
    v0, v1 = y1 + 0.2 * h, y1 + 0.6 * h
    d = depth_median(depth_m, u0, v0, u1, v1, d_min, d_max)
    if d is None:
        return None
    return backproject((u0 + u1) / 2.0, (v0 + v1) / 2.0, d, K)

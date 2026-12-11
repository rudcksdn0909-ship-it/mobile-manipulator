"""vision.py 시험. 합성 영상에서 마커 위치가 복원되는지 확인한다."""
import math
import os
import sys
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from pill_delivery import vision  # noqa: E402

W, H = 640, 360
FX = FY = 460.0
K = np.array([[FX, 0, W / 2], [0, FY, H / 2], [0, 0, 1]], dtype=np.float64)
SIZE = 0.025


def _marker_image(marker_id, px=200):
    d = vision._dictionary('DICT_4X4_50')
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(d, marker_id, px)
    return cv2.aruco.drawMarker(d, marker_id, px)


def _render(marker_id, tvec, rvec):
    """마커를 주어진 자세로 카메라 영상에 그려 넣는다 (흰 여백 포함)."""
    px, border = 200, 50
    tile = np.full((px + 2 * border, px + 2 * border), 255, np.uint8)
    tile[border:-border, border:-border] = _marker_image(marker_id, px)
    full = px + 2 * border
    scale = SIZE / px
    s = full * scale / 2.0
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
    img_pts, _ = cv2.projectPoints(obj, rvec, tvec, K, np.zeros(5))
    src = np.array([[0, 0], [full, 0], [full, full], [0, full]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(src, img_pts.reshape(4, 2).astype(np.float32))
    canvas = np.full((H, W), 128, np.uint8)
    warped = cv2.warpPerspective(tile, M, (W, H), flags=cv2.INTER_AREA, borderValue=128)
    mask = cv2.warpPerspective(np.full_like(tile, 255), M, (W, H))
    canvas[mask > 0] = warped[mask > 0]
    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def test_aruco_position_recovered():
    finder = vision.ArucoFinder('DICT_4X4_50', SIZE)
    cases = [
        (2, (0.00, 0.00, 0.30), (0.0, 0.0, 0.0)),
        (3, (0.05, -0.03, 0.25), (0.0, 0.3, 0.0)),
        (1, (-0.06, 0.04, 0.40), (0.25, -0.2, 0.1)),
        (4, (0.02, 0.05, 0.20), (-0.2, 0.0, 0.0)),
    ]
    for marker_id, tvec, rv in cases:
        # 마커 면이 카메라를 향하도록 x축으로 180도 돌린 뒤 조금 기울인다
        R0, _ = cv2.Rodrigues(np.array([math.pi, 0.0, 0.0]))
        R1, _ = cv2.Rodrigues(np.array(rv, dtype=np.float64))
        rvec, _ = cv2.Rodrigues(R1 @ R0)
        img = _render(marker_id, np.array(tvec, dtype=np.float64), rvec)
        found = finder.detect(img)
        assert [i for i, _ in found] == [marker_id], (marker_id, found)
        pose = finder.pose(found[0][1], K)
        assert pose is not None
        t, quat = pose
        err = np.linalg.norm(t - np.array(tvec))
        assert err < 0.01, (marker_id, t, tvec, err)
        assert abs(np.linalg.norm(quat) - 1.0) < 1e-6


def test_depth_refine_and_person_point():
    depth = np.zeros((H, W), np.float32)
    depth[150:210, 290:350] = 0.31
    corners = np.array([[300, 160], [340, 160], [340, 200], [300, 200]], dtype=np.float64)
    t = np.array([0.0, 0.0, 0.29])
    t2, used = vision.refine_with_depth(t, corners, depth)
    assert used and abs(t2[2] - 0.31) < 1e-6
    # 뎁스가 PnP와 크게 다르면 쓰지 않는다
    depth[150:210, 290:350] = 0.80
    t3, used = vision.refine_with_depth(t, corners, depth)
    assert not used and abs(t3[2] - 0.29) < 1e-9
    # 사람: 박스 몸통 부근 뎁스 2 m
    depth[:] = 0.0
    depth[60:300, 250:390] = 2.0
    p = vision.person_point((250, 60, 390, 300), depth, K)
    assert p is not None and abs(p[2] - 2.0) < 1e-6 and abs(p[0]) < 0.05
    assert vision.person_point((10, 10, 100, 200), depth, K) is None


def test_image_conversion():
    rgb = np.zeros((4, 6, 3), np.uint8)
    rgb[..., 0] = 200          # R
    msg = SimpleNamespace(height=4, width=6, step=18, encoding='rgb8', data=rgb.tobytes(), is_bigendian=0)
    bgr = vision.image_to_bgr(msg)
    assert bgr.shape == (4, 6, 3) and bgr[0, 0, 2] == 200 and bgr[0, 0, 0] == 0
    d = (np.arange(24, dtype=np.uint16).reshape(4, 6) * 100)
    dmsg = SimpleNamespace(height=4, width=6, step=12, encoding='16UC1', data=d.tobytes(), is_bigendian=0)
    dm = vision.depth_to_meters(dmsg)
    assert dm.shape == (4, 6) and abs(dm[1, 2] - 0.8) < 1e-6


def test_quaternion_from_matrix():
    for rv in [(0.3, -0.2, 0.9), (3.0, 0.1, 0.0), (0.0, 3.1, 0.2), (0.1, 0.0, 3.0)]:
        R, _ = cv2.Rodrigues(np.array(rv))
        x, y, z, w = vision.mat_to_quat(R)
        R2 = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(R, R2, atol=1e-9)

"""core.py 시험. ROS 없이 실행: python3 -m pytest test/test_core.py"""
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from pill_delivery import core  # noqa: E402


# ---- URDF 값을 그대로 쓰는 독립 정기구학 (회전행렬 곱) ------------------------
def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def urdf_fk(q):
    """open_manipulator_x.urdf.xacro의 joint origin/axis를 그대로 따라간 정기구학."""
    chain = [  # (origin xyz, 회전 함수)
        ((0.012, 0.0, 0.017), _rot_z),   # joint1, axis z
        ((0.0, 0.0, 0.0595), _rot_y),    # joint2, axis y
        ((0.024, 0.0, 0.128), _rot_y),   # joint3
        ((0.124, 0.0, 0.0), _rot_y),     # joint4
    ]
    R = np.eye(3)
    p = np.zeros(3)
    for (xyz, rot), qi in zip(chain, q):
        p = p + R @ np.array(xyz)
        R = R @ rot(qi)
    p = p + R @ np.array((0.126, 0.0, 0.0))   # end_effector_joint
    x_axis = R @ np.array((1.0, 0.0, 0.0))
    pitch = math.atan2(-x_axis[2], math.hypot(x_axis[0], x_axis[1]))
    return p, pitch


def _random_q(rng):
    return [rng.uniform(lo + 0.05, hi - 0.05) for lo, hi in core.JOINT_LIMITS]


def test_fk_matches_urdf():
    rng = random.Random(1)
    for _ in range(500):
        q = _random_q(rng)
        (x, y, z), _ = core.fk(q)
        p, _ = urdf_fk(q)
        assert np.allclose([x, y, z], p, atol=1e-9), (q, (x, y, z), p)


def test_fk_pitch_matches_urdf_when_not_flipped():
    rng = random.Random(2)
    n = 0
    for _ in range(500):
        q = _random_q(rng)
        _, pitch = core.fk(q)
        if abs(pitch) < math.pi / 2 - 0.05:
            _, p2 = urdf_fk(q)
            assert abs(pitch - p2) < 1e-9
            n += 1
    assert n > 100


def test_ik_roundtrip():
    rng = random.Random(3)
    solved = 0
    for _ in range(2000):
        q = _random_q(rng)
        (x, y, z), pitch = core.fk(q)
        # 파지점이 joint1 축 뒤쪽으로 넘어간 자세는 같은 점을 joint1을 180도 돌려 푸는 해가 나오므로 제외
        if core.fk_plane(q)['ee'][0] < 0.05:
            continue
        q2, why = core.ik(x, y, z, pitch, margin=0.0)
        assert q2 is not None, (q, why)
        (x2, y2, z2), p2 = core.fk(q2)
        assert math.dist((x, y, z), (x2, y2, z2)) < 1e-9
        assert abs(core.wrap(pitch - p2)) < 1e-9
        p_urdf, _ = urdf_fk(q2)
        assert np.allclose(p_urdf, (x, y, z), atol=1e-9)
        solved += 1
    assert solved > 1000


def test_ik_rejects_unreachable():
    q, why = core.ik(0.60, 0.0, 0.10, 0.0)
    assert q is None and '멀다' in why
    q, why = core.ik(core.J1_X, 0.0, 0.2, 0.0)
    assert q is None


def test_typical_grasp_reachable():
    # 선반 위 약통: joint1 축에서 0.33 m 앞, link1 기준 높이 0.07 ~ 0.18 m, 수평 접근
    for z in (0.07, 0.10, 0.14, 0.18):
        q, why = core.ik(core.J1_X + 0.33, 0.0, z, 0.0)
        assert q is not None, (z, why)
        assert core.pose_collision(q) is None, (z, q)


def test_named_poses_are_safe():
    poses = {
        'home': [0.0, -1.0, 0.7, 0.3],
        'look': [0.0, -1.0, 0.7, 0.8],
        'search': [0.0, -1.0, 0.7, -0.15],
        'handover': [0.0, -0.185, -0.815, 1.0],
    }
    for name, q in poses.items():
        assert core.within_limits(q), name
        assert core.pose_collision(q) is None, name
    for a in poses:
        for b in poses:
            assert core.path_collision(poses[a], poses[b]) is None, (a, b)


def test_collision_detects_lidar():
    # 팔을 앞으로 낮게 숙여 라이다 위를 덮는 자세는 막혀야 한다
    low = [0.0, 0.9, 0.9, 0.2]
    assert core.pose_collision(low) is not None
    # 라이다 바로 위로 그리퍼를 내리는 자세도 막혀야 한다
    q, why = core.ik(core.J1_X + 0.07, 0.0, 0.05, 1.2, margin=0.0)
    if q is not None:
        assert core.pose_collision(q) == 'lidar'
    # 안전한 자세에서 위험한 자세로 가는 경로도 막혀야 한다
    home = [0.0, -1.0, 0.7, 0.3]
    assert core.path_collision(home, low) is not None


def test_plan_path_uses_via():
    home = [0.0, -1.0, 0.7, 0.3]
    q_pre, why = core.ik(core.J1_X + 0.27, 0.0, 0.10, 0.0)
    assert q_pre is not None, why
    path, why = core.plan_joint_path(home, q_pre, via=home)
    assert path is not None, why
    for a, b in zip([home] + path[:-1], path):
        assert core.path_collision(a, b) is None


def test_grasp_sequence_from_marker():
    marker = (core.J1_X + 0.31, 0.04, 0.12)
    t = core.grasp_targets(marker, bottle_radius=0.02, z_offset=0.0, pre_dist=0.07, lift=0.04)
    prev = [0.0, -1.0, 0.7, 0.3]
    for key in ('pre', 'grasp', 'lift', 'retreat'):
        q, pitch, why = core.ik_best(*t[key])
        assert q is not None, (key, why)
        assert core.pose_collision(q) is None, key
        (x, y, z), _ = core.fk(q)
        assert math.dist((x, y, z), t[key]) < 1e-9
        prev = q
    # 파지점은 마커보다 방사 방향으로 약통 반지름만큼 더 멀다
    assert abs(math.hypot(t['grasp'][0] - core.J1_X, t['grasp'][1]) - (t['r_marker'] + 0.02)) < 1e-9


def test_transform_and_yaw():
    q = core.quat_from_yaw(math.pi / 2)
    p = core.transform_point((1.0, 2.0, 0.0), q, (1.0, 0.0, 0.0))
    assert np.allclose(p, (1.0, 3.0, 0.0), atol=1e-9)
    assert abs(core.yaw_from_quat(q) - math.pi / 2) < 1e-9


def test_approach_goal():
    gx, gy, yaw, dist = core.approach_goal((0.0, 0.0), (3.0, 0.0), 0.8)
    assert abs(gx - 2.2) < 1e-9 and abs(gy) < 1e-9
    assert abs(yaw) < 1e-9 and abs(dist - 3.0) < 1e-9
    gx, gy, yaw, _ = core.approach_goal((0.0, 0.0), (0.0, -2.0), 0.8)
    assert abs(gy + 1.2) < 1e-9 and abs(yaw + math.pi / 2) < 1e-9


def test_move_duration():
    assert core.move_duration([0, 0, 0, 0], [0, 0, 0, 0.1]) == 1.5
    assert abs(core.move_duration([0, 0, 0, 0], [0, 1.8, 0, 0]) - 3.0) < 1e-9


def test_camera_quat_matches_sim_convention():
    import numpy as np
    import sys, os
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import sim
    for rpy in ((0, 0, 0), (0.1, -0.2, 0.3), (-0.4, 0.5, -1.0), (3.0, 0.2, 0.1)):
        R_ref = sim._rz(rpy[2]) @ sim._ry(rpy[1]) @ sim._rx(rpy[0]) @ sim.R_BODY_OPTICAL
        R = np.array(core.quat_to_mat(core.camera_optical_quat(rpy)))
        assert np.allclose(R, R_ref, atol=1e-9), rpy
    # 광학축(z)은 장착 각이 0일 때 부모의 x(앞)를 본다
    p = core.transform_point((0, 0, 0), core.camera_optical_quat((0, 0, 0)), (0, 0, 1))
    assert max(abs(a - b) for a, b in zip(p, (1, 0, 0))) < 1e-9


def test_gripper_invert_mapping():
    """invert면 코드의 '열기(0.019)'가 제어기에는 -0.010으로, 읽은 값도 반대로 바뀐다."""
    assert core.gripper_to_hw(0.019, False) == 0.019
    assert abs(core.gripper_to_hw(0.019, True) - (-0.010)) < 1e-12
    assert abs(core.gripper_to_hw(-0.010, True) - 0.019) < 1e-12
    assert abs(core.gripper_to_hw(0.05, True) - (-0.010)) < 1e-12        # 범위 밖은 먼저 자른다
    for v in (-0.010, -0.0065, 0.0, 0.0155, 0.019):
        assert abs(core.gripper_from_hw(core.gripper_to_hw(v, True), True) - v) < 1e-12
    # 실측: 반대로 달린 그리퍼가 빈손으로 끝까지 닫히면 제어기 값 0.0155 -> 코드 값 -0.0065 (닫힘 쪽)
    assert abs(core.gripper_from_hw(0.0155, True) - (-0.0065)) < 1e-9
    assert core.gripper_from_hw(-0.0100, True) > 0.012                    # 실측 완전 열림은 open_min을 넘는다
    assert core.gripper_from_hw(None, True) is None


def test_soft_hold_and_release():
    t = core.soft_hold_target(0.0087, 0.004)
    assert abs(t - 0.0047) < 1e-9
    assert not core.handoff_released(0.0087, t, 0.004)   # 잡고 있다
    assert not core.handoff_released(0.0072, t, 0.004)   # 조금 눌렸을 뿐
    assert core.handoff_released(0.0050, t, 0.004)       # 빠졌다
    assert core.soft_hold_target(-0.008, 0.004) == core.GRIPPER_MIN

"""ROS 없이 동작하는 계산 모듈.

- OpenMANIPULATOR-X 정기구학/역기구학 (link1 좌표계 기준)
- 관절 경로가 라이다나 상판에 닿는지 검사
- 좌표 변환, 사람 접근 목표 계산

치수 출처: turtlebot3_manipulation_description (humble) open_manipulator_x.urdf.xacro
"""
import math

# ---- 팔 치수 (m) -----------------------------------------------------------
J1_X = 0.012          # link1 원점 -> joint1 축 (x)
J1_Z = 0.017          # link1 원점 -> joint1 (z)
J2_Z = 0.0595         # joint1 -> joint2 (z)
L3_X, L3_Z = 0.024, 0.128   # joint2 -> joint3 (관절각 0일 때)
LB = 0.124            # joint3 -> joint4
LT = 0.126            # joint4 -> end_effector_link (그리퍼 파지점)

LA = math.hypot(L3_X, L3_Z)       # joint2-joint3 직선 길이
BETA = math.atan2(L3_X, L3_Z)     # 그 직선이 수직에서 기운 각
SHOULDER_Z = J1_Z + J2_Z          # link1 원점에서 joint2까지 높이

JOINT_LIMITS = [
    (-math.pi * 0.9, math.pi * 0.9),
    (-math.pi * 0.57, math.pi * 0.5),
    (-math.pi * 0.3, math.pi * 0.44),
    (-math.pi * 0.57, math.pi * 0.65),
]
GRIPPER_MIN, GRIPPER_MAX = -0.010, 0.019   # gripper_left_joint (m)
LIMIT_MARGIN = 0.02   # 한계에서 이만큼 안쪽까지만 사용 (rad)


# 코드 안의 그리퍼 값은 항상 "클수록 벌어짐"(0.019 최대로 벌림, -0.010 끝까지 닫음)이다.
# 실물에서 방향이 반대로 달린 경우(gripper.invert: true) 제어기와 주고받을 때만 범위 안에서 뒤집는다.
def gripper_to_hw(pos, invert=False):
    """코드 값 -> 제어기에 보낼 gripper_left_joint 값."""
    pos = max(GRIPPER_MIN, min(GRIPPER_MAX, float(pos)))
    return (GRIPPER_MIN + GRIPPER_MAX) - pos if invert else pos


def gripper_from_hw(value, invert=False):
    """/joint_states 의 gripper_left_joint 값 -> 코드 값."""
    if value is None:
        return None
    return (GRIPPER_MIN + GRIPPER_MAX) - float(value) if invert else float(value)


def within_limits(q, margin=LIMIT_MARGIN):
    return all(lo + margin <= v <= hi - margin for v, (lo, hi) in zip(q, JOINT_LIMITS))


def fk_plane(q):
    """관절각 -> 팔 평면 안의 점들 (r, z). r은 joint1 축에서의 수평 거리, z는 link1 원점 기준 높이.

    반환: dict(j2, j3, j4, ee, pitch). pitch는 그리퍼가 아래로 숙인 각(+가 아래).
    """
    _, q2, q3, q4 = q
    a = q2 + BETA            # joint2-joint3 선분이 수직에서 앞으로 기운 각
    g = q2 + q3              # joint3-joint4 선분이 수평에서 아래로 숙인 각
    th = q2 + q3 + q4        # 그리퍼 피치
    j2 = (0.0, SHOULDER_Z)
    j3 = (j2[0] + LA * math.sin(a), j2[1] + LA * math.cos(a))
    j4 = (j3[0] + LB * math.cos(g), j3[1] - LB * math.sin(g))
    ee = (j4[0] + LT * math.cos(th), j4[1] - LT * math.sin(th))
    return {'j2': j2, 'j3': j3, 'j4': j4, 'ee': ee, 'pitch': th}


def fk(q):
    """관절각 -> 그리퍼 파지점 (x, y, z) [link1 좌표계], 피치."""
    p = fk_plane(q)
    r, z = p['ee']
    x = J1_X + r * math.cos(q[0])
    y = r * math.sin(q[0])
    return (x, y, z), p['pitch']


def ik(x, y, z, pitch=0.0, margin=LIMIT_MARGIN):
    """파지점 (x, y, z) [link1 좌표계]과 피치 -> 관절각 4개.

    4축 팔이라 접근 방향은 항상 joint1에서 바깥쪽(방사 방향)이다.
    반환: (q, None) 또는 (None, 실패 이유)
    """
    dx = x - J1_X
    r = math.hypot(dx, y)
    if r < 0.03:
        return None, '목표가 joint1 축에 너무 가까움'
    q1 = math.atan2(y, dx)
    zz = z - SHOULDER_Z
    wr = r - LT * math.cos(pitch)
    wz = zz + LT * math.sin(pitch)
    d2 = wr * wr + wz * wz
    s = (d2 - LA * LA - LB * LB) / (2.0 * LA * LB)
    if s > 1.0:
        return None, '너무 멀다 (팔 길이 초과 %.3f m)' % (math.sqrt(d2) - (LA + LB))
    if s < -1.0:
        return None, '너무 가깝다 (팔을 더 접을 수 없음)'
    psi = math.asin(s)
    q3 = BETA - psi
    alpha = math.atan2(wr, wz) - math.atan2(LB * math.cos(psi), LA + LB * math.sin(psi))
    q2 = alpha - BETA
    q4 = pitch - q2 - q3
    q = [q1, q2, q3, q4]
    for i, (v, (lo, hi)) in enumerate(zip(q, JOINT_LIMITS)):
        if not (lo + margin <= v <= hi - margin):
            return None, 'joint%d 한계 초과 (%.2f rad, 허용 %.2f ~ %.2f)' % (i + 1, v, lo, hi)
    return q, None


def ik_best(x, y, z, pitch_pref=0.0, pitch_min=-0.35, pitch_max=0.6, step=0.05):
    """선호 피치에서 가까운 순서로 피치를 바꿔가며 풀리는 해를 찾는다."""
    n = int(round((pitch_max - pitch_min) / step))
    cands = sorted((pitch_min + i * step for i in range(n + 1)),
                   key=lambda p: abs(p - pitch_pref))
    cands.insert(0, pitch_pref)
    last = None
    for p in cands:
        q, why = ik(x, y, z, p)
        if q is not None:
            return q, p, None
        last = why
    return None, None, last


# ---- 간섭 검사 --------------------------------------------------------------
# 팔 평면 (r, z)에서 들어가면 안 되는 영역. r0 <= r <= r1 이고 z < z_top 이면 충돌로 본다.
# 기본값은 URDF 기준 (라이다 x=-0.024, 팔 joint1 축 x=-0.080 -> 라이다 중심 r=0.056).
# 실제 라이다 위치가 다르면 config의 keepout 값을 바꾼다.
DEFAULT_KEEPOUT = [
    # 라이다: URDF상 r 0.021 ~ 0.091, 스캔면 높이 z 0.031. 여유를 더해 잡았다.
    {'name': 'lidar', 'r0': 0.02, 'r1': 0.10, 'z_top': 0.065},
    # 상판: joint1 축에서 앞 가장자리까지 0.149 m
    {'name': 'deck', 'r0': -0.20, 'r1': 0.17, 'z_top': 0.015},
    # 바닥: link1 원점은 바닥에서 0.101 m 위
    {'name': 'floor', 'r0': -1.0, 'r1': 1.0, 'z_top': -0.085},
]
GRIPPER_HALF_HEIGHT = 0.03   # 그리퍼 몸체가 축 아래로 내려오는 두께


def _segment_points(a, b, n):
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def pose_collision(q, keepout=None):
    """한 자세가 금지 영역에 들어가면 그 영역 이름을, 아니면 None을 돌려준다."""
    keepout = DEFAULT_KEEPOUT if keepout is None else keepout
    p = fk_plane(q)
    pts = [(pt, 0.012) for pt in _segment_points(p['j2'], p['j3'], 6)]
    pts += [(pt, 0.015) for pt in _segment_points(p['j3'], p['j4'], 6)]
    pts += [(pt, GRIPPER_HALF_HEIGHT) for pt in _segment_points(p['j4'], p['ee'], 6)]
    for (r, z), pad in pts:
        for k in keepout:
            if k['r0'] <= r <= k['r1'] and (z - pad) < k['z_top']:
                return k['name']
    return None


def path_collision(qa, qb, keepout=None, n=30):
    """qa에서 qb까지 관절 선형 보간 경로가 금지 영역을 지나면 영역 이름을 돌려준다."""
    for i in range(n + 1):
        t = i / n
        q = [a + (b - a) * t for a, b in zip(qa, qb)]
        hit = pose_collision(q, keepout)
        if hit:
            return hit
    return None


def plan_joint_path(q_from, q_to, via=None, keepout=None):
    """안전한 관절 경로(경유점 목록)를 만든다. 직행이 막히면 via 자세를 거친다.

    반환: ([q, ...], None) 또는 (None, 이유)
    """
    hit = path_collision(q_from, q_to, keepout)
    if hit is None:
        return [list(q_to)], None
    if via is not None:
        h1 = path_collision(q_from, via, keepout)
        h2 = path_collision(via, q_to, keepout)
        if h1 is None and h2 is None:
            return [list(via), list(q_to)], None
        return None, '경유 자세를 거쳐도 %s에 닿음' % (h1 or h2)
    return None, '%s에 닿음' % hit


def move_duration(q_from, q_to, max_speed=0.6, min_time=1.5):
    """관절 이동 시간(초). 가장 많이 움직이는 관절 기준."""
    d = max(abs(b - a) for a, b in zip(q_from, q_to))
    return max(min_time, d / max_speed)


# ---- 좌표 변환 --------------------------------------------------------------
def quat_to_mat(q):
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def transform_point(translation, quaternion, p):
    """부모 좌표계 <- 자식 좌표계 변환(translation, quaternion xyzw)을 점 p에 적용."""
    m = quat_to_mat(quaternion)
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + translation[i] for i in range(3))


def yaw_from_quat(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def approach_goal(robot_xy, person_xy, standoff):
    """사람 앞 standoff 거리 지점과 사람을 향하는 방향(yaw).

    반환: (gx, gy, yaw, 현재 거리)
    """
    dx = robot_xy[0] - person_xy[0]
    dy = robot_xy[1] - person_xy[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return robot_xy[0], robot_xy[1], 0.0, 0.0
    gx = person_xy[0] + dx / dist * standoff
    gy = person_xy[1] + dy / dist * standoff
    yaw = math.atan2(person_xy[1] - gy, person_xy[0] - gx)
    return gx, gy, yaw, dist


def grasp_targets(marker_xyz, bottle_radius, z_offset, pre_dist, lift):
    """마커 위치 [link1 좌표계]에서 접근/파지/들기 목표점을 만든다.

    4축 팔은 방사 방향으로만 접근하므로 마커의 자세는 쓰지 않는다.
    파지점 = 마커에서 방사 방향으로 bottle_radius 만큼 더 들어간 곳(약통 중심).
    """
    mx, my, mz = marker_xyz
    dx, dy = mx - J1_X, my
    r = math.hypot(dx, dy)
    ux, uy = dx / r, dy / r
    gz = mz + z_offset
    grasp = (mx + ux * bottle_radius, my + uy * bottle_radius, gz)
    pre = (grasp[0] - ux * pre_dist, grasp[1] - uy * pre_dist, gz)
    up = (grasp[0], grasp[1], gz + lift)
    back = (pre[0], pre[1], gz + lift)
    return {'pre': pre, 'grasp': grasp, 'lift': up, 'retreat': back, 'r_marker': r}


# ---- 카메라 장착 자세 ----------------------------------------------------------
# 카메라 몸체 좌표계(x 앞, y 왼쪽, z 위) <- 광학 좌표계(x 오른쪽, y 아래, z 앞)
R_BODY_OPTICAL = [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rpy_to_mat(roll, pitch, yaw):
    """고정축 roll(x) -> pitch(y) -> yaw(z) 순서. URDF의 rpy와 같은 약속."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
    ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]
    rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]
    return _matmul(rz, _matmul(ry, rx))


def mat_to_quat(m):
    """회전행렬 -> 쿼터니언 (x, y, z, w)."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)


def camera_optical_quat(rpy):
    """카메라 몸체의 장착 rpy(부모 좌표계 기준)로부터 부모 <- 광학 좌표계 쿼터니언."""
    return mat_to_quat(_matmul(rpy_to_mat(*rpy), R_BODY_OPTICAL))


def mat_transpose_apply(m, v):
    """m의 전치(역회전)를 벡터 v에 적용."""
    return tuple(m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2] for i in range(3))


# ---- 건네기: 약하게 잡고 빼 가면 알아채기 ----------------------------------------
def soft_hold_target(held, loosen):
    """잡은 위치(held)보다 loosen만큼만 더 닫는 목표. 위치 제어라 힘은 이 차이에 비례한다."""
    return max(GRIPPER_MIN, held - loosen)


def handoff_released(pos, target, loosen):
    """약통이 빠져 손가락이 목표 근처(차이의 40 % 안)까지 닫혔으면 True."""
    return pos <= target + 0.4 * loosen

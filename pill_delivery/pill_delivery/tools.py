"""조정과 점검용 명령 모음 (노트북에서 실행).

  ros2 run pill_delivery tool <명령> [값 ...]

  check                      준비 상태 점검 (무엇이 안 들어오는지 알려준다)
  where                      지도 위 현재 위치
  joints                     팔 관절값, 그리퍼 값, 파지점 위치
  pose <이름>                 mission.yaml의 arm.poses에 있는 자세로 이동 (home, look, search, handover ...)
  move <q1> <q2> <q3> <q4>   관절값으로 이동. 끝에 --force 를 붙이면 안전 검사 없이 보낸다
  xyz <x> <y> <z> [pitch]    파지점을 link1 기준 좌표로 이동
  grip open|close|<값>        그리퍼
  mode idle|aruco|person|both  Orin 인식 모드를 바꿔 둔다 (미션 노드가 돌고 있으면 미션이 다시 바꾼다)
  marker [번호] [초]          마커 위치를 계속 출력 (link1 기준)
  person [초]                사람 위치를 계속 출력 (base_link 기준)
  point <번호> [거리]         그리퍼 끝을 마커 앞 '거리'(기본 0.03 m)까지 가져간다. 카메라 위치 확인용
  calib_cam <번호> <x> <y> <z>  마커의 실제 위치(link1 기준, m)를 주면 camera.xyz 보정값을 계산
  set home|shelf|search      지금 로봇이 있는 자리를 site.yaml에 기록 (search는 지점 추가, 'set search clear'는 지점 비우기)
  softgrip <값> [벌림] [초]   지금 꽉 잡고 있는 약통을 '지금 값 - <값>' 목표로 약하게 잡고 그리퍼 값을 계속 출력 (그리퍼만 움직인다)
                             handover.soft_squeeze를 맞출 때 쓴다. [벌림]을 주면 그만큼 벌렸다가 닫는다(soft_reopen 시험)
  soft [전류] [초]            잡은 채로 그리퍼 전류 상한만 낮춰(기본 10, 원래 80) 힘을 빼고, 빼 가면 알리고 연다
  pulse [약] [강] [주기] [강시간] [초]  약하게 두다가 주기적으로 잠깐 쥐어 보며, 빼 가면 알리고 연다 (기본 0 10 1.0 0.3 90)
  release                    건네는 중인 미션에 '놓아라' 신호 보내기 (/handover/release)
  order <번호>                미션 노드에 요청 보내기
  cancel                     진행 중인 미션 중단
"""
import statistics
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, Int32

from . import config, core
from .arm import Arm
from .robot_io import MissionAbort, Robot


def _wait_for(robot, test, what, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if test():
            return True
        time.sleep(0.1)
    print('안 됨: %s' % what)
    return False


def _need_arm(robot):
    return _wait_for(robot, lambda: robot.arm_joints() is not None,
                     '/joint_states 가 안 들어온다. 라즈베리파이의 bringup과 ROS_DOMAIN_ID를 확인')


def _fmt(vals, digits=3):
    return '[' + ', '.join(('%.' + str(digits) + 'f') % v for v in vals) + ']'


def _measure(robot, frame, marker_id, samples=12, timeout=6.0):
    got = []
    end = time.monotonic() + timeout
    while time.monotonic() < end and len(got) < samples:
        m = robot.marker(frame, marker_id, 0.15)
        if m is not None:
            got.append(m)
        robot.sleep(0.12)
    if len(got) < 4:
        return None
    return tuple(statistics.median(v[i] for v in got) for i in range(3))


# ---- 명령 -------------------------------------------------------------------
def cmd_check(robot, args):
    time.sleep(3.0)
    probs = robot.problems(need_nav=True, need_perception=True)
    st = robot.perception_status()
    print('인식 노드: %s' % (st or '응답 없음'))
    pose = robot.pose_in_map()
    print('지도 위 위치: %s' % ('없음 (Nav2/AMCL 미실행 또는 초기 위치 미지정)' if pose is None
                             else 'x=%.2f y=%.2f yaw=%.2f' % pose))
    q = robot.arm_joints()
    print('팔 관절값: %s' % ('없음' if q is None else _fmt(q)))
    if not probs:
        print('문제 없음. 미션을 시작할 수 있다')
        return 0
    for p in probs:
        print('문제: ' + p)
    return 1


def cmd_where(robot, args):
    if not _wait_for(robot, lambda: robot.pose_in_map() is not None,
                     'TF map <- base_footprint 가 없다. Nav2를 켜고 RViz에서 초기 위치를 찍었는지 확인'):
        return 1
    time.sleep(0.5)
    x, y, yaw = robot.pose_in_map()
    print('{x: %.2f, y: %.2f, yaw: %.2f}' % (x, y, yaw))
    return 0


def cmd_joints(robot, args):
    if not _need_arm(robot):
        return 1
    q = robot.arm_joints()
    (x, y, z), pitch = core.fk(q)
    g = robot.gripper_pos()
    print('관절값(rad): %s' % _fmt(q))
    print('그리퍼: %s' % ('없음' if g is None else '%.4f' % g))
    print('파지점(link1 기준): x=%.3f y=%.3f z=%.3f pitch=%.2f  (바닥에서 %.3f m)' % (x, y, z, pitch, z + 0.101))
    hit = core.pose_collision(q, robot.cfg['keepout'])
    if hit:
        print('주의: 지금 자세는 금지 영역(%s) 안이다' % hit)
    return 0


def cmd_pose(robot, args):
    if len(args) != 1:
        print('사용법: pose <이름>   가능: %s' % ', '.join(robot.cfg['arm']['poses']))
        return 1
    if not _need_arm(robot):
        return 1
    arm = Arm(robot, robot.cfg)
    return 0 if arm.to_named(args[0]) else 1


def cmd_move(robot, args):
    force = '--force' in args
    vals = [a for a in args if a != '--force']
    if len(vals) != 4:
        print('사용법: move <q1> <q2> <q3> <q4> [--force]')
        return 1
    if not _need_arm(robot):
        return 1
    arm = Arm(robot, robot.cfg)
    return 0 if arm.to_joints([float(v) for v in vals], force=force) else 1


def cmd_xyz(robot, args):
    if len(args) not in (3, 4):
        print('사용법: xyz <x> <y> <z> [pitch]')
        return 1
    if not _need_arm(robot):
        return 1
    arm = Arm(robot, robot.cfg)
    pitch = float(args[3]) if len(args) == 4 else 0.0
    return 0 if arm.to_xyz(tuple(float(v) for v in args[:3]), pitch) else 1


def cmd_grip(robot, args):
    if len(args) != 1:
        print('사용법: grip open|close|<값 %.3f ~ %.3f>' % (core.GRIPPER_MIN, core.GRIPPER_MAX))
        return 1
    g = robot.cfg['gripper']
    val = {'open': g['open'], 'close': g['close']}.get(args[0])
    if val is None:
        val = float(args[0])
    if not robot.gripper(val):
        print('그리퍼가 응답하지 않는다')
        return 1
    robot.sleep(g['settle'])
    pos = robot.gripper_pos()
    print('그리퍼 값: %s' % ('없음' if pos is None else '%.4f' % pos))
    if pos is not None and args[0] == 'close':
        print('판정: %s (hold_min %.4f)' % ('무언가 잡혔다' if pos > g['hold_min'] else '빈손', g['hold_min']))
    return 0


def _open_after_handoff(robot):
    """가져간 뒤: 전류를 80으로 되돌리고 그리퍼를 연다 (다음 집기 준비)."""
    robot.set_gripper_current(80.0)
    robot.sleep(0.2)
    robot.gripper(robot.cfg['gripper']['open'])
    robot.sleep(0.5)
    pos = robot.gripper_pos()
    print('그리퍼를 열었다 (값 %s)' % ('없음' if pos is None else '%.4f' % pos))


def cmd_soft(robot, args):
    """건네기 시험: 잡은 채로 그리퍼 전류 상한만 낮춰 힘을 빼고(손가락은 벌리지 않는다),
    사람이 약통을 빼 가서 손가락이 빈손 쪽으로 닫히면 '가져갔다'로 판정한다. 팔과 바퀴는 움직이지 않는다.
    끝나면(가져감, 시간 초과, Ctrl-C) 전류 상한을 기본 80으로 되돌린다."""
    g = robot.cfg['gripper']
    current = float(args[0]) if args else 10.0
    secs = float(args[1]) if len(args) > 1 else 60.0
    if not 0.0 <= current <= 80.0:
        print('전류 값은 0 ~ 80 (기본 80, 약 2.69 mA 단위)')
        return 1
    if not _wait_for(robot, lambda: robot.gripper_pos() is not None,
                     '그리퍼 값을 읽을 수 없다 (/joint_states, 라즈베리파이 bringup 확인)'):
        return 1
    if not _wait_for(robot, robot.gripper_current_ready,
                     '라즈베리파이 드라이버가 전류 조절을 지원하지 않는다 (gripper_current_controller 없음)'):
        return 1
    held = robot.gripper_pos()
    if held <= g['hold_min']:
        print('지금 잡고 있는 것이 없다 (값 %.4f, hold_min %.4f). 먼저 약통을 잡는다' % (held, g['hold_min']))
        return 1

    def cur():
        c = robot.gripper_current()
        return '없음' if c is None else '%.0f' % c

    print('잡은 위치 %.4f, 실제 전류 %s. 닫기 명령은 그대로 두고 전류 상한만 80 -> %.0f' % (held, cur(), current))
    try:
        robot.set_gripper_current(current)
        robot.sleep(0.5)
        print('힘을 뺀 뒤: 위치 %.4f, 실제 전류 %s. 이제 약통을 빼 가 본다 (%.0f초, Ctrl-C로 중단)'
              % (robot.gripper_pos(), cur(), secs))
        end = time.monotonic() + secs
        since = None
        last_print = 0.0
        while time.monotonic() < end:
            pos = robot.gripper_pos()
            if pos is not None and pos < g['hold_min']:
                since = since or time.monotonic()
                if time.monotonic() - since >= 0.3:
                    print('가져갔다! 그리퍼 %.4f (hold_min %.4f 아래). 미션이라면 여기서 대기 위치로 돌아간다'
                          % (pos, g['hold_min']))
                    _open_after_handoff(robot)
                    return 0
            else:
                since = None
            if time.monotonic() - last_print > 0.5:
                last_print = time.monotonic()
                print('  그리퍼 %s  전류 %s' % ('없음' if pos is None else '%.4f' % pos, cur()))
            robot.sleep(0.05)
        print('시간 초과: 가져가지 않았다')
        return 2
    finally:
        robot.set_gripper_current(80.0)
        robot.sleep(0.3)
        print('전류 상한을 80으로 되돌렸다 (실제 전류 %s)' % cur())


def cmd_pulse(robot, args):
    """건네기 시험 (주기 모드): 대부분은 약한 전류(low)로 두어 빼기 쉽게 하고,
    period초마다 on초 동안만 high로 쥐어 본다. 약통이 빠졌으면 그때 손가락이 빈손 쪽으로 닫혀 알아챈다.
    팔과 바퀴는 움직이지 않는다. 끝나면 전류 상한을 80으로 되돌린다."""
    g = robot.cfg['gripper']
    vals = [float(a) for a in args]
    low, high, period, on, secs = (vals + [0.0, 10.0, 1.0, 0.3, 90.0][len(vals):])[:5]
    if not (0.0 <= low <= 80.0 and 0.0 <= high <= 80.0 and 0.0 < on < period):
        print('사용법: pulse [약 0] [강 10] [주기 1.0] [강 시간 0.3] [초 90]  (전류 0 ~ 80, 강 시간 < 주기)')
        return 1
    if not _wait_for(robot, lambda: robot.gripper_pos() is not None, '그리퍼 값을 읽을 수 없다'):
        return 1
    if not _wait_for(robot, robot.gripper_current_ready, '드라이버가 전류 조절을 지원하지 않는다'):
        return 1
    held = robot.gripper_pos()
    if held <= g['hold_min']:
        print('지금 잡고 있는 것이 없다 (값 %.4f)' % held)
        return 1

    def cur():
        c = robot.gripper_current()
        return '없음' if c is None else '%.0f' % c

    print('잡은 위치 %.4f. 약 %.0f / 강 %.0f, %.1f초마다 %.1f초 쥔다. 약통을 빼 가 본다 (%.0f초)'
          % (held, low, high, period, on, secs))
    try:
        t0 = time.monotonic()
        end = t0 + secs
        phase = None
        since = None
        last_print = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            want = 'high' if ((now - t0) % period) < on else 'low'
            if want != phase:
                phase = want
                robot.set_gripper_current(high if phase == 'high' else low)
            pos = robot.gripper_pos()
            if pos is not None and pos < g['hold_min']:
                since = since or now
                if now - since >= 0.2:
                    print('가져갔다! 그리퍼 %.4f (%s 구간, %.1f초 만에)' % (pos, '강' if phase == 'high' else '약', now - t0))
                    _open_after_handoff(robot)
                    return 0
            else:
                since = None
            if now - last_print > 0.25:
                last_print = now
                print('  %s  그리퍼 %s  전류 %s' % ('강' if phase == 'high' else '약',
                                               '없음' if pos is None else '%.4f' % pos, cur()))
            robot.sleep(0.03)
        print('시간 초과: 가져가지 않았다')
        return 2
    finally:
        robot.set_gripper_current(80.0)
        robot.sleep(0.3)
        print('전류 상한을 80으로 되돌렸다 (실제 전류 %s)' % cur())


def cmd_mode(robot, args):
    if len(args) != 1 or args[0] not in ('idle', 'aruco', 'person', 'both'):
        print('사용법: mode idle|aruco|person|both')
        return 1
    robot.set_mode(args[0])
    robot.sleep(2.5)
    print('인식 노드: %s' % (robot.perception_status() or '응답 없음'))
    robot._mode = None        # 끝낼 때 idle로 되돌리지 않는다
    return 0


def cmd_marker(robot, args):
    want = int(args[0]) if args else None
    secs = float(args[1]) if len(args) > 1 else 30.0
    robot.set_mode('aruco')
    end = time.monotonic() + secs
    print('마커 위치 출력 (%.0f초, Ctrl-C로 중단). link1 기준 x 앞 / y 왼쪽 / z 위' % secs)
    while time.monotonic() < end:
        ids = [want] if want is not None else robot.markers_seen(0.5)
        if not ids:
            print('  보이는 마커 없음   (%s)' % (robot.perception_status() or '인식 노드 응답 없음'))
        for i in ids:
            m = robot.marker('link1', i, 0.5)
            c = robot.marker(robot.camera_frame, i, 0.5)
            if m is None or c is None:
                print('  %2d번: 안 보임' % i)
            else:
                print('  %2d번: x=%.3f y=%+.3f z=%.3f   팔 축에서 %.3f m, 카메라에서 %.3f m'
                      % (i, m[0], m[1], m[2], ((m[0] - core.J1_X) ** 2 + m[1] ** 2) ** 0.5, c[2]))
        robot.sleep(0.5)
    return 0


def cmd_person(robot, args):
    secs = float(args[0]) if args else 30.0
    robot.set_mode('person')
    end = time.monotonic() + secs
    print('사람 위치 출력 (%.0f초). base_link 기준' % secs)
    while time.monotonic() < end:
        p = robot.person('base_link', 0.6)
        if p is None:
            print('  안 보임   (%s)' % (robot.perception_status() or '인식 노드 응답 없음'))
        else:
            print('  x=%.2f y=%+.2f z=%.2f   거리 %.2f m' % (p[0], p[1], p[2], (p[0] ** 2 + p[1] ** 2) ** 0.5))
        robot.sleep(0.5)
    return 0


def cmd_point(robot, args):
    if not args:
        print('사용법: point <번호> [거리]')
        return 1
    marker_id = int(args[0])
    gap = float(args[1]) if len(args) > 1 else 0.03
    if not _need_arm(robot):
        return 1
    arm = Arm(robot, robot.cfg)
    robot.set_mode('aruco')
    robot.gripper(robot.cfg['gripper']['open'])
    m = None
    for name in robot.cfg['grasp']['look_poses']:
        if not arm.to_named(name):
            return 1
        robot.sleep(0.8)
        m = _measure(robot, 'link1', marker_id)
        if m is not None:
            break
    if m is None:
        print('%d번 마커가 안 보인다' % marker_id)
        return 1
    print('마커(link1): x=%.3f y=%+.3f z=%.3f' % m)
    # 마커 앞 gap만큼 떨어진 점 (팔 축에서 마커를 향하는 방향으로)
    t = core.grasp_targets(m, -gap, 0.0, 0.06, 0.0)
    if not arm.to_xyz(t['pre']) or not arm.line_to(t['grasp']):
        print('갈 수 없다: %s' % arm.last_error)
        print('마커가 팔 회전축에서 0.25 ~ 0.34 m, 바닥에서 16 ~ 31 cm 높이에 있어야 한다')
        arm.to_named('home')
        return 1
    print('벌린 두 손가락 사이의 중심이 마커 중심 앞 %.0f mm에 있어야 한다.' % (gap * 1000))
    print('좌우/상하/앞뒤로 어긋난 만큼 calib_cam으로 보정하거나 camera.xyz를 고친다.')
    print('확인이 끝나면: ros2 run pill_delivery tool pose home')
    return 0


def cmd_calib_cam(robot, args):
    if len(args) != 4:
        print('사용법: calib_cam <번호> <x> <y> <z>   (마커 중심의 실제 위치, link1 기준, m)')
        print('  x: 팔 회전축(첫 번째 모터 축)에서 앞으로 잰 거리 + 0.012')
        print('  y: 왼쪽이 +, z: 바닥에서 잰 높이 - 0.101')
        return 1
    marker_id = int(args[0])
    truth = tuple(float(v) for v in args[1:])
    robot.set_mode('aruco')
    robot.sleep(1.5)
    m = _measure(robot, 'link1', marker_id, samples=20, timeout=8.0)
    if m is None:
        print('%d번 마커가 안 보인다. tool pose look 으로 카메라가 마커를 보게 한 뒤 다시 한다' % marker_id)
        return 1
    tf = robot._lookup('link1', 'link5')
    if tf is None:
        return 1
    err = tuple(t - v for t, v in zip(truth, m))
    d = core.mat_transpose_apply(core.quat_to_mat(tf[1]), err)      # link5 좌표계로 본 오차
    old = robot.cfg['camera']['xyz']
    new = [old[i] + d[i] for i in range(3)]
    print('측정값(link1): x=%.3f y=%+.3f z=%.3f' % m)
    print('실제값(link1): x=%.3f y=%+.3f z=%.3f' % truth)
    print('오차: %.1f mm' % (1000 * sum(e * e for e in err) ** 0.5))
    print('mission.yaml의 camera.xyz를 아래 값으로 바꾸고 카메라 TF(launch)를 껐다 켠다:')
    print('  xyz: %s' % _fmt(new, 4))
    if max(abs(v) for v in d) > 0.05:
        print('주의: 보정량이 5 cm를 넘는다. 실제 위치를 잘못 쟀거나 카메라 각도(rpy)가 틀렸을 수 있다')
    return 0


def cmd_set(robot, args):
    usage = '사용법: set home | set shelf | set search | set search clear'
    if not args or args[0] not in ('home', 'shelf', 'search') or len(args) > 2:
        print(usage)
        return 1
    key = args[0]
    clear = len(args) == 2 and key == 'search' and args[1] == 'clear'
    if len(args) == 2 and not clear:
        print(usage)
        return 1
    path = config.site_path()
    site = config.read_site(path)
    search = site.setdefault('search', {})
    search.setdefault('here_first', True)
    search['points'] = list(search.get('points') or [])
    site.setdefault('initial_pose', {'set': True, 'x': 0.0, 'y': 0.0, 'yaw': 0.0})
    site.setdefault('home', {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'measured': True})
    site.setdefault('shelf', {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'measured': False})
    if clear:
        search['points'] = []
        config.write_site(site, path)
        print('search.points 를 비웠다 -> %s' % path)
        return 0
    if not _wait_for(robot, lambda: robot.pose_in_map() is not None,
                     'TF map <- base_footprint 가 없다. Nav2가 켜져 있고 위치가 잡혔는지 확인 (기록하지 않았다)'):
        return 1
    time.sleep(0.5)
    x, y, yaw = (round(v, 2) for v in robot.pose_in_map())
    if key == 'search':
        search['points'].append({'x': x, 'y': y, 'yaw': yaw})
        what = 'search.points[%d]' % (len(search['points']) - 1)
    else:
        site[key] = {'x': x, 'y': y, 'yaw': yaw, 'measured': True}
        what = key
    config.write_site(site, path)
    print('%s = {x: %.2f, y: %.2f, yaw: %.2f} -> %s' % (what, x, y, yaw, path))
    print('미션을 다시 켜야 반영된다 (빌드는 필요 없다)')
    return 0


def cmd_softgrip(robot, args):
    if not 1 <= len(args) <= 3:
        print('사용법: softgrip <값> [벌림] [초]   예: softgrip 0.0008   /   softgrip 0.0008 0.002')
        return 1
    squeeze = float(args[0])
    reopen = float(args[1]) if len(args) > 1 else 0.0
    secs = float(args[2]) if len(args) > 2 else 30.0
    if not 0.0 < squeeze <= 0.005 or not 0.0 <= reopen <= 0.005:
        print('<값>은 0 ~ 0.005 m, [벌림]은 0 ~ 0.005 m 사이로 준다')
        return 1
    if not _wait_for(robot, lambda: robot.gripper_pos() is not None, '/joint_states 가 안 들어온다'):
        return 1
    width = robot.gripper_pos()
    g = robot.cfg['gripper']
    if width <= g['hold_min']:
        print('지금 그리퍼 값 %.4f 는 빈손이다 (hold_min %.4f). 약통을 잡은 뒤(tool grip close) 다시 한다'
              % (width, g['hold_min']))
        return 1
    taken_below = width - squeeze / 2.0
    print('지금 값(약통 폭) %.4f -> 목표 %.4f. %.4f 보다 닫히면 미션은 "가져감"으로 본다'
          % (width, width - squeeze, taken_below))
    if reopen > 0.0:
        robot.gripper(width + reopen)
        robot.sleep(0.3)
    if not robot.gripper(width - squeeze):
        print('그리퍼가 응답하지 않는다')
        return 1
    print('%.0f초 동안 출력한다 (Ctrl-C로 중단). 약통을 당겨 본다. 끝나면 다시 꽉: tool grip close' % secs)
    end = time.monotonic() + secs
    low = None
    while time.monotonic() < end:
        pos = robot.gripper_pos()
        if pos is None:
            print('  값 없음')
        else:
            low = pos if low is None else min(low, pos)
            print('  %.4f  (기억한 값보다 %+.4f)%s' % (pos, pos - width, '   <- 가져감' if pos < taken_below else ''))
        robot.sleep(0.2)
    print('가장 닫힌 값 %s' % ('없음' if low is None else '%.4f' % low))
    return 0


def cmd_release(robot, args):
    pub = robot.create_publisher(Empty, '/handover/release', 10)
    if not _wait_for(robot, lambda: pub.get_subscription_count() > 0, '미션 노드가 없다', timeout=3.0):
        return 1
    pub.publish(Empty())
    time.sleep(0.5)
    print('놓기 신호를 보냈다')
    return 0


def cmd_order(robot, args):
    if len(args) != 1:
        print('사용법: order <마커번호>')
        return 1
    pub = robot.create_publisher(Int32, '/order', 10)
    if not _wait_for(robot, lambda: pub.get_subscription_count() > 0, '미션 노드가 /order를 듣고 있지 않다'):
        return 1
    pub.publish(Int32(data=int(args[0])))
    time.sleep(0.5)
    print('%s번 요청을 보냈다' % args[0])
    return 0


def cmd_cancel(robot, args):
    pub = robot.create_publisher(Empty, '/mission/cancel', 10)
    if not _wait_for(robot, lambda: pub.get_subscription_count() > 0, '미션 노드가 없다', timeout=3.0):
        return 1
    pub.publish(Empty())
    time.sleep(0.5)
    print('취소 요청을 보냈다')
    return 0


COMMANDS = {
    'check': cmd_check, 'where': cmd_where, 'joints': cmd_joints, 'pose': cmd_pose,
    'move': cmd_move, 'xyz': cmd_xyz, 'grip': cmd_grip, 'mode': cmd_mode,
    'marker': cmd_marker, 'person': cmd_person, 'point': cmd_point,
    'calib_cam': cmd_calib_cam, 'set': cmd_set, 'softgrip': cmd_softgrip,
    'release': cmd_release, 'soft': cmd_soft, 'pulse': cmd_pulse, 'order': cmd_order, 'cancel': cmd_cancel,
}


def main():
    argv = remove_ros_args(sys.argv)[1:]
    if not argv or argv[0] not in COMMANDS:
        print(__doc__)
        return 1
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        robot = Robot(node_name='pill_tool', listen_orders=False)
    except Exception as e:
        print('설정 오류: %s' % e, file=sys.stderr)
        rclpy.shutdown()
        return 1
    code = 1
    try:
        time.sleep(1.0)       # 토픽과 TF가 붙을 시간
        code = COMMANDS[argv[0]](robot, argv[1:])
    except (KeyboardInterrupt, MissionAbort):
        print('중단')
    except ValueError as e:
        print('값이 잘못됐다: %s' % e)
    finally:
        robot.close()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())

"""약통 전달 미션 (상태기계).

robot 객체가 제공해야 하는 것:
  sleep(초), now() -> 초, log(문자열), set_state(이름)
  set_mode('idle'|'aruco'|'person'|'both')
  arm_joints() -> [q1..q4] | None,  move_joints(경로, 시간들) -> bool
  gripper(값) -> bool,  gripper_pos() -> float | None
  drive(v, w),  stop()
  marker(좌표계, 번호, 최대나이) -> (x, y, z) | None
  person(좌표계, 최대나이) -> (x, y, z) | None,  clear_person()
  pose_in_map() -> (x, y, yaw) | None
  goto(x, y, yaw, 제한시간) -> bool,  set_initial_pose(x, y, yaw)
  release_requested() -> bool,  clear_release()      /handover/release 신호 (앱 버튼, tool release)
실제 로봇용 구현은 robot_io.Robot, 시험용은 test/sim.py의 SimRobot.
"""
import math
import statistics

from . import core
from .arm import Arm

ALL_STEPS = ('go_shelf', 'align', 'pick', 'backoff', 'search', 'approach', 'handover', 'home')


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _signed_min(v, lo, hi):
    """크기를 lo ~ hi로 맞춘다 (부호 유지). 0에 가까우면 lo를 쓴다."""
    mag = _clamp(abs(v), lo, hi)
    return mag if v >= 0 else -mag


class Mission:

    def __init__(self, robot, cfg):
        self.r = robot
        self.c = cfg
        self.arm = Arm(robot, cfg)
        self.holding = False
        self.grip_width = None      # 집은 직후의 그리퍼 값(약통 폭). 건넬 때 약하게 잡는 기준
        self.shelf_arrival = None   # go_shelf로 도착한 자리 (odom). backoff가 이 뒤까지 물러난다
        self.reason = ''

    # ---- 공통 -----------------------------------------------------------------
    def _fail(self, msg):
        self.reason = msg
        self.r.log('실패: ' + msg)
        return False

    def _state(self, name):
        self.r.set_state(name)
        self.r.log('--- %s ---' % name)

    def _wait_marker(self, frame, marker_id, max_age, timeout):
        t_end = self.r.now() + timeout
        while self.r.now() < t_end:
            m = self.r.marker(frame, marker_id, max_age)
            if m is not None:
                return m
            self.r.sleep(0.1)
        return None

    def _rotate(self, angle, w=0.3):
        """제자리에서 angle(rad)만큼 시간 기준으로 돈다."""
        if abs(angle) < 1e-3:
            return
        t_end = self.r.now() + abs(angle) / w
        while self.r.now() < t_end:
            self.r.drive(0.0, w if angle > 0 else -w)
            self.r.sleep(0.05)
        self.r.stop()

    # ---- 1. 선반으로 ------------------------------------------------------------
    def go_shelf(self):
        s = self.c['shelf']
        if not self.arm.to_named('home'):
            return self._fail('팔을 주행 자세로 못 만들었다: ' + self.arm.last_error)
        if not self.r.goto(s['x'], s['y'], s['yaw'], self.c['nav_timeout']):
            return self._fail('선반 앞까지 이동하지 못했다 (Nav2)')
        return True

    # ---- 2. 정렬 ----------------------------------------------------------------
    def _find_marker(self, marker_id, wait):
        """관측 자세를 차례로 바꿔 보며 마커가 보이는 자세를 찾는다. 보이면 True."""
        a = self.c['align']
        for name in a['look_poses']:
            if not self.arm.to_named(name):
                continue
            if self._wait_marker('base_link', marker_id, a['max_age'], wait) is not None:
                return True
        return False

    def align(self, marker_id):
        a = self.c['align']
        self.r.set_mode('aruco')
        if not self.arm.to_named(a['look_poses'][0]):
            return self._fail('팔을 관측 자세로 못 만들었다: ' + self.arm.last_error)
        self.r.sleep(0.5)
        if not self._find_marker(marker_id, 1.5):
            found, turned = False, 0.0
            for target in a['sweep']:
                self._rotate(target - turned)
                turned = target
                if self._find_marker(marker_id, 1.2):
                    found = True
                    break
            if not found:
                self._rotate(-turned)
                return self._fail('선반에서 %d번 마커를 찾지 못했다' % marker_id)
        t_end = self.r.now() + a['timeout']
        lost_since = None
        while self.r.now() < t_end:
            mb = self.r.marker('base_link', marker_id, a['max_age'])
            ma = self.r.marker('link1', marker_id, a['max_age'])
            if mb is None or ma is None:
                self.r.stop()
                lost_since = self.r.now() if lost_since is None else lost_since
                if self.r.now() - lost_since > a['lost_timeout']:
                    # 가까워지면서 화면 밖으로 나갔을 수 있다. 카메라 각도를 바꿔 본다
                    if not self._find_marker(marker_id, 1.0):
                        return self._fail('접근 중에 마커를 놓쳤다')
                    lost_since = None
                self.r.sleep(0.1)
                continue
            lost_since = None
            bearing = math.atan2(mb[1], mb[0])
            err = math.hypot(ma[0] - core.J1_X, ma[1]) - a['standoff_r']
            if abs(bearing) > a['bearing_tol']:
                self.r.drive(0.0, _signed_min(a['k_w'] * bearing, a['min_w'], a['max_w']))
            elif err > a['r_tol']:
                v = _clamp(a['k_v'] * err, a['min_v'], a['max_v'])
                self.r.drive(v, _clamp(a['k_w'] * bearing, -a['max_w'], a['max_w']))
            elif err < -a['r_tol_back']:
                self.r.drive(-a['min_v'], 0.0)
            else:
                self.r.stop()
                self.r.sleep(a['settle'])
                self.r.log('정렬 완료: 마커까지 %.3f m, 방향 오차 %.2f rad'
                           % (err + a['standoff_r'], bearing))
                return True
            self.r.sleep(0.1)
        self.r.stop()
        return self._fail('정렬 시간 초과')

    # ---- 3. 집기 ----------------------------------------------------------------
    def measure_marker(self, frame, marker_id, samples, timeout):
        """마커 위치를 여러 번 재서 축별 중앙값을 돌려준다."""
        got = []
        t_end = self.r.now() + timeout
        while self.r.now() < t_end and len(got) < samples:
            m = self.r.marker(frame, marker_id, 0.15)
            if m is not None:
                got.append(m)
            self.r.sleep(0.12)
        if len(got) < max(3, samples // 2):
            return None
        return tuple(statistics.median(v[i] for v in got) for i in range(3))

    def _wait_gripper_open(self, min_pos, timeout):
        """그리퍼 값이 min_pos 이상이 될 때까지 최대 timeout초 기다린다. 마지막으로 읽은 값을 돌려준다."""
        t_end = self.r.now() + timeout
        pos = self.r.gripper_pos()
        while (pos is None or pos < min_pos) and self.r.now() < t_end:
            self.r.sleep(0.05)
            pos = self.r.gripper_pos()
        return pos

    def z_offset_for(self, marker_id):
        """마커(약통)별 z_offset. grasp.z_offset_by_marker에 없으면 grasp.z_offset."""
        g = self.c['grasp']
        by = g.get('z_offset_by_marker') or {}
        v = by.get(marker_id, by.get(str(marker_id)))
        return float(g['z_offset'] if v is None else v)

    def pick(self, marker_id):
        g, gr = self.c['grasp'], self.c['gripper']
        self.r.set_mode('aruco')
        m = None
        for name in g['look_poses']:
            if not self.arm.to_named(name):
                return self._fail('관측 자세 실패: ' + self.arm.last_error)
            self.r.sleep(0.6)
            m = self.measure_marker('link1', marker_id, g['samples'], g['measure_timeout'])
            if m is not None:
                break
        if m is None:
            return self._fail('파지 직전에 %d번 마커가 보이지 않는다' % marker_id)
        zo = self.z_offset_for(marker_id)
        t = core.grasp_targets(m, g['bottle_radius'], zo, g['pre_dist'], g['lift'])
        self.r.log('마커 위치(link1): x=%.3f y=%.3f z=%.3f, 팔 축에서 %.3f m, z_offset %.3f'
                   % (m[0], m[1], m[2], t['r_marker'], zo))
        if not (g['z_min'] <= t['grasp'][2] <= g['z_max']):
            return self._fail('파지 높이 %.3f m가 허용 범위(%.2f ~ %.2f)를 벗어난다'
                              % (t['grasp'][2], g['z_min'], g['z_max']))
        for key in ('pre', 'grasp'):
            q, info = self.arm.solve(t[key], g['pitch'])
            if q is None:
                return self._fail('%s 지점에 팔이 닿지 않는다: %s' % (key, info))
        # 들어 올리는 높이: 팔이 닿는 만큼 (lift부터 1.5 cm까지 줄여 본다. 팔 길이 끝에서는 높이 들 수 없다)
        for lift in [g['lift']] + [v for v in (0.03, 0.02, 0.015) if v < g['lift']]:
            t = core.grasp_targets(m, g['bottle_radius'], zo, g['pre_dist'], lift)
            bad = [(key, info) for key in ('lift', 'retreat')
                   for q, info in [self.arm.solve(t[key], g['pitch'])] if q is None]
            if not bad:
                break
        if bad:
            return self._fail('%s 지점에 팔이 닿지 않는다: %s' % bad[0])
        if lift < g['lift']:
            self.r.log('팔 길이 끝이라 %.1f cm만 들어 올린다' % (lift * 100))
        if not self.r.gripper(gr['open']):
            return self._fail('그리퍼가 응답하지 않는다')
        # 열기 명령이 접수돼도 실제로 열렸는지는 따로 확인한다. 닫힌 채로 접근하면 약통을 민다
        pos = self._wait_gripper_open(gr.get('open_min', 0.012), gr.get('open_timeout', 4.0))
        if pos is None or pos < gr.get('open_min', 0.012):
            return self._fail('그리퍼가 열리지 않았다 (값 %s)' % ('없음' if pos is None else '%.4f' % pos))
        if not self.arm.to_xyz(t['pre'], g['pitch']):
            return self._fail('접근 준비 자세 실패: ' + self.arm.last_error)
        if not self.arm.line_to(t['grasp'], g['pitch']):
            self.arm.to_named('home')
            return self._fail('접근 실패: ' + self.arm.last_error)
        self.r.gripper(gr['close'])
        self.r.sleep(gr['settle'])
        pos = self.r.gripper_pos()
        if pos is None or pos <= gr['hold_min']:
            self.r.gripper(gr['open'])
            self.arm.line_to(t['pre'], g['pitch'])
            self.arm.to_named('home')
            return self._fail('그리퍼가 끝까지 닫혔다. 잡힌 것이 없다 (값 %s)'
                              % ('없음' if pos is None else '%.4f' % pos))
        self.holding = True
        self.grip_width = pos
        self.r.log('잡았다. 그리퍼 값 %.4f' % pos)
        ok = (self.arm.line_to(t['lift'], g['pitch'])
              and self.arm.line_to(t['retreat'], g['pitch'])
              and self.arm.to_named('home'))
        if not ok:
            return self._fail('들어올린 뒤 이동 실패: ' + self.arm.last_error)
        pos = self.r.gripper_pos()
        if pos is None or pos <= gr['hold_min']:
            self.holding = False
            return self._fail('들어올리다가 놓쳤다')
        return True

    def backoff(self):
        """선반에서 뒤로 물러난다. 선반 자리(go_shelf 도착점)를 알면 그보다 backoff_extra 더 뒤까지 물러난다.
        정렬하며 선반 쪽으로 다가간 만큼 되돌아가야 Nav2가 다음 경로를 만들 수 있다
        (선반에 붙은 채면 로봇이 장애물 여유 구역 안이라 경로 계획이 실패한다, 2026-11-26 실물)."""
        g = self.c['grasp']
        dist = g['backoff']
        here = self.r.pose_in_odom()
        if self.shelf_arrival is not None and here is not None:
            ahead = math.hypot(here[0] - self.shelf_arrival[0], here[1] - self.shelf_arrival[1])
            dist = max(dist, min(ahead + g.get('backoff_extra', 0.10), g.get('backoff_max', 0.8)))
            self.r.log('선반 자리보다 %.2f m 앞에 있다. %.2f m 물러난다' % (ahead, dist))
        t_end = self.r.now() + dist / g['backoff_v']
        while self.r.now() < t_end:
            self.r.drive(-g['backoff_v'], 0.0)
            self.r.sleep(0.05)
        self.r.stop()
        return True

    # ---- 4. 사람 찾기 -----------------------------------------------------------
    def _face_person(self, timeout=8.0):
        """사람이 화면 가운데 오도록 돈다. 성공하면 base_link 기준 위치를 돌려준다."""
        s = self.c['search']
        t_end = self.r.now() + timeout
        last, lost = None, None
        while self.r.now() < t_end:
            p = self.r.person('base_link', s['max_age'])
            if p is None:
                self.r.stop()
                lost = self.r.now() if lost is None else lost
                if self.r.now() - lost > 1.5:
                    return None
                self.r.sleep(0.1)
                continue
            lost, last = None, p
            bearing = math.atan2(p[1], p[0])
            if abs(bearing) < s['face_tol']:
                self.r.stop()
                return p
            self.r.drive(0.0, _signed_min(1.0 * bearing, 0.1, 0.4))
            self.r.sleep(0.1)
        self.r.stop()
        return last

    def _confirm_person(self):
        """멈춘 상태에서 새로 들어온 검출로 사람의 지도 좌표를 구한다."""
        s = self.c['search']
        self.r.sleep(s['settle'])
        self.r.clear_person()
        t_end = self.r.now() + s['confirm_timeout']
        while self.r.now() < t_end:
            p = self.r.person(self._world_frame(), s['max_age'])
            if p is not None:
                return p
            self.r.sleep(0.1)
        return None

    def _spin_for_person(self):
        """한 바퀴를 끝까지 돌면서 보인 사람들을 모으고, 가까운 사람부터 멈춰서 다시 확인한다.
        확인된 첫 사람(= 확인되는 사람 중 가장 가까운 사람)의 지도 좌표를 돌려준다."""
        s = self.c['search']
        self.r.clear_person()
        self.r.sleep(0.6)
        turned, total = 0.0, 2 * math.pi + 0.4
        seen = []                         # [로봇에서의 거리, 지도 좌표]. 0.7 m 안이면 같은 사람으로 본다
        while turned < total:
            b = self.r.person('base_link', s['max_age'])
            m = self.r.person(self._world_frame(), s['max_age']) if b is not None else None
            if m is not None:
                d = math.hypot(b[0], b[1])
                for c in seen:
                    if math.hypot(c[1][0] - m[0], c[1][1] - m[1]) < 0.7:
                        if d < c[0]:
                            c[0], c[1] = d, m
                        break
                else:
                    seen.append([d, m])
            self.r.drive(0.0, s['spin_w'])
            self.r.sleep(0.1)
            turned += s['spin_w'] * 0.1
        self.r.stop()
        if not seen:
            return None
        seen.sort(key=lambda c: c[0])
        self.r.log('한 바퀴 돌았다. 보인 사람 %d명, 거리 %s m. 가까운 사람부터 확인한다'
                   % (len(seen), ', '.join('%.2f' % c[0] for c in seen)))
        for d, m in seen:
            pose = self._pose()
            if pose is None:
                break
            self._rotate(core.wrap(math.atan2(m[1] - pose[1], m[0] - pose[0]) - pose[2]))
            self.r.clear_person()
            if self._face_person() is not None:
                p = self._confirm_person()
                if p is not None:
                    return p
            self.r.log('%.2f m에서 보였던 사람을 멈춰서 다시 확인하지 못했다' % d)
        return None

    def search(self):
        """사람을 찾으면 지도 좌표 (x, y, z)를, 못 찾으면 None을 돌려준다."""
        s = self.c['search']
        if not self.arm.to_named('search'):
            self._fail('팔을 탐색 자세로 못 만들었다: ' + self.arm.last_error)
            return None
        self.r.set_mode('person')
        if self.c.get('no_nav'):
            points = [None]          # 지도 없이: 지금 자리에서 한 바퀴만
        else:
            points = ([None] if s.get('here_first', True) else []) + list(s.get('points') or [])
        spun = 0
        for i, pt in enumerate(points):
            if pt is not None:
                self.r.log('탐색 지점 %d로 이동' % i)
                if not self.r.goto(pt['x'], pt['y'], pt['yaw'], self.c['nav_timeout']):
                    self.r.log('탐색 지점 %d에 가지 못했다. 다음 지점으로' % i)
                    continue
            spun += 1
            p = self._spin_for_person()
            if p is not None:
                self.r.log('사람 발견: %s 좌표 (%.2f, %.2f)' % (self._world_frame(), p[0], p[1]))
                return p
        if points and spun == 0:
            # 어느 탐색 지점에도 못 갔다: 그래도 지금 자리에서 한 바퀴는 돌아본다
            self.r.log('탐색 지점에 하나도 가지 못했다. 지금 자리에서 한 바퀴 돌아본다')
            spun = 1
            p = self._spin_for_person()
            if p is not None:
                self.r.log('사람 발견: %s 좌표 (%.2f, %.2f)' % (self._world_frame(), p[0], p[1]))
                return p
            self._fail('탐색 지점에 가지 못했고(Nav2), 지금 자리에서 한 바퀴 돌았지만 사람을 찾지 못했다')
            return None
        self._fail('탐색 지점 %d곳을 돌았지만 사람을 찾지 못했다' % spun if spun > 1
                   else '한 바퀴 돌았지만 사람을 찾지 못했다' if points
                   else '탐색할 곳이 없다 (search.here_first가 false이고 search.points가 비어 있다)')
        return None

    def _world_frame(self):
        return 'odom' if self.c.get('no_nav') else 'map'

    def _pose(self):
        return self.r.pose_in_odom() if self.c.get('no_nav') else self.r.pose_in_map()

    def _approach_direct(self):
        """지도 없이 다가가기: 사람을 정면에 두고, 거리가 standoff가 될 때까지 천천히 직진한다.
        사람이 1.5초 넘게 안 보이면 멈추고 실패. 장애물 회피는 없다(시험용)."""
        s = self.c['search']
        v_max = s.get('direct_v', 0.08)
        t_end = self.r.now() + s.get('direct_timeout', 40.0)
        lost = None
        while self.r.now() < t_end:
            p = self.r.person('base_link', s['max_age'])
            if p is None:
                self.r.stop()
                lost = self.r.now() if lost is None else lost
                if self.r.now() - lost > 1.5:
                    return self._fail('다가가는 중에 사람을 놓쳤다')
                self.r.sleep(0.1)
                continue
            lost = None
            dist = math.hypot(p[0], p[1])
            bearing = math.atan2(p[1], p[0])
            if dist <= s['standoff']:
                self.r.stop()
                break
            v = min(v_max, 0.5 * (dist - s['standoff'])) if abs(bearing) < 0.35 else 0.0
            self.r.drive(max(v, 0.0), _signed_min(1.0 * bearing, 0.0, 0.4))
            self.r.sleep(0.1)
        else:
            self.r.stop()
            return self._fail('시간 안에 사람 앞에 가지 못했다')
        p = self._face_person()
        if p is None:
            return self._fail('도착했지만 사람이 보이지 않는다')
        self.r.log('사람까지 %.2f m (지도 없이 직접 접근)' % math.hypot(p[0], p[1]))
        return True

    def approach(self, person_map):
        s = self.c['search']
        if self.c.get('no_nav'):
            return self._approach_direct()
        pose = self.r.pose_in_map()
        if pose is None:
            return self._fail('지도에서 로봇 위치를 모른다 (TF map -> base_footprint)')
        for standoff in (s['standoff'], s['standoff'] + 0.3):
            gx, gy, yaw, dist = core.approach_goal(pose[:2], person_map[:2], standoff)
            if dist <= standoff + 0.15:
                break
            if self.r.goto(gx, gy, yaw, self.c['nav_timeout']):
                break
            self.r.log('사람 앞 %.1f m 지점으로 가지 못했다' % standoff)
        else:
            return self._fail('사람에게 접근하지 못했다 (Nav2)')
        if not s.get('face_on_arrival', True):
            # Nav2 목표 방향이 이미 사람 쪽이다. 가까이(0.8 m)서는 몸이 다 안 보여 YOLO가 놓치기 쉬워 다시 보지 않는다
            pose = self.r.pose_in_map()
            if pose is not None:
                self.r.log('도착. 사람까지 약 %.2f m (지도 좌표 기준, 다시 보지 않음)'
                           % math.hypot(person_map[0] - pose[0], person_map[1] - pose[1]))
            return True
        p = self._face_person()
        if p is None:
            return self._fail('도착했지만 사람이 보이지 않는다')
        self.r.log('사람까지 %.2f m' % math.hypot(p[0], p[1]))
        return True

    # ---- 5. 건네기, 복귀 --------------------------------------------------------
    def _release(self, why):
        h = self.c['handover']
        self.r.log('%s. 그리퍼를 연다' % why)
        self.r.gripper(self.c['gripper']['open'])
        self.holding = False
        self.r.sleep(h['release_wait'])
        self.arm.to_named('home')
        return True

    def handover(self):
        """약통을 내밀고 넘겨준다. handover.mode:
          pulse  그리퍼 전류를 빼고(0) 주기적으로 살짝(10) 쥐어 본다. 사람이 빼 가면 손가락이 닫혀 알아채고 연다 (2026-11-26 실물 확인)
                 라즈베리파이 드라이버에 전류 조절(gripper_current_controller)이 없으면 soft로 바꿔 한다
          soft   약하게 잡고 있다가 사람이 빼 가면(그리퍼가 더 닫히면) 연다. /handover/release 신호로도 연다
          button 꽉 잡은 채 /handover/release 신호만 기다린다
          timer  wait초 뒤에 무조건 연다 (예전 방식)
        soft, button은 timeout초 동안 아무 일도 없으면 꽉 잡고 실패로 끝낸다(약통을 든 채 복귀)."""
        h, gr = self.c['handover'], self.c['gripper']
        mode = h.get('mode', 'pulse')
        if mode not in ('pulse', 'soft', 'button', 'timer'):
            return self._fail('handover.mode 값이 잘못됐다: %s (pulse | soft | button | timer)' % mode)
        if mode == 'pulse' and not self.r.gripper_current_ready():
            self.r.log('그리퍼 전류 조절이 없다 (라즈베리파이 드라이버). soft 방식으로 건넨다')
            mode = 'soft'
        if not self.arm.to_named('handover'):
            return self._fail('건네는 자세 실패: ' + self.arm.last_error)
        if mode == 'pulse':
            p = h['pulse']
            timeout = float(p.get('timeout', h.get('timeout', 30.0)))
            self.r.clear_release()
            self._state('HANDOVER_WAIT')
            self.r.log('약통을 내밀었다. 힘을 빼고 가져가기를 기다린다 (최대 %.0f초)' % timeout)
            got = self._wait_taken(p, timeout)
            if got == 'taken':
                return self._release('사람이 가져갔다')
            if got == 'release':
                return self._release('놓기 신호를 받았다')
            self.arm.to_named('home')
            return self._fail('건네기 시간 초과 (%.0f초 동안 가져가지 않았고 놓기 신호도 없었다)' % timeout)
        if mode == 'timer':
            self.r.log('약통을 내밀었다. %.0f초 뒤에 놓는다' % h['wait'])
            self.r.sleep(h['wait'])
            return self._release('시간이 됐다')

        timeout = float(h.get('timeout', 30.0))
        squeeze = float(h.get('soft_squeeze', 0.0008))
        self.r.clear_release()
        taken_below = None
        if mode == 'soft':
            now_pos = self.r.gripper_pos()
            width = self.grip_width if self.grip_width is not None else now_pos   # 집기 없이 이 단계만 돌릴 때
            if width is None:
                return self._fail('그리퍼 값을 읽지 못해 약하게 잡을 수 없다')
            reopen = float(h.get('soft_reopen', 0.0))
            if reopen > 0.0:          # 기어 마찰로 힘이 안 빠질 때: 살짝 벌렸다가 약하게 다시 닫는다
                self.r.gripper(width + reopen)
                self.r.sleep(0.3)
            self.r.gripper(width - squeeze)
            taken_below = width - squeeze / 2.0
            self.r.log('약하게 잡았다: 기억한 값 %.4f (지금 %s), 목표 %.4f, %.4f 보다 닫히면 가져간 것으로 본다'
                       % (width, '없음' if now_pos is None else '%.4f' % now_pos, width - squeeze, taken_below))
        self._state('HANDOVER_WAIT')
        self.r.log('약통을 내밀었다. %s (최대 %.0f초)'
                   % ('빼 가면 놓는다' if mode == 'soft' else '놓기 신호를 기다린다', timeout))
        t_end = self.r.now() + timeout
        below = 0
        while self.r.now() < t_end:
            if self.r.release_requested():
                return self._release('놓기 신호를 받았다')
            if taken_below is not None:
                pos = self.r.gripper_pos()
                below = below + 1 if (pos is not None and pos < taken_below) else 0
                if below >= 3:        # 0.3초 연속. 값이 한 번 튀는 것은 무시
                    return self._release('사람이 가져갔다 (그리퍼 값 %.4f)' % pos)
            self.r.sleep(0.1)
        self.r.gripper(gr['close'])   # 다시 끝까지 닫아 꽉 잡는다
        self.r.sleep(gr['settle'])
        self.arm.to_named('home')
        return self._fail('건네기 시간 초과 (%.0f초 동안 가져가지 않았고 놓기 신호도 없었다)' % timeout)

    def _wait_taken(self, p, timeout):
        """pulse 건네기: 잡은 채로 그리퍼 전류를 low로 두고 period초마다 on_time초만 high로 쥔다(닫기 명령은 그대로).
        약통이 빠지면 손가락이 빈손 쪽으로 닫혀 값이 gripper.hold_min 아래로 confirm초 이상 머문다 -> 'taken'.
        /handover/release 신호 -> 'release'. 시간 초과 -> None. 끝나면 언제나 전류를 full로 되돌린다."""
        hold_min = self.c['gripper']['hold_min']
        t0 = self.r.now()
        phase = None
        since = None
        try:
            while self.r.now() - t0 < timeout:
                if self.r.release_requested():
                    return 'release'
                now = self.r.now()
                want = 'high' if ((now - t0) % p['period']) < p['on_time'] else 'low'
                if want != phase:
                    phase = want
                    self.r.set_gripper_current(p['high'] if phase == 'high' else p['low'])
                pos = self.r.gripper_pos()
                if pos is not None and pos < hold_min:
                    since = now if since is None else since
                    if now - since >= p['confirm']:
                        self.r.log('그리퍼 %.4f (hold_min %.4f 아래), %.1f초 만에 가져감' % (pos, hold_min, now - t0))
                        return 'taken'
                else:
                    since = None
                self.r.sleep(0.03)
            return None
        finally:
            self.r.set_gripper_current(p.get('full', 80.0))
            self.r.sleep(0.2)

    def go_home(self):
        self.r.set_mode('idle')
        self.arm.to_named('home')
        h = self.c['home']
        if not self.r.goto(h['x'], h['y'], h['yaw'], self.c['nav_timeout']):
            return self._fail('대기 위치로 돌아가지 못했다 (Nav2)')
        return True

    # ---- 전체 순서 --------------------------------------------------------------
    def run_order(self, marker_id, steps=ALL_STEPS):
        """요청 한 건을 처리한다. 성공하면 True."""
        steps = set(steps)
        self.reason = ''
        self.r.log('요청 접수: %d번 약통' % marker_id)
        ok = True
        aligned = False

        self.shelf_arrival = None
        if 'go_shelf' in steps:
            self._state('GO_SHELF')
            ok = self.go_shelf()
            if ok:
                self.shelf_arrival = self.r.pose_in_odom()    # 물러날 때 이 자리 뒤까지 간다

        if ok and ('align' in steps or 'pick' in steps):
            tries = 1 + int(self.c['grasp']['retries'])
            for attempt in range(tries):
                ok = True
                if 'align' in steps:
                    self._state('ALIGN')
                    ok = self.align(marker_id)
                    aligned = aligned or ok
                if ok and 'pick' in steps:
                    self._state('PICK')
                    ok = self.pick(marker_id)
                if ok or attempt == tries - 1:
                    break
                self.r.log('다시 시도한다 (%d/%d)' % (attempt + 2, tries))
            if not ok:
                self.r.stop()
                self.arm.to_named('home')      # 실패해도 팔은 주행 자세로 접어 둔다

        if aligned and 'backoff' in steps:
            self._state('BACKOFF')
            self.backoff()

        person = None
        if ok and 'search' in steps:
            self._state('SEARCH')
            person = self.search()
            ok = person is not None
        if ok and 'approach' in steps and person is not None:
            self._state('APPROACH')
            ok = self.approach(person)
        if ok and 'handover' in steps:
            self._state('HANDOVER')
            ok = self.handover()

        self.r.stop()
        result_reason = self.reason
        if 'home' in steps:
            self._state('HOME')
            self.go_home()
        self.r.set_mode('idle')
        if ok:
            self._state('DONE')
            self.r.log('완료')
        else:
            self.reason = result_reason or self.reason
            self._state('FAILED')
            self.r.log('중단: %s%s' % (self.reason, ' (약통을 든 채로 복귀)' if self.holding else ''))
        return ok

"""미션 로직 시험. 가짜 로봇(sim.py)으로 전체 순서와 실패 처리를 돌려본다."""
import copy
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)

from pill_delivery import config, core  # noqa: E402
from pill_delivery.mission import Mission  # noqa: E402
from sim import SimRobot  # noqa: E402

CFG_PATH = os.path.join(HERE, '..', 'config', 'mission.yaml')


# 가짜 로봇(sim.py)의 가정과 맞물리는 값. mission.yaml의 현장 보정값 대신 이 값으로 시험한다.
# - 카메라: 가짜 카메라는 설정값대로 달린다. 현장값(아래로 11도)이면 가짜 사람이 화면 밖으로 나간다
# - 약통: 가짜 약통은 반지름 0.02, 마커 중심 높이에서 잡혀야 한다(위아래 3.5 cm 안)
# - 그리퍼: 가짜 그리퍼는 방향이 정상이고, 약통에 닿으면 -0.002에서 멈춘다(빈손 -0.010)
SIM_VALUES = {
    'camera': {'xyz': [0.070, 0.0325, 0.050], 'rpy': [0.0, 0.0, 0.0]},
    'grasp': {'bottle_radius': 0.020, 'z_offset': 0.0, 'retries': 1},
    'gripper': {'invert': False, 'hold_min': -0.007},
}


def make_cfg(**over):
    """현장 설정 위에 SIM_VALUES(와 over)를 덮어쓴 시험용 설정."""
    cfg = copy.deepcopy(config.load(CFG_PATH))
    for section, vals in list(SIM_VALUES.items()) + list(over.items()):
        cfg[section].update(copy.deepcopy(vals))
    cfg['shelf'] = {'x': 1.50, 'y': 0.0, 'yaw': 0.0}
    cfg['search']['points'] = [{'x': 0.8, 'y': 0.8, 'yaw': 1.57}, {'x': 0.0, 'y': 1.5, 'yaw': 3.14}]
    cfg['handover']['wait'] = 1.0
    return cfg


def test_empty_search_points_spins_in_place():
    cfg = make_cfg()
    cfg['search']['points'] = []
    sim = make_world(cfg, person=(1.3, 1.5, 1.1))
    m = Mission(sim, cfg)
    assert m.run_order(2), '\n'.join(sim.logs)
    assert len(sim.goto_calls) == 3, sim.goto_calls      # 선반, 사람 앞, 대기 위치. 탐색 지점 이동은 없다
    cfg2 = make_cfg()
    cfg2['search']['points'] = []
    sim2 = make_world(cfg2, person=None)
    m2 = Mission(sim2, cfg2)
    assert not m2.run_order(2)
    assert '한 바퀴' in m2.reason and m2.holding


def _handover_run(mode='soft', takes_after=None, release_after=None, timeout=6.0):
    cfg = make_cfg(handover={'mode': mode, 'timeout': timeout})
    sim = make_world(cfg)
    sim.takes_after = takes_after
    sim.release_after = release_after
    m = Mission(sim, cfg)
    ok = m.run_order(2)
    return ok, m, sim, '\n'.join(sim.logs)


def test_handover_soft_opens_when_taken():
    ok, m, sim, log = _handover_run(takes_after=2.0)
    assert ok, log
    assert sim.released_by == 'taken', log          # 열어서 떨어뜨린 게 아니라 사람이 빼 갔다
    assert sim.held is None and not m.holding
    assert sim.grip == cfg_open(m), log             # 그 뒤 그리퍼를 열었다
    assert 'HANDOVER_WAIT' in sim.states and sim.states[-1] == 'DONE', sim.states
    assert sim.q == list(m.c['arm']['poses']['home'])
    assert sim.violations == [], sim.violations


def cfg_open(m):
    return m.c['gripper']['open']


def test_handover_soft_holds_firmly_until_then():
    # 약하게 잡기 전(이동 중)에는 사람이 당겨도 안 빠진다: 건네는 자세 전에는 soft 상태가 아니다
    ok, m, sim, log = _handover_run(takes_after=0.0)
    assert ok, log
    b = sim.bottles[2]
    assert math.hypot(b[0] - 0.3, b[1] - 2.2) < 1.0, (b, log)     # 사람 근처에서 떠났다


def test_handover_release_signal_opens():
    for mode in ('soft', 'button'):
        ok, m, sim, log = _handover_run(mode=mode, release_after=1.0)
        assert ok, (mode, log)
        assert sim.released_by == 'opened', (mode, log)
        assert sim.held is None and not m.holding
        assert 'HANDOVER_WAIT' in sim.states and sim.states[-1] == 'DONE', sim.states


def test_handover_button_ignores_pull():
    # button 모드는 약하게 잡지 않는다. 당겨도 안 빠지고 시간 초과
    ok, m, sim, log = _handover_run(mode='button', takes_after=0.5)
    assert not ok and '시간 초과' in m.reason, log
    assert sim.held == 2 and m.holding


def test_handover_timeout_regrips_and_returns_holding():
    ok, m, sim, log = _handover_run(timeout=4.0)
    assert not ok and '시간 초과' in m.reason, log
    assert sim.held == 2 and m.holding, log
    assert sim.grip_target == m.c['gripper']['close'] and sim.soft_since is None, log    # 다시 꽉 잡았다
    assert sim.states[-3:] == ['HANDOVER_WAIT', 'HOME', 'FAILED'], sim.states
    assert math.hypot(sim.base[0], sim.base[1]) < 0.1                                    # 든 채로 원점 복귀
    assert sim.q == list(m.c['arm']['poses']['home'])
    assert '약통을 든 채로 복귀' in log


def test_handover_timer_mode_is_old_behaviour():
    ok, m, sim, log = _handover_run(mode='timer')
    assert ok, log
    assert sim.released_by == 'opened' and 'HANDOVER_WAIT' not in sim.states


def make_world(cfg, bottle_xy=(2.13, 0.05), bottle_z=0.21, person=(0.3, 2.2, 1.1), marker_id=2, seed=0):
    bottles = {marker_id: (bottle_xy[0], bottle_xy[1], bottle_z)}
    sim = SimRobot(cfg, bottles=bottles, person=person, shelf_x=2.10, seed=seed)
    sim.takes_after = 1.5        # 사람은 약하게 잡힌 약통을 1.5초 뒤에 빼 간다
    return sim


def test_config_loads_and_is_safe():
    cfg = config.load(CFG_PATH)
    poses = cfg['arm']['poses']
    for a in poses:
        for b in poses:
            assert core.path_collision(poses[a], poses[b], cfg['keepout']) is None, (a, b)


def test_full_mission_succeeds():
    for seed in range(6):
        cfg = make_cfg()
        sim = make_world(cfg, seed=seed)
        m = Mission(sim, cfg)
        ok = m.run_order(2)
        log = '\n'.join(sim.logs)
        assert ok, log
        assert sim.violations == [], (sim.violations, log)
        assert sim.grip_closed_on == [2], log
        assert sim.held is None and not m.holding
        for s in ('GO_SHELF', 'ALIGN', 'PICK', 'BACKOFF', 'SEARCH', 'APPROACH', 'HANDOVER', 'HOME', 'DONE'):
            assert s in sim.states, (s, sim.states)
        # 약통은 사람 근처에서 놓였다
        b = sim.bottles[2]
        assert math.hypot(b[0] - 0.3, b[1] - 2.2) < 1.0, (b, log)
        # 로봇은 대기 위치로 돌아왔다
        assert math.hypot(sim.base[0], sim.base[1]) < 0.1
        assert sim.mode == 'idle'


def test_bottle_positions_across_shelf():
    # 약통이 좌우와 높이가 달라도 집는다
    for y in (-0.12, 0.0, 0.12):
        for z in (0.17, 0.21, 0.27):
            cfg = make_cfg()
            sim = make_world(cfg, bottle_xy=(2.13, y), bottle_z=z)
            m = Mission(sim, cfg)
            ok = m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff'))
            assert ok, (y, z, '\n'.join(sim.logs))
            assert sim.violations == [], (y, z, sim.violations)
            assert sim.held == 2 and m.holding


def test_person_found_at_second_point():
    cfg = make_cfg()
    sim = make_world(cfg, person=(-2.0, 4.5, 1.1))
    m = Mission(sim, cfg)
    assert m.run_order(2), '\n'.join(sim.logs)
    assert sim.violations == []
    assert len(sim.goto_calls) >= 4       # 선반, 탐색 지점, 사람 앞, 복귀


def test_missing_marker_fails_cleanly():
    cfg = make_cfg()
    sim = make_world(cfg)
    m = Mission(sim, cfg)
    ok = m.run_order(7)
    assert not ok and '마커' in m.reason
    assert 'FAILED' in sim.states and 'SEARCH' not in sim.states
    assert sim.grip_closed_on == [] and sim.violations == []
    assert math.hypot(sim.base[0], sim.base[1]) < 0.1
    assert max(abs(a - b) for a, b in zip(sim.q, cfg['arm']['poses']['home'])) < 1e-6
    sim.sleep(1.0)
    assert sim.cmd == (0.0, 0.0)


def test_no_person_returns_home_holding():
    cfg = make_cfg()
    sim = make_world(cfg, person=None)
    m = Mission(sim, cfg)
    ok = m.run_order(2)
    assert not ok and '사람' in m.reason
    assert m.holding and sim.held == 2
    assert math.hypot(sim.base[0], sim.base[1]) < 0.1
    assert sim.violations == []


def test_nav_failure_to_shelf():
    cfg = make_cfg()
    sim = make_world(cfg)
    sim.nav_fail = [(1.50, 0.0)]
    m = Mission(sim, cfg)
    assert not m.run_order(2)
    assert 'ALIGN' not in sim.states and sim.grip_closed_on == []


def test_marker_too_high_is_refused():
    cfg = make_cfg()
    sim = make_world(cfg, bottle_z=0.40)
    m = Mission(sim, cfg)
    ok = m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff'))
    assert not ok
    assert sim.grip_closed_on == [] and sim.violations == []
    assert max(abs(a - b) for a, b in zip(sim.q, cfg['arm']['poses']['home'])) < 1e-6


def test_measurement_bias_is_reported_as_miss():
    # 카메라 장착 위치가 설정과 3 cm 다를 때와 같은 효과: 마커 좌표가 3 cm 밀려 들어온다.
    # 빗나가야 하고, 미션은 그것을 "잡힌 것이 없다"로 보고해야 한다.
    cfg = make_cfg()
    sim = make_world(cfg)
    m = Mission(sim, cfg)
    orig_marker = sim.marker

    def biased(frame, marker_id, max_age):
        p = orig_marker(frame, marker_id, max_age)
        return None if p is None else (p[0] + 0.03, p[1], p[2])
    sim.marker = biased
    ok = m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff'))
    assert not ok, '\n'.join(sim.logs)
    assert '잡힌 것이 없다' in m.reason or '놓쳤다' in m.reason
    assert sim.held is None


def test_many_random_layouts():
    # 선반 앞 도착 오차, 약통 위치, 사람 위치를 바꿔 가며 전체 순서를 돌린다
    import random
    rng = random.Random(42)
    fails = []
    for i in range(40):
        cfg = make_cfg()
        y = rng.uniform(-0.15, 0.15)
        z = rng.uniform(0.17, 0.27)
        person = (rng.uniform(-1.5, 1.2), rng.uniform(1.5, 3.5), rng.uniform(0.9, 1.3))
        sim = make_world(cfg, bottle_xy=(2.13, y), bottle_z=z, person=person, seed=i)
        m = Mission(sim, cfg)
        ok = m.run_order(2)
        if not ok or sim.violations:
            fails.append((i, round(y, 3), round(z, 3), person, m.reason, sim.violations))
    assert not fails, fails


def test_gripper_not_opening_stops_before_reaching():
    """여는 명령이 먹지 않으면(닫힌 채) 팔을 뻗지 않고 '그리퍼가 열리지 않았다'로 끝난다."""
    cfg = make_cfg()
    sim = make_world(cfg)
    sim.grip_stuck = True          # 그리퍼는 처음 값(0.0, 닫힘)에 머문다
    closest = [1e9]
    orig_step = sim._step

    def step(dt):
        orig_step(dt)
        ee = sim.ee_map()
        c = sim.bottles[2]
        closest[0] = min(closest[0], math.hypot(ee[0] - c[0], ee[1] - c[1]))
    sim._step = step
    m = Mission(sim, cfg)
    ok = m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff'))
    log = '\n'.join(sim.logs)
    assert not ok, log
    assert '그리퍼가 열리지 않았다' in m.reason, log
    assert '0.0000' in m.reason, m.reason
    assert sim.grip_closed_on == [] and sim.held is None
    # 팔은 관측 자세에서 멈추고 접근 준비점(약통 중심 앞 pre_dist)까지도 가지 않는다
    assert closest[0] > cfg['grasp']['pre_dist'] + 0.02, (closest[0], log)


class ReversedGripperSim(SimRobot):
    """그리퍼가 반대로 달린 로봇. 미션과 손가락 사이에 robot_io의 변환(gripper.invert)을 흉내 낸다.

    미션 값 --(robot_io: gripper_to_hw, invert 설정)--> 제어기 값 --(반대로 달림)--> 실제 벌림
    """

    def _invert(self):
        return self.cfg['gripper'].get('invert', False)

    def gripper(self, pos):
        hw = core.gripper_to_hw(pos, self._invert())           # robot_io가 제어기에 보내는 값
        return SimRobot.gripper(self, core.gripper_from_hw(hw, True))

    def gripper_pos(self):
        hw = core.gripper_to_hw(SimRobot.gripper_pos(self), True)   # 제어기가 /joint_states로 내는 값
        return core.gripper_from_hw(hw, self._invert())


def make_reversed_world(cfg):
    return ReversedGripperSim(cfg, bottles={2: (2.13, 0.05, 0.21)}, person=(0.3, 2.2, 1.1),
                              shelf_x=2.10, seed=0)


def test_reversed_gripper_with_invert_picks():
    """반대로 달린 그리퍼라도 gripper.invert: true면 열고 접근해서 잡는다."""
    cfg = make_cfg(gripper={'invert': True})
    sim = make_reversed_world(cfg)
    m = Mission(sim, cfg)
    ok = m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff'))
    log = '\n'.join(sim.logs)
    assert ok, log
    assert sim.violations == [], (sim.violations, log)
    assert sim.grip_closed_on == [2] and sim.held == 2 and m.holding


def test_reversed_gripper_without_invert_fails_like_real_robot():
    """invert를 빠뜨리면 2026-11-23 실물과 같은 증상: 제어기 값은 '열림'인데 실제로는 닫힌 채 접근,
    '닫기'에서 오히려 벌어져 빈손으로 판정된다. (열림 확인으로는 못 잡는다. 읽는 값도 뒤집혀 있으므로)"""
    cfg = make_cfg(gripper={'invert': False}, grasp={'retries': 0})   # 첫 시도의 증상만 본다
    sim = make_reversed_world(cfg)
    m = Mission(sim, cfg)
    ok = m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff'))
    log = '\n'.join(sim.logs)
    assert not ok, log
    assert '잡힌 것이 없다' in m.reason, log
    assert not m.holding
    # 빈손 판정 뒤 미션이 보내는 '열기'가 실제로는 닫기라서 약통 앞에서 손가락이 오므라든다(약통을 쥐거나 민다).
    # invert 설정이 필요한 이유. 정상 설정(위 시험)에서는 이런 일이 없다.
    assert sim.grip_closed_on == [2]


def test_nearest_of_several_people_gets_the_bottle():
    """한 바퀴 도는 동안 먼 사람이 먼저 보여도, 가장 가까운 사람에게 간다."""
    cfg = make_cfg()
    cfg['search']['points'] = [{'x': 0.0, 'y': 1.5, 'yaw': 0.0}]
    cfg['search']['here_first'] = False
    far, near, mid = (3.0, 1.8, 1.1), (-1.6, 1.2, 1.1), (0.3, 4.2, 1.1)     # 탐색 지점에서 3.0 / 1.6 / 2.7 m
    for people in ([far, near, mid], [near, mid, far], [mid, far, near]):
        sim = make_world(cfg, person=people)
        m = Mission(sim, cfg)
        assert m.run_order(2), '\n'.join(sim.logs)
        gx, gy = sim.goto_calls[-2][:2]                # 사람 앞 지점 (마지막은 대기 위치)
        dists = [math.hypot(gx - q[0], gy - q[1]) for q in (far, near, mid)]
        assert dists[1] < 1.0 and min(dists) == dists[1], (dists, '\n'.join(sim.logs))
        assert sim.violations == []


def test_pulse_handover_waits_until_taken():
    """건네기(pulse): 힘을 뺀 채 기다리다가 사람이 빼 가면 알아채고 연다. 전류는 마지막에 80으로 돌아온다."""
    cfg = make_cfg()
    assert cfg['handover']['mode'] == 'pulse'
    sim = make_world(cfg)
    sim.takes_after = 3.0
    m = Mission(sim, cfg)
    assert m.run_order(2), '\n'.join(sim.logs)
    log = '\n'.join(sim.logs)
    assert '가져갔다' in log and sim.released_by == 'taken', log
    p = cfg['handover']['pulse']
    assert p['low'] in sim.current_log and p['high'] in sim.current_log
    assert sim.current_log[-1] == p['full'] and sim.grip_current == 80.0
    assert sim.held is None and not m.holding
    assert math.hypot(sim.base[0], sim.base[1]) < 0.1


def test_pulse_handover_nobody_takes_keeps_bottle():
    """아무도 안 가져가면 시간 초과 뒤 다시 꽉 쥐고(80), 약통을 든 채 대기 위치로 돌아온다."""
    cfg = make_cfg(handover={'pulse': dict(make_cfg()['handover']['pulse'], timeout=5.0)})
    sim = make_world(cfg)
    sim.takes_after = None
    m = Mission(sim, cfg)
    assert not m.run_order(2)
    assert '시간 초과' in m.reason, m.reason
    assert m.holding and sim.held == 2 and sim.grip_current == 80.0
    assert math.hypot(sim.base[0], sim.base[1]) < 0.1


def test_handover_pulse_falls_back_to_soft_without_current_control():
    """드라이버에 전류 조절이 없으면 pulse 대신 soft(위치 목표로 약하게)로 건넨다."""
    cfg = make_cfg()
    sim = make_world(cfg)
    sim.current_ok = False
    m = Mission(sim, cfg)
    assert m.run_order(2), '\n'.join(sim.logs)
    assert sim.current_log == [] and sim.held is None and sim.released_by == 'taken'
    assert 'soft 방식으로 건넨다' in '\n'.join(sim.logs)


def test_handover_pulse_release_signal_opens():
    """pulse 중에도 놓기 신호(/handover/release)를 받으면 연다."""
    cfg = make_cfg()
    sim = make_world(cfg)
    sim.takes_after = None
    sim.release_after = 1.0
    m = Mission(sim, cfg)
    assert m.run_order(2), '\n'.join(sim.logs)
    assert sim.released_by == 'opened' and sim.grip_current == 80.0


def test_z_offset_by_marker():
    """약통별 z_offset: 표에 있는 번호는 그 값, 없는 번호는 grasp.z_offset."""
    cfg = make_cfg(grasp={'z_offset': 0.0, 'z_offset_by_marker': {2: 0.01}})
    m = Mission(make_world(cfg), cfg)
    assert m.z_offset_for(2) == 0.01 and m.z_offset_for(5) == 0.0
    real = config.load(CFG_PATH)['grasp']['z_offset_by_marker']
    assert real[0] == 0.110 and real[1] == 0.095


def test_no_nav_pick_search_approach_handover():
    """지도 없이: 집고 물러나서 제자리 한 바퀴로 사람을 찾고, 보면서 다가가 건넨다. Nav2(goto)는 안 쓴다."""
    for person in ((0.3, 2.2, 1.1), (-1.5, -1.0, 1.0), (2.0 - 3.5, 0.3, 1.2)):
        cfg = make_cfg()
        cfg['no_nav'] = True
        sim = make_world(cfg, person=person)
        sim.base = [1.50, 0.0, 0.0]          # 선반 앞에 손으로 놓았다
        m = Mission(sim, cfg)
        ok = m.run_order(2, steps=('align', 'pick', 'backoff', 'search', 'approach', 'handover'))
        log = '\n'.join(sim.logs)
        assert ok, (person, log)
        assert sim.goto_calls == [], sim.goto_calls
        assert sim.violations == [], sim.violations
        d = math.hypot(sim.base[0] - person[0], sim.base[1] - person[1])
        assert d < cfg['search']['standoff'] + 0.25, (person, d, log)
        assert sim.held is None and not m.holding


def test_backoff_returns_past_shelf_arrival():
    """정렬로 선반에 다가간 만큼 되돌아가, go_shelf 도착 자리보다 backoff_extra 더 뒤에서 멈춘다."""
    cfg = make_cfg()
    sim = make_world(cfg)
    m = Mission(sim, cfg)
    assert m.run_order(2, steps=('go_shelf', 'align', 'pick', 'backoff')), '\n'.join(sim.logs)
    arrival = m.shelf_arrival
    behind = (arrival[0] - sim.base[0]) * math.cos(arrival[2]) + (arrival[1] - sim.base[1]) * math.sin(arrival[2])
    assert abs(behind - cfg['grasp']['backoff_extra']) < 0.05, (arrival, sim.base, behind)


def test_unreachable_search_point_still_spins_here():
    """탐색 지점에 못 가면 지금 자리에서라도 한 바퀴 돌아 사람을 찾는다."""
    cfg = make_cfg()
    cfg['search']['here_first'] = False
    cfg['search']['points'] = [{'x': 0.8, 'y': 0.8, 'yaw': 1.57}]
    sim = make_world(cfg)
    sim.nav_fail = [(0.8, 0.8)]
    m = Mission(sim, cfg)
    assert m.run_order(2), '\n'.join(sim.logs)
    assert '지금 자리에서 한 바퀴' in '\n'.join(sim.logs)


def test_no_face_on_arrival_skips_second_look():
    """face_on_arrival: false면 도착 뒤 사람이 안 보여도 건네기로 넘어간다."""
    cfg = make_cfg()
    cfg['search']['face_on_arrival'] = False
    sim = make_world(cfg)
    m = Mission(sim, cfg)
    orig = sim.person
    calls = {'n': 0}
    state = {'approach': False}
    orig_state = sim.set_state

    def set_state(name):
        state['approach'] = (name == 'APPROACH')
        orig_state(name)
    sim.set_state = set_state

    def person(frame, max_age):
        if state['approach'] and frame == 'base_link':
            calls['n'] += 1
            return None                   # 도착 뒤에는 안 보인다고 친다
        return orig(frame, max_age)
    sim.person = person
    assert m.run_order(2), '\n'.join(sim.logs)
    assert '다시 보지 않음' in '\n'.join(sim.logs)
    assert 'HANDOVER_WAIT' in sim.states

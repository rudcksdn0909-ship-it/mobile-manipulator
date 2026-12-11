"""팔 동작 계획. robot 객체(실제 또는 시뮬레이션)에 관절 경로를 넘긴다.

MoveIt을 거치지 않고 해석적 역기구학으로 관절값을 구해 arm_controller에 직접 보낸다.
4축 팔은 MoveIt의 자세 목표가 자주 실패해서, 데모에서는 이 방식이 더 예측하기 쉽다.
"""
import math

from . import core


class Arm:

    def __init__(self, robot, cfg):
        self.r = robot
        self.poses = cfg['arm']['poses']
        self.via = list(self.poses['home'])
        self.keepout = cfg.get('keepout') or core.DEFAULT_KEEPOUT
        self.max_speed = float(cfg['arm'].get('max_speed', 0.6))
        self.line_speed = float(cfg['arm'].get('line_speed', 0.04))
        self.last_error = ''

    def _fail(self, msg):
        self.last_error = msg
        self.r.log('팔: ' + msg)
        return False

    def current(self):
        return self.r.arm_joints()

    def to_joints(self, q, force=False):
        """관절값으로 이동. 직행 경로가 막히면 home 자세를 거친다."""
        cur = self.current()
        if cur is None:
            return self._fail('현재 관절값을 모른다 (/joint_states 확인)')
        q = [float(v) for v in q]
        if force:
            return self.r.move_joints([q], [core.move_duration(cur, q, self.max_speed)])
        if not core.within_limits(q, 0.0):
            return self._fail('목표가 관절 한계를 넘는다: %s' % _fmt(q))
        hit = core.pose_collision(q, self.keepout)
        if hit:
            return self._fail('목표 자세가 %s 영역에 들어간다' % hit)
        if core.pose_collision(cur, self.keepout):
            return self._fail('지금 자세가 금지 영역 안이다. 손으로 팔을 들어 올리거나 '
                              'tool joints ... --force 로 home까지 보낸다')
        path, why = core.plan_joint_path(cur, q, via=self.via, keepout=self.keepout)
        if path is None:
            return self._fail('안전한 경로가 없다: %s' % why)
        durations, prev = [], cur
        for p in path:
            durations.append(core.move_duration(prev, p, self.max_speed))
            prev = p
        if not self.r.move_joints(path, durations):
            return self._fail('팔 제어기가 이동을 끝내지 못했다')
        return True

    def to_named(self, name):
        if name not in self.poses:
            return self._fail('이름 없는 자세: %s' % name)
        return self.to_joints(self.poses[name])

    def solve(self, xyz, pitch_pref=0.0):
        """파지점 xyz [link1 좌표계]의 관절해. (q, pitch) 또는 (None, 이유)."""
        q, pitch, why = core.ik_best(xyz[0], xyz[1], xyz[2], pitch_pref)
        if q is None:
            return None, why
        hit = core.pose_collision(q, self.keepout)
        if hit:
            return None, '%s 영역에 들어간다' % hit
        return q, pitch

    def to_xyz(self, xyz, pitch_pref=0.0):
        q, info = self.solve(xyz, pitch_pref)
        if q is None:
            return self._fail('(%.3f, %.3f, %.3f)로 갈 수 없다: %s' % (xyz[0], xyz[1], xyz[2], info))
        return self.to_joints(q)

    def line_to(self, xyz, pitch_pref=0.0):
        """현재 파지점에서 xyz까지 직선으로 이동."""
        cur = self.current()
        if cur is None:
            return self._fail('현재 관절값을 모른다')
        (x0, y0, z0), _ = core.fk(cur)
        dist = math.dist((x0, y0, z0), xyz)
        n = max(2, min(12, int(dist / 0.012) + 1))
        path, durations, prev = [], [], cur
        for i in range(1, n + 1):
            t = i / n
            p = (x0 + (xyz[0] - x0) * t, y0 + (xyz[1] - y0) * t, z0 + (xyz[2] - z0) * t)
            q, info = self.solve(p, pitch_pref)
            if q is None:
                return self._fail('직선 경로 중간(%.0f%%)에서 막힘: %s' % (t * 100, info))
            if max(abs(a - b) for a, b in zip(prev, q)) > 0.6:
                return self._fail('직선 경로에서 관절이 크게 튄다 (특이 자세 근처)')
            if core.path_collision(prev, q, self.keepout, n=6):
                return self._fail('직선 경로가 금지 영역을 지난다')
            path.append(q)
            durations.append(max(0.25, (dist / n) / self.line_speed))
            prev = q
        if not self.r.move_joints(path, durations):
            return self._fail('팔 제어기가 직선 이동을 끝내지 못했다')
        return True

    def ee(self):
        """현재 파지점 (x, y, z) [link1 좌표계]과 피치."""
        cur = self.current()
        return None if cur is None else core.fk(cur)


def _fmt(q):
    return '[' + ', '.join('%.2f' % v for v in q) + ']'

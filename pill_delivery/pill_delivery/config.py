"""설정 파일(mission.yaml) 읽기."""
import copy
import os

import yaml


def default_path():
    """설치된 패키지의 기본 설정 파일 경로."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('pill_delivery'), 'config', 'mission.yaml')
    except Exception:
        return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            'config', 'mission.yaml')


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def load(path=None):
    """기본 설정 위에 path의 내용을 덮어써서 돌려준다. path가 없으면 기본 설정만."""
    base_path = default_path()
    with open(base_path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    if path and os.path.abspath(path) != os.path.abspath(base_path):
        with open(path, 'r', encoding='utf-8') as f:
            cfg = _merge(cfg, yaml.safe_load(f))
    check(cfg)
    return cfg


def check(cfg):
    """빠지면 안 되는 항목과 값의 범위를 확인한다."""
    from . import core
    for key in ('initial_pose', 'home', 'shelf', 'search', 'align', 'grasp', 'gripper',
                'handover', 'arm', 'camera', 'keepout'):
        if key not in cfg:
            raise ValueError('설정에 %s 항목이 없다' % key)
    poses = cfg['arm']['poses']
    for name in ('home', 'look', 'search', 'handover'):
        if name not in poses:
            raise ValueError('arm.poses.%s 가 없다' % name)
    for name in list(cfg['align']['look_poses']) + list(cfg['grasp']['look_poses']):
        if name not in poses:
            raise ValueError('look_poses에 적힌 %s 자세가 arm.poses에 없다' % name)
    for name, q in poses.items():
        if q is None or len(q) != 4:
            raise ValueError('arm.poses.%s 는 관절값 4개여야 한다' % name)
        if not core.within_limits(q, 0.0):
            raise ValueError('arm.poses.%s 가 관절 한계를 넘는다: %s' % (name, q))
        hit = core.pose_collision(q, cfg['keepout'])
        if hit:
            raise ValueError('arm.poses.%s 가 금지 영역(%s)에 들어간다' % (name, hit))
    for key in ('home', 'shelf'):
        if not isinstance(cfg[key], dict) or any(k not in cfg[key] for k in ('x', 'y', 'yaw')):
            raise ValueError('%s 는 {x, y, yaw} 여야 한다' % key)
    cfg['search']['points'] = list(cfg['search'].get('points') or [])     # 비워 둬도 된다
    for i, pt in enumerate(cfg['search']['points']):
        if not isinstance(pt, dict) or any(k not in pt for k in ('x', 'y', 'yaw')):
            raise ValueError('search.points[%d] 는 {x, y, yaw} 여야 한다' % i)
    g = cfg['gripper']
    if not (core.GRIPPER_MIN <= g['close'] < g['open'] <= core.GRIPPER_MAX):
        raise ValueError('gripper.open/close 값이 범위(%.3f ~ %.3f)를 벗어난다'
                         % (core.GRIPPER_MIN, core.GRIPPER_MAX))
    return cfg


# ---- 장소 설정 (site.yaml) ----------------------------------------------------
# 장소마다 달라지는 값만 담은 덮어쓰기 파일. 패키지 밖에 있어서 고쳐도 다시 빌드하지 않는다.
SITE_KEYS = ('initial_pose', 'home', 'shelf', 'search')


def site_path():
    """장소 설정 파일 경로. 환경변수 PILL_SITE가 있으면 그것, 없으면 ~/pill_ws/site/site.yaml."""
    return os.path.expanduser(os.environ.get('PILL_SITE') or '~/pill_ws/site/site.yaml')


def site_warnings(cfg):
    """아직 정하지 않은 장소 값의 목록 (문장). 비어 있으면 모두 정해진 것이다."""
    out = []
    for key, what in (('home', '대기 위치'), ('shelf', '선반 앞')):
        if not cfg[key].get('measured', False):
            out.append('%s(%s) 좌표가 미설정이다 (지금 값 x=%.2f y=%.2f yaw=%.2f 는 자리 표시용). '
                       '로봇을 그 자리에 두고: ros2 run pill_delivery tool set %s'
                       % (key, what, cfg[key]['x'], cfg[key]['y'], cfg[key]['yaw'], key))
    s = cfg['search']
    if not (s.get('points') or []):
        if s.get('here_first', False):
            out.append('search.points 가 비어 있다. 약통을 집은 자리에서 한 바퀴만 돌아본다 '
                       '(지점 추가: ros2 run pill_delivery tool set search)')
        else:
            out.append('search.here_first 가 false이고 search.points 도 비어 있다. 사람을 찾을 수 없다')
    return out


def read_site(path=None):
    """site.yaml을 읽는다. 없으면 빈 dict."""
    path = path or site_path()
    if not os.path.exists(path):
        return {}
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def _pose_text(p, with_flag=True):
    text = 'x: %.2f, y: %.2f, yaw: %.2f' % (float(p.get('x', 0.0)), float(p.get('y', 0.0)),
                                           float(p.get('yaw', 0.0)))
    if with_flag:
        text += ', measured: %s' % ('true' if p.get('measured', False) else 'false')
    return '{' + text + '}'


def render_site(site):
    """site.yaml 내용을 주석과 함께 만든다. SITE_KEYS 밖의 항목은 끝에 그대로 붙인다."""
    ip = site.get('initial_pose') or {}
    home = site.get('home') or {'measured': True}
    shelf = site.get('shelf') or {}
    search = site.get('search') or {}
    lines = [
        '# 이 장소에만 해당하는 값. 패키지의 config/mission.yaml 위에 덮어쓴다.',
        '# 미션을 config:=<이 파일> 로 켜면 읽는다 (demo.launch.py / run_demo.sh가 그렇게 한다).',
        '# 고친 뒤에는 다시 빌드할 필요 없이 미션만 다시 켠다.',
        '# 기록: Nav2가 켜진 상태에서 로봇을 그 자리에 두고',
        '#   ros2 run pill_delivery tool set home | set shelf | set search (지점 추가) | set search clear',
        '# measured: false 인 자리는 아직 안 정한 것이고, 미션을 켤 때 경고가 나온다.',
        '# (tool set 이 이 파일을 다시 쓰므로 여기 적은 다른 주석은 지워진다.)',
        '',
        '# 로봇은 항상 지도 원점(SLAM을 시작한 자리, 그때 보던 방향)에서 시작한다',
        'initial_pose: {set: %s, x: %.2f, y: %.2f, yaw: %.2f}'
        % ('true' if ip.get('set', True) else 'false', float(ip.get('x', 0.0)),
           float(ip.get('y', 0.0)), float(ip.get('yaw', 0.0))),
        '',
        '# 끝나고 돌아올 자리',
        'home: ' + _pose_text(home),
        '',
        '# 선반 앞. 선반 정면에서 로봇 앞면까지 35 ~ 40 cm, 선반을 똑바로 보는 방향 (20 mm 마커는 40 cm 안에서만 읽힌다)',
        'shelf: ' + _pose_text(shelf),
        '',
        '# 사람 찾기. here_first: 약통을 집고 물러난 자리에서 먼저 한 바퀴. points: 그 뒤 차례로 가 볼 지점(없어도 된다)',
        'search:',
        '  here_first: %s' % ('true' if search.get('here_first', True) else 'false'),
    ]
    points = search.get('points') or []
    if points:
        lines.append('  points:')
        lines += ['    - ' + _pose_text(p, with_flag=False) for p in points]
    else:
        lines.append('  points: []')
    extra_search = {k: v for k, v in search.items() if k not in ('here_first', 'points')}
    if extra_search:
        lines += ['  ' + ln for ln in yaml.safe_dump(extra_search, allow_unicode=True,
                                                     default_flow_style=False).splitlines()]
    extra = {k: v for k, v in site.items() if k not in SITE_KEYS}
    if extra:
        lines += ['', '# 그 밖에 이 장소에서만 덮어쓰는 값']
        lines += yaml.safe_dump(extra, allow_unicode=True, default_flow_style=False).splitlines()
    return '\n'.join(lines) + '\n'


def write_site(site, path=None):
    """site.yaml을 쓴다. 쓰기 전에 기본 설정과 합쳐서 검사하고, 임시 파일을 거쳐 바꿔치운다."""
    path = path or site_path()
    text = render_site(site)
    with open(default_path(), 'r', encoding='utf-8') as f:
        check(_merge(yaml.safe_load(f), yaml.safe_load(text)))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, path)
    return path

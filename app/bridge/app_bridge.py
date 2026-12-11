#!/usr/bin/env python3
"""약통 로봇 앱 <-> ROS 연결 프로그램 (노트북이나 오린에서 실행. 앱에는 이걸 켠 컴퓨터의 IP를 넣는다).

폰 앱이 HTTP로 보낸 요청을 ROS 토픽으로 바꿔 준다.

  실행:        python3 app_bridge.py            (ROS와 pill_ws를 source 한 터미널에서)
  로봇 없이:   python3 app_bridge.py --fake     (앱 화면 시험용. ROS가 없어도 된다)

  GET  /status                  상태, 약 목록
  POST /order   {"item": "yellow"}        /order (std_msgs/Int32) 로 마커 번호를 보낸다
  POST /cancel                            /mission/cancel (std_msgs/Empty)
  POST /drive   {"lin": 0.08, "ang": 0}   /cmd_vel. 0.4초 안에 다음 값이 안 오면 멈춘다
  POST /arm     {"pose": "home"}          ros2 run pill_delivery tool pose <이름>
  POST /grip    {"cmd": "open"}           ros2 run pill_delivery tool grip open|close
  POST /release                           /handover/release (std_msgs/Empty). 건네기 대기 중에 그리퍼를 열게 한다
"""
import json
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ---- 여기만 고치면 된다 -------------------------------------------------
ITEMS = [   # 실제 약통: 검은색 = ArUco 0번, 노란색 = ArUco 1번 (2026-11-26 확인)
    {'id': 'yellow', 'name': '노란색 약', 'marker': 1},
    {'id': 'black', 'name': '검은색 약', 'marker': 0},
]
PORT = 8080
MAX_LIN = 0.10          # m/s   앱 조종의 상한 (미션 코드의 MAX_V와 같다)
MAX_ANG = 0.60          # rad/s
DRIVE_TIMEOUT = 0.4     # s     이 시간 동안 /drive가 안 오면 정지
POSES = ('home', 'look', 'search', 'handover')
GRIPS = ('open', 'close')
TOOL_TIMEOUT = 40.0     # s     tool 명령 하나의 제한 시간
# -------------------------------------------------------------------------

RUNNING = ('GO_SHELF', 'ALIGN', 'PICK', 'BACKOFF', 'SEARCH', 'APPROACH', 'HANDOVER', 'HANDOVER_WAIT',
           'HOME', 'STARTING')
# 앱이 모르는 상태 이름을 앱이 아는 이름으로 바꿔서 알려준다 (앱을 다시 빌드하지 않아도 되게)
APP_STATE = {'HANDOVER_WAIT': 'HANDOVER'}


def clamp(v, lim):
    return max(-lim, min(lim, float(v)))


class Core:
    """ROS와 무관한 부분: 상태 기억, 조종 시간 제한, tool 실행."""

    def __init__(self):
        self.lock = threading.Lock()
        self.state = None            # /mission/state 의 마지막 값. None = 아직 못 받음
        self.last_result = ''        # DONE | FAILED | ABORTED
        self.last_item = ''
        self.drive = (0.0, 0.0)
        self.drive_t = 0.0
        self.driving = False
        self.job = {'running': False, 'name': '', 'ok': None, 'output': ''}
        self.proc = None

    # --- 하위 클래스가 채운다
    def mission_ready(self):
        raise NotImplementedError

    def send_order(self, marker):
        raise NotImplementedError

    def send_cancel(self):
        raise NotImplementedError

    def send_release(self):
        raise NotImplementedError

    def send_twist(self, lin, ang):
        raise NotImplementedError

    def run_tool(self, args):
        """tool 명령을 실행하고 (성공 여부, 출력)을 돌려준다."""
        try:
            self.proc = subprocess.Popen(['ros2', 'run', 'pill_delivery', 'tool'] + args,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            out, _ = self.proc.communicate(timeout=TOOL_TIMEOUT)
            return self.proc.returncode == 0, out
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            return False, '제한 시간(%d초)을 넘겨 중단했다' % TOOL_TIMEOUT
        except Exception as e:                       # noqa
            return False, '실행 실패: %s' % e
        finally:
            self.proc = None

    # --- 공통
    def on_state(self, name):
        with self.lock:
            self.state = name
            if name in ('DONE', 'FAILED', 'ABORTED'):
                self.last_result = name

    def busy(self):
        # 미션 노드가 꺼졌으면 마지막 상태가 남아 있어도 진행 중으로 보지 않는다
        return self.state in RUNNING and bool(self.mission_ready())

    def status(self):
        ready = bool(self.mission_ready())
        with self.lock:
            state = self.state if ready else None      # 미션이 꺼졌으면 옛 상태를 보여주지 않는다
            return {
                'ok': True,
                'state': APP_STATE.get(state, state) or 'UNKNOWN',
                'raw_state': self.state or 'UNKNOWN',
                'mission_ready': ready,
                'last_result': self.last_result,
                'last_item': self.last_item,
                'items': ITEMS,
                'job': dict(self.job),
            }

    def order(self, item_id):
        item = next((i for i in ITEMS if i['id'] == item_id), None)
        if item is None:
            return False, '모르는 약이다: %s' % item_id
        if not self.mission_ready():
            return False, '미션 노드가 꺼져 있다 (mission.launch.py 를 먼저 켠다)'
        if self.busy():
            return False, '이미 진행 중이다 (%s)' % self.state
        if self.job['running']:
            return False, '팔 명령(%s)이 끝난 뒤에 요청한다' % self.job['name']
        self.stop_drive()
        self.last_item = item['name']
        self.last_result = ''
        self.send_order(int(item['marker']))
        return True, '%s 요청을 보냈다 (마커 %d번)' % (item['name'], item['marker'])

    def cancel(self):
        self.stop_drive()
        self.send_cancel()
        p = self.proc
        if p is not None:
            p.terminate()
        return True, '취소를 보냈다'

    def release(self):
        if self.state not in ('HANDOVER', 'HANDOVER_WAIT'):
            return False, '건네기 단계가 아니다 (%s)' % (self.state or 'UNKNOWN')
        self.send_release()
        return True, '놓기를 보냈다'

    def set_drive(self, lin, ang):
        if self.busy():
            return False, '미션 진행 중에는 조종할 수 없다'
        if self.job['running']:
            return False, '팔이 움직이는 중에는 조종할 수 없다'
        with self.lock:
            self.drive = (clamp(lin, MAX_LIN), clamp(ang, MAX_ANG))
            self.drive_t = time.monotonic()
        return True, ''

    def stop_drive(self):
        with self.lock:
            self.drive = (0.0, 0.0)
            self.drive_t = 0.0

    def tick(self):
        """0.1초마다 부른다. 조종 값이 새로 들어오는 동안만 /cmd_vel 을 낸다."""
        with self.lock:
            lin, ang = self.drive
            fresh = (time.monotonic() - self.drive_t) < DRIVE_TIMEOUT and (lin != 0.0 or ang != 0.0)
            was = self.driving
            self.driving = fresh
        if fresh and not self.busy():
            self.send_twist(lin, ang)
        elif was:
            for _ in range(3):                # 멈춤은 몇 번 보낸다. 그 뒤로는 아무것도 내지 않는다
                self.send_twist(0.0, 0.0)

    def tool(self, name, args):
        if self.busy():
            return False, '미션 진행 중에는 쓸 수 없다'
        with self.lock:
            if self.job['running']:
                return False, '앞 명령(%s)이 아직 안 끝났다' % self.job['name']
            self.job = {'running': True, 'name': name, 'ok': None, 'output': ''}
        self.stop_drive()

        def work():
            ok, out = self.run_tool(args)
            tail = '\n'.join((out or '').strip().splitlines()[-6:])
            with self.lock:
                self.job = {'running': False, 'name': name, 'ok': ok, 'output': tail}

        threading.Thread(target=work, daemon=True).start()
        return True, '%s 실행' % name


class FakeCore(Core):
    """ROS 없이 앱 화면을 시험하기 위한 가짜 로봇."""

    def __init__(self):
        super().__init__()
        self.state = 'IDLE'
        self._abort = False

    def mission_ready(self):
        return True

    def send_order(self, marker):
        def run():
            for s in ('GO_SHELF', 'ALIGN', 'PICK', 'BACKOFF', 'SEARCH', 'APPROACH', 'HANDOVER', 'HANDOVER_WAIT', 'HOME'):
                if self._abort:
                    self.on_state('ABORTED')
                    break
                self.on_state(s)
                time.sleep(2.0)
            else:
                self.on_state('DONE')
            time.sleep(1.0)
            self.on_state('IDLE')
        self._abort = False
        print('[fake] /order', marker)
        threading.Thread(target=run, daemon=True).start()

    def send_cancel(self):
        self._abort = True
        print('[fake] /mission/cancel')

    def send_release(self):
        print('[fake] /handover/release')

    def send_twist(self, lin, ang):
        print('[fake] /cmd_vel lin=%.2f ang=%.2f' % (lin, ang))

    def run_tool(self, args):
        print('[fake] tool', ' '.join(args))
        time.sleep(2.0)
        return True, '(가짜) %s 완료' % ' '.join(args)


def make_ros_core():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSDurabilityPolicy
    from std_msgs.msg import Int32, Empty, String
    from geometry_msgs.msg import Twist

    class RosCore(Core):
        def __init__(self):
            super().__init__()
            rclpy.init()
            self.node = Node('pill_app_bridge')
            latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            self.pub_order = self.node.create_publisher(Int32, '/order', 10)
            self.pub_cancel = self.node.create_publisher(Empty, '/mission/cancel', 10)
            self.pub_cmd = self.node.create_publisher(Twist, '/cmd_vel', 10)
            self.pub_release = self.node.create_publisher(Empty, '/handover/release', 10)
            self.node.create_subscription(String, '/mission/state', lambda m: self.on_state(m.data), latched)
            self.node.create_timer(0.1, self.tick)

        def mission_ready(self):
            return self.pub_order.get_subscription_count() > 0

        def send_order(self, marker):
            self.pub_order.publish(Int32(data=marker))
            self.node.get_logger().info('/order %d' % marker)

        def send_cancel(self):
            self.pub_cancel.publish(Empty())
            self.node.get_logger().info('/mission/cancel')

        def send_release(self):
            self.pub_release.publish(Empty())
            self.node.get_logger().info('/handover/release')

        def send_twist(self, lin, ang):
            t = Twist()
            t.linear.x = float(lin)
            t.angular.z = float(ang)
            self.pub_cmd.publish(t)

        def spin(self):
            try:
                rclpy.spin(self.node)
            except KeyboardInterrupt:
                pass
            finally:
                try:
                    self.send_twist(0.0, 0.0)
                except Exception:                    # noqa  종료 중에는 못 보낼 수 있다
                    pass

    return RosCore()


def make_handler(core):
    class H(BaseHTTPRequestHandler):
        def _send(self, code, obj):
            body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _reply(self, ok, msg):
            self._send(200 if ok else 409, {'ok': ok, 'msg': msg})

        def _body(self):
            n = int(self.headers.get('Content-Length') or 0)
            if n <= 0:
                return {}
            try:
                return json.loads(self.rfile.read(n).decode('utf-8'))
            except Exception:                        # noqa
                return {}

        def do_GET(self):
            if self.path.startswith('/status'):
                self._send(200, core.status())
            else:
                self._send(200, {'ok': True, 'msg': 'pill app bridge'})

        def do_POST(self):
            b = self._body()
            try:
                if self.path == '/order':
                    self._reply(*core.order(str(b.get('item', ''))))
                elif self.path == '/cancel':
                    self._reply(*core.cancel())
                elif self.path == '/release':
                    self._reply(*core.release())
                elif self.path == '/drive':
                    self._reply(*core.set_drive(b.get('lin', 0.0), b.get('ang', 0.0)))
                elif self.path == '/arm':
                    pose = str(b.get('pose', ''))
                    if pose not in POSES:
                        self._reply(False, '모르는 자세다: %s' % pose)
                    else:
                        self._reply(*core.tool('팔 ' + pose, ['pose', pose]))
                elif self.path == '/grip':
                    cmd = str(b.get('cmd', ''))
                    if cmd not in GRIPS:
                        self._reply(False, '모르는 명령이다: %s' % cmd)
                    else:
                        self._reply(*core.tool('그리퍼 ' + cmd, ['grip', cmd]))
                else:
                    self._send(404, {'ok': False, 'msg': '없는 주소다'})
            except Exception as e:                   # noqa
                self._send(500, {'ok': False, 'msg': '오류: %s' % e})

        def log_message(self, fmt, *args):
            if '/status' in (args[0] if args else '') or '/drive' in (args[0] if args else ''):
                return
            sys.stderr.write('[app] %s\n' % (fmt % args))

    return H


def main():
    fake = '--fake' in sys.argv
    core = FakeCore() if fake else make_ros_core()
    server = ThreadingHTTPServer(('0.0.0.0', PORT), make_handler(core))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print('앱 연결 대기: 포트 %d%s. 앱에 이 컴퓨터의 IP를 넣는다 (hostname -I 로 확인)'
          % (PORT, ' (가짜 로봇)' if fake else ''), flush=True)
    try:
        if fake:
            while True:
                core.tick()
                time.sleep(0.1)
        else:
            core.spin()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()


if __name__ == '__main__':
    main()

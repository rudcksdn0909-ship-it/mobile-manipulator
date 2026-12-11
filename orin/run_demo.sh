#!/bin/bash
# 약통 전달 시연을 Orin에서 한 번에 켠다. 켜기 전에 점검하고, 문제가 있으면 한 줄로 알리고 켜지 않는다.
#   ~/pill_ws/run_demo.sh                 전체
#   ~/pill_ws/run_demo.sh app:=true       폰 앱 연결 프로그램도
#   ~/pill_ws/run_demo.sh steps:=search,approach,handover,home order:=0     (launch 인자를 그대로 넘긴다)
# 먼저 라즈베리파이에서: ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
#
# [GitHub용 재구성본, 2026-12-11] 오린 원본 ~/pill_ws/run_demo.sh 를 가져오지 못해 다시 만들었다.
#   - 맨 위부터 '/joint_states 수신 없음' 판정까지는 오린에서 읽어 둔 원본 그대로
#   - 그 뒤(시계 차이·중복 노드 판정, 통과 메시지, launch 실행)는 실제 실행 로그의 문구와 동작에 맞춰 다시 씀
#   오린을 켤 수 있으면 원본과 비교해 원본으로 바꾼다.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PILL_WS="$WS" PILL_SITE="$WS/site/site.yaml"
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-03

fail() { echo "[run_demo] 켜지 않는다: $1" >&2; exit 1; }

source /opt/ros/humble/setup.bash
[ -f "$HOME/turtlebot3_ws/install/setup.bash" ] || fail "~/turtlebot3_ws/install 이 없다"
source "$HOME/turtlebot3_ws/install/setup.bash"
[ -f "$WS/install/setup.bash" ] || fail "빌드가 안 돼 있다 (cd $WS && colcon build --packages-select pill_delivery)"
source "$WS/install/setup.bash"

for f in site/site.yaml site/nav2_params.yaml maps/map.yaml models/best.pt; do
  [ -f "$WS/$f" ] || fail "$WS/$f 파일이 없다"
done
img="$(sed -n 's/^image:[[:space:]]*//p' "$WS/maps/map.yaml" | tr -d "\"'")"
case "$img" in /*) ;; *) img="$WS/maps/$img" ;; esac
[ -f "$img" ] || fail "map.yaml의 image($img)가 없다"
S="$WS/src/pill_delivery"; I="$WS/install/pill_delivery"
if [ -d "$S" ] && ! { diff -rq -x __pycache__ "$S/pill_delivery" "$I/lib/python3.10/site-packages/pill_delivery" \
      && diff -rq "$S/config" "$I/share/pill_delivery/config" \
      && diff -rq -x __pycache__ "$S/launch" "$I/share/pill_delivery/launch"; } >/dev/null 2>&1; then
  fail "패키지를 고친 뒤 빌드하지 않았다 (cd $WS && colcon build --packages-select pill_delivery)"
fi

# /joint_states 수신, 시계 차이, 중복 노드 점검
python3 - <<'PY' || exit 1
import sys, time
import rclpy
from sensor_msgs.msg import JointState

MAX_DIFF = 0.5
OURS = ('perception', 'd435', 'camera_tf', 'pill_mission', 'app_bridge', 'amcl', 'map_server',
        'controller_server', 'planner_server', 'bt_navigator', 'behavior_server')

def fail(msg):
    print('[run_demo] 켜지 않는다: ' + msg, file=sys.stderr)
    sys.exit(1)

rclpy.init()
node = rclpy.create_node('run_demo_check')
diffs = []
def on_js(msg):
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    diffs.append(time.time() - stamp)
node.create_subscription(JointState, '/joint_states', on_js, 20)
end = time.monotonic() + 8.0
while time.monotonic() < end and (len(diffs) < 10 or time.monotonic() < end - 4.0):
    rclpy.spin_once(node, timeout_sec=0.1)      # 최소 4초는 돌려서 다른 노드도 발견한다
names = sorted(n for n in node.get_node_names() if n in OURS)
node.destroy_node()
rclpy.shutdown()
if not diffs:
    fail('/joint_states 가 안 들어온다. 라즈베리파이 bringup, 같은 Wi-Fi, ROS_DOMAIN_ID=30 확인')
# ---- 여기부터 재구성 ----
d = sorted(diffs)[len(diffs) // 2]          # 메시지 지연이 섞이므로 중앙값
if abs(d) > MAX_DIFF:
    fail('라즈베리파이와 이 컴퓨터의 시계가 %.2f초 다르다 (%.1f초 넘음). 두 컴퓨터에서 timedatectl 로 동기화 확인'
         % (d, MAX_DIFF))
if names:
    fail('이미 떠 있는 노드가 있다: %s. 이 컴퓨터나 노트북에서 먼저 끈다' % ', '.join(sorted(set(names))))
print('[run_demo] 점검 통과: /joint_states 수신, 시계 차이 %.2f초, 중복 노드 없음' % d)
PY

# 카메라·인식, Nav2(지도), camera_tf, 미션(, app:=true 면 앱 브리지)을 켠다. 인자는 demo.launch.py 로 그대로 넘긴다
exec ros2 launch pill_delivery demo.launch.py "$@"

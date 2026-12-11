#!/bin/bash
# 노트북에서 전체 시연을 켠다: 라즈베리파이 bringup -> Orin run_demo.sh(카메라·인식·Nav2·미션) -> 준비 완료 대기.
#   ~/pill_ws/demo_start.sh                 전체 시연 (준비되면 tool order 로 주문)
#   ~/pill_ws/demo_start.sh app:=true       폰 앱 연결도 (Orin에 app_bridge가 있을 때)
#   ~/pill_ws/demo_start.sh steps:=go_shelf,align,pick   (run_demo.sh에 그대로 넘긴다)
# 켜기 전에: 로봇을 지도 원점(SLAM을 시작한 자리)에 그때 방향으로 놓는다. 미션이 켜질 때 (0, 0, 0)을 초기 위치로 보낸다.
# 끄기: ~/pill_ws/demo_stop.sh
# 프로그램은 각 컴퓨터에서 nohup으로 켜고 PID를 기록한다 (라즈베리파이 ~/bringup.pid, Orin ~/demo.pid).
PI=turtlebot@10.110.157.84
ORIN=chae@10.110.157.102
SSH="ssh -o ConnectTimeout=20 -o ConnectionAttempts=3 -o BatchMode=yes"

say()  { echo "[demo_start] $*"; }
fail() { echo "[demo_start] 멈춤: $*" >&2; exit 1; }

source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/pill_ws/install/setup.bash
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi

# 1. 접속
for h in "$PI" "$ORIN"; do
  $SSH "$h" true 2>/dev/null || fail "$h 에 접속할 수 없다 (전원, 같은 Wi-Fi인지 확인. 노트북 주소: $(hostname -I))"
done
say "라즈베리파이, Orin 접속 확인"

# 2. 라즈베리파이 bringup (이미 돌고 있으면 그대로 쓴다)
running=$($SSH "$PI" 'pgrep -f "ros2 launch [t]urtlebot3_manipulation_bringup" | head -1')
if [ -n "$running" ]; then
  say "bringup이 이미 돌고 있다 (PID $running)"
else
  $SSH "$PI" '[ -x ~/run_bringup.sh ] || exit 3
    setsid nohup ~/run_bringup.sh > ~/bringup.log 2>&1 < /dev/null &
    echo $! > ~/bringup.pid' || fail "라즈베리파이에 ~/run_bringup.sh 가 없다"
  say "bringup 켰다 (PID $($SSH "$PI" 'cat ~/bringup.pid')). 팔이 초기 자세로 움직인다"
fi

# 3. bringup 준비 대기: 라즈베리파이에서 컨트롤러가 다 켜지고, 오린(미션이 도는 곳)에서 /joint_states가 보일 때까지
#    전원 켠 직후에는 2~3분 걸린다. 노트북에서 재면 DDS 탐색이 늦어 실패로 보일 때가 있어 오린에서 잰다.
say "bringup 준비 기다리는 중 (최대 240초. 전원 켠 직후면 2~3분 걸린다)"
ok=0
for i in $(seq 1 48); do
  st=$($SSH "$PI" 'p=$(cat ~/bringup.pid 2>/dev/null); pgrep -f "[r]os2_control_node" >/dev/null || { echo DEAD; exit; }
    sed "s/\x1b\[[0-9;]*m//g" ~/bringup.log 2>/dev/null | grep -q "Configured and activated arm_controller" && echo READY || echo WAIT' 2>/dev/null)
  if [ "$st" = DEAD ] && [ $i -gt 6 ]; then
    fail "라즈베리파이 ros2_control_node 가 죽었다 (배터리 부족일 때 자주). 배터리 확인 후 ~/pill_ws/demo_stop.sh all → 다시"
  fi
  if [ "$st" = READY ] && $SSH "$ORIN" 'source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=30 timeout 8 ros2 topic echo --once /joint_states' >/dev/null 2>&1; then
    ok=1; break
  fi
  [ $((i % 6)) = 0 ] && say "  아직 준비 중... (${i}회째, 라즈베리파이: ${st:-응답 없음})"
  sleep 5
done
[ $ok = 1 ] || fail "240초 안에 bringup이 준비되지 않았다. 라즈베리파이 ~/bringup.log 확인"
if ros2 control list_controllers 2>/dev/null | grep -q "gripper_current_controller.*active" \
   || $SSH "$PI" 'sed "s/\x1b\[[0-9;]*m//g" ~/bringup.log | grep -q "activated gripper_current_controller"'; then
  say "그리퍼 전류 조절 있음 -> 건네기는 pulse 방식"
else
  say "경고: gripper_current_controller 가 없다 -> 건네기는 soft 방식으로 바뀐다"
fi

# 4. Orin 시연 (이미 돌고 있으면 멈춘다: 겹쳐 켜지 않는다)
if $SSH "$ORIN" '[ -f ~/demo.pid ] && kill -0 $(cat ~/demo.pid) 2>/dev/null'; then
  fail "Orin에서 시연이 이미 돌고 있다 (PID $($SSH "$ORIN" 'cat ~/demo.pid')). 먼저 ~/pill_ws/demo_stop.sh"
fi
args=''; [ $# -gt 0 ] && args=$(printf ' %q' "$@")
$SSH "$ORIN" "setsid nohup ~/pill_ws/run_demo.sh$args > ~/demo.log 2>&1 < /dev/null &
  echo \$! > ~/demo.pid" || fail "Orin에서 run_demo.sh 를 켜지 못했다"
say "Orin run_demo.sh 켰다 (PID $($SSH "$ORIN" 'cat ~/demo.pid')$args). 준비 완료 기다리는 중 (최대 150초)"

# 5. 준비 완료 대기
for i in $(seq 1 75); do
  sleep 2
  log=$($SSH "$ORIN" 'sed "s/\x1b\[[0-9;]*m//g" ~/demo.log')
  if echo "$log" | grep -q "켜지 않는다"; then
    echo "$log" | grep "켜지 않는다" >&2; fail "Orin run_demo.sh 점검에서 멈췄다"
  fi
  if ! $SSH "$ORIN" 'kill -0 $(cat ~/demo.pid) 2>/dev/null'; then
    echo "$log" | tail -15 >&2; fail "Orin 시연이 끝나 버렸다 (위 로그)"
  fi
  if echo "$log" | grep -q "준비 완료"; then
    echo "$log" | grep -E "장소 설정|대기 중|준비 완료" | tail -5
    say "준비 완료. 주문:  ros2 run pill_delivery tool order 0   (또는 1)"
    say "진행 보기:  ssh $ORIN 'tail -f ~/demo.log'   /  끄기: ~/pill_ws/demo_stop.sh"
    exit 0
  fi
  [ $((i % 10)) = 0 ] && echo "$log" | grep -E "대기 중|WARN|ERROR" | tail -2
done
echo "$log" | tail -15 >&2
fail "150초 안에 준비 완료가 안 나왔다 (위 로그. 지도 위치가 안 잡혔으면 RViz의 2D Pose Estimate)"

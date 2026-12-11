#!/bin/bash
# 시연 전 점검 (노트북에서). 아무것도 켜거나 움직이지 않는다. 보기만 한다.
#   ~/pill_ws/demo_check.sh
# 2026-11-26~27에 실제로 생긴 문제들을 차례로 확인한다:
#   IP 대역 바뀜 / 노트북이 다른 와이파이 / ssh 호스트 키 / 남은 프로세스·PID / bringup 죽음(배터리)
#   / 앱 브리지가 예전 네트워크에 묶임 / 미션 준비 / 원점 정렬(라이다-지도 일치)
PI_HOST=$(sed -n 's/^PI=//p' ~/pill_ws/demo_start.sh | head -1)
ORIN_HOST=$(sed -n 's/^ORIN=//p' ~/pill_ws/demo_start.sh | head -1)
PI_IP=${PI_HOST#*@}; ORIN_IP=${ORIN_HOST#*@}
SSH="ssh -o ConnectTimeout=10 -o BatchMode=yes"
ok()   { echo "  [OK]   $*"; }
bad()  { echo "  [문제] $*"; PROBLEMS=$((PROBLEMS+1)); }
info() { echo "  [참고] $*"; }
PROBLEMS=0

echo "1) 네트워크"
LAP_IP=$(hostname -I | awk '{print $1}')
info "노트북 $LAP_IP / 스크립트의 라즈베리파이 $PI_IP, 오린 $ORIN_IP"
[ "${LAP_IP%.*}" = "${PI_IP%.*}" ] && ok "노트북과 로봇이 같은 대역 (${LAP_IP%.*}.x)" \
  || bad "노트북(${LAP_IP%.*}.x)과 스크립트 주소(${PI_IP%.*}.x) 대역이 다르다 → 와이파이 확인, 로봇 IP가 바뀌었으면 새 주소로 스크립트 수정"
SSID=$(nmcli -t -f active,ssid dev wifi 2>/dev/null | sed -n 's/^yes://p' | head -1); info "와이파이: ${SSID:-알 수 없음}"

echo "2) 접속 (ping, ssh 비밀번호 없이)"
for h in "$PI_HOST" "$ORIN_HOST"; do
  ip=${h#*@}
  if ! ping -c 3 -W 3 "$ip" 2>/dev/null | grep -q " 0% packet loss\| [12]... received\|[1-3] received"; then bad "$ip ping 안 됨 (전원·와이파이)"; continue; fi
  out=$($SSH "$h" hostname 2>&1)
  if [ $? -eq 0 ]; then ok "$h ssh 됨 ($out)"
  elif echo "$out" | grep -q "Host key verification failed"; then bad "$h 호스트 키 미등록 (새 IP). 지문 확인 후 known_hosts에 추가 필요"
  else bad "$h ssh 실패: $(echo "$out" | tail -1)"; fi
done

echo "3) 라즈베리파이 bringup"
r=$($SSH "$PI_HOST" 'uptime -p; pgrep -f "[r]os2_control_node" >/dev/null && echo ALIVE || echo DEAD
  f=~/bringup.log; [ -f $f ] && sed "s/\x1b\[[0-9;]*m//g" $f | grep -cE "stack smashing|process has died" ' 2>/dev/null)
if [ -n "$r" ]; then
  info "라즈베리파이 켜진 지: $(echo "$r" | sed -n 1p)"
  [ "$(echo "$r" | sed -n 2p)" = ALIVE ] && ok "ros2_control_node 살아 있음" || info "bringup 꺼져 있음 (demo_start.sh가 켠다)"
  n=$(echo "$r" | sed -n 3p); [ -n "$n" ] && [ "$n" != 0 ] && bad "마지막 bringup 로그에 죽은 기록 $n건 (stack smashing/died) → 배터리 확인"
fi

echo "4) 오린 데모"
r=$($SSH "$ORIN_HOST" 'ps -eo pid,etime,args | grep -E "[d]emo.launch|[l]ib/pill_delivery/mission" | cut -c1-80
  pgrep -f "[l]ib/pill_delivery/mission" >/dev/null && echo MISSION_RUNNING
  [ -f ~/demo.pid ] && { p=$(cat ~/demo.pid); kill -0 $p 2>/dev/null && echo "PIDFILE $p alive" || echo "PIDFILE $p stale"; }' 2>/dev/null)
[ -n "$(echo "$r" | grep -v "PIDFILE\|MISSION_RUNNING")" ] && { info "오린에서 도는 중:"; echo "$r" | grep -v "PIDFILE\|MISSION_RUNNING" | sed 's/^/         /'; } || info "오린 데모 꺼져 있음"
echo "$r" | grep -q "stale" && info "오린 demo.pid는 끝난 번호 (무시됨)"

echo "5) 노트북 쪽 남은 프로그램"
b=$(pgrep -f "[a]pp_bridge.py")
if [ -n "$b" ]; then
  st=$(curl -s -m 3 localhost:8080/status | python3 -c "import json,sys;d=json.load(sys.stdin);print(d['mission_ready'],d['state'])" 2>/dev/null)
  started=$(ps -o lstart= -p $b)
  info "앱 브리지 PID $b (켠 시각 $started) 상태: $st"
  if [ "${st%% *}" != "True" ] && echo "$r" | grep -q MISSION_RUNNING; then
    bad "오린 미션은 도는데 브리지가 못 찾음 → 브리지를 와이파이 바뀌기 전에 켠 것. 다시 켠다: kill -INT $b 후 재실행"
  fi
else info "앱 브리지 꺼져 있음"; fi
pgrep -af "[m]ission.launch.py|[l]ib/pill_delivery/camera_tf" >/dev/null && bad "노트북에 시험용 mission/camera_tf가 남아 있다 (오린 run_demo가 중복으로 거부함)"

echo "6) 원점 정렬 (오린 미션이 켜져 있을 때만): 라이다 점이 지도 벽에 얼마나 붙는지"
if echo "$r" | grep -q MISSION_RUNNING; then
  $SSH "$ORIN_HOST" 'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=30; timeout 20 python3 - <<"EOF"
import rclpy, time, math
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
rclpy.init(); n=rclpy.create_node("demo_check_align"); g={}
n.create_subscription(OccupancyGrid,"/map",lambda m:g.__setitem__("m",m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(LaserScan,"/scan",lambda m:g.__setitem__("s",m),qos_profile_sensor_data)
buf=Buffer(); TransformListener(buf,n); t=time.time()
while time.time()-t<10 and len(g)<2: rclpy.spin_once(n,timeout_sec=0.2)
for _ in range(20): rclpy.spin_once(n,timeout_sec=0.05)
if len(g)<2: print("  [참고] /scan 또는 /map 을 못 받음"); raise SystemExit
s,m=g["s"],g["m"]
try: tf=buf.lookup_transform("map",s.header.frame_id,rclpy.time.Time())
except Exception as e: print("  [참고] map 위치 없음:",e); raise SystemExit
tx,ty=tf.transform.translation.x,tf.transform.translation.y; q=tf.transform.rotation
yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
W=m.info.width; ox,oy,r=m.info.origin.position.x,m.info.origin.position.y,m.info.resolution
occ={(i,j) for j in range(m.info.height) for i in range(W) if m.data[j*W+i]>=65}
def near(i,j):
  for k in range(0,3):
    for di in range(-k,k+1):
      for dj in range(-k,k+1):
        if (i+di,j+dj) in occ: return True
  return False
a=s.angle_min; tot=hit=0
for rr in s.ranges:
  if s.range_min<rr<min(s.range_max,4.0):
    x=tx+rr*math.cos(yaw+a); y=ty+rr*math.sin(yaw+a); tot+=1; hit+=near(int((x-ox)/r),int((y-oy)/r))
  a+=s.angle_increment
p=100.0*hit/max(tot,1)
print("  [%s] 지도 위치 (%.2f, %.2f, %.2f), 라이다 점 %d개 중 %.0f%%가 지도 벽 10 cm 안" % ("OK" if p>=60 else "문제", tx,ty,yaw,tot,p))
if p<60: print("         → 원점 위치·방향이 틀어졌을 가능성. 로봇을 원점에 다시 놓거나 RViz 2D Pose Estimate")
EOF' 2>/dev/null
else info "오린 미션이 꺼져 있어 건너뜀"; fi

echo
[ $PROBLEMS -eq 0 ] && echo "점검 끝: 문제 없음" || echo "점검 끝: 문제 $PROBLEMS건 (위 [문제] 줄)"

#!/bin/bash
# OpenCR 펌웨어·팔/바퀴 연결 점검 (노트북에서 실행). 읽기만 한다. 아무것도 안 움직인다.
#   ~/pill_ws/opencr_check.sh
# bringup이 켜져 있으면 포트를 같이 쓸 수 없어서 점검하지 않고 알려 준다 (먼저 bringup을 끈다).
PI=$(sed -n 's/^PI=//p' ~/pill_ws/demo_start.sh | head -1)
PI=${PI:-turtlebot@10.110.157.84}
GOOD_MD5=3cdd69c7c50a7dc945192b28391d5a88   # turtlebot3_manipulation.opencr V230127R1 (11-16에 문제를 고친 파일)

ssh -o ConnectTimeout=10 "$PI" "GOOD_MD5=$GOOD_MD5 bash -s" <<'REMOTE'
echo "=================================================="
echo " OpenCR 점검  ($(hostname), 켜진 지 $(uptime -p | sed 's/up //'))"
echo "=================================================="

echo
echo "[1] ROS / 라이다 설정"
echo "  OS        : $(lsb_release -ds)"
echo "  ROS       : $(ls /opt/ros/ | tr '\n' ' ')"
grep -o "LDS_MODEL=[A-Z0-9-]*" ~/run_bringup.sh | sed 's/^/  라이다    : /'
[ -e /dev/tb3_lidar ] && echo "  라이다 포트: /dev/tb3_lidar -> $(readlink /dev/tb3_lidar)" || echo "  라이다 포트: 없음 (USB 확인)"

echo
echo "[2] 펌웨어 파일 (~/opencr_update/turtlebot3_manipulation.opencr)"
f=~/opencr_update/turtlebot3_manipulation.opencr
if [ -f $f ]; then
  m=$(md5sum $f | cut -d' ' -f1)
  echo "  버전      : $(strings -n 6 $f | grep -m1 -E '^V[0-9]{6}')  ($(strings -n 6 $f | grep -m1 -i 'manipulator\|turtlebot3_manipulation'))"
  [ "$m" = "$GOOD_MD5" ] && echo "  md5       : $m  [OK] 알려진 정상 파일과 같음" || echo "  md5       : $m  [주의] 알려진 정상 파일과 다름"
else
  echo "  파일 없음"
fi

echo
echo "[3] 마지막 업로드 기록"
log=$(ls -t ~/opencr_flash_*.log 2>/dev/null | head -1)
if [ -n "$log" ]; then
  echo "  파일      : $log"
  grep -E "fw_name|fw_ver|Board Name|flash_write|CRC Check|Download|jump_to_fw" "$log" | sed 's/^/  /'
else
  echo "  업로드 기록 없음"
fi

echo
echo "[4] 지금 OpenCR에 직접 물어보기"
if pgrep -f "[r]os2_control_node" >/dev/null || fuser /dev/ttyACM0 >/dev/null 2>&1; then
  echo "  [건너뜀] bringup이 /dev/ttyACM0 를 쓰고 있다. bringup을 끄고 다시 실행"
  echo "           (bringup 로그에서 확인: grep -E 'Model Number|onnected' ~/bringup.log)"
  exit 0
fi
[ -e /dev/ttyACM0 ] || { echo "  [문제] /dev/ttyACM0 없음 (OpenCR USB 케이블·전원 확인)"; exit 0; }
python3 - <<'EOF'
import serial, struct, time
def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc
def send(s, ins, params):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, 200]) + struct.pack('<H', len(params) + 3) + bytes([ins]) + bytes(params)
    s.reset_input_buffer(); s.write(body + struct.pack('<H', crc16(body))); time.sleep(0.15)
def rd(s, addr, n):
    send(s, 0x02, list(struct.pack('<HH', addr, n)))
    r = s.read(11 + n + 4)
    return r[9:9 + n] if len(r) >= 11 + n else None
s = serial.Serial('/dev/ttyACM0', 1000000, timeout=0.5); time.sleep(0.3)
send(s, 0x01, []); r = s.read(14)
if len(r) < 14:
    print('  [문제] OpenCR 응답 없음 (통신 실패. USB·전원 확인)'); raise SystemExit
model, ver = struct.unpack('<H', r[9:11])[0], r[11]
print('  응답      : model %d, 펌웨어 버전 %d, ID 200, 프로토콜 2.0  %s' % (model, ver, '[OK]' if model == 20480 else '[주의] model 이 20480 이 아님'))
ms = rd(s, 10, 4); v = rd(s, 42, 4); p = rd(s, 46, 4); a = rd(s, 16, 1); w = rd(s, 148, 1)
if ms: print('  켜진 지   : %.0f초' % (struct.unpack('<I', ms)[0] / 1000))
if v:  print('  배터리    : %.2f V (%.0f%%)  %s' % (0.01 * struct.unpack('<i', v)[0], 0.01 * struct.unpack('<i', p)[0],
                                               '[OK]' if 0.01 * struct.unpack('<i', v)[0] > 11.0 else '[주의] 전압 낮음'))
print('  바퀴 연결 : %s' % ('1  [OK]' if w and w[0] else '0  [문제] 바퀴 모터(ID 1,2)를 못 찾음'))
print('  팔 연결   : %s' % ('1  [OK]' if a and a[0] else '0  [문제] 팔 모터(ID 11~15)를 못 찾음 → bringup 이 "Not connected manipulator" 로 멈춘다'))
s.close()
EOF
echo
echo "  ※ 팔/바퀴 연결은 OpenCR이 켜질 때 한 번만 정해진다. 케이블을 바꿨으면 리셋 후 다시 실행"
REMOTE

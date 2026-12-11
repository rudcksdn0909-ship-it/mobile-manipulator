# pill_delivery

TurtleBot3 Waffle Pi + OpenMANIPULATOR-X + D435i(손목) + Jetson Orin Nano로
**선반의 약통을 ArUco 마커 번호로 골라 집어서, 돌아다니며 찾은 사람에게 건네는** 데모.

```
요청(/order, 마커 번호)
 → 선반 앞으로 이동(Nav2) → 마커를 보며 거리·방향 정렬 → 집기 → 후진
 → 탐색 지점을 돌며 사람 찾기(YOLO) → 사람 앞 0.8 m로 이동 → 팔을 내밀고 5초 뒤 놓기 → 대기 위치로 복귀
```

| 컴퓨터 | 여기서 도는 것 | 이 패키지에서 쓰는 것 |
|---|---|---|
| 라즈베리파이 | `turtlebot3_manipulation_bringup` (바퀴, 팔, 라이다) | 없음. 설치하지 않는다 |
| Jetson Orin Nano | D435i 드라이버, 마커·사람 인식 | `orin_perception.launch.py` |
| 노트북 | Nav2, RViz, 미션 | `mission.launch.py`, `tool` |

영상은 Orin 안에서만 쓰고, Wi-Fi로는 마커 번호·좌표와 사람 좌표만 나간다.

---

## 0. 먼저 끝나 있어야 하는 것

1. **팔 통신 문제 해결.** `There is no status packet` / `Can't control joints`가 나는 상태로는 이 패키지가 동작하지 않는다.
   Dynamixel Wizard에서 모터 7개(ID 1, 2, 11~15) 모두 Return Delay Time(주소 9)을 0으로 바꾸는 작업이 아직 남아 있다.
   기준: 라즈베리파이에서 bringup을 켰을 때 오류 없이 `ros2 topic echo /joint_states`에 joint1~4와 gripper_left_joint가 계속 나온다.
2. **지도.** 데모 장소를 SLAM으로 만들어 저장한 `map.yaml`.
3. **Orin.** Ubuntu 22.04(JetPack 6)여야 ROS 2 Humble을 apt로 깔 수 있다. `lsb_release -a`로 확인. 20.04(JetPack 5)면 방법이 달라지니 먼저 알려줄 것.
4. 세 컴퓨터 모두 같은 Wi-Fi, `ROS_DOMAIN_ID=30`.

## 1. 실물 조건

이 값들을 벗어나면 코드가 "닿지 않는다 / 높이가 허용 범위를 벗어난다"로 거절한다.

| 항목 | 조건 | 이유 |
|---|---|---|
| 마커 중심 높이 | 바닥에서 **16 ~ 31 cm** (18 ~ 28 cm 권장) | 팔이 수평으로 닿고 들어올릴 수 있는 범위 (`grasp.z_min/z_max`) |
| 약통 위치 | 선반 앞 가장자리에서 10 cm 이내, 앞에 턱이 없을 것 | 로봇 몸체가 선반에 닿기 전에 팔이 닿아야 한다 |
| 약통 지름 | 3 ~ 7 cm | 그리퍼 벌림 폭 2 ~ 7.8 cm |
| 약통 간격 | 중심 간 10 cm 이상 | 벌린 그리퍼가 옆 약통을 치지 않게 |
| 마커 | DICT_4X4_50, 한 변 25 mm, **평평하게** | 아래 참고 |
| 마커가 붙은 면 | 로봇 쪽(선반 정면)을 향할 것 | 팔은 정면에서만 접근한다 |

**마커는 둥근 약통에 그대로 감아 붙이면 안 된다.** 휘어서 인식이 불안정하고 위치가 틀어진다.
두꺼운 종이에 붙여 평평한 카드로 만든 뒤 약통 앞면에 세워 붙인다. 그때 `grasp.bottle_radius`는 "카드 면에서 약통 중심까지 거리"다.

마커 인쇄: `markers/aruco_4x4_25mm.pdf` (0~9번, 3장씩). **실제 크기(100%)** 로 인쇄하고 아래쪽 100 mm 눈금을 자로 확인한다.

그리퍼 높이는 약 6 cm다. 마커 중심이 선반 바닥에서 4 cm보다 낮으면 그리퍼 아래쪽이 선반에 닿으니 `grasp.z_offset`을 +로 준다.

## 2. 설치

### 노트북
```bash
mkdir -p ~/pill_ws/src && cd ~/pill_ws/src
unzip ~/Downloads/pill_delivery.zip          # pill_delivery 폴더가 생긴다
cd ~/pill_ws
colcon build --symlink-install --packages-select pill_delivery
echo "source ~/pill_ws/install/setup.bash" >> ~/.bashrc && source ~/.bashrc
```
필요한 것은 Nav2, MoveIt을 깔 때 이미 들어왔다(`nav2_msgs`, `control_msgs`, `tf2_ros`). 빠졌다면
`sudo apt install ros-humble-nav2-msgs ros-humble-control-msgs python3-yaml python3-opencv python3-pytest`.

계산 부분 시험(로봇 없이):
```bash
cd ~/pill_ws/src/pill_delivery && python3 -m pytest test -q      # 27 passed 가 나와야 한다
```

### Jetson Orin Nano
```bash
sudo apt install ros-humble-ros-base ros-humble-realsense2-camera \
     python3-colcon-common-extensions python3-opencv python3-pip
pip3 install ultralytics "numpy<2"          # numpy 2가 깔리면 ROS 메시지가 깨진다
echo "export ROS_DOMAIN_ID=30" >> ~/.bashrc
```
그다음 노트북과 같은 방법으로 `~/pill_ws`에 빌드한다.

확인하지 못한 것(직접 해 봐야 안다):
- `ros-humble-realsense2-camera`가 Jetson(arm64)에서 apt로 바로 깔리고 D435i를 잡는지. 안 되면 librealsense를 소스로 빌드해야 한다.
- `pip3 install ultralytics`가 GPU용 PyTorch를 깔아 주지 않는다. CPU로도 돌지만 느리다(사람 찾기에만 쓰므로 초당 몇 장이면 충분). GPU는 Jetson용 PyTorch를 따로 깔아야 한다.
- 사람 인식 모델은 기본 `yolov8n.pt`(COCO, 0번이 사람)이고 처음 실행할 때 인터넷에서 받는다. 직접 학습한 `best.pt`를 쓰려면 그 모델의 0번 클래스가 사람이어야 한다.

D435i는 **USB 3 포트에 USB 3 케이블**로 꽂는다. USB 2로 잡히면 해상도가 안 나온다.

## 3. 설정: `config/mission.yaml`

`[측정 필요]`가 붙은 값을 채운다. `--symlink-install`로 빌드했으면 파일만 고치고 노드를 다시 켜면 된다.

| 값 | 재는 방법 |
|---|---|
| `initial_pose`, `home`, `shelf`, `search.points` | 로봇을 그 자리에 두고 `ros2 run pill_delivery tool where` → 출력을 그대로 붙여 넣는다 |
| `shelf` | 선반 정면에서 로봇 앞면까지 **35 ~ 45 cm**, 선반을 똑바로 보는 방향 |
| `camera.xyz` | 4단계의 `calib_cam` |
| `grasp.bottle_radius` | 마커 면에서 약통 중심까지 (m) |
| `gripper.hold_min` | 5단계 |
| `keepout`의 lidar | 라이다를 URDF 위치와 다른 곳에 달았을 때만 |
| `arm.poses` | 1단계에서 하나씩 보내 보고, 걸리는 데가 있으면 고친다 |

좌표계: `link1`은 팔 받침 원점이다. x 앞, y 왼쪽, z 위. 바닥에서 10.1 cm 위에 있고, 팔 회전축은 그 원점에서 앞으로 1.2 cm다.

## 4. 단계별 시험 (이 순서대로, 앞 단계가 되어야 다음으로)

모든 단계에서 라즈베리파이는 이 상태다:
```bash
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
```
노트북 터미널 하나에 카메라 TF를 켜 둔다(1~5단계 내내):
```bash
ros2 launch pill_delivery mission.launch.py run_mission:=false
```

### 1단계. 팔과 그리퍼
처음에는 한 손을 OpenCR 전원 스위치 근처에 둔다.
```bash
ros2 run pill_delivery tool joints          # 관절값이 나오는가
ros2 run pill_delivery tool pose home
ros2 run pill_delivery tool pose look
ros2 run pill_delivery tool pose search
ros2 run pill_delivery tool pose handover
ros2 run pill_delivery tool pose home
ros2 run pill_delivery tool grip open
ros2 run pill_delivery tool grip close
```
- "지금 자세가 금지 영역 안이다"가 나오면(팔이 내려앉은 채로 켰을 때): `ros2 run pill_delivery tool move 0 -1.0 0.7 0.3 --force`. 이때는 안전 검사가 없으니 라이다 위를 지나가는지 지켜본다.
- 통과 기준: 모든 자세에서 라이다·상판·케이블에 닿지 않는다. 닿으면 그 자세의 숫자를 고친다.

### 2단계. 인식 (Orin)
```bash
ros2 launch pill_delivery orin_perception.launch.py          # Orin에서
```
노트북에서:
```bash
ros2 topic echo /perception/status                           # camera_info=ok depth=ok 인가
ros2 run pill_delivery tool pose look
ros2 run pill_delivery tool marker                           # 마커를 카메라 앞 30 cm에 들고 있는다
ros2 run rqt_image_view rqt_image_view /perception/debug/compressed    # 눈으로 확인
```
- `camera_info=waiting`이면 토픽 이름이 다른 것이다. Orin에서 `ros2 topic list | grep -e image_raw -e camera_info`로 실제 이름을 보고
  `color_topic:=... depth_topic:=... info_topic:=...`을 launch에 넘긴다.
- 통과 기준: 마커 번호가 맞고, 줄자로 잰 거리와 `카메라에서 0.xxx m`가 1 cm 안쪽으로 맞는다.

### 3단계. 사람 인식
```bash
ros2 run pill_delivery tool pose search
ros2 run pill_delivery tool person           # 1.5 ~ 3 m 앞에 선다
```
통과 기준: 거리와 좌우(y: 왼쪽이 +)가 실제와 맞는다. `yolo=off`면 Orin 터미널의 오류를 본다.

### 4단계. 카메라 위치 맞추기
이 단계가 집기 정확도를 정한다. 그리퍼가 닿는 오차 허용은 좌우 약 ±1.5 cm다.
1. `tool pose look`. 마커를 팔 회전축에서 정면으로 약 30 cm(25 ~ 34 cm), 바닥에서 20 cm쯤에 세워 두고 위치를 잰다.
   - x = 팔 회전축(맨 아래 모터 축)에서 마커까지 앞으로 잰 거리 + 0.012
   - y = 왼쪽으로 벗어난 거리(정면이면 0)
   - z = 바닥에서 마커 중심까지 높이 − 0.101
2. `ros2 run pill_delivery tool calib_cam <번호> <x> <y> <z>` → 출력된 `xyz`를 `mission.yaml`의 `camera.xyz`에 넣는다.
3. 카메라 TF launch를 껐다 켠다.
4. `ros2 run pill_delivery tool point <번호>` → 벌린 그리퍼의 가운데가 마커 중심 3 cm 앞에 오는지 눈으로 본다. 어긋나면 2번을 반복한다.

카메라가 그리퍼와 평행하지 않게 달렸으면(위나 아래로 기울었으면) `camera.rpy`의 가운데 값(pitch, 아래를 보면 +)도 고쳐야 한다.
거리를 바꿔 가며 `point`를 했을 때 오차가 거리에 따라 커지면 각도가 틀린 것이다.

### 5단계. 그리퍼 잡힘 판정
```bash
ros2 run pill_delivery tool grip open
ros2 run pill_delivery tool grip close       # 빈손일 때 값
ros2 run pill_delivery tool grip open
ros2 run pill_delivery tool grip close       # 약통을 손가락 사이에 대고. 이때 값
```
`gripper.hold_min`을 두 값의 중간으로 정한다. (기본 -0.007. 빈손이면 -0.010 근처, 4 cm 약통이면 0.000 근처가 나와야 한다.)

### 6단계. 집기만 (Nav2 없이)
로봇을 손으로 선반 정면 40 cm 앞에 놓는다. 카메라 TF launch는 끄고:
```bash
ros2 launch pill_delivery mission.launch.py steps:=align,pick,backoff order:=2
```
- 정렬할 때 천천히(최대 4 cm/s) 다가간다. 이상하면 Ctrl-C. 바퀴는 0.5초 안에 멈추고 팔은 그 자리에 선다.
- 통과 기준: 약통 위치를 좌우·높이로 바꿔 가며 5번 중 4번 이상.
- 실패 문구가 원인을 말해 준다. `잡힌 것이 없다`면 4단계로 돌아간다.

### 7단계. 지도와 이동
지도 만들기(한 번만):
```bash
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py     # 노트북
ros2 run turtlebot3_teleop teleop_keyboard                                  # 다른 터미널
ros2 run nav2_map_server map_saver_cli -f ~/map                             # 다 돌고 나서
```
Nav2:
```bash
ros2 launch turtlebot3_manipulation_navigation2 navigation2.launch.py map_yaml_file:=$HOME/map.yaml
```
RViz에서 2D Pose Estimate로 위치를 찍고, 로봇을 대기 위치·선반 앞·탐색 지점에 차례로 두면서 `tool where`로 좌표를 읽어 `mission.yaml`에 넣는다.
`initial_pose.set`은 로봇을 항상 같은 자리에서 켤 때만 true로 둔다. 아니면 false로 두고 매번 RViz에서 찍는다.

### 8단계. 사람 찾기와 건네기만
```bash
ros2 launch pill_delivery mission.launch.py steps:=search,approach,handover,home order:=0
```

### 9단계. 전체
아래 5절.

## 5. 전체 실행 순서

| 순서 | 어디서 | 명령 |
|---|---|---|
| 1 | 라즈베리파이 | `ros2 launch turtlebot3_manipulation_bringup hardware.launch.py` |
| 2 | Orin | `ros2 launch pill_delivery orin_perception.launch.py` |
| 3 | 노트북 | `ros2 launch turtlebot3_manipulation_navigation2 navigation2.launch.py map_yaml_file:=$HOME/map.yaml` |
| 4 | 노트북 | `ros2 launch pill_delivery mission.launch.py` → "준비 완료"가 뜰 때까지 기다린다. 안 뜨면 무엇을 기다리는지 5초마다 알려준다 |
| 5 | 노트북 | `ros2 run pill_delivery tool order 2` |

- 중단: `ros2 run pill_delivery tool cancel` 또는 미션 터미널에서 Ctrl-C.
- 진행 상태: `ros2 topic echo /mission/state`
  (GO_SHELF → ALIGN → PICK → BACKOFF → SEARCH → APPROACH → HANDOVER → HOME → DONE / FAILED)
- 사람을 못 찾으면 약통을 든 채 대기 위치로 돌아온다. 집기에 실패하면 한 번 더 시도하고, 그래도 안 되면 빈손으로 돌아온다.

## 6. `tool` 명령

```
check                       무엇이 안 들어오는지 점검
where                       지도 위 현재 위치
joints                      관절값, 그리퍼 값, 그리퍼 위치
pose <이름>                  home | look | look_up | look_down | search | handover
move <q1> <q2> <q3> <q4>    관절값으로 이동 (--force: 안전 검사 없이)
xyz <x> <y> <z> [pitch]     그리퍼를 link1 기준 좌표로
grip open|close|<값>
mode idle|aruco|person|both
marker [번호] [초]           마커 위치 계속 출력
person [초]                 사람 위치 계속 출력
point <번호> [거리]          그리퍼를 마커 앞까지 (카메라 위치 확인)
calib_cam <번호> <x> <y> <z>
order <번호> / cancel
```
`tool`은 카메라 TF가 켜져 있어야 마커·사람 좌표를 낸다(미션 launch 또는 `run_mission:=false`).
미션이 돌고 있을 때는 `order`, `cancel`, `where`, `joints`, `check`만 쓴다.

## 7. 문제가 생기면

| 증상 | 볼 곳 |
|---|---|
| "대기 중: /joint_states 가 안 들어온다" | 라즈베리파이 bringup, `ROS_DOMAIN_ID`, 같은 Wi-Fi인지. 노트북에서 `ros2 topic list` |
| "대기 중: /perception/status 가 안 들어온다" | Orin 인식 노드, Orin의 `ROS_DOMAIN_ID` |
| "대기 중: Nav2 navigate_to_pose 액션 서버가 없다" | Nav2 launch, RViz에서 초기 위치를 찍었는지 |
| "TF link5 <- d435_optical 가 없다" | 카메라 TF. 미션 launch를 `camera_tf:=false`로 켜지 않았는지 |
| 마커 좌표계 이름이 다르다는 경고 | Orin launch의 `camera_frame`과 `mission.yaml`의 `camera.frame`을 같게 |
| 선반에서 마커를 못 찾는다 | `shelf` 좌표가 너무 멀거나(마커는 60 cm 안쪽에서 잘 읽힌다) 방향이 틀어짐. 조명 반사. 그 자리에서 `tool pose look` + `tool marker`로 확인 |
| 접근 중에 마커를 놓쳤다 | 마커가 화면 위아래로 벗어남. `arm.poses`의 look_up / look_down 마지막 숫자를 조정 |
| 파지 높이가 허용 범위를 벗어난다 | 선반 높이를 1절 조건에 맞춘다 |
| ○○ 지점에 팔이 닿지 않는다 | `align.standoff_r`를 줄이거나(0.28) 선반 높이를 낮춘다 |
| 그리퍼가 끝까지 닫혔다. 잡힌 것이 없다 | 4단계(카메라 위치), `grasp.bottle_radius` |
| 잡았는데 "빈손"으로 판정 / 빈손인데 "잡았다" | 5단계(`hold_min`) |
| 팔이 목표에 못 미쳤다 | 무언가에 걸렸거나 모터 과부하(LED 깜빡임 → OpenCR 전원을 껐다 켠다) |
| 사람을 못 찾는다 | `tool person`으로 확인. 탐색 지점이 사람에게서 5 m 넘게 떨어져 있지 않은지. `yolo_conf`를 0.4로 |
| 사람에게 접근하지 못했다 | 사람 주변 0.8 m가 지도에서 막힌 곳. `search.standoff`를 늘린다 |
| 이동은 되는데 자꾸 헤맨다 | 배터리 전압, 초기 위치, 지도와 실제의 차이 |

## 8. 이렇게 만들었다

- **MoveIt을 쓰지 않는다.** 4축 팔은 MoveIt의 자세 목표가 자주 실패한다. 관절값을 식으로 직접 풀어 `arm_controller`에 보낸다(`core.py`). 팔은 항상 "회전축에서 바깥으로 수평" 방향으로 접근한다.
- **충돌 검사는 단순하다.** 라이다·상판·바닥을 팔 평면의 사각형으로 두고(`keepout`) 팔의 관절점과 그리퍼가 들어가는지만 본다. 선반·약통·사람은 모른다.
- **카메라 좌표계는 `d435_optical` 하나만 쓴다.** 터틀봇 URDF에 이미 `camera_link`가 있어서 RealSense 드라이버의 TF는 끄고(`publish_tf:=false`), 장착 위치는 설정 파일에서 읽어 노트북이 방송한다.
- **Orin의 시계를 믿지 않는다.** 인식 결과가 도착한 시각만 쓰고, 좌표 변환은 로봇이 멈춘 상태에서 한다. 세 컴퓨터의 시간이 안 맞아도 된다.
- **YOLO는 사람 찾기에만 쓴다.** 약통은 마커가 번호와 위치를 다 알려준다.
- 그리퍼는 물체에 닿아 멈추면 제어기가 "실패"로 답한다(정상). 그래서 결과 대신 닫힌 뒤의 그리퍼 값으로 잡았는지 판단한다.

### 어디까지 확인했나

| 부분 | 상태 |
|---|---|
| 역기구학·정기구학, 충돌 검사, 좌표 계산 (`core.py`) | 시험 통과. URDF 수치로 따로 계산한 값과 대조 |
| 마커 검출·거리 계산 (`vision.py`) | 합성 영상으로 시험 통과 (OpenCV 4.5.5와 5.0 둘 다). 실제 카메라로는 안 해 봄 |
| 미션 순서와 실패 처리 (`mission.py`, `arm.py`) | 기하 계산만 하는 가짜 로봇으로 시험 통과 (무작위 배치 40가지, 실패 상황 5가지) |
| 마커 PDF | 다시 읽어서 30개 모두 검출, 한 변 25.0 mm 확인 |
| ROS 연결 (`robot_io.py`, `mission_node.py`, `tools.py`, `camera_tf.py`) | **실제 ROS에서는 실행해 보지 못함** (만든 환경에 ROS가 없었다). ROS 흉내를 내는 가짜 모듈을 끼워 미션 전체와 `tool` 명령이 끝까지 도는 것, `calib_cam`이 2.8 cm 틀린 카메라 위치를 되찾는 것까지만 확인했다. ROS 함수 이름·메시지 필드를 잘못 쓴 곳은 이 방법으로 안 잡힌다. 처음 켤 때 그런 오류가 나오면 메시지를 그대로 알려줄 것 |
| 인식 노드와 launch (`perception_node.py`, `launch/`) | **실행해 보지 못함.** 문법 검사만. RealSense launch 인자 이름은 드라이버 소스(4.51, 4.54, 최신)에서 확인 |
| 실제 로봇 | 전혀 안 해 봄. 속도·대기 시간·자세 값은 전부 추정에서 시작한 값이다 |

가짜 로봇은 Nav2, 모터 지연, 처짐, 조명, 뎁스 잡음을 흉내 내지 않는다. 시험 통과는 "순서와 계산이 맞다"는 뜻이지 "실물에서 집힌다"는 뜻이 아니다.

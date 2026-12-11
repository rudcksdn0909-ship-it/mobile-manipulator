# Mobile Manipulator — 약통 전달 로봇

TurtleBot3 Waffle Pi + OpenMANIPULATOR-X로 만든 모바일 매니퓰레이터.
**앱에서 약을 고르면 로봇이 선반으로 가서 약통을 집고, 주변을 돌며 가장 가까운 사람을 찾아가 건넨 뒤, 사람이 약통을 빼 가면 알아채고 대기 위치로 돌아온다.**
(2026년 2학기, 산업의료원 관련 프로젝트. 2026-11-26 전 과정 자동 시연 성공)

저장소: https://github.com/rudcksdn0909-ship-it/mobile-manipulator

![시스템 구성](docs/figures/시스템구성.png)

## 구성
| 장치 | 역할 |
|---|---|
| TurtleBot3 Waffle Pi + OpenCR 1.0 | 이동, 모터 제어 (펌웨어 `turtlebot3_manipulation` V230127R1) |
| OpenMANIPULATOR-X | 4축 팔 + 그리퍼 (다이나믹셀 ID 11~15) |
| Raspberry Pi 4 | bringup (ros2_control, LDS-03 라이다) |
| Jetson Orin Nano + RealSense D435i(손목) | 인식(ArUco, YOLOv8), Nav2, 미션 |
| 노트북 | 켜기·끄기 스크립트, RViz, 앱 브리지 |
| 안드로이드 앱 | 약 선택, 진행 상태, 취소, 수동 조종 |

모두 ROS 2 Humble, Ubuntu 22.04, `ROS_DOMAIN_ID=30`.

## 폴더
| 폴더 | 내용 |
|---|---|
| `pill_delivery/` | ROS 2 패키지 (Python). 미션 상태 머신, 역기구학(MoveIt 미사용), 인식 노드, 점검 도구, 가짜 로봇 시험 52개 |
| `scripts/` | 노트북 운영 스크립트: `demo_start.sh`(한 번에 켜기), `demo_stop.sh`, `demo_check.sh`(점검), `opencr_check.sh`, `robot_poweroff.sh` |
| `app/` | 안드로이드 앱 소스(`android/`), 앱 브리지 `app_bridge.py`(폰 HTTP 8080 ↔ ROS), 빌드된 apk |
| `turtlebot3_driver_patch/` | 라즈베리파이 드라이버 수정분 (그리퍼 전류 조절, 바퀴 엔코더 주행거리) |
| `raspberry_pi/` | 라즈베리파이 bringup 실행 스크립트, 손으로 바꾼 설정 기록(LDS-03, DDS, 시계, 펌웨어) |
| `orin/` | 오린에 두는 시연 실행 스크립트(`run_demo.sh`), 장소 설정, Nav2 파라미터, 지도, 사람 인식 모델 |
| `docs/` | 프로젝트 정리, 주차별 진행, 그림, 시연 명령어, 인계 기록, 13주차 발표 자료 |

## 미션 흐름
```
IDLE → GO_SHELF(Nav2) → ALIGN(마커 보며 정렬) → PICK(역기구학 집기) → BACKOFF
     → SEARCH(한 바퀴 돌며 가장 가까운 사람) → APPROACH(사람 앞 0.8 m) → HANDOVER(힘 빼고 기다리기) → HOME → DONE
```
![미션 흐름](docs/figures/미션흐름.png)

## 주요 기능
- **직접 구현한 4축 역기구학**과 금지 영역 충돌 검사 (MoveIt 없음)
- **손목 카메라 보정**: 카메라가 11° 아래로 달린 것을 위치+기울기 최소제곱으로 보정 (높이 오차 약 50 mm → 2 mm)
- **ArUco 마커(20 mm)로 약통 구분과 위치 측정**, 약통별 잡는 높이 설정
- **YOLOv8 사람 인식**(직접 학습, mAP50 0.768)으로 가장 가까운 사람 찾기
- **pulse 건네기**: 드라이버에 그리퍼 전류 조절을 추가해, 힘을 빼고 쥐고 있다가 1초마다 살짝 쥐어 보며 사람이 빼 간 것을 감지
- 실패 처리: Nav2 실패 시 장애물 지도 비우고 재시도, 그리퍼 열림 확인 후 접근, 안 가져가면 든 채 복귀 등

## 사용법

### 1. 저장소 받기
저장소: **https://github.com/rudcksdn0909-ship-it/mobile-manipulator** (비공개)
```bash
git clone git@github.com:rudcksdn0909-ship-it/mobile-manipulator.git      # SSH 키를 등록한 경우
git clone https://github.com/rudcksdn0909-ship-it/mobile-manipulator.git  # 비공개라 로그인(토큰) 필요
```

### 2. 컴퓨터별 설치
세 컴퓨터 모두 Ubuntu 22.04 + ROS 2 Humble, 같은 Wi-Fi, `ROS_DOMAIN_ID=30`. 노트북에서 라즈베리파이·오린으로 **비밀번호 없는 ssh**가 되게 해 둔다(`ssh-copy-id`).

| 컴퓨터 | 할 일 |
|---|---|
| **Raspberry Pi 4** | ① `~/turtlebot3_ws`에 ROBOTIS `turtlebot3_manipulation`(Humble)과 LDS-03 드라이버 `coin_d4_driver` 빌드 ② `turtlebot3_driver_patch/modified/`를 같은 경로에 덮어쓰고 다시 빌드 (`turtlebot3_driver_patch/README.md`) ③ `raspberry_pi/run_bringup.sh` → `~/run_bringup.sh` ④ OpenCR 펌웨어 `turtlebot3_manipulation` (`raspberry_pi/README.md`) |
| **Jetson Orin Nano** | ① `~/turtlebot3_ws`에 `turtlebot3_manipulation`(Nav2·Cartographer 포함) ② RealSense: `sudo apt install ros-humble-librealsense2 ros-humble-realsense2-camera ros-humble-realsense2-camera-msgs` ③ YOLO: `pip3 install ultralytics "numpy<2"` ④ `pill_delivery/` → `~/pill_ws/src/pill_delivery`, `cd ~/pill_ws && colcon build --packages-select pill_delivery` ⑤ `orin/` 안의 `run_demo.sh`, `site/`, `maps/`, `models/` → `~/pill_ws/` 아래 같은 이름으로 |
| **노트북** | ① `pill_delivery/` → `~/pill_ws/src/pill_delivery` 후 빌드 (`tool` 명령용) ② `scripts/*.sh` → `~/pill_ws/` ③ `app/bridge/app_bridge.py` → `~/` ④ 스크립트 맨 위 `PI=`, `ORIN=`의 IP를 지금 네트워크에 맞게 수정 |

### 3. 시연 장소 준비 (장소가 바뀔 때만)
1. 지도 그리기: `docs` 의 SLAM 안내(`pill_delivery/docs/SLAM_지도만들기.md`) → `~/pill_ws/maps/map.yaml`, `map.pgm`
2. 지도를 그리기 시작한 자리를 **원점(대기 위치)** 으로 바닥에 테이프로 표시
3. Nav2를 켠 상태에서 로봇을 각 자리에 두고 오린에서 위치 기록 → `~/pill_ws/site/site.yaml`
   ```bash
   ros2 run pill_delivery tool set shelf     # 선반 앞 (마커가 정면 35~40 cm)
   ros2 run pill_delivery tool set search    # 사람 찾을 지점 (여러 번 = 여러 곳)
   ros2 run pill_delivery tool set home      # 대기 위치
   ```
4. 약통에 ArUco 마커(DICT_4X4_50, 20 mm, 평평한 카드)를 붙이고, 약통별 잡는 높이를 `config/mission.yaml`의 `grasp.z_offset_by_marker`에 (지금: 0번 0.110, 1번 0.095)

### 4. 시연 (노트북에서)
```bash
~/pill_ws/demo_check.sh          # 켜기 전 점검 (아무것도 안 움직임): IP, ssh, 남은 프로그램, 원점 정렬 등
~/pill_ws/demo_start.sh          # 라즈베리파이 bringup + 오린 시연 → "준비 완료"까지 1~3분 (팔이 움직인다)
```
주문 — 앱에서 약 버튼, 또는:
```bash
ssh <오린> 'source /opt/ros/humble/setup.bash; source ~/pill_ws/install/setup.bash; ROS_DOMAIN_ID=30 ros2 run pill_delivery tool order 0'   # 0 = 검은색 약, 1 = 노란색 약
```
- 로봇: 선반 → 정렬 → 집기 → 물러나기 → 한 바퀴 돌며 사람 찾기 → 사람 앞 0.8 m → 팔 내밀기
- 사람은 제자리에서 기다렸다가 **내민 약통을 손으로 빼 간다** → 로봇이 감지하고 그리퍼를 열고 원점으로 돌아온다
- 멈추기: 앱의 취소, 또는 `... ros2 run pill_delivery tool cancel`
- 진행 보기: `ssh <오린> 'tail -f ~/demo.log' | grep --line-buffered pill_mission`

끄기:
```bash
~/pill_ws/demo_stop.sh all       # 오린 시연 + 라즈베리파이 bringup (팔 힘이 빠지니 받친다)
~/pill_ws/robot_poweroff.sh      # 전부 끄고 오린·라즈베리파이 셧다운 (비밀번호 두 번)
```
**로봇은 켤 때마다 원점에 원래 방향으로 놓는다** (켜질 때 그 자리를 원점으로 믿는다). 손으로 하나씩 켜는 방법·오류 대처는 `docs/demo_commands.txt`.

### 5. 앱으로 주문하기
```bash
source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; source ~/pill_ws/install/setup.bash; export ROS_DOMAIN_ID=30
python3 -u ~/app_bridge.py       # "앱 연결 대기: 포트 8080"
```
폰(같은 Wi-Fi)에 `app/PillRobot-debug.apk` 설치 → IP 칸에 노트북 주소(`hostname -I`) → 상태 IDLE이면 약 버튼. 와이파이가 바뀌면 브리지를 다시 켠다. 자세한 내용: `app/README.md`.

### 6. 자주 쓰는 `tool` 명령
| 명령 | 하는 일 |
|---|---|
| `tool check` | 준비 안 된 것 알려 주기 |
| `tool where` | 지도 위 로봇 위치 |
| `tool joints` | 팔 관절값·그리퍼 값 |
| `tool pose home` / `grip open` | 팔 접기 / 그리퍼 열기 (움직인다) |
| `tool marker` / `tool person` | 마커·사람 인식 결과 보기 |
| `tool order N` / `cancel` / `release` | 주문 / 취소 / 건네기 중 강제로 놓기 |
| `tool set shelf\|search\|home` | 장소 좌표 기록 |
(모두 `ros2 run pill_delivery tool ...`, 전체 목록은 `pill_delivery/README.md` 6장)

### 7. 문제가 생기면
| 증상 | 할 일 |
|---|---|
| "현재 관절값을 모른다", bringup `process has died` | 배터리 확인 → `demo_stop.sh all` → 원점에 놓고 `demo_start.sh` |
| bringup `Not connected manipulator` | `scripts/opencr_check.sh`로 팔 연결 확인 → 팔 케이블 재장착 → OpenCR 리셋 |
| 엉뚱한 곳으로 감 / 경로 실패 | 원점 정렬 확인(RViz에서 라이다 점이 벽에 겹치는지), 로봇 주변 비우기 |
| 앱이 "미션 노드가 꺼져 있다" | 앱 브리지 다시 켜기 (와이파이·IP가 바뀐 경우) |
| 접속 안 됨 | 같은 Wi-Fi인지, 스크립트의 IP가 맞는지 |

### 8. 빌드·시험
```bash
cd ~/pill_ws && colcon build --packages-select pill_delivery    # --symlink-install 아님: 코드·설정을 고치면 다시 빌드
cd ~/pill_ws/src/pill_delivery && python3 -m pytest test -q     # 52 passed (가짜 로봇으로 미션 전체 시험)
```
자세한 설계·설정 설명: `pill_delivery/README.md`, 날짜별 기록: `pill_delivery/HANDOFF.md`, 프로젝트 정리: `docs/project_summary.md`.

## 알려진 한계
- 라즈베리파이 `ros2_control_node`가 가끔 종료됨("There is no status packet!" 뒤 stack smashing). 다시 켜서 대처
- 정렬·물러나기·제자리 회전은 라이다를 보지 않음, 로봇을 원점에 정확히 놓아야 함
- "가장 가까운 사람"에게 감(특정인 식별 없음)
- 자세한 내용: `docs/project_summary.md` 9장

## 이 저장소에 없는 것

- YOLO 학습 노트북(Colab)과 학습 데이터 — 학습 결과 모델(`orin/models/best.pt`)만 있음
- 오린 파일 일부는 기록으로 재구성한 것 — `orin/README.md` 참고

# 인계 메모 (2026-11-23, 최신 내용은 11·12·13절)

다음 작업자(사람 또는 다른 Claude 세션)가 이어 받을 수 있게 오늘 바꾼 것과 현재 상황을 정리했다.
README.md의 단계 번호를 그대로 쓴다.

## 1. 한 줄 요약

**README 6단계(집기만, Nav2 없이)가 실물에서 동작한다.** 마지막 설정으로 4번 연속 성공했다
(같은 자리 2번(그중 1번은 촬영용) + 약통 위치를 바꾼 시험 2번). 6단계 통과 기준(좌우·높이를 바꿔 5번 중 4번)은
위치를 바꾼 시험 2/2까지 했고, **높이를 바꾼 시험은 아직 안 했다.**

## 2. 접속과 실행 환경

| 컴퓨터 | 접속 | 도는 것 |
|---|---|---|
| 라즈베리파이 | `ssh turtlebot@10.213.233.84` | `turtlebot3_manipulation_bringup hardware.launch.py` |
| Jetson Orin | `ssh chae@10.213.233.102` | `ros2 launch pill_delivery orin_perception.launch.py marker_size:=0.020` |
| 노트북 | (이 폴더) | `mission.launch.py`, `tool` |

- 모두 `ROS_DOMAIN_ID=30`.
- **팔이나 바퀴가 움직이는 명령은 실행 전에 사용자에게 먼저 묻는다** (사용자 규칙). 그리퍼만 여닫는 것은 허락받고 해 왔다.
- 사용자가 한/영 전환 없이 한글을 영문 자판으로 치는 일이 잦다(예: `tlfgodgo` = 실행해). 움직임 허락을 이것으로 해석하면
  Claude Code 자동 권한 검사가 거부할 수 있으니 애매하면 한글로 다시 확인받는다.

## 3. 오늘 바꾼 것

### 3.1 실물에서 알아낸 사실
1. **마커는 20 mm로 인쇄돼 있다** (README의 25 mm가 아님). Orin 인식은 `marker_size:=0.020`으로 켠다.
   마커를 둥근 약통에 그대로 붙이면 휘어서 검출이 거의 안 된다 → 두꺼운 종이 카드로 평평하게 붙였다.
2. **그리퍼 방향이 반대로 달려 있다.** 제어기에 0.019(코드의 '열기')를 보내면 닫히고, -0.010을 보내면 벌어진다.
   이것 때문에 처음 집기 시도들이 닫힌 그리퍼로 약통을 밀었다.
3. **카메라가 그리퍼보다 약 11° 아래를 본다.** 위치(xyz)만 고치는 `tool calib_cam`으로는 못 맞춘다.
4. 노트북 빌드는 `--symlink-install`이 아니다. **config나 코드를 고치면 `colcon build --packages-select pill_delivery`를
   다시 하고 launch를 다시 켜야 한다.** 실제로 쓰이는 값은 `install/.../config/mission.yaml`.
5. 팔이 낮은 높이(마커 바닥 18 cm)에서는 파지점이 팔 축에서 **0.23 m보다 가까우면** 손목이 라이다 금지 영역에 걸린다.

### 3.2 코드 변경
| 파일 | 내용 |
|---|---|
| `pill_delivery/core.py` | `gripper_to_hw()`, `gripper_from_hw()` 추가. 코드 안의 그리퍼 값은 계속 "클수록 벌어짐"이고, `invert`면 제어기와 주고받을 때만 `(MIN+MAX) - 값`으로 뒤집는다 |
| `pill_delivery/robot_io.py` | `gripper()`가 보내는 값과 `gripper_pos()`가 돌려주는 값이 위 함수를 거친다. `self.grip_invert` = `gripper.invert` |
| `pill_delivery/mission.py` | `pick()`: 열기 명령 뒤 `gripper_pos >= open_min(0.012)`이 될 때까지 최대 `open_timeout(4초)` 기다리고, 안 되면 팔을 뻗지 않고 "그리퍼가 열리지 않았다 (값 …)"로 실패. 헬퍼 `_wait_gripper_open()` |
| `test/sim.py` | 가짜 로봇에 `grip_stuck`(여는 명령 무시) 추가 |
| `test/test_mission.py` | `test_gripper_not_opening_stops_before_reaching` 추가 (고치기 전 코드에서는 실패함을 확인) |
| `test/test_core.py` | `test_gripper_invert_mapping` 추가 |

### 3.3 설정 변경 (`config/mission.yaml`)
| 값 | 이전 | 지금 | 근거 |
|---|---|---|---|
| `camera.xyz` | [0.070, 0.0325, 0.050] | **[0.0860, 0.0301, 0.0396]** | 마커 3위치 × 손목 2자세 최소제곱(x, z, pitch). y는 처음 0.0151로 풀었으나 집기에서 약통이 그리퍼 왼쪽 손가락에 걸려 +0.015 |
| `camera.rpy` | [0, 0, 0] | **[0, 0.1907, 0]** | pitch 10.9° (아래가 +) |
| `grasp.bottle_radius` | 0.020 | **0.025** | 약통 지름 5 cm |
| `grasp.z_offset` | 0.0 | **0.035** | 선반 윗면 15 cm. 그리퍼 아래쪽이 처짐 2 cm 감안해 선반보다 1 cm 이상 위 |
| `grasp.pre_dist` | 0.07 | 0.07 (그대로) | 손가락 끝이 카드 앞 약 24 mm에서 멈춤 |
| `grasp.retries` | 1 | **0** | 사용자 요청 |
| `gripper.invert` | (없음) | **true** | 3.1의 2 |
| `gripper.hold_min` | -0.007 | **0.003** | 실측: 빈손 닫힘 -0.0065, 5 cm 약통 0.0126 의 중간 |
| `gripper.open_min` / `open_timeout` | (없음) | **0.012 / 4.0** | 3.2의 mission.py |

## 4. 현재 상태 (인계 시점)
- 노트북: 미션·카메라 TF 노드 모두 꺼져 있다. 빌드는 최신(install = src).
- 팔: home 자세, 그리퍼 열림(0.019). 약통은 사용자가 들고 있다.
- 로봇: 마지막 집기 뒤 선반에서 20 cm 후진한 자리.
- 라즈베리파이: 중복 bringup(01:45에 켠 PID 1155와 그 자식 1160, 1164)은 **정리했다**. 남은 bringup은 PID 1627 하나이고
  `/scan` 10 Hz, `/joint_states` 정상, `robot_state_publisher`·`lidar_node` 각 1개.
- 라즈베리파이 시계: **고쳤다.** `ros-direct.conf`를 `NTP=0.kr.pool.ntp.org 1.kr.pool.ntp.org time.google.com`으로 바꿈
  (원본 `~/ros-direct.conf.bak`). 같은 NTP 서버 기준 세 대 모두 ±0.03 s 안 → 서로 0.1 s 안.
- 라즈베리파이 bringup: 시계를 맞추느라 껐다가 **백그라운드로 다시 켰다** (launch PID 3348, 로그 `~/bringup_1123_1535.log`).
  끌 때는 `kill -INT 3348`. bringup을 끄면 OpenCR가 팔·바퀴 토크를 끈다(`opencr.cpp` 46행) → 팔을 받치고 끌 것.
- 팔: 토크가 꺼진 사이 내려앉아 지금 `[0.002, -1.045, 1.104, 0.012]`, 그리퍼 0.009(반쯤). home으로 되돌리지 않았다.

## 5. 시험 상태
- `python3 -m pytest test -q`: **34 passed** (ROS 환경). ROS 없이 돌리면 31 passed, 1 skipped(`test_robot_io.py`).
- `test_mission.make_cfg()`는 현장 설정을 읽은 뒤 `SIM_VALUES`(카메라 수평, bottle_radius 0.02, z_offset 0,
  retries 1, invert false, hold_min -0.007)로 가짜 로봇과 맞물리는 값만 덮어쓴다. `make_cfg(gripper={...})`처럼 더 덮어쓸 수 있다.
- 그리퍼 방향 시험: `test_reversed_gripper_with_invert_picks`, `test_reversed_gripper_without_invert_fails_like_real_robot`
  (반대로 달린 가짜 그리퍼), `test_robot_io.py`(robot_io가 명령·읽은 값을 실제로 뒤집는지).

## 6. 남은 일
1. (완료) 라즈베리파이 시계 — 4절 참고.
2. 6단계 마무리: 약통 **높이**를 바꾼 시험 포함해 5번 중 4번 (지금 위치 변경 2/2).
3. 카메라 y(0.0301)는 집기 결과로 맞춘 값이다. 계속 한쪽 손가락이 먼저 닿으면 그쪽으로 몇 mm 더 고친다.
4. 마커 높이가 줄자 값(카드 중심 19.5 cm)보다 약 1.8 cm 낮게(17.7 cm) 읽힌다. `z_offset`은 읽힌 값 기준이라
   집기는 되지만, 원인은 확인 못 했다.
5. 7단계(지도, Nav2) → 8단계.

## 7. 작업할 때 주의
- 노드를 끌 때 `pkill -f "...mission..."`을 쓰지 말 것. 패턴이 자기 셸 명령줄과도 맞아서 명령이 중간에 끊긴다. PID로 끈다.
- `mission.launch.py`는 `camera_tf`도 같이 띄운다. 별도로 `run_mission:=false` launch를 켜 두었으면 먼저 끈다(중복 TF).
- RealSense 원본 영상 토픽을 구독할 때는 QoS를 `qos_profile_sensor_data`로 해야 받아진다.
- 라즈베리파이 시계는 2026-11-23 15:35에 맞췄다. 그 전 로그(제어기 로그 등)는 약 36,069초 늦게 찍혀 있다.
- 집기 진단에는 `/joint_states`의 `gripper_left_joint`를 미션과 함께 기록하는 게 가장 확실했다
  (닫는 동안 한 번도 느려지지 않으면 손가락 사이에 아무것도 없었던 것).

## 8. 7단계(지도 만들기) 진행 상황 — 2026-11-23 16:29 중단
- 사전 점검은 통과했다(시계 차이 0.13 s 안, bringup 1개, /scan 10 Hz, /odom, TF, 팔 home, Orin 인식 launch는 끔).
- Orin에서 Cartographer를 켜고(`~/carto.log`, `start_rviz:=false`) 사용자가 teleop으로 돌던 중 **로봇 배터리가 다 돼서 꺼졌다.**
  Cartographer는 정상이었다(ERROR 0, 라이다 점 버림 약 0.1%, 끝날 무렵 odom이 끊겨 "Queue waiting for data: (0, odom)").
- 정리: 30초 감시 중지, Orin Cartographer 종료(PID로), 라즈베리파이는 종료 중(ssh 닫힘). **지도는 저장하지 않았다** → 처음부터 다시 그린다.
- Orin 인식 launch는 꺼 둔 상태. 카메라 선은 뽑혀 있을 수 있다.
- 4~6시 무렵 `ros2_control_node`가 "no status packet" 연속 후 stack smashing으로 한 번 죽은 적이 있다(배터리 전압 저하가 원인이었을 수 있음).

### 재개 순서 (충전 후)
1. 로봇 충전 → 배터리로 켜기. 라즈베리파이 터미널에서 `ros2 launch turtlebot3_manipulation_bringup hardware.launch.py`
   (사용자 터미널에서 켜는 게 원칙. 백그라운드로 켤 때는 PID를 `~/bringup.pid`에 적는다).
2. 1번 사전 점검 다시: 시계, bringup 1개(`pgrep -xc ros2_control_no` = 1), /scan, /odom, TF odom→base_footprint, 팔 home.
3. 로봇을 대기 위치·방향에 놓고(지도 원점), 케이블 없는지 확인.
4. Orin: `source /opt/ros/humble/setup.bash; source ~/turtlebot3_ws/install/setup.bash; export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi`
   `setsid nohup ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false > ~/carto.log 2>&1 &` (PID → `~/carto.pid`)
5. 노트북에서 사용자가 RViz(`.../rviz/cartographer.rviz`)와 `teleop_keyboard` 실행, 운전. 30초 감시 스크립트: 스크래치패드의 `carto_watch.sh`(없으면 다시 작성).
6. "다 돌았다" → 노트북에서 `ros2 run nav2_map_server map_saver_cli -f ~/map` → map.yaml(resolution, origin)·map.pgm 확인 → Orin 홈에도 복사.

## 9. 지도·Nav2 진행 (다른 세션에서 진행, 2026-11-23 17시대) — 파일로 확인한 내용
- 지도 저장됨: `~/map.yaml`, `~/map.pgm` (17:17). 4.55 × 7.10 m(91 × 142칸, 0.05 m/칸), origin (−1.58, −2.25).
  벽이 한 겹으로 그려지고 휜 곳 없음. 위쪽 통로 끝은 닫히지 않음(끝까지 주행 안 함). Orin 홈에 복사됐는지는 확인 못 함(Orin 꺼져 있었음).
- `config/mission.yaml`의 `shelf`가 `{x: 0.52, y: -0.78, yaw: -1.47}`로 바뀜(17:36). 선반 앞면까지 약 0.45 m로 기준(35~45 cm) 안.
  **단, 빌드가 안 돼 install에는 아직 예전 값 `{x: 1.5, y: 0.0}`** → 미션 전에 `colcon build --packages-select pill_delivery` 필요.
- `home`/`initial_pose`는 (0, 0, 0) = 지도 원점(출발 자리). `search.points`는 아직 기본값 → 등록 필요.
- 13주차 발표 자료: `docs/TURTLEBOT3_MANIPULATOR-X_13주차.pptx`(+pdf), USB `산업의료원/`에도 저장. 생성 스크립트는 스크래치패드 `ppt/build13.py`.
- 사용자는 Nav2를 Orin에서 돌리길 원함. Orin에 `ros-humble-navigation2`·`nav2-bringup`이 있는지 아직 확인 못 함.

## 10. 나중에 할 일: 건네기를 "약하게 쥐고, 사람이 빼 가면 놓기"로 바꾸기 (2026-11-24 사용자 제안, 보류)
- 지금: 건네는 자세에서 5초 뒤 무조건 그리퍼를 연다 → 사람이 안 잡고 있으면 떨어뜨림.
- 제안: 이동 중엔 세게 쥐고, 건네는 자세에서 약통 접촉값(0.0126)보다 조금 더 닫힌 값(0.008~0.010)을 명령해 약하게 쥔다.
  사람이 빼면 손가락이 더 닫혀 그리퍼 값이 떨어짐(예: 0.004 미만) → "가져감"으로 보고 열고 복귀. 제한 시간(예: 15 s) 넘으면 다시 세게 쥐고 들고 복귀.
- 필요한 것: 그리퍼만 움직이는 시험으로 `hold_light`(약하게 쥐는 값)·`taken_below`(가져감 기준) 실측,
  `mission.py`의 `handover()`와 `mission.yaml`의 `handover` 항목 수정, 가짜 로봇 시험(가져감 / 아무도 안 가져감).

## 11. Orin 한 곳으로 정리 (2026-11-24)
라즈베리파이는 bringup만, 나머지(카메라·인식·Nav2·미션)는 전부 Orin에서 돈다. 노트북과 폰 앱은 `/order`만 보낸다.
README의 "노트북에서 실행" 설명은 예전 구성이다.

```
~/pill_ws/src/pill_delivery   패키지 (고치면 colcon build --packages-select pill_delivery, --symlink-install 아님)
~/pill_ws/maps/               map.yaml, map.pgm
~/pill_ws/models/             best.pt (0 child, 1 man, 2 woman), yolov8n.pt
~/pill_ws/site/site.yaml      장소 값(initial_pose, home, shelf, search). 고쳐도 빌드 불필요, 미션만 다시 켠다
~/pill_ws/site/nav2_params.yaml   Nav2 파라미터 복사본. goal tolerance만 줄임([pill] 표시 3곳)
~/pill_ws/run_demo.sh         점검(/joint_states, 시계 차이 0.5초, 중복 노드, 빌드 여부) 후 demo.launch.py 실행
```
- 실행: Orin에서 `~/pill_ws/run_demo.sh` (앱 연결은 `app:=true`). 요청: 노트북에서 `ros2 run pill_delivery tool order <번호>`.
- 장소 기록: Nav2가 켜진 상태에서 로봇을 그 자리에 두고 Orin에서 `ros2 run pill_delivery tool set home|shelf|search`
  (`set search`는 지점 추가, `set search clear`는 비우기). `measured: false`인 자리는 미션 시작 때 경고가 나온다.
  패키지 `mission.yaml`의 좌표는 자리 표시용이다(예전 지도의 shelf 0.52, -0.78, -1.47은 지웠다).
- 인식 노드 `person_class`(launch 인자): 사람으로 볼 클래스 번호, 쉼표로 여러 개. demo는 `0,1,2`.
  best.pt는 Orin GPU에서 416 기준 약 29 ms/장.
- `search.spin_w` 0.35 → 0.25. `search.points`는 비어 있어도 된다(제자리 한 바퀴만).
- 건네기(10절의 제안을 구현): `handover.mode` soft(기본) / button / timer. soft는 집은 직후 그리퍼 값에서
  `soft_squeeze`(0.0008)만큼만 닫는 목표로 약하게 잡고, 값이 `집은 값 - soft_squeeze/2`보다 닫히면(0.3초 연속) 가져간 것으로 본다.
  `/handover/release`(std_msgs/Empty, `tool release`)로도 연다. `timeout`(30초) 넘으면 꽉 잡고 실패, 든 채 복귀.
  기다리는 동안 `/mission/state`는 `HANDOVER_WAIT`. **실물에서는 아직 안 해 봤다.** 맞추기: `tool softgrip <값> [벌림]`.
  목표만 바꿔서 힘이 안 빠지면 `handover.soft_reopen`(기본 0 = 끔)에 벌림 값을 준다.
- app_bridge.py, PROJECT_HANDOFF.md, APP_HANDOFF.md는 Orin에 없었다. app_bridge를 넣으면 `setup.py`의 console_scripts에
  `app_bridge = pill_delivery.app_bridge:main`을 추가하고 다시 빌드한다(demo.launch.py는 `app:=true`일 때 그 실행 파일을 찾는다).
- 시험: `python3 -m pytest test -q` 41 passed. 로봇 없이 확인한 것: 가짜 카메라로 인식 노드(best.pt, GPU), demo.launch.py 기동,
  run_demo.sh의 차단 동작. 로봇을 켠 상태의 전체 실행은 아직 안 했다.

## 12. 새 지도와 장소 좌표, 가장 가까운 사람에게 건네기 (2026-11-24 저녁)
로봇 없이 한 작업이다(팔·바퀴는 움직이지 않았다). 실물 시험은 아직이다.

- 지도 교체: `~/pill_ws/maps/map.yaml`, `map.pgm` (212 × 210칸, 0.05 m/칸, origin (−2.84, −7.75)). 9절의 예전 지도 좌표는 모두 무효.
- `~/pill_ws/site/site.yaml` (노트북에서 Nav2를 켜고 `tool where`로 읽은 값):

  | 항목 | 값 |
  |---|---|
  | initial_pose | set true, (0, 0, 0) |
  | home | (0.00, 0.00, 0.00) |
  | shelf | (0.11, −1.51, −1.59), measured: true |
  | search.here_first | false (선반 앞에서 돌지 않는다) |
  | search.points | [(2.39, −0.16, −1.19)] 한 곳 |

- 지도 대조(픽셀 기준): 세 자리 모두 지도 안의 빈 칸이고 서로 30 cm 여유로 이어져 있다. 가장 가까운 장애물까지
  shelf 0.58 m, search 0.55 m, **원점(home) 0.27 m** (오른쪽 y ≈ −0.27의 막대 모양 장애물, 뒤쪽 벽은 약 0.35 m).
  원점은 30 cm 기준에 못 미친다. 로봇 반지름 0.22 m라 여유 약 5 cm → 복귀(home)가 느리거나 실패하면 `home`만 +x 쪽으로 20~30 cm 옮긴다
  (`initial_pose`는 그대로 둔다). shelf 자리 정면 약 0.5 m에 선반으로 보이는 장애물이 있다.
- 지도의 오른쪽·아래쪽은 벽이 없고 라이다 거리 한계로 둥글게 끝난다 → search 지점 근처에서 AMCL이 기댈 벽이 적다.
- best.pt는 사용자가 실물로 확인했다. 기본 모델, `person_class` 0,1,2 그대로. app_bridge는 아직 없다(`app:=true` 쓰지 않는다).
- **가장 가까운 사람에게 건네기** (사용자 요청):
  - `perception_node.py`: `/person/point`가 "신뢰도 가장 높은 사람"에서 **"거리가 재지는 사람 중 가장 가까운 사람"**으로 바뀜.
  - `mission.py` `_spin_for_person()`: 처음 보인 사람에서 멈추지 않고 **한 바퀴를 끝까지 돈다**(0.25 rad/s, 약 27초). 도는 동안 보인 사람을
    지도 좌표로 모으고(0.7 m 안이면 같은 사람), 가까운 순서로 그쪽으로 돌아 멈춰서 다시 확인한다. 확인된 첫 사람에게 간다.
  - `test/sim.py`: 사람 여러 명 지원. `test_mission.py`: `test_nearest_of_several_people_gets_the_bottle` 추가.
  - 한계: 탐색 지점에서 5 m 안(person_max_range)에 보이는 사람만 대상이다. 구경하는 사람이 더 가까우면 그 사람에게 간다.
- 확인한 것: 설정 검사 통과(경고 없음), `python3 -m pytest test -q` **42 passed**, 빌드 후 install = src,
  `run_demo.sh`를 로봇 없이 켜면 "/joint_states 가 안 들어온다"에서 멈춘다. run_demo.sh/demo.launch.py 기본값은
  `maps/map.yaml`, `site/site.yaml`, `site/nav2_params.yaml`, `models/best.pt`.
- 주의: 미션은 **켤 때마다 초기 위치 (0, 0, 0)을 AMCL에 보낸다.** 단계별 시험에서 run_demo.sh를 다시 켤 때는 로봇을 원점에
  원래 방향으로 되돌려 놓은 뒤 켠다(선반 앞에 둔 채 켜면 위치가 틀어진다).
- 단계별 시험 형식: `~/pill_ws/run_demo.sh steps:=go_shelf,align` 처럼 켜고 "준비 완료"가 나오면 `ros2 run pill_delivery tool order <번호>`.
  `search,approach,handover,home`만 돌릴 때는 먼저 `tool grip close`로 약통을 쥐여 둔다(soft 건네기는 그때의 그리퍼 값을 기준으로 삼는다).
- `handover.soft_squeeze`를 바꿀 때는 site.yaml 끝에 `handover: {soft_squeeze: 값}`을 적으면 빌드 없이 반영된다.

## 13. 2026-11-26: 약통별 z_offset, 힘 빼고 건네기(pulse), 지도 없이 시험(no_nav)

- 바꾸기 전 노트북 패키지 백업: `~/backup/pill_delivery_20261126_before_handoff/` (pill_ws 안에 두면 colcon이 같은 패키지 두 개로 보고 빌드가 멈춘다)
- `grasp.z_offset_by_marker: {0: 0.110, 1: 0.095}` (뚜껑 쪽 잡기). launch 인자 `z_offset:=`는 시험용으로 모든 마커를 덮어쓴다.
- 라즈베리파이 드라이버(turtlebot3_manipulation_hardware) 수정: 그리퍼 전류 상한을 `gripper_left_joint/effort` 명령으로 바꿀 수 있고(0~80, 기본 80),
  실제 전류가 `/joint_states` effort로 나온다. 컨트롤러 `gripper_current_controller`
  (`/gripper_current_controller/commands`, Float64MultiArray). 원본은 라즈베리파이·노트북 모두 `*.orig`.
  bringup은 라즈베리파이 `~/run_bringup.sh`를 nohup으로, PID는 `~/bringup.pid`, 로그 `~/bringup.log`.
- `handover.mode: pulse`: 팔을 내민 뒤 전류 0으로 두고 1초마다 0.3초 10으로 쥐어 본다. 그리퍼 값이 hold_min(0.003) 아래로 0.2초 → 가져감 → 80 복귀, 열기, 팔 접기.
  60초 안에 안 가져가면 80으로 다시 쥐고 실패(약통 든 채 복귀). 전류 조절이 없는 드라이버면 예전 open 방식.
- 실물 시험(전류만, 팔 정지): 전류 1과 0에서 약통을 빼자 0.0026 / 0.0021로 닫혀 감지됨. 미션 안에서의 실물 시험은 아직.
- 2026-11-26 실물: no_nav로 align,pick,backoff,search,approach,handover 전체 성공 (사람 0.80 m 앞, 4.7초 만에 가져감 감지 후 열기). 이 방식 채택.
- 시험용 tool: `tool soft <전류>`, `tool pulse [약] [강] [주기] [강시간] [초]`. 감지하면 그리퍼를 연다.
- `no_nav:=true` (launch 인자): 지도/Nav2 없이 시험. search는 제자리 한 바퀴(사람 좌표는 odom 기준), approach는 사람을 보며 직진(최고 0.08 m/s, standoff 0.8 m에서 정지, 장애물 회피 없음). go_shelf와 home은 쓸 수 없다.
- **통합 (2026-11-26 오후)**: Orin에서 고친 것(11·12절: site.yaml, demo.launch.py/run_demo.sh, 가장 가까운 사람, soft/button/timer 건네기,
  /handover/release, tool set/softgrip/release)과 노트북에서 고친 것(이 절)을 합쳤다. Orin 버전을 바탕으로 노트북 변경을 얹었다.
  - handover.mode 기본은 **pulse**. soft/button/timer도 그대로 쓸 수 있다. pulse 중에도 /handover/release를 받으면 연다.
    드라이버에 전류 조절이 없으면 pulse 대신 soft로 한다. pulse 시간 초과는 handover.pulse.timeout(60초).
  - no_nav는 Orin의 '한 바퀴 다 돌고 가장 가까운 사람' 탐색을 그대로 쓰고 좌표계만 odom으로 바꾼다.
  - 시험 49개 통과. 바꾸기 전 Orin 패키지: Orin ~/backup/pill_delivery_orin_20261126.tar.gz,
    노트북 패키지: 노트북 ~/backup/pill_delivery_laptop_20261126.tar.gz
- **첫 전체 시연 (2026-11-26 15:20, Orin run_demo)**: go_shelf → align → pick(뚜껑, 3 cm 들기) 성공. 그 뒤 backoff 20 cm로는 정렬로 다가간 거리(~0.4 m)를
  다 못 돌아가 로봇이 선반 inflation 안 → Nav2 경로 계획 실패(탐색 지점, home 모두). 수정: backoff가 go_shelf 도착 자리보다
  `grasp.backoff_extra`(0.10 m) 더 뒤까지 물러난다(최대 `backoff_max` 0.8). 탐색 지점에 하나도 못 가면 지금 자리에서 한 바퀴 돈다. 시험 51개.
- 노트북 `~/pill_ws/demo_start.sh` / `demo_stop.sh`: 노트북에서 라즈베리파이 bringup과 Orin run_demo.sh를 켜고(nohup, PID 기록) 준비 완료까지 기다린다.
  끄기는 프로세스 그룹 단위.
- **전체 시연 첫 성공 (2026-11-26 15:50, Orin run_demo + 노트북 demo_start.sh)**: 0번 약통. go_shelf → align(0.306 m) → pick(0.0079, 3 cm 들기)
  → backoff 0.59 m → 탐색 지점 이동 → 한 바퀴(사람 4명, 가장 가까운 1.01 m) → approach(0.94 m) → pulse 건네기(14.8초 만에 가져감) → home → 성공.
  - 앞선 실패 원인: 로봇을 원점에 정확히 놓지 않아 초기 위치가 틀어짐 + 남은 장애물 표시. goto 실패 시 costmap 비우고 한 번 재시도 추가.
  - 와이파이가 불안정하면 `tool order`가 한 번에 안 들어갈 수 있다: `/mission/state`가 IDLE 그대로면 다시 보낸다.
- **open_loop: false** (라즈베리파이 hardware_controller_manager.yaml, 백업 `.before_openloop_20261126`): 명령 속도 대신 바퀴 엔코더로 odom.
  이 설정으로 17:20 전체 시연 성공(0번, 사람 0.90 m, 4.6초 만에 가져감, 복귀).
- **주의: 라즈베리파이 ros2_control_node가 가끔 죽는다** ("There is no status packet!" → "stack smashing detected", exit -11).
  11-23(open_loop true), 11-26 16:00·17:13(open_loop false, 켠 뒤 3~5분). 죽으면 /joint_states가 끊겨 미션이 "현재 관절값을 모른다"로 실패.
  원인 미확정(OpenCR 통신 응답 없음 뒤 드라이버 메모리 오류). 대처: demo_stop.sh all → demo_start.sh 로 다시 켠다.
- 노트북에서 보낸 `tool order`가 와이파이로 자주 유실됐다. Orin에서 보내면 확실하다:
  `ssh chae@10.213.233.102 'source /opt/ros/humble/setup.bash; source ~/pill_ws/install/setup.bash; ROS_DOMAIN_ID=30 ros2 run pill_delivery tool order 0'`
- 노트북이 학교 와이파이(WHKNU)에 자동으로 붙어 로봇망(chanwoo 핫스팟)에서 빠지는 일이 있었다.
- 2026-12-01: 사람 앞 0.8 m 도착 뒤 YOLO(best.pt)가 사람을 못 봐 "도착했지만 사람이 보이지 않는다"로 실패(가까워서 몸이 다 안 보임 추정).
  `search.face_on_arrival: false` 추가(기본): Nav2가 사람 쪽을 보고 서므로 도착 뒤 다시 보지 않고 바로 건네기. true면 예전 동작. 시험 52개.
- **2026-12-01 "Not connected manipulator" (11-16과 글자는 같지만 원인 다름)**: OpenCR에서 팔 연결 0, 바퀴 1, 전압 12.2 V.
  펌웨어 재설치(V230127R1, md5 일치)로도 안 됨 → 켤 때 팔 모터 LED가 11번만 깜빡 → 11→12번 케이블 재장착 후 팔 연결 1로 해결.
  (선반으로 가다 벽에 부딪힌 뒤 생김.) 점검: 노트북 `~/pill_ws/opencr_check.sh` (읽기 전용, bringup 꺼진 상태에서).
  OpenCR은 켜질 때 한 번만 팔을 찾는다 → 케이블 바꾸면 리셋. 이 펌웨어는 USB로 모터 개별 ping을 중계하지 않는다.

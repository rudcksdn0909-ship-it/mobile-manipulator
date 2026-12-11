# 인계 문서 2: 13주차 발표 자료 수정 + 약 선택 앱

- 작성일: 2026-11-23 밤 (KST)
- 대상: 이 작업을 이어받는 AI 또는 사람
- 범위: 2026-11-23 21:25 ~ 23:10에 윈도우 PC에서 한 작업. 로봇 쪽 전체 내용은 같은 폴더의 `PROJECT_HANDOFF.md`가 기준이다. **먼저 그 문서를 읽는다.**

## 0. 읽는 방법

1. 이 문서는 `PROJECT_HANDOFF.md`를 대체하지 않는다. 그 뒤에 이어지는 내용이다.
2. "확인 안 됨"으로 적힌 것은 추측하지 말고 사용자에게 묻는다.
3. 사용자와 소통하는 방식(반말, 짧게, 선택지 하나로, 팔·바퀴가 움직이는 명령은 먼저 묻기, 영문 자판으로 친 한글 해독)은 `PROJECT_HANDOFF.md` 1절을 그대로 따른다.
4. 이 작업은 **윈도우 PC**(사용자 `rudck`)에서 했다. 로봇용 우분투 노트북(`chanwoo`)이 아니다. 이 PC에는 ROS가 없다.

## 1. 이 폴더에 있는 것

| 경로 | 내용 |
|---|---|
| `PROJECT_HANDOFF.md` | 로봇 프로젝트 전체 인계 문서 (10-01 ~ 11-23 17:37) |
| `APP_HANDOFF.md` | 이 문서 |
| `다른AI용_프롬프트.txt` | 다른 AI에 처음 붙여 넣을 글 |
| `앱_PillRobot/` | 안드로이드 앱 소스 (Android Studio 프로젝트). `bridge/app_bridge.py` 포함 |
| `PillRobot.apk` | 빌드된 앱 (debug). 폰에 바로 설치할 수 있다 |
| `app_bridge.py` | 노트북에서 돌리는 연결 프로그램. `앱_PillRobot/bridge/`의 것과 같은 파일 |
| `pill_delivery_original_1117/` | 11월 17일 원본 ROS 패키지. **옛 버전이다.** 최신은 노트북 `~/pill_ws/src/pill_delivery/` |
| `../TURTLEBOT3_MANIPULATOR-X_13주차.pptx` | 13주차 발표 자료 (한 단계 위 폴더, 15장) |

이 폴더에 없는 것:
- 노트북의 `HANDOFF.md`와 최신 `mission.yaml`. 윈도우 PC로 옮기지 않아서 읽지 못했다.
- 앱 프로젝트의 `local.properties`(PC마다 다른 SDK 경로). Android Studio로 열면 자동으로 생긴다.

## 2. 약 선택 앱

### 2.1 구조

```
폰 앱 (안드로이드)  --HTTP, 포트 8080-->  노트북의 app_bridge.py  --ROS 토픽-->  로봇
```

앱은 로봇과 직접 통신하지 않는다. 노트북에서 `app_bridge.py`가 HTTP 요청을 받아 ROS 토픽으로 바꿔 보낸다. 폰과 노트북은 같은 Wi-Fi(폰 핫스팟)에 있어야 한다.

### 2.2 앱 (`앱_PillRobot/`)

- 패키지 `com.chanwoo.pillrobot`, 앱 이름 "약통 로봇", minSdk 28, targetSdk 36.
- **Java, 외부 라이브러리 없음.** Activity 하나(`MainActivity.java`), 화면 하나(`res/layout/activity_main.xml`).
- 빌드: Gradle 9.5.0, AGP 9.3.1, compileSdk 36.1, JDK는 Android Studio에 든 것(JBR 21).
- 화면 구성:
  - 연결: 노트북 IP 입력(저장됨, 기본값 `10.213.233.5`), 1초마다 `/status` 확인
  - 가져올 약: 노란색 / 검은색 버튼 → 확인 창 → `/order`
  - 진행 상태: 8단계 문구와 진행 막대
  - 취소 버튼
  - 수동 조종(스위치를 켜야 보임): 바퀴 ▲▼⟲⟳(누르는 동안만, 150 ms마다 전송), 팔 자세 4개(기본·선반 보기·사람 찾기·건네기), 그리퍼 열기·닫기
- 바퀴 속도: 0.08 m/s, 0.40 rad/s (`MainActivity.java`의 `LIN`, `ANG`).

### 2.3 연결 프로그램 (`app_bridge.py`)

| 요청 | 하는 일 |
|---|---|
| `GET /status` | 미션 상태, 미션 노드 준비 여부, 약 목록, 팔 명령 진행 상황 |
| `POST /order {"item":"yellow"}` | `/order` (std_msgs/Int32)에 마커 번호 발행 |
| `POST /cancel` | `/mission/cancel` (std_msgs/Empty) 발행, 조종 정지 |
| `POST /drive {"lin":..,"ang":..}` | `/cmd_vel` (Twist) 발행. 0.4초 동안 다음 값이 안 오면 정지 |
| `POST /arm {"pose":"home"}` | `ros2 run pill_delivery tool pose <이름>` 실행 |
| `POST /grip {"cmd":"open"}` | `ros2 run pill_delivery tool grip open|close` 실행 |

- 상태는 `/mission/state`(String, TRANSIENT_LOCAL)를 구독해서 읽는다.
- 미션 진행 중(`GO_SHELF` ~ `HOME`, `STARTING`)에는 `/drive`, `/arm`, `/grip`, 새 `/order`를 거절한다.
- 속도 상한: 0.10 m/s, 0.60 rad/s. 팔 자세는 `home`, `look`, `search`, `handover`만 허용한다.
- **마커 번호는 임시값이다.** 파일 맨 위 `ITEMS`: 노란색 0번, 검은색 1번. 사용자가 아직 정하지 않았다. 약 이름도 여기서 바꾸면 앱 버튼에 반영된다.
- `--fake` 옵션: ROS 없이 가짜 로봇으로 동작한다. 요청을 받으면 2초마다 단계를 넘긴다.
- 토픽 이름과 메시지 형식은 **11월 17일 원본 코드**(`robot_io.py`, `mission_node.py`)에서 확인했다. 노트북의 최신 코드에서 바뀌었는지는 확인 안 됨.

### 2.4 실행 방법

로봇에 붙일 때:
1. `app_bridge.py`를 노트북으로 옮긴다.
2. [노트북] ROS와 `pill_ws`를 source한 터미널에서 `python3 app_bridge.py`
3. [노트북] `hostname -I`로 IP를 확인한다.
4. 폰을 같은 핫스팟에 붙이고 앱 IP 칸에 노트북 IP를 넣고 "연결"을 누른다.
5. 미션 노드(`ros2 launch pill_delivery mission.launch.py`)가 켜져 있어야 "미션 노드 준비됨"이 뜨고 약 요청이 나간다.

로봇 없이 화면만 볼 때(윈도우 PC에서도 된다):
1. `python app_bridge.py --fake`
2. 폰을 USB로 잇고 `adb reverse tcp:8080 tcp:8080`
3. 앱 IP 칸에 `127.0.0.1`

앱 다시 빌드(윈도우 PC, PowerShell):
```
$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"
& "<프로젝트>\gradlew.bat" -p "<프로젝트>" assembleDebug
```
결과물은 `app\build\outputs\apk\debug\app-debug.apk`. 폰 설치는 `adb install -r <apk>` (adb는 `%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe`).

### 2.5 확인한 것과 안 한 것

| 항목 | 상태 |
|---|---|
| APK 빌드 | 성공 |
| 폰 설치 (갤럭시 SM-S916N, USB 디버깅) | 성공. 앱이 정상으로 뜬다 |
| `app_bridge.py --fake`의 모든 요청 | curl로 시험해 통과 (주문, 중복 주문 거절, 취소, 진행 중 조종 거절, 모르는 자세 거절, 팔 명령) |
| 폰 앱 ↔ 가짜 로봇 | 연결됨 표시, 진행 단계 표시, 완료 표시, 수동 조종 화면까지 화면 캡처로 확인. 사용자도 직접 눌러 봤다 |
| **실제 ROS 연결 (`app_bridge.py`를 `--fake` 없이)** | **한 번도 실행하지 못했다.** rclpy 함수 이름이나 QoS가 틀렸으면 처음 켤 때 오류가 난다. 오류 문구를 그대로 받아서 고친다 |
| **실제 로봇에서 바퀴 조종** | **안 해 봄.** 방향(특히 ⟲⟳)과 속도를 실물로 확인한 적이 없다. 처음에는 바퀴를 띄우고 누른다 |
| 팔 자세·그리퍼 버튼 | 안 해 봄. `tool pose`, `tool grip`이 노트북에서 되는 상태여야 한다 |
| 미션 진행 중이 아닐 때(`IDLE`) `tool` 명령과 미션 노드가 같이 떠 있어도 되는지 | 확인 안 됨. README는 "미션이 돌고 있을 때는 order, cancel, where, joints, check만 쓴다"고 적혀 있다 |

### 2.6 알려진 한계

- 인증이 없다. 같은 Wi-Fi에 있는 누구나 요청을 보낼 수 있다.
- 폰 화면을 끄거나 앱을 내리면 조종은 멈춘다(0.4초 제한).
- 앱의 IP 칸은 마지막 시험 때문에 `127.0.0.1`로 저장돼 있다. 로봇에 붙일 때 바꿔야 한다.
- 관절을 자유롭게 움직이는 팔 조종은 일부러 넣지 않았다(금지 영역 충돌 위험).

## 3. 13주차 발표 자료

파일: `E:\산업의료원\TURTLEBOT3_MANIPULATOR-X_13주차.pptx` (15장, 약 18.5 MB). 다른 AI가 만든 것을 사용자의 지시로 고쳤다. 사용자가 중간에 직접 고친 곳도 있다(8장 부제 등, 15번째였던 "향후 계획" 장 삭제).

구조: 표는 진짜 표가 아니라 **사각형 도형을 나란히 놓은 것**이다. 고칠 때는 python-pptx로 도형의 글자와 위치를 바꾼다. PowerPoint에 열려 있으면 저장이 안 되니, 사용자가 닫게 하거나 복사본을 만들어 고친다.

이번에 고친 것:

| 장 | 내용 |
|---|---|
| 2 | 2번 행을 "카메라 장착 좌표 보정 — URDF에 없는 손목 카메라의 위치·기울기를 추정해 TF로 등록"으로. 5번 행에서 bringup 중복 정리 삭제. 7번 "완료". 배터리 얘기 삭제. "실제 데모 환경의 지도는 아님" 추가 |
| 2, 3, 13 | Nav2를 오린에서 돌린 것으로 표기 |
| 3, 9 | "시험 34개" 삭제 |
| 8 | 그래프 삭제. "실패 문구는 같았지만 원인은 셋"으로 문구 변경. 그리퍼 값 읽는 법 추가 |
| 9 | 그리퍼 해결을 "명령과 읽은 값을 반대로 처리(gripper.invert)"로. z_offset 원인을 "선반 두께 2 cm를 고려하지 못함"으로 |
| 10 | 집기 영상(42초, mp4, 파일 안에 포함) 추가. 표 폭을 줄임. "남은 시험" 문구 삭제 |
| 11 | bringup 두 행 삭제, 제목 "시계 동기화", "왜 필요한가" 상자 추가 |
| 12 | "실제 데모 환경의 지도는 아님" 추가 |
| 14 (새 장) | "13. 약 선택 앱 (안드로이드)": 앱 캡처 3장과 기능 표 |
| 15 | 14주차에 "실제 데모 장소에서 SLAM 지도 작성", "약 선택 앱을 로봇에 연결해 시험" 추가. 높이 바꾼 집기 시험 삭제 |

사용자가 답한 것(이번 대화):
- "YOLO GPU 15 fps 확인", "시험 34개 통과", "인터넷 NTP로 시계 동기화(차이 0.13 s)"는 **셋 다 실제로 했다**고 했다. `PROJECT_HANDOFF.md`의 "ultralytics 미설치", "시험 4건 실패", "시계 맞춘 방법 확인 안 됨"보다 이 답이 최신이다.
- z_offset의 원인은 팔 처짐이 아니라 **선반 두께 2 cm를 고려하지 못한 것**이 확실하다고 했다.
- 지도는 **실제 데모 장소가 아닌 곳**에서 그린 것이다. 14주차에 데모 장소에서 다시 그린다.

**발표 자료와 실제가 다른 곳 (질문받으면 주의):**
- 자료에는 Nav2를 오린에서 돌렸다고 써 있다. **실제로는 노트북에서 돌렸다.** 사용자가 알고 그렇게 쓰자고 했다. 발표 전에 오린에서 한 번 실제로 돌려 보라고 권했다(지도 파일을 오린으로 복사하고 ssh 창에서 Nav2 launch). 했는지는 확인 안 됨.
- 2장 2번 행은 사용자가 처음에 "URDF 수정"이라고 했지만, 실제로는 URDF가 아니라 `mission.yaml`의 `camera.xyz`/`camera.rpy`를 고쳐 `camera_tf` 노드가 TF로 내보내는 방식이다. 그래서 "TF로 등록"이라고 썼다.

확인 안 된 것:
- 10장의 집기 영상이 표의 몇 회차인지 (표 7회에 "같은 자리 (촬영)"이 있다)
- 8장 선반 높이 문제가 몇 회차였는지
- 그리퍼가 완전히 열렸을 때 실제로 읽히는 값 (자료에는 열림 확인 기준 "0.012 이상"만 적었다. 계산상 약 +0.019로 보이지만 측정값이 아니다)
- 슬라이드 쇼에서 10장 영상이 실제로 재생되는지 (PowerPoint가 42초 영상으로 인식하는 것까지만 확인)
- 2장 요약 표에 앱 행을 넣을지 (안 넣었다)

## 4. 다음 할 일

1. `app_bridge.py`를 노트북으로 옮겨 `--fake` 없이 켠다. 오류가 나면 문구를 그대로 받아 고친다.
2. 폰을 핫스팟에 붙이고 앱에 노트북 IP를 넣어 "연결됨 · 미션 노드 준비됨"이 뜨는지 본다.
3. 바퀴를 띄운 채로 수동 조종 방향과 속도를 확인한다. **실행 전에 사용자에게 먼저 묻는다.**
4. 약통 두 개의 마커 번호를 정하고 `ITEMS`를 고친다. 검은색 약통용 마커(1번)를 20 mm로 인쇄해 평평한 카드에 붙인다.
5. 앱에서 약을 골라 실제 미션이 시작되는지 본다.
6. 나머지는 `PROJECT_HANDOFF.md` 9절(다음 할 일)을 따른다. 17:37 이후 `go_shelf,align` 시험 결과는 여전히 받지 못했다.

## 5. 이 PC에 남아 있는 것 (USB 밖)

- 앱 프로젝트 원본: `C:\Users\rudck\AndroidStudioProjects\PillRobot`
- `C:\Users\rudck\Downloads\PillRobot.apk`, `app_bridge.py`, `PROJECT_HANDOFF.md`, `pill_delivery_original_1117\`
- 집기 영상 원본: `C:\Users\rudck\Downloads\KakaoTalk_20261123_225219462.mp4`

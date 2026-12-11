# TurtleBot3 + OpenMANIPULATOR-X 프로젝트 — 주차별 발표 자료 정리

> 출처: `pptx_text/` 폴더의 슬라이드 텍스트 15개 파일. 슬라이드에 적힌 내용만 옮겼고, 해석이 필요한 부분은 **[모호]** 또는 **[참고]**로 표시함.
> 자료가 있는 주차: 1, 3, 4, 5, 6, 중간발표, 9, 10, 11, 12, 13주차. **2 · 7 · 8 · 14 · 15주차 발표 자료는 없음.**
> 사진 · 그래프 · 영상은 텍스트로 추출되지 않아 캡션만 남아 있음 (예: "results.png", "집기 영상 (42초)").

---

## 0. 한눈에 보는 흐름

| 구간 | 주차 | 주제 |
|---|---|---|
| 1단계 — 이동 로봇 | 1~6주차 | 조립, Ubuntu 22.04 · ROS 2 Humble 환경, OpenCR 펌웨어, 원격 주행, 통신/좌표 원리 스터디 |
| 중간발표 | (6주차 직후) | 1단계 결과 정리, 문제 5건, 이후 일정 |
| 1단계 마무리 | 9주차 | Cartographer SLAM 지도, Nav2 목표점 자율주행 |
| 2단계 — 로봇팔 | 10~12주차 | OpenMANIPULATOR-X 스터디, 약품 배송 시나리오, 카메라 장착, YOLO 학습, Jetson Orin Nano, TurtleBot3에 팔 장착 |
| 통합 | 13주차 | ArUco 마커 인식, 카메라 보정, 선반 앞 정렬 → 약통 집기 4/4 성공, Orin에서 SLAM · Nav2, 약 선택 앱 |
| 제안 발표 | (11월, 1~3주차/13~15주차 계획) | "올리브영 매장 픽업 모바일 매니퓰레이터" |

팀원 (매장픽업로봇 제안 발표 표지): **변승현**, **경찬우**. 소속: ICT로봇공학전공.

---

## 1. 프로젝트 제안 요약

### 1-1. 제안 발표 ① — `매장픽업로봇_제안발표_변승현 경찬우_수정_v3`

- **제목**: 매장 픽업 로봇 — 올리브영 매장을 가정한 제품 픽업 · 전달. TurtleBot3 Waffle Pi + OpenMANIPULATOR-X.
- **표지 정보**: 2026.11, "제안 발표 | 1 ~ 3주차 계획", ROS 2 Humble · Nav2 · MoveIt 2 · YOLOv8, 팀원 변승현 · 경찬우.
- **목차**: 제안 배경 / 픽업 시나리오 / 로봇 구성 / 지도 작성 · 자율주행 / 인식 · 요청 방식 / 해석 · 제어 계획 / 향후 계획(1~3주차).
- **제안 배경 (매장의 문제 → 로봇의 해결)**
  - 제품 찾기가 어렵다: 품목이 많아 진열 위치를 찾는 데 시간이 걸림 → 요청한 제품을 로봇이 진열대에서 찾아 파지.
  - 직원 손이 부족하다: 혼잡한 시간에 안내와 전달을 모두 맡기 어려움 → 로봇이 고객에게 직접 가져다줌.
- **픽업 시나리오 (5단계)**
  1. 요청 — 고객이 원하는 제품 선택 (Wi-Fi · ROS 2 토픽)
  2. 이동 — 진열대 앞까지 자율주행 (SLAM 지도 · Nav2)
  3. 인식 — 요청 제품을 찾고 위치 계산 (YOLO 객체 구별, ArUco · Depth)
  4. 파지 — 로봇팔로 제품 파지 (MoveIt 2)
  5. 전달 — 고객을 찾아 앞에서 건네기 (Nav2, YOLO 사람 검출)
  - 제품: 화장품 · 세안용품 · 선크림 등 2~3종, 그리퍼로 파지 가능한 크기와 무게.
  - 진열대: 낮은 1단 진열대, 높이와 정차 거리는 실습으로 정하고 해석으로 검증.
- **로봇 구성 ① 구성 요소와 역할**

| 구분 | 장치 | 역할 |
|---|---|---|
| 연산 | 노트북 (원격 PC) | 명령 입력, RViz 시각화, SLAM(Cartographer) · Nav2 · MoveIt 2 연산 |
| 연산 | Jetson Orin Nano | D435i 영상 처리, YOLOv8 · ArUco 인식 |
| 제어 | 라즈베리파이 4 (SBC) | ROS 2 노드 실행, 센서 토픽 발행, 명령을 OpenCR로 중계 |
| 제어 | OpenCR 1.0 (MCU) | 바퀴 · 팔 모터 실시간 제어, IMU 측정, 전원 분배 |
| 구동 | 바퀴 모터 XM430-W210 ×2 | 바퀴 구동 및 엔코더 피드백 |
| 구동 | OpenMANIPULATOR-X XM430-W350 ×5 | 관절 4축 + 그리퍼로 파지 · 건네기 |
| 센서 | LDS-03 LiDAR | 360° 거리 → /scan |
| 센서 | RealSense D435i (손목 장착) | 컬러 · Depth → 제품 · 사람 인식, 거리 측정 |
| 전원 | 리튬폴리머 11.1 V | OpenCR 거쳐 모터와 라즈베리파이에 분배 |
| SW | ROS 2 Humble, Cartographer, Nav2, MoveIt 2, YOLOv8, ArUco(OpenCV), MATLAB(해석) | |

- **로봇 구성 ② 연결 구조**: 노트북–라즈베리파이 Wi-Fi, 라즈베리파이–OpenCR USB, OpenCR–모터 TTL ×2 (바퀴 ID 1/2, 팔 ID 11~15), LiDAR UART → USB, Jetson–노트북 Wi-Fi, D435i–Jetson USB 3.0, 배터리 11.1 V / 5 V 전원.
- **지도 작성 · 자율주행**: ① 시연 공간을 SLAM으로 2D 지도 작성 · 저장 → ② 대기 위치 · 진열대 앞 · 픽업 구역 좌표 등록 → ③ Nav2로 이동 및 장애물 회피. Cartographer + LDS-03, AMCL 위치 추정, 장애물 시 경로 재계획, 정차 거리는 실습으로 정하고 해석으로 검증.
- **인식 · 요청 방식**
  - 제품 식별: YOLOv8, 제품마다 1 클래스, 제품 사진 직접 촬영.
  - 파지 위치: ArUco 마커로 위치 · 자세, Depth로 거리, TF로 로봇팔 기준 좌표 변환.
  - 요청 · 전달: 제품 번호를 ROS 2 토픽으로 받아 작업 시작, 기존 Wi-Fi 사용, YOLO 사람 검출로 전달 대상 확인.
  - "요청 번호와 YOLO 클래스 번호를 같게 두어 요청 → 인식 → 파지를 하나의 번호로 연결".
- **해석 · 제어 계획 (과제 6개 항목)**: 1. 로봇 설계(URDF · RViz) 2. 기구학(DH, FK · IK, MATLAB) 3. 링크 플롯(진열대 높이) 4. 자코비안(특이점 · 조작성 → 정차 거리 · 접근 자세) 5. 동역학(라그랑주, 관절 토크 → 파지 가능 무게) 6. 궤적 · 제어(5차 다항식, 직선 접근, PD).
- **일정 (1~3주차)**

| 주차 | 기간 | 목표 | 완료 기준 |
|---|---|---|---|
| 1주차 | 11/17~11/23 | 카메라 TF · 물체 인식 · 파지 (TF 설정 → YOLOv8 · ArUco 인식 → 파지 → 주행과 파지 연결) | RViz 카메라 위치가 실제와 일치, 상품 1개 파지 성공 |
| 2주차 | 11/24~11/30 | 프로젝트 수행 완료 (주문 연결 → 선반 이동 · 정렬 · 파지 통합 → 사람 검출 · 건네기 → 반복 시험 · 영상) | 주문 1건을 사람 조작 없이 완료, 성공률 측정 |
| 3주차 | 12/1~12/7 | AI로봇시스템 이론 학습 · 최종 발표 (FK · IK → 자코비안 · 특이점 → 동역학 → 궤적 · 제어를 MATLAB으로) | MATLAB · ROS 코드 정리 |

### 1-2. 제안 발표 ② — `AI로봇시스템_프로젝트제안_v3`

- 슬라이드 번호가 1, 22~28로, 더 큰 자료에서 발췌된 것으로 보임 **[참고]**.
- **제목**: 프로젝트 제안 — 올리브영 매장 픽업 모바일 매니퓰레이터 (TURTLEBOT3 + MANIPULATOR-X).
- **개요**: "손님이 앱에서 상품을 고르면 로봇이 선반에서 집어 손님에게 가져다준다". 5단계: ① 주문(웹 앱 → ROS 2 토픽) ② 이동(LiDAR · Nav2) ③ 인식(YOLO · ArUco · 뎁스) ④ 집기(MoveIt 2 · 궤적 계획) ⑤ 전달(Nav2 · YOLO 사람 검출).
- **데모 범위**: 상품 = 박스형 화장품 2~3종, 상품마다 ArUco 마커. 선반 = 1단, 높이와 정차 거리는 작업공간 · 조작성 해석으로 결정. 전달 = 고정 픽업 구역까지 이동 → 사람 검출 → 뎁스 거리로 접근 → 건네기.
- **기존 실습에서 확인한 것**: SLAM · Nav2 자율주행, MoveIt 2 팔 제어, YOLO 사람 검출 (mAP50 0.768).
- **로봇 설계**: Waffle Pi(차동구동) + OpenMANIPULATOR-X 4축 + 그리퍼, LDS-03 + D435i(손목), Raspberry Pi 4(구동) + Jetson Orin Nano(영상 · YOLO), ROS 2 Humble · Nav2 · MoveIt 2 · MATLAB. 사진 캡션은 "그리퍼 위에 D435를 장착한 OpenMANIPULATOR-X" (D435 / D435i 표기 혼용 **[모호]**). 설계 변수(선반 높이 · 정차 거리 · 상품 무게)를 MATLAB 해석으로 결정.
- **과제 항목과 수행 계획 (도구 포함)**: 로봇 설계(URDF · RViz) / 기구학(MATLAB) / 링크 플롯(MATLAB · RViz) / 자코비안(MATLAB) / 동역학(MATLAB) / 궤적 · 제어(MATLAB · MoveIt 2). AI 요소: "YOLO가 찾은 상품 · 사람 위치가 궤적 계획의 목표점이 됨".
- **기구학 · 링크 플롯 MATLAB 사전 검토 (수치)**
  - joint2 축 높이 h₀ = 0.178 m (바닥 기준)
  - 링크 길이 a₂ / a₃ / a₄ = 0.130 / 0.124 / 0.126 m
  - 최대 도달 거리 0.380 m, 수평 파지 가능 높이 0.02~0.45 m
  - 정기구학: r = a₂ sin(θ₂+β) + a₃ cos(θ₂+θ₃) + a₄ cos(θ₂+θ₃+θ₄), z = h₀ + a₂ cos(θ₂+β) − a₃ sin(θ₂+θ₃) − a₄ sin(θ₂+θ₃+θ₄), x = r cos θ₁, y = r sin θ₁, φ = θ₂+θ₃+θ₄
  - 역기구학: θ₁ = atan2(y, x), 나머지는 평면 3링크 해
  - 사전 결과: 조작성이 높은 구간 높이 0.10~0.25 m, 거리 0.28~0.36 m → 선반 높이 후보 (차체 간섭 미반영)
- **자코비안 · 동역학 계획**
  - 4축 (위치 3 + 피치 1), 최대 도달 0.38 m, 정격 가반하중 500 g (제조사), 모터 정지 토크 4.1 N·m (12 V, 제조사)
  - (x, y, z, φ)에 대한 4×4 자코비안, det J = r · a₂ · a₃ · cos(θ₃ − β)
  - 특이점: r = 0 (그리퍼가 joint1 축 위), θ₃ = β − 90° ≈ −79° (팔을 완전히 편 자세)
  - 동역학: 라그랑주 방정식으로 관절 토크 τ (관성 · 코리올리 · 중력), 상품 무게별 토크 → 집을 수 있는 무게 결정
  - 검증: det J 해석식을 MATLAB 수치 자코비안과 비교해 일치 확인
- **궤적 계획 · 제어 · AI 인식**: 인식(YOLO 분류, ArUco 자세 · 뎁스 거리) → TF로 팔 기준 좌표 → 역기구학 → 관절 궤적 / 직선 접근 → 관절 궤적 추종 · 그리퍼.
  - 대기 → 접근 자세: 관절 공간 5차 다항식 (시작 · 끝 속도 · 가속도 0) — MATLAB 궤적과 MoveIt 2 궤적 비교
  - 상품 앞 직선 접근 · 후퇴: 작업공간 직선, 점마다 IK — 그리퍼 끝 경로 오차 측정
  - 관절 추종: PD + 중력 보상 (MATLAB 시뮬레이션) — 실기 Dynamixel 위치 제어와 추종 오차 비교
  - 손님에게 건네기: 사람 앞 정지 후 팔 뻗는 5차 다항식 — 뎁스로 잰 사람 거리와 정지 위치 비교
  - 비교 방법: 같은 시작 · 목표 자세에서 MATLAB 궤적과 실기 관절 각도 기록을 겹쳐 그려 오차 확인
- **향후 계획 — 13~15주차**: 내용은 제안 ①의 1~3주차와 동일(13주차 11/17~11/23, 14주차 11/24~11/30, 15주차 12/1~12/7). 14주차 TASK에 "웹 앱 주문 연결" 명시. 15주차 완료 기준 "과제 6개 항목 해석 결과 정리 / MATLAB · ROS 코드 제출". 대안: "실기 통합이 늦어지면 집기 구간은 Gazebo 시뮬레이션으로 대체하고, 해석 결과는 MATLAB 코드로 따로 제출".

### 1-3. 주제의 변화 (약품 배송 ↔ 매장 픽업)

- **1~9주차 자료**: 시연 주제가 정해져 있지 않음. 목표는 "TurtleBot3 Waffle Pi에 OpenMANIPULATOR-X를 결합한 모바일 매니퓰레이터" 구성, 1단계(구동 → SLAM → Nav2), 2단계(매니퓰레이터 연동 → 이동 후 Pick-and-Place) (중간발표 slide 3).
- **10주차**: 시연 주제를 **"약품 배송"**으로 정함 — 보관대에서 요청한 약통(A · B · C · A)을 집어 배송 위치 1 · 2에 놓는 시나리오 (로봇팔 단독, TurtleBot3 없이).
- **11~13주차**: 약통 기반으로 계속 진행 (약통 촬영, ArUco ID 0 · 1, YOLO 클래스 `pill`, 13주차 "약 선택 앱"). 13주차 계획에 "YOLOv8 사람 인식 → 사람 앞 0.8 m 이동 → 건네기"가 추가되어 사람에게 전달하는 단계가 생김.
- **제안 발표 2종**: 같은 기간(11/17~12/7)을 "1~3주차"(제안 ①) 또는 "13~15주차"(제안 ②)로 부르며, 주제를 **"올리브영 매장 픽업"**(화장품 상품, 선반, 손님에게 전달)으로 제시. 11주차 YOLO 사람 검출 결과(mAP50 0.768)를 "기존 실습에서 확인"으로 인용함.
- **[모호]** 두 제안 발표는 날짜상 12~13주차 무렵 작성된 것으로 보이며, 같은 시기 주간 발표(13주차)는 여전히 "약통 · 약 선택 앱"을 사용함. 슬라이드만으로는 (a) 수업(AI로봇시스템) 제안용으로 약품 배송을 매장 픽업 시나리오로 다시 포장한 것인지, (b) 실제 주제를 바꾼 것인지 알 수 없음. 두 시나리오는 "요청 → 이동 → 인식(YOLO · ArUco · 뎁스) → 집기(MoveIt 2) → 사람에게 전달" 파이프라인이 같고 대상물(약통 vs 화장품 상품)만 다름. 작업 폴더 이름은 `pill_delivery`.

---

## 2. 주차별 진행

### 1주차 — `TURTLEBOT+MANIPULATOR-X_1주차`

- **한 일 (사진 슬라이드 위주)**
  - 조립: First / Second / Third Floor (3층 구조) 사진.
  - 환경 설정: Ubuntu 22.04 초기 화면 · 설치 확인.
  - ROS 2 Humble 선택 근거: "매니퓰레이션 지원", "Noetic Nav2, MoveIt2 사용 불가", "Foxy 지원 종료".
  - 토픽 구독 정상(메시지 수신) / 토픽 발행 정상(메시지 송신).
  - Gazebo: 로봇 모델 및 도메인 ID 설정.
- **주차별 진행 표 (계획)**
  - 1주차: TurtleBot3 조립 → Ubuntu 22.04 → ROS 2 Humble → TurtleBot3 패키지 빌드 → 토픽 통신 검증. 완료 기준: **16개 패키지 빌드 성공**, talker/listener 토픽 통신 정상.
  - 2주차: 기본 구동 — SBC/OpenCR 연결 → 펌웨어 업로드 → Bringup → Teleop → Topic/RViz 확인 → 주행 오차 측정. 완료 기준: 키보드로 전진 · 후진 · 회전, /scan /odom /imu /cmd_vel 정상, 명령값 대비 실제 이동 거리 측정.
  - 3주차: LiDAR · TF · Odometry 확인 → Cartographer → 지도 저장 → AMCL 초기 위치 → Nav2 목표점 주행. 완료 기준: 실습 공간 map 저장, 지정 목적지까지 사람 조작 없이 이동.
  - 4주차: Waypoint 순차 주행 → 반복 테스트 → Nav2 파라미터 조정 → launch 정리 → 영상 · 로그 저장.
- 마지막 슬라이드에 1주차 목록(조립, Ubuntu 22.04 설치 — "기존 20.04 환경 전환", ROS 2 Humble 설치 및 환경 변수, 패키지 소스 빌드, talker/listener, SBC · OpenCR 펌웨어, bringup · teleop, 토픽 · 서비스 · 액션 · TF 실습, 주행 오차 측정)이 나열됨. 다만 이 목록 상당 부분(SBC, OpenCR, bringup)은 실제로는 3·5주차에 수행됨 → 계획 목록으로 보는 것이 맞음 **[모호]**.
- **[모호]** 중간발표의 진행 현황표에서는 "조립 · Ubuntu 22.04 · ROS 2 Humble · 패키지 16개 빌드 · talker/listener"를 **2주차** 결과로 적음. 즉 "1주차" 자료 내용 = 중간발표 기준 "2주차". 중간발표는 조립을 "(2주차)"로 표기.

### 2주차 — 자료 없음
- 중간발표 기준 2주차 = 하드웨어 조립 + 개발 환경 구축 (위 1주차 자료 내용과 같음).

### 3주차 — `TURTLEBOT3_3주차` (TurtleBot3 실기 환경 구축)

- **노트북 Ubuntu 듀얼부팅**: Windows 유지, Ubuntu 설치용 파티션 설정 및 부팅 확인.
- **Raspberry Pi ROS 2 Humble 환경 확인**: `source /opt/ros/humble/setup.bash`, `ROS_DISTRO = humble` 출력 확인, 필요 패키지 설치.
- **TurtleBot3 환경 설정 및 빌드**
  - `ROS_DOMAIN_ID = 30`
  - `TURTLEBOT3_MODEL = waffle_pi`
  - `LDS_MODEL = LDS-01` ← **이후 5주차 /scan 미수신 문제의 원인** (실물은 LDS-03)
  - `turtlebot3_ws`에서 `colcon build`, TurtleBot3 관련 **6개 패키지** 빌드 완료 (라즈베리파이 측으로 보임; 노트북은 16개 **[참고]**)
- **OpenCR 펌웨어**: Waffle용 `waffle.opencr`, `/dev/ttyACM0`로 연결, flash erase / write / CRC check [OK], 업로드 완료.
- **조이스틱 제어**: 전진 · 후진 · 회전 · 속도 제어, 정지 버튼 확인.
- **다음 주 (4주차) 계획**: 노트북 ROS 2 Humble 설치, 환경 변수 자동 적용, Talker/Listener, Workspace colcon build, Gazebo 실습 준비.
- **이후 일정 (이 시점 계획)**: 5주차 Gazebo 시뮬레이션 + 센서 구조 이해 → 6주차 SLAM 심화 → 7주차 Nav2 + 장애물 → 8주차 Manipulator-X 연동 + 통합 데모.

### 4주차 — `TURTLEBOT3_4주차` (시스템 동작 원리 복습 및 코드 분석)

- **지금까지 진행상황**: 1. PC 셋업(Ubuntu 22.04 듀얼부팅, ROS 2 Humble, 패키지 빌드) 2. SBC 셋업(Ubuntu Server, ROS base, 패키지 빌드, SSH 원격 작업) 3. OpenCR 와플용 펌웨어 4. Bringup · 통신 확인(/scan /odom /cmd_vel 수신) 5. 조이스틱 원격 주행 성공.
- **이번 주**: 완성한 시스템이 어떻게 동작하는지 원리 복습 — 부품 역할 · 통신 방식 · OpenCR · 모터 제어.
- **전체 연결 구조**: 노트북 —Wi-Fi— 라즈베리파이 4 —USB— OpenCR 1.0 —TTL 3핀— 다이나믹셀 ×2 (XM430 ID 1/2). LDS-03 — UART → USB. 배터리 11.1 V 리포 **1800 mAh**. RC-100B 리모컨 — BT-410 ×2 페어(블루투스 BLE).
- **부품 역할**: 노트북(명령, rviz, SLAM · 내비게이션), 라즈베리파이(ROS 2 노드, 센서 토픽, OpenCR 중계), OpenCR(모터 실시간 제어, IMU, 전원 분배), XM430-W210 ×2(바퀴 + 엔코더), LDS-03(/scan, "SLAM·장애물 인식의 눈"), 배터리.
- **통신 방식 4구간**
  1. 노트북–라즈베리: SSH + ROS 2 DDS
  2. 라즈베리–OpenCR: USB 시리얼. "모터 규약을 재활용: OpenCR이 **ID 200** 다이나믹셀인 척하고, SBC는 제어 테이블 번지를 읽고 쓴다"
  3. OpenCR–다이나믹셀: TTL 3핀 반이중 버스(VCC · GND · DATA), ID로 구분, Sync Write/Read로 두 바퀴 한 패킷 동시 제어
  4. 라이다–라즈베리: UART → USB2LDS → USB, LDS-03은 송신 전용 UART, `coin_d4_driver` 노드가 /scan 발행
- **다이나믹셀 vs 일반 DC 모터**: XM430은 모터 + 감속기 + 드라이버 + 엔코더 + MCU 일체형, 패킷으로 목표 속도/위치만 전달 → 내부 PID 추종, 위치 · 속도 · 전류 · 온도 · 전압 되읽기 (4096 펄스/회전, 0.088°), 3선 데이지체인 ID 0~252, 동작 모드 6가지(전류 · 속도 · 위치 · 확장위치 · 전류기반위치 · PWM). 터틀봇은 바퀴를 속도 모드로, 로봇팔은 같은 모터를 위치 모드로.
- **블루투스 리모컨 주행 경로**: RC-100B 버튼 → BT-410 송신 → OpenCR 쪽 BT-410 → UART → OpenCR 펌웨어가 코드 해석 → 선속도 v · 각속도 ω 증감 → 바퀴별 속도 분해 → rpm 환산 → Sync Write로 ID 1 · 2의 Goal Velocity(**104번지**) 기록 → 다이나믹셀 내부 PI 제어기. 3단계(비트 판별 → 모터 단위 정수 환산 → 패킷 전송)로 코드 분석.
- **분석 대상**: turtlebot3_node · OpenCR 펌웨어 소스(기구학 · 오도메트리), 통신 프로토콜 2.0.
- **다음 (5주차 계획)**: 실기 SLAM · 지도 생성 (Cartographer, map 저장 pgm/yaml, AMCL 초기 위치 테스트). 6주차 Nav2, 7주차 Manipulator-X, 8주차 통합 데모.

### 5주차 — `TURTLEBOT3_5주차` (Bringup · 키보드 원격 조작 · RViz)

- **요약**: bringup → 노트북↔로봇 통신 → 키보드 원격 조작 → RViz 라이다 시각화 모두 완료. 라이다 드라이버 · QoS 문제 해결.
- **Bringup**: SSH로 SBC 접속 후 `ros2 launch turtlebot3_bringup robot.launch.py`. 기동 노드 4종:
  - `robot_state_publisher` (URDF → TF), `lidar_node` (/scan), `turtlebot3_node` (OpenCR 통신, IMU · 배터리 · 바퀴 상태), `diff_drive_controller` (/cmd_vel → 바퀴, /odom)
- **토픽 13개**: 센서 /scan /imu /magnetic_field /battery_state /sensor_state, 상태 추정 /odom /joint_states /tf /tf_static, 명령 /cmd_vel, 시스템 /robot_description /rosout /parameter_events (각 역할 표 정리).
- **ROS 1 vs ROS 2**: roscore 중앙 서버 vs DDS 자동 탐색, 실행 순서 무관, 장애 시 해당 노드만 영향, 토픽별 QoS.
- **RViz 설정**: Fixed Frame `odom` (map 없음), RobotModel `/robot_description`, LaserScan `/scan` + **Best Effort**, TF, Odometry `/odom`.
- **결과**: 점군이 벽 · 장애물 형상과 일치, 키보드 주행 중 위치 · 점군 실시간 갱신, **LDS-03 /scan 약 10 Hz**. 터미널 3개(bringup(SSH) / RViz / teleop) 동시 운용, 명령 전달과 센서 수신 동시 정상.
- **문제 해결 (5건)**

| 문제 | 원인 | 해결 |
|---|---|---|
| /scan 데이터 미수신 | LDS_MODEL이 LDS-01 — 실물 LDS-03과 다른 드라이버 기동 | LDS_MODEL=LDS-03 |
| 변경 후 bringup 실패 `PackageNotFoundError` | LDS-03 전용 `coin_d4_driver` 미설치 | 소스 clone 후 colcon build |
| RViz 점군 미표시 | QoS 불일치 — /scan Best Effort, RViz 기본 Reliable | Reliability Policy를 Best Effort로 |
| SSH 접속 불가 | 핫스팟 재시작으로 IP 대역 변경 | `nmap -sn`으로 로봇 IP 재탐색 |
| 주행 중 노드 비정상 종료 | 배터리 11.2 V — OpenCR 저전압 보호 | 배터리 충전, 12 V 어댑터로 유선 구동 (중간발표에서는 "주행 전 전압 확인 절차 추가") |

- **다음 (6주차 계획)**: SLAM 지도 작성, 오도메트리 오차 측정.

### 6주차 — `TURTLEBOT3_6주차` (ROS 2 핵심 개념 스터디)

- **스터디 흐름 5단계**: STEP 1 Node · Topic · Interface / STEP 2 DDS · QoS / STEP 3 TTL · RS-232 · RS-485 / STEP 4 ODOM · TF / STEP 5 URDF · State Publisher.
- **Node · Topic**: Node = 일하는 주체, Topic · Service · Action = 대화 방법. `/cmd_vel` = `geometry_msgs/msg/Twist`. 이름 · 형식 · QoS가 모두 맞아야 연결. 1:N, N:1, 중계 패턴, `rqt_graph`.
- **통신 방식별 역할**: Topic(Pub→Sub, 응답 없음), Service(Client↔Server, 1요청 1응답), Action(목표 → 피드백 → 결과, 취소 가능), Parameter.
- **Interface**: .msg / .srv / .action, `ros2 interface show`.
- **DDS 계층**: rclcpp · rclpy → RMW → DDS/RTPS. Discovery, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`.
- **QoS**: Reliability(RELIABLE / BEST_EFFORT), History · Depth, Durability, Deadline · Lifespan. 규칙: 받는 쪽 요구가 보내는 쪽보다 높으면 연결 안 됨 (Pub BEST_EFFORT + Sub RELIABLE = 연결 X).
- **하드웨어 통신**: UART, TTL 레벨. TTL(0V / 3.3·5V, 1:1, 보드 안) vs RS-232(±3~15V, 1:1, 약 15 m) vs RS-485(A/B 차동, 1:N, 약 1.2 km, 노이즈 강함).
- **TurtleBot3 명령 흐름**: 제어 노드 /cmd_vel → Raspberry Pi → USB → OpenCR → 모터. "Waffle Pi의 Raspberry Pi – OpenCR은 USB 연결 (RS-485 · TTL 직접 연결 아님)".
- **ODOM**: 바퀴 이동량 = 반지름 × 회전각, 전진 = (R+L)/2, 회전 = (R−L)/바퀴 간격, 누적 → 오차도 누적. Odometry 메시지(header.stamp, frame_id=odom, child_frame_id=base_footprint, pose, twist).
- **TF**: map → odom → base_footprint → base_link → base_scan, /tf(동적) vs /tf_static(고정).
- **URDF**: Link / Joint / Origin(xyz, rpy) / Xacro; base_link, wheel_left/right_link(continuous), base_scan(fixed). joint_state_publisher vs robot_state_publisher (ODOM은 계산 안 함).
- **전체 데이터 흐름**: 명령 → 구동 → 센서 → 추정 → 구조.
- **터미널 명령어**: `ros2 node list`, `ros2 node info /turtlebot3_node`, `ros2 topic list -t`, `ros2 topic info /cmd_vel -v`, `ros2 interface show nav_msgs/msg/Odometry`, `ros2 topic echo /odom --once`, `ros2 run tf2_ros tf2_echo odom base_footprint`, `ros2 run tf2_tools view_frames`.
- **다음 계획**: 7주차 실기 SLAM + 지도 생성, 오도메트리 오차 측정 → 8주차 Nav2 → 9주차 Manipulator-X 연동.

### 중간발표 — `TURTLEBOT3_중간발표`

- **목차**: 프로젝트 개요 / 시스템 구성 / 개발 환경 / 통신 구조 / 로봇 구동 및 검증 / 문제와 해결 / 진행 현황 및 향후 계획.
- **개요**: 이동 플랫폼 Waffle Pi(차동구동, XM430-W210 ×2), 매니퓰레이터 OpenMANIPULATOR-X (**추후 장착 예정**), Ubuntu 22.04 · ROS 2 Humble.
  - 1단계(2~8주차): 로봇 구동 → SLAM → Nav2 / 2단계(9주차~): 매니퓰레이터 연동 → 이동 후 Pick-and-Place.
  - 현재 위치: 1단계 중 로봇 구동 · 원격 제어 · 센서 검증까지 완료. "2~3주차 환경 구축, 4 · 6주차 동작 원리 정리, 5주차 실기 검증".
- **3계층 구조**: 상위 노트북 / 중위 라즈베리파이 4 / 하위 OpenCR / 구동 XM430-W210 ×2 / 센서 LDS-03 (**측정 거리 0.05~12 m, 10 Hz**) / 전원 리튬폴리머 11.1 V.
- **하드웨어 조립 (2주차)**: 1층 섀시 · 배터리(무게중심 낮춤), 2층 OpenCR · 라즈베리파이(배선 짧게), 3층 플레이트 · LiDAR(시야 확보).
- **ROS 2 배포판 선정**

| 후보 | 세대 | Ubuntu | 지원 종료 | 결과 |
|---|---|---|---|---|
| Noetic | ROS 1 | 20.04 | 2025.05 | Nav2 · MoveIt 2 사용 불가 |
| Foxy | ROS 2 | 20.04 | 2023.05 | 지원 종료 |
| Jazzy | ROS 2 | 24.04 | 2029.05 | 매니퓰레이션 미지원 |
| Humble | ROS 2 | 22.04 | 2027.05 | **채택** |

  근거: ROBOTIS 지원표에서 매니퓰레이션은 Noetic과 Humble만 지원, ROS 2 배포판과 Ubuntu 버전은 1:1.
- **원격 PC**: Windows 유지 듀얼부팅(2~3주차), ROS 2 Humble Desktop, .bashrc 자동 적용, 패키지 16개 빌드, 토픽 통신 검증.
- **SBC · OpenCR**: 라즈베리파이는 RViz · Gazebo 불필요 → ros-base 설치(3주차), 빌드 중 메모리 부족 방지 **2 GB swap** 추가, **turtlebot3_ws 빌드 7분 25초**, `waffle.opencr` 업로드, 조이스틱 확인.
- **구간별 통신**

| 구간 | 물리 | 프로토콜 | 장치 파일 |
|---|---|---|---|
| 노트북 ↔ 라즈베리파이 | Wi-Fi | ROS 2 DDS | — |
| 라즈베리파이 ↔ OpenCR | USB | DynamixelSDK (OpenCR = ID 200) | /dev/ttyACM0 |
| OpenCR ↔ 다이나믹셀 | TTL 3핀 반이중 | Dynamixel Protocol 2.0 | ID 1 / ID 2 |
| 라이다 → 라즈베리파이 | UART → USB2LDS | LDS-03 전용 패킷 (송신 전용) | /dev/ttyUSB0 |

  DDS는 노트북 ↔ 로봇 구간에만, 로봇 내부는 모두 직렬.
- **속도 명령 → 모터 3단계**: 입력 → v · ω / v · ω를 **바퀴 간격 0.287 m**로 좌우 속도 분해, 모터 단위 정수 (`control_motors()`) / Sync Write로 Goal Velocity(104번지) (`write_velocity()`).
- **DDS · QoS**: ROS_DOMAIN_ID 현재 30. /scan은 BEST_EFFORT, /cmd_vel은 RELIABLE.
- **Bringup**: 프로세스 3개 · 노드 4개, 기동 시 **자이로 캘리브레이션 5초** (이 동안 로봇 건드리지 않기). lidar_node `/dev/ttyUSB0`, turtlebot3_node `/dev/ttyACM0`.
- **토픽 13개**: 상대 IP 설정 없이 ROS_DOMAIN_ID만 일치시켜 DDS 탐색으로 통신. 노트북 → 로봇은 /cmd_vel 하나뿐.
- **키보드 원격 주행**: 바퀴 반지름 **0.033 m**, 바퀴 간격 **0.287 m**. "3주차 조이스틱 주행과 달리 ROS 2 전 경로를 거치는 첫 주행" (노트북 → Wi-Fi → SBC → USB → OpenCR → 모터).
- **RViz**: odom 기준, /scan Best Effort, /scan 약 10 Hz.
- **문제와 해결 5건**: 5주차 표와 같음. 확인 포인트: "환경 변수는 센서를 자동 인식하지 않고 설정값대로 드라이버를 띄운다. 노드는 정상 기동하는데 데이터만 나오지 않는 상태가 이 때문에 발생".
- **진행 현황 2~6주차**: 2주차 조립 + 환경, 3주차 실기 환경, 4주차 동작 원리, 5주차 구동 · 센서 검증(문제 5건 해결), 6주차 ROS 2 개념. 중간 시점: /scan · /odom · TF 확보 → 곧바로 SLAM 가능.
- **향후 계획**: 7주차 SLAM, 8주차 Nav2, 9주차 OpenMANIPULATOR-X 연동(장착 → OpenCR 펌웨어 재업로드 → MoveIt 2), 10주차 통합 데모.
- **보완 예정**: ROS_DOMAIN_ID를 팀 고유 번호로 변경 (30은 공식 예시 값), 핫스팟은 접속마다 IP가 바뀌고 데이터 소모가 커서 실습실 전용 공유기로 전환 확인, 매니퓰레이터 장착 전후 주행 오차 비교용 기준 데이터 측정.
  - **[참고]** 12주차 자료에서도 ROS_DOMAIN_ID=30을 그대로 등록함 → 변경 여부는 슬라이드상 확인 안 됨.

### 7 · 8주차 — 자료 없음
- 중간발표 · 6주차 계획에서는 7주차 SLAM, 8주차 Nav2였으나, 실제 SLAM · Nav2 결과는 9주차 자료에 나옴. 7 · 8주차에 무엇을 했는지(시험 기간 등)는 슬라이드에 없음 **[모호]**.

### 9주차 — `TURTLEBOT3_9주차` (SLAM 지도 생성 · Nav2 자율주행)

- **요약 (모두 완료)**: Cartographer SLAM으로 연구실 지도 생성 → `map_saver_cli`로 map.pgm · map.yaml → Nav2 실행, AMCL 초기 위치 → Nav2 Goal 자율주행 도달 → SLAM 원리 조사. Nav2 실행 중 노트북 성능 부족으로 종료 → 노트북 교체로 해결.
- **SLAM 개념**: 입력 /scan + /odom → 출력 /map(Occupancy Grid) + map → odom TF. 순환 문제, ODOM 누적 오차, 스캔 매칭 + 루프 클로저. 격자값 빈 공간 0 / 장애물 100 / 미탐색 −1, 기본 해상도 0.05 m/칸.
- **2D LiDAR SLAM 비교**: Gmapping(RBPF, 비공식 포팅), Hector(스캔 매칭만, 루프 클로저 없음), **Cartographer**(그래프 기반, 실시간 루프 클로저, 공식 지원, TurtleBot3 기본, lua 튜닝 어려움), SLAM Toolbox(Karto 계열, Nav2 권장). 선택 이유: ROBOTIS e-Manual 기본 예제, apt 설치 가능, 그래프 기반이라 큰 공간에서 안정적.
- **Cartographer 원리**: 전처리(복셀 필터) → 스캔 매칭 → 서브맵(hit/miss) → 포즈 그래프 → 루프 클로저(Branch-and-Bound). "RViz에서 지도가 갑자기 정렬되는 순간이 루프 클로저".
- **실행 (터미널 3개)**
  1. [로봇 SSH] `ros2 launch turtlebot3_bringup robot.launch.py`
  2. [노트북] `ros2 launch turtlebot3_cartographer cartographer.launch.py`
  3. [노트북] `ros2 run turtlebot3_teleop teleop_keyboard`
  - 노드: cartographer_node, cartographer_occupancy_grid_node(해상도 0.05 m), teleop_keyboard, rviz2.
- **지도 결과 (연구실)**: 벽 · 책상 · 장애물 윤곽 일치, 회전 · 모서리 후에도 벽 이중 겹침 없음. Fixed Frame `map`.
- **지도 저장**: `ros2 run nav2_map_server map_saver_cli -f ~/map` → "Map saved successfully". **258 × 153 칸 @ 0.05 m → 약 12.9 m × 7.7 m**. free_thresh 0.25, occupied_thresh 0.65.
- **Nav2 구조**: map_server → AMCL → planner_server(NavFn, Dijkstra/A*) → controller_server(DWB) → 로봇. costmap(inflation), bt_navigator(복구: 회전 · 후진 · 대기).
- **Nav2 결과**: `navigation2.launch.py map:=$HOME/map.yaml` → 2D Pose Estimate(AMCL 파티클 수렴) → Nav2 Goal → **Feedback: reached, Distance remaining 0.00 m, Recoveries 0**. 로그 "Reached the goal!" → "bt_navigator: Goal succeeded". 영상 슬라이드 있음.
- **문제 해결**: Nav2 실행 중 RViz · Nav2 노드 종료 — 원인: 노트북 성능 부족(costmap · 경로 계획 · AMCL · RViz 모두 노트북에서 처리) — 해결: 노트북 교체 (호스트명 `sh-16TD90P-GX56K` → `wjdcodbs-960XFG`). 확인 포인트: 자율주행부터는 노트북 사양이 주행 안정성에 직접 영향.
- **향후 계획**: 10주차 Navigation 심화(Costmap, AMCL, NavFn/Smac, DWB/MPPI, BT, Waypoint) → 11주차 로봇팔 스터디 ①(구조 · 하드웨어) → 12주차 로봇팔 스터디 ②(FK/IK, DH, MoveIt 2, ros2_control, Pick-and-Place 설계) → 13주차 TurtleBot3 장착 · 기본 제어(펌웨어 waffle → turtlebot3_manipulation) → 14주차 이동 + 팔 통합 데모. "완제품 로봇팔 수령(조립 생략)", 장착 후 무게중심 변화로 주행 재확인.
  - **[참고]** 실제 10주차는 Navigation 심화 대신 로봇팔 스터디 · 시나리오로 바로 넘어감 (계획 변경).

### 10주차 — `TURTLEBOT3_MANIPULATOR-X_10주차` (로봇팔 스터디 · 시연 시나리오 검토, 10/27~11/2)

- **요약**: OpenMANIPULATOR-X 스터디(완료), 시연 주제 = 약품 배송(검토), 인식 = D435i + ArUco + 깊이 보정 + YOLO 분류(검토), 구현 = MoveIt 2 + 순서 제어 노드(검토), 장착 계획(검토), 일정 수립(완료). "지금은 TurtleBot3 없이 로봇팔만으로 진행".
- **시연 시나리오 — 약품 배송**: ① 요청(예: '약품 A → 배송 위치 1') ② 인식(YOLO 약품 종류 + ArUco 위치 · 방향 + 깊이 보정, 요청과 다른 약은 집지 않음) ③ 집기(경로 계획으로 접근 → 직선 접근 → 파지 → 들어올림) ④ 운반(joint1 회전) ⑤ 놓기 · 복귀. 보관대에 약통 **A · B · C · A** 배치 — 같은 약 두 개라 골라 집는 과정이 드러남.
- **용어 정리**: MoveIt 2(move_group), SRDF, Planning Scene, OMPL · RRT-Connect, Cartesian Path(fraction 0~1), FK/IK, ros2_control, FollowJointTrajectory, joint_trajectory_controller, GripperCommand, U2D2 / OpenCR, ArUco, YOLO · 전이학습.
- **OpenMANIPULATOR-X 구성**: joint1~4 + 그리퍼, XM430 ×5 데이지체인. joint1 몸통 회전, joint2~4 어깨 · 팔꿈치 · 손목 상하(좌우 회전 불가). PC–U2D2(USB), 장착 시 OpenCR. 패키지 `open_manipulator`(단독) / `turtlebot3_manipulation`(장착 시). "새로 추가되는 것은 ros2_control과 MoveIt 2".
- **기구학 · MoveIt 2**: 4축이라 위치 + 상하 각도만, IK 해 보통 2개(팔꿈치 위/아래). 큰 이동은 MoveIt 경로 계획, 약통 앞 접근 · 후퇴는 Cartesian Path.
- **장착 · 고정 계획**: 받침판 고정 → 장착 시 상판 뒤쪽, 카메라는 그리퍼(손목) 위 같은 방향, 브래킷 제작, 위치 정해지면 URDF에 카메라 추가.
- **인식 방법 5단계**: 데이터 수집 → YOLO 전이학습(train/val/test, mAP · 혼동 행렬) → 추론 → ArUco(마커 ID와 YOLO 클래스가 같을 때만 확정) → 깊이 보정(align, TF). "두 결과가 다르면 집지 않아 잘못된 약이 배송되는 일을 막음".
- **구현 방식 비교**: MoveIt 2 경로 계획 + 직선 접근(좋음) / 직접 IK + 관절 궤적(단점이 큼) / 저장 자세 재생(대기 · 인식 자세에만). 결론: MoveIt 2 + 순서 제어 노드, 그리퍼는 GripperCommand.
- **일정**: 11주차(11/3~11/9) 고정 · 카메라 · 마커 인식 · 약통 1개 집기 · YOLO, 12주차(11/10~11/16) 시나리오 통합 · 성공률. 매주 화요일 발표.

### 11주차 — `TURTLEBOT3_MANIPULATOR-X_11주차` (로봇팔 구동 · 카메라 장착 · YOLO · Jetson, 11/3~11/9)

- **요약**: 로봇팔 bringup · MoveIt 2 · Servo 키보드 제어(완료), 와플 플레이트 고정 + D435 그리퍼 장착(완료), YOLO 전이학습 mAP50 0.768(완료), Jetson Orin Nano JetPack 6.2.3 설치(진행), 마커 인식 · 약통 집기는 12주차로 이월.
- **로봇팔 고정**: TurtleBot3 와플 플레이트 위 볼트 체결, U2D2 · 전원 보드로 PC 연결.
- **bringup**: `ros2 launch open_manipulator_x_bringup hardware.launch.py start_rviz:=true` — /dev/ttyUSB0, 1 Mbps, OpenManipulatorX System 로드, Status: Ok, Fixed Frame world.
- **MoveIt 2**: move_group.launch.py, moveit_rviz.launch.py. 로그 `[WARN] end_effector_link … no collision geometry`, `[ERROR] /recognize_objects not available` (물체 인식 기능 미사용 시 출력).
- **Servo 키보드 제어**: moveit_servo + open_manipulator_x_teleop. 키 1/q~4/r = Joint1~4 ±, o/p = 그리퍼 열기/닫기. 확인 필요: "Objects in collision: link2, link5" 경고 반복. 구동 영상 촬영.
- **카메라 거치대 3D 프린팅**: `stand_rs-d435_s01.stl`, 약 25 × 38 × 53 mm, 약 7.0 cm³, 삼각형 4,736개. 그리퍼 위 같은 방향, 그리퍼 브래킷에 볼트 체결.
- **YOLO 전이학습 (사람 데이터)**: Roboflow Universe human 데이터셋(by Meraki), 3,202장, child · man · woman, CC BY 4.0. yolov8n.pt, 30 epoch, batch 32, imgsz 640, AdamW, Colab Tesla T4. mAP50 약 0.33 → 0.77.
  - 검증(valid 639장 · 1,142 객체): **mAP50 0.768, mAP50-95 0.397, P 0.706, R 0.720**. child 0.809 / man 0.756 / woman 0.737 (mAP50). 추론 5.3 ms/이미지(T4).
  - D435 실시간: `yolo predict model=best.pt source=0 show=True`, 입력 480×640, man 0.86, 약 36~40 ms, 약 25 FPS (노트북).
- **Jetson Orin Nano 설치**: Balena Etcher vs **NVIDIA SDK Manager**(선택). Samsung T7 SSD에 설치, FC REC–GND 점퍼로 리커버리. lsusb `0955:7523 APX`(리커버리) / `0955:7035`(플래시용 임시) / `0955:7020`(정상, 192.168.55.1 SSH). Orin Nano 8GB dev kit (P3767-0005), JetPack 6.2.3 (Ubuntu 22.04), Manual Setup, Pre-Config, Storage USB.
- **트러블슈팅**

| 증상 | 원인 | 해결 |
|---|---|---|
| `sdkmanager: command not found` | Windows용 .exe를 받음 | Ubuntu용 .deb를 apt로 설치 |
| lsusb에 NVIDIA 장치 없음 | 점퍼가 PWR BTN 쪽 | GND · FC REC로 옮김 → APX 인식 |
| 다운로드 Error | 와이파이 불안정 | 네트워크 변경 후 RETRY |
| not in recovery mode or normal mode | Automatic Setup, 보드가 7035 상태로 멈춤 | 전원 재시작 + Manual Setup |
| Flash failure (2% · 18%) | T7이 읽기 전용 (/dev/sda) | T7 보안 기능 해제 |
| Install 단계 Could not detect a board | 보드가 T7으로 부팅 못 함 | UEFI 부팅 순서 USB 1순위 |

  - 원인 분석: "Can't write to /dev/sda, because it is opened read-only." 보안 해제 전 RO=1, sda1 72.9 MB만 / 해제 후 RO=0, 931.5 GB. 삼성 T7 비밀번호 설정 시 작은 읽기 전용 영역만 노출.
  - 설치 이후: Boot Maintenance Manager로 부팅 순서 → `ssh chaechae@192.168.55.1` → `sudo apt install nvidia-jetpack` → `sudo apt install ros-humble-ros-base`.
- **다음 (12주차 계획)**: Jetson에 RealSense 설치, URDF에 카메라, ArUco 위치 + 거리 보정, 약통 1개 집기, 약통 YOLO 학습.

### 12주차 — `TURTLEBOT3_MANIPULATOR-X_12주차` (장착 · 고정 · YOLOv8 학습, 11/10~11/16)

- **요약 (모두 완료)**: Jetson을 TurtleBot3에 장착 · 환경 설정, 매니퓰레이터 고정 보강, OpenCR 펌웨어 ROS 1용 오업로드 → ROS 2용 재업로드, MoveIt 2에서 LDS-03과 충돌 없이 회전 확인, 약통 2개에 ArUco ID 0 · 1, YOLOv8 학습(62장).
- **Jetson**: ROS 2 Humble Desktop(ros-humble-desktop · ros-dev-tools), turtlebot3 · nav2_bringup · cartographer_ros, turtlebot3_manipulation 패키지 7개. 담당: 매니퓰레이터 · SLAM · Nav2 · YOLOv8.
- **노트북**: turtlebot3_ws 패키지 21개 빌드, **4 GB swap**, .bashrc(TURTLEBOT3_MODEL=waffle_pi, ROS_DOMAIN_ID=30), turtlebot3_manipulation 패키지 9개.
- **시스템 구성 (이번 주)**: 연산은 Jetson, 라즈베리파이 · OpenCR은 노트북에서 SSH. OpenCR은 바퀴 · 팔 모터(TTL).
- **매니퓰레이터 고정**: ROBOTIS 지정 장착 위치, 베이스 옆에 LDS-03.
- **bringup 오류**: `turtlebot3_manipulation_bringup` → 로그 `Not connected manipulator`, `Incorrect status packet` 반복. 원인: OpenCR에 ROS 1용 펌웨어 업로드. 해결: `update.sh`로 ROS 2용 `turtlebot3_manipulation.opencr` 재업로드 → MoveIt 2 RViz에서 구동 확인.
- **MoveIt 2 RViz**: Fixed Frame base_footprint, Planning Group arm, Velocity/Accel Scaling 0.10, Collision-aware IK. TurtleBot3 + 팔 결합 모델 표시. 회전 시 LDS-03 충돌 없음.
- **ArUco**: 크기가 다른 약통 2개, ID 0 · ID 1. YOLO는 `pill` 1클래스로 위치만, 종류는 마커 ID로 구분 (10주차 계획인 "YOLO가 약품 종류 분류"에서 변경).
- **YOLOv8 데이터셋**: Roboflow v1, 62장, 640×640(Stretch), Train 49(79%) / Valid 12(19%) / Test 1(2%).
- **학습 결과 (약 150 epoch, 그래프에서 읽은 값)**: Precision 약 1.00, Recall 약 0.94, **mAP50 약 0.93**, mAP50-95 약 0.93 (약 0.77 → 0.93). 검증 이미지: 가까운 거리 pill 1.0, 먼 거리 0.8 · 0.9. "Valid 12장 기준 → D435 실시간 영상으로 추가 확인 필요".
- **다음**: 13주차 D435 · URDF 카메라, YOLOv8 실시간, ArUco 위치 보정, 약통 1개 집기 / 14주차(11/24~11/30) YOLO+ArUco 교차 확인, 순서 제어 노드, SLAM · Nav2 연동, 성공률.

### 13주차 — `TURTLEBOT3_MANIPULATOR-X_13주차` (마커 인식 · 집기 · 지도, 11/17~11/23)

- **요약**: D435i · ArUco(Orin, 20 mm 마커, 평평한 카드) 완료, 카메라 장착 좌표 보정(pitch 포함) 완료, 그리퍼 방향 반전 수정 · 잡힘 판정 값 측정 완료, **선반 앞 정렬 → 약통 집기 → 후진 (Nav2 없이) 4회 연속 성공**, 라즈베리파이 시계 동기화, Orin에서 Cartographer 지도(실제 데모 환경 아님), Orin에서 Nav2 · 지점 등록. 실패 원인 4가지(마커 인쇄 · 부착, 카메라 기울기, 그리퍼 방향, 좌우 오차)를 하나씩 해결.
- **시스템 구성**: "영상은 Orin 안에서만 처리하고, Wi-Fi로는 마커 번호 · 좌표만 전송". D435i —USB— Orin(인식 · SLAM · Nav2) —Wi-Fi— 노트북(미션 · RViz) —Wi-Fi— 라즈베리파이(bringup · 라이다) —USB— OpenCR(바퀴 · 관절).
  - Orin: D435i 드라이버, ArUco, YOLOv8 사람 인식, Cartographer, Nav2 — marker_size 0.020, **YOLO GPU 15 fps**.
  - 노트북: 미션 노드(정렬 · 집기 · 후진), 조정 도구(tool), RViz.
  - 라즈베리파이: turtlebot3_manipulation bringup(바퀴 · 팔 · 라이다), NTP 동기화.
- **문제 ① 마커 인식 실패**
  - 증상: 30 cm 앞에서 검출 **0.5초 간격 20회 중 0회**, 마커 한 변 52 px (25 mm면 69 px), 윗변 휨 약 2 px, 칸당 약 9 px.
  - 원인: 25 mm가 아닌 **20 mm로 인쇄** + 둥근 약통에 감아 붙여 휨.
  - 해결: `marker_size:=0.020`, 두꺼운 종이 평평한 카드 → **20회 중 20회**, 40회 측정 범위 0.1 mm 이하.
- **문제 ② 카메라 위치 보정**
  - 증상 (팔 기준): x 실제 312 / 측정 320 (+8 mm), y 0 / +10 (+10 mm), **z 79 / 131 (+52 mm)**. 손목 각도 look 0.65 rad와 0.80 rad 모두 높이 오차 +52.4 mm → 손목을 돌려도 오차가 같으므로 위치(xyz)가 아니라 **기울기 문제**. 원인: 카메라가 그리퍼보다 약 **11° 아래**를 보게 장착.
  - 방법: 마커 3위치 × 손목 2각도 = 6회 측정, 관절각 → 카메라 → 마커 좌표 최소제곱으로 위치 · 기울기 동시 추정.
  - 결과: **x 86, z 40 mm, pitch 10.9°**, 잔차 2.1 mm RMS, 새 위치 검증 4 mm 이내. **높이 오차 52 mm → 1 mm 안팎**, 풀이에 안 쓴 위치에서도 x · y · z 1 cm 이내.
- **문제 ③ 집기 실패 ("잡힌 것이 없다" 5회 연속)**
  - 정렬 오차 0.01 rad 이하, 마커 위치 1~2 mm 안에서 일정 → 인식 문제 아님.
  - 원인 3가지와 해결:

| 증상 | 원인 | 해결 |
|---|---|---|
| 닫힌 채로 접근, "닫기"에 오히려 벌어짐 | 그리퍼가 반대 방향으로 조립 (명령 · 읽은 값 모두 반대) | `gripper.invert` |
| 열고 접근해도 왼쪽 손가락에 걸림 | 카메라 좌우값 기준(바퀴 중심선)이 팔 축과 어긋남 | 카메라 y +15 mm |
| 그리퍼 아래쪽이 선반에 닿음 | 선반 두께 2 cm 미반영, 파지 높이 낮음 | z_offset +35 mm |

  - 그리퍼 값 판정: 열림 0.012 이상(4초) / 약통 잡음 +0.0126 / 빈손 닫힘 −0.0065 → **0.003 초과면 잡은 것**.
- **집기 시험 결과 (9회 시도)**

| 회 | 바꾼 것 | 닫은 뒤 값 | 결과 | 메모 |
|---|---|---|---|---|
| 1 | 처음 시도 (재시도 포함) | −0.0100 | 실패 | 닫힌 그리퍼로 약통을 밂 |
| 2 | z_offset +35 mm | −0.0100 | 실패 | 같은 원인 |
| 3 | 열림 확인 추가 | −0.0100 | 실패 | 읽는 값도 반대라 확인 통과 |
| 4 | 그리퍼 방향 반전 | −0.0064 | 실패 | 왼쪽 손가락에 걸림 |
| 5 | 같은 조건 재확인 | −0.0064 | 실패 | 같은 위치로 빗나감 (재현) |
| 6 | 카메라 y +15 mm | +0.0126 | 성공 | 잡고 · 들고 · 물러남 |
| 7 | 같은 자리 (촬영) | +0.0126 | 성공 | |
| 8 | 약통 위치 변경 | +0.0126 | 성공 | |
| 9 | 약통 위치 변경 | +0.0125 | 성공 | |

  결과: 설정 확정 후 **4/4 성공** (같은 자리 2회 + 위치 변경 2회). 집기 영상 42초.
  - **[참고]** 요약 슬라이드의 "4회 연속 성공"은 6~9회차.
- **문제 ④ 라즈베리파이 시계**: 10시간 늦음, NTP 서버가 예전 유선 Orin 주소(192.168.10.2)로 고정 → 인터넷 NTP로 변경. 노트북 기준, Orin −0.01 s, 라즈베리파이 −0.03 s / +0.01 s, 최대 차이 약 0.13 s (기준 0.5 s 이내). 이유: Cartographer · Nav2는 타임스탬프로 데이터를 맞추므로 시계가 다르면 데이터를 버림.
  - **[모호]** 시계 표의 열 배치가 텍스트 추출에서 섞여 정확한 값 대응이 불분명함 (요약은 "세 컴퓨터 차이 0.1초 이내", 상세는 "약 0.13 s").
- **SLAM 지도 (Orin, 실제 데모 환경 아님)**: 사전 점검(시계 차이 0.13 s, /scan 10 Hz, /odom · TF 정상, 팔 home). 1차 시도 — 주행 중 배터리 방전으로 저장 전 종료(오류 0건, 라이다 점 손실 약 0.1%). 2차 — 충전 후 다시 주행 · 저장. **4.55 × 7.10 m (91 × 142칸)**, 원점 = 대기 위치 (0, 0). 벽 한 겹, 위쪽 통로 끝은 미주행으로 열림.
- **Nav2 지점 등록 (Orin)**: `tool where`로 좌표 읽기. 대기 위치 (0, 0, 0°), **선반 앞 (0.52, −0.78, −84°)** 등록, 탐색 지점(사람 찾기용) 등록 예정. 대기 → 선반 약 0.94 m, 선반 앞면까지 약 0.45 m(로봇 앞면), 기준(README) 35~45 cm.
- **약 선택 앱 (안드로이드)**: 폰 앱 → Wi-Fi(HTTP) → 노트북 연결 프로그램 → ROS 토픽. 노란색 · 검은색 버튼 → 확인 창 → 마커 번호 `/order`, 미션 8단계 1초마다 표시 `/mission/state`, 취소 `/mission/cancel`, 수동 조종(바퀴 누르는 동안만, 팔 자세, 그리퍼). 가짜 로봇(시험 모드)으로 화면 · 버튼 확인, 실제 로봇 연결은 14주차.
- **14주차 계획**: 실제 데모 장소 SLAM 지도 · 지점 등록 → Nav2로 선반 이동 → 집기 연결 → **YOLOv8 사람 인식 → 사람 앞 0.8 m 이동 → 건네기** → 앱 연결 → 전체 시나리오 반복 시험 · 성공률.

### 14 · 15주차 — 자료 없음
- 계획만 있음 (13주차 자료 및 제안 발표 참고).

---

## 3. 시스템 구성 (도식 자료 2종)

### 3-1. `시스템구성_현재기준_v2` — "연산은 노트북과 Jetson이, 실시간 제어는 OpenCR이 나누어 담당한다."

| 계층 | 장치 | 역할 |
|---|---|---|
| 상위 | 노트북 (원격 PC) | 명령 입력, RViz, SLAM(Cartographer) · Nav2 · MoveIt 2 연산 |
| 영상 | Jetson Orin Nano | D435i 영상 처리, YOLOv8 · ArUco 인식 |
| 중위 | 라즈베리파이 4 (SBC) | ROS 2 노드, 센서 토픽 발행, 명령을 OpenCR로 중계 |
| 하위 | OpenCR 1.0 (MCU) | 바퀴 · 팔 모터 실시간 제어, IMU, 전원 분배 |
| 구동 | XM430-W210 ×2 (ID 1, 2) | 바퀴 구동 · 엔코더 |
| 구동 | OpenMANIPULATOR-X (XM430-W350 ×5, ID 11~15) | 관절 4축 + 그리퍼, 집기 · 건네기 |
| 센서 | LDS-03 (USB2LDS 보드 경유) | /scan (지도, 위치 추정, 장애물) |
| 센서 | RealSense D435i (손목) | 컬러 · 뎁스 → 제품 · 사람 인식, 거리 |
| 전원 | 리튬폴리머 11.1 V | OpenCR 거쳐 분배 |

연결: 노트북 –Wi-Fi– 라즈베리파이 –USB– OpenCR –TTL ×2– 바퀴 / 팔 모터, LiDAR –USB– 라즈베리파이, D435i –USB 3.0– Jetson –Wi-Fi– 노트북.

### 3-2. `전체연결구조_현재기준_v2`
- 노트북(조종 · SLAM · Nav2 · MoveIt 2) —Wi-Fi— 라즈베리파이 4(SBC · ROS 2 노드) —USB— OpenCR 1.0(모터 제어 · IMU · 전원) —TTL ×2— 바퀴 모터 ×2 (XM430-W210 ID 1/2) / —TTL 3핀— 로봇팔 모터 ×5 (XM430-W350 ID 11~15).
- LDS-03 (360° → /scan) —UART → USB— 라즈베리파이.
- Jetson Orin Nano(영상 처리 · YOLO · ArUco) —Wi-Fi— 노트북, D435i(손목, 컬러 + 뎁스) —USB 3.0— Jetson.
- 배터리 11.1 V 리포 1800 mAh → OpenCR(11.1 V) → 라즈베리파이 5 V 전원.

### 3-3. 데이터 흐름 (도식 + 13주차 기준)
- 주문: 폰 앱 → HTTP → 노트북 → `/order` (마커 번호) → 미션 노드 → `/mission/state` 피드백, `/mission/cancel`.
- 인식: D435i → Orin(ArUco · YOLO) → Wi-Fi로 마커 번호 · 좌표만 노트북에 전송.
- 주행: 라즈베리파이 bringup → /scan, /odom, TF → SLAM/Nav2 → /cmd_vel → OpenCR → 바퀴.
- 팔: MoveIt 2 / ros2_control → OpenCR → XM430-W350.

### 3-4. 도식 간 차이 **[모호]**
- "현재기준_v2" 두 도식(및 제안 발표)은 **SLAM · Nav2 · MoveIt 2를 노트북**에서, Jetson은 영상만 담당한다고 적음.
- 12주차는 Jetson이 "매니퓰레이터 · SLAM · Nav2 · YOLOv8" 담당, 13주차는 Orin이 "인식 · SLAM · Nav2", 노트북은 "미션 · RViz"를 담당한다고 적음. 즉 13주차 실제 구성은 도식과 다름. 최종 발표에는 13주차 구성이 최신으로 보이나, 어느 쪽이 최종인지는 슬라이드만으로 확정 불가.
- 카메라 표기: 11주차 "D435"(거치대 이름 rs-d435), 12주차 "D435i"/"D435" 혼용, 13주차 "D435i".

---

## 4. 반복해서 나온 문제와 해결

| 주차 | 문제 | 원인 | 해결 |
|---|---|---|---|
| 5 | /scan 데이터 미수신 | 3주차에 LDS_MODEL=LDS-01로 설정, 실물은 LDS-03 | LDS_MODEL=LDS-03 |
| 5 | bringup 실패 `PackageNotFoundError` | LDS-03 전용 `coin_d4_driver` 미설치 | 소스 clone 후 colcon build |
| 5 | RViz 점군 미표시 | QoS 불일치 (/scan BEST_EFFORT vs RViz RELIABLE) | RViz Reliability를 Best Effort로 |
| 5 | SSH 접속 불가 | 핫스팟 재시작으로 IP 대역 변경 | `nmap -sn`으로 IP 재탐색 (중간발표: 전용 공유기 전환 검토) |
| 5 | 주행 중 노드 종료 | 배터리 11.2 V, OpenCR 저전압 보호 | 충전, 12 V 어댑터 유선 구동, 주행 전 전압 확인 |
| 중간 | (예방) 라즈베리파이 빌드 메모리 부족 | — | 2 GB swap (12주차 노트북 4 GB swap) |
| 9 | Nav2 실행 중 RViz · Nav2 종료 | 노트북 성능 부족 (연산 집중) | 노트북 교체 |
| 11 | MoveIt Servo "Objects in collision: link2, link5" 반복 | 현재 자세가 충돌로 판정 | "확인 필요"로만 기록 (해결 미기재) |
| 11 | `sdkmanager: command not found` | Windows용 .exe | Ubuntu .deb를 apt로 설치 |
| 11 | lsusb에 NVIDIA 장치 없음 | 점퍼 위치 오류 (PWR BTN) | GND · FC REC 점퍼 |
| 11 | SDK Manager 다운로드 Error | Wi-Fi 불안정 | 네트워크 변경 후 RETRY |
| 11 | not in recovery mode or normal mode | Automatic Setup, 7035 상태 정지 | 전원 재시작 + Manual Setup |
| 11 | Flash failure (2% · 18%) | Samsung T7 보안 잠금 → 읽기 전용 | T7 보안 해제 (RO 1 → 0) |
| 11 | Could not detect a board | T7로 부팅 못 함 | UEFI 부팅 순서 USB 1순위 |
| 12 | `Not connected manipulator`, `Incorrect status packet` | OpenCR에 ROS 1용 펌웨어 업로드 | `update.sh`로 ROS 2용 `turtlebot3_manipulation.opencr` |
| 13 | ArUco 검출 0/20 | 20 mm로 인쇄 + 둥근 약통에 휘어 부착 | `marker_size:=0.020`, 평평한 카드 → 20/20 |
| 13 | 마커 높이 오차 +52 mm | 카메라가 약 11° 아래로 장착 (기울기) | 6회 측정 최소제곱 → pitch 10.9°, 오차 1 mm 안팎 |
| 13 | 닫힌 채 접근 / "닫기"에 벌어짐 | 그리퍼 반대 방향 조립 | `gripper.invert` |
| 13 | 왼쪽 손가락에 걸림 | 카메라 좌우 기준(바퀴 중심선)과 팔 축 어긋남 | 카메라 y +15 mm |
| 13 | 그리퍼가 선반에 닿음 | 선반 두께 2 cm 미반영 | z_offset +35 mm |
| 13 | 라즈베리파이 시계 10시간 늦음 | NTP 서버가 예전 유선 Orin 주소(192.168.10.2) | 인터넷 NTP, 차이 약 0.13 s 이내 |
| 13 | SLAM 1차 시도 중단 | 주행 중 배터리 방전 | 충전 후 재주행 |

**반복 패턴**
- **설정값 불일치**: LDS_MODEL(LDS-01 vs LDS-03), OpenCR 펌웨어(ROS 1 vs ROS 2, waffle vs turtlebot3_manipulation), marker_size(25 vs 20 mm). 중간발표의 교훈: "환경 변수는 센서를 자동 인식하지 않고 설정값대로 드라이버를 띄운다".
- **네트워크 / IP**: 핫스팟 IP 변경(5주차), NTP 주소 고정(13주차).
- **배터리**: 11.2 V 저전압 보호(5주차), SLAM 중 방전(13주차).
- **연산 자원**: 라즈베리파이 swap(3주차), 노트북 교체(9주차), 노트북 swap(12주차), 이후 Jetson으로 연산 이동.
- **기구 · 장착 오차**: 카메라 기울기, 그리퍼 방향, 좌우 기준, 선반 두께 — 13주차에 측정값 기반으로 하나씩 해결.

---

## 5. 발표에 쓸 만한 포인트 (슬라이드에 있는 내용만)

**전후 비교 (Before → After)**
- ArUco 검출률 **0/20 → 20/20**, 40회 측정 흔들림 0.1 mm 이하 (13주차).
- 카메라 높이 오차 **+52 mm → 1 mm 안팎**, 보정값 pitch 10.9°, 잔차 2.1 mm RMS, 새 위치 검증 4 mm 이내 (13주차).
- 집기: 처음 5회 실패 → 원인 3개 수정 후 **4/4 연속 성공**, 잡힘 값 +0.0126으로 매번 같음, 영상 42초 (13주차). 9회 시도 표는 "고칠 때마다 실패 모습이 달라짐"을 보여 주는 좋은 자료.
- 라즈베리파이 시계 10시간 차이 → 세 컴퓨터 약 0.13 s 이내 (13주차).
- 5주차 문제 5건 → 모두 해결, 이후 /scan · /odom · TF 확보 (중간발표).
- Nav2 노트북 교체 전 종료 → 교체 후 목표 도달 (9주차).
- YOLO 학습 곡선: 사람 mAP50 약 0.33 → 0.77 (11주차), 약통 mAP50-95 약 0.77 → 0.93 (12주차).

**핵심 숫자**
- Nav2: Distance remaining 0.00 m, Recoveries 0, "Reached the goal!" (9주차).
- 연구실 지도 258 × 153칸, 약 12.9 × 7.7 m, 0.05 m/칸 (9주차); Orin 지도 4.55 × 7.10 m, 91 × 142칸 (13주차).
- YOLO 사람: mAP50 0.768, mAP50-95 0.397, P 0.706, R 0.720, T4 5.3 ms, 노트북 D435 약 25 FPS; Orin GPU 15 fps (13주차).
- YOLO 약통: 62장, 약 150 epoch, P 약 1.00, R 약 0.94, mAP50 약 0.93.
- 로봇 상수: 바퀴 반지름 0.033 m, 바퀴 간격 0.287 m, LDS-03 0.05~12 m · 10 Hz, 자이로 캘리브레이션 5초, Goal Velocity 104번지, OpenCR = 다이나믹셀 ID 200, XM430 4096 펄스/회전(0.088°).
- 팔 해석: 최대 도달 0.38 m, 가반하중 500 g, 정지 토크 4.1 N·m, 조작성 좋은 구간 높이 0.10~0.25 m · 거리 0.28~0.36 m, det J = r · a₂ · a₃ · cos(θ₃ − β).
- 선반 앞 지점 (0.52, −0.78, −84°), 대기 → 선반 약 0.94 m, 선반까지 약 0.45 m (기준 35~45 cm).
- 3D 프린팅 거치대 25 × 38 × 53 mm, 7.0 cm³.

**구조 · 설계 근거 (설명용 슬라이드로 좋음)**
- ROS 2 배포판 선정표 (Noetic / Foxy / Jazzy / Humble) — 매니퓰레이션 지원 + 지원 기간 (중간발표).
- 속도 명령 하나가 4개 통신 구간을 거쳐 모터까지 (Wi-Fi DDS → USB → TTL, 라이다 UART) (중간발표).
- SLAM 알고리즘 비교와 Cartographer 선택 이유 (9주차).
- 로봇팔 구현 방식 비교 (MoveIt 2 + 직선 접근 vs 직접 IK vs 저장 자세) → MoveIt 2 + 순서 제어 노드 (10주차).
- 인식 역할 분담: YOLO = 무엇(사람/약통 위치), ArUco = 종류 · 위치 · 방향, 깊이 = 거리 (10 · 12주차). 12주차에 YOLO는 `pill` 1클래스, 종류는 마커 ID로 바뀜.
- "영상은 Orin 안에서만 처리하고 Wi-Fi로는 마커 번호 · 좌표만 전송" (13주차).
- 카메라 기울기 진단 논리: "손목을 돌려도 오차가 같다 → 위치가 아니라 기울기 문제" (13주차).
- 시계 동기화가 필요한 이유 (타임스탬프로 데이터를 맞추는 Cartographer · Nav2) (13주차).
- 약 선택 안드로이드 앱: /order, /mission/state(8단계), /mission/cancel, 수동 조종 (13주차, 실제 로봇 연결은 14주차 예정).

**영상 · 사진 자료가 있다고 표시된 슬라이드**
- 9주차 Nav2 자율주행 영상, 11주차 로봇팔 키보드 제어 영상, 13주차 집기 영상(42초), 조립 · 카메라 장착 · RViz · 지도 · Roboflow · results.png 사진.

---

## 6. 빠진 부분 · 주의 사항
- 2, 7, 8, 14, 15주차 자료 없음. 14주차 계획(데모 장소 지도, Nav2 → 집기 연결, 사람 인식 · 0.8 m 접근 · 건네기, 앱 실연결, 성공률 측정)의 실제 결과는 슬라이드에 없음.
- 제안 발표의 MATLAB 해석(자코비안 검증 외 동역학 · 궤적 비교 결과)은 계획으로만 있고 결과 자료는 없음. "det J 해석식을 MATLAB 수치 자코비안과 비교해 일치 확인"만 결과로 적혀 있음.
- 9주차에 계획한 "Navigation 심화 스터디"(10주차)와 "오도메트리 오차 측정"(5 · 6주차 계획), "장착 전후 주행 오차 비교"(중간발표)는 실시한 기록이 없음.
- 주차 번호가 자료마다 어긋남: "1주차" 자료 내용 = 중간발표 기준 2주차; 제안 ①의 "1~3주차" = 제안 ② · 주간자료의 13~15주차.
- 13주차의 집기는 Nav2 없이 "선반 앞 정렬"로 수행; Nav2 이동 + 집기 연결은 14주차 계획.

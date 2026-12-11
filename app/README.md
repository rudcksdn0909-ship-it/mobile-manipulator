# 약 선택 앱

| 폴더 | 내용 |
|---|---|
| `android/` | 안드로이드 앱 소스 (Android Studio 프로젝트, Java, 패키지 `com.chanwoo.pillrobot`, 화면 1개) |
| `bridge/app_bridge.py` | 노트북에서 돌리는 연결 프로그램. 앱(HTTP 8080) ↔ ROS 토픽 (최신본) |
| `PillRobot-debug.apk` | 빌드된 앱 (debug) |

- 앱 기능: 노트북 IP 입력·연결 상태, 약 선택(노란색/검은색) → 확인 → 주문, 진행 단계 표시, 취소, 수동 조종(바퀴·팔 자세·그리퍼)
- 약 색과 마커 번호는 `app_bridge.py`의 `ITEMS`에서 정한다 (지금: 검은색 = 0번, 노란색 = 1번)
- 빌드: Android Studio로 `android/`를 열거나 `./gradlew assembleDebug` (minSdk 28, targetSdk 36)
- 실행: 노트북에서 ROS를 source 한 뒤 `python3 -u app_bridge.py`, 앱 IP 칸에 노트북 IP
- 로봇 없이 화면 시험: `python3 app_bridge.py --fake`

# Mobile Manipulator — 약통 전달 로봇

TurtleBot3 Waffle Pi + OpenMANIPULATOR-X로 만든 모바일 매니퓰레이터.
**앱에서 약을 고르면 로봇이 선반으로 가서 약통을 집고, 주변을 돌며 가장 가까운 사람을 찾아가 건넨 뒤, 사람이 약통을 빼 가면 알아채고 대기 위치로 돌아온다.**
(2026년 2학기, 산업의료원 관련 프로젝트. 2026-11-26 전 과정 자동 시연 성공)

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

## 실행 (요약)
```bash
# 노트북 (로봇을 원점에 놓고)
scripts/demo_check.sh      # 점검
scripts/demo_start.sh      # 라즈베리파이 bringup + 오린 시연, "준비 완료"까지
# 주문: 앱에서 약 선택, 또는
ssh <orin> 'source /opt/ros/humble/setup.bash; source ~/pill_ws/install/setup.bash; ROS_DOMAIN_ID=30 ros2 run pill_delivery tool order 0'
scripts/demo_stop.sh all   # 끄기
```
자세한 순서: `docs/demo_commands.txt`, 패키지 설명: `pill_delivery/README.md`, 날짜별 기록: `pill_delivery/HANDOFF.md`.
스크립트 안의 IP(`PI=`, `ORIN=`)는 네트워크에 맞게 바꾼다.

## 빌드·시험
```bash
cd ~/pill_ws/src && ln -s <이 저장소>/pill_delivery .
cd ~/pill_ws && colcon build --packages-select pill_delivery
cd src/pill_delivery && python3 -m pytest test -q    # 52 passed
```

## 알려진 한계
- 라즈베리파이 `ros2_control_node`가 가끔 종료됨("There is no status packet!" 뒤 stack smashing). 다시 켜서 대처
- 정렬·물러나기·제자리 회전은 라이다를 보지 않음, 로봇을 원점에 정확히 놓아야 함
- "가장 가까운 사람"에게 감(특정인 식별 없음)
- 자세한 내용: `docs/project_summary.md` 9장

## 이 저장소에 없는 것

- 라즈베리파이 `hardware.launch.py`의 LDS-03 수정 파일 (내용은 `raspberry_pi/README.md`에 기록)
- YOLO 학습 노트북(Colab)과 학습 데이터 — 학습 결과 모델(`orin/models/best.pt`)만 있음
- 오린 파일 일부는 기록으로 재구성한 것 — `orin/README.md` 참고

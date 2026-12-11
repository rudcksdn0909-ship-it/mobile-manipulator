# Raspberry Pi 4 쪽

| 파일 | 위치 | 내용 |
|---|---|---|
| `run_bringup.sh` | `~/run_bringup.sh` | bringup 실행 (ROS_DOMAIN_ID=30, LDS-03). 노트북 `scripts/demo_start.sh`가 nohup으로 켜고 PID를 `~/bringup.pid`, 로그를 `~/bringup.log`에 남긴다 |

드라이버 수정분(그리퍼 전류 조절, open_loop)은 `../turtlebot3_driver_patch/`.

## 라즈베리파이에서 손으로 바꾼 것
1. **LDS-03 라이다 분기** — `hardware.launch.py`. 파일은 `../turtlebot3_driver_patch/modified/turtlebot3_manipulation_bringup/launch/`에 있다 (기록으로 재적용, 줄 위치 일치 확인).
2. **CycloneDDS 설정 해제** — `~/.bashrc`의 `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` 두 줄 주석 처리
   (살아 있으면 `eth0: does not match an available interface`로 모든 노드가 죽음).
3. **시계 동기화** — RTC가 없어 시계가 틀어짐. NTP 서버를 `0.kr.pool.ntp.org 1.kr.pool.ntp.org time.google.com`으로 설정
   (`ros-direct.conf`, 원본 `~/ros-direct.conf.bak`). 세 컴퓨터 차이 0.13 s 이내 확인.
4. **OpenCR 펌웨어** — ROS 2용 `turtlebot3_manipulation` V230127R1
   (`~/opencr_update && ./update.sh /dev/ttyACM0 turtlebot3_manipulation.opencr`). 점검: 노트북 `scripts/opencr_check.sh`.

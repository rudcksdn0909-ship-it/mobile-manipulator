# Jetson Orin Nano 쪽 파일

오린에서는 `~/pill_ws/` 아래에 이렇게 둔다.

| 이 저장소 | 오린 위치 | 내용 |
|---|---|---|
| `site/site.yaml` | `~/pill_ws/site/site.yaml` | 시연 장소 좌표 (원점, 선반 앞, 탐색 지점) |
| `site/nav2_params.yaml` | `~/pill_ws/site/nav2_params.yaml` | Nav2 파라미터 (도착 허용 오차만 0.08 m / 0.10 rad로 줄임) |
| `maps/map.yaml`, `map.pgm` | `~/pill_ws/maps/` | 시연 장소 지도 (Cartographer, 0.05 m/칸, 210 × 227칸) |
| `models/best.pt` | `~/pill_ws/models/best.pt` | 사람 인식 YOLOv8n (3클래스 child/man/woman, mAP50 0.768) |
| `run_demo.sh` | `~/pill_ws/run_demo.sh` | 시연 실행 스크립트: 점검(필요 파일·빌드 여부·/joint_states 수신·시계 차이 0.5초·중복 노드) 후 `demo.launch.py` 실행. **재구성본** (아래 참고) |

## 주의
- 올릴 때 오린이 꺼져 있어서 노트북에 있던 사본과 기록으로 모았다.
  - `site.yaml`: 오린 파일 내용을 그대로 옮김
  - `nav2_params.yaml`: 원본 `turtlebot3.yaml`에 기록된 [pill] 변경 3줄을 적용해 재구성
  - `map.*`: 노트북 사본(크기·origin이 시연 때 Nav2 지도와 같음)
  - `best.pt`: 노트북 사본(크기 동일). 오린 파일과 직접 대조는 못 함
  - `run_demo.sh`: 오린에서 읽어 둔 앞부분(점검 ~ /joint_states 판정)은 원본 그대로, 뒷부분(시계 차이·중복 노드 판정, launch 실행)은 실행 로그의 문구와 동작으로 재구성
- 오린을 켤 수 있으면 위 파일들을 오린 원본과 비교해 다르면 원본으로 바꾼다.

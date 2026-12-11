# TurtleBot3 Manipulation 드라이버 수정분

라즈베리파이의 `~/turtlebot3_ws/src/turtlebot3_manipulation`(ROBOTIS 배포판, ROS 2 Humble)에 적용한 변경이다. 원본 전체는 올리지 않고 바뀐 파일만 둔다.

| 폴더 | 내용 |
|---|---|
| `original/` | 수정 전 파일 |
| `modified/` | 수정 후 파일 (같은 상대 경로에 덮어쓴다) |
| `gripper_current_control.diff` | 전체 변경 내용 |

## 바꾼 것
1. **그리퍼 전류 상한 조절 (2026-11-26)**
   - `opencr.cpp/.hpp`: 그리퍼 전류 상한(OpenCR 주소 340)을 값으로 받아 쓰고, 실제 전류(주소 272)를 읽는 함수 추가
   - `turtlebot3_manipulation_system.cpp/.hpp`: `gripper_left_joint/effort` 명령 인터페이스(0~80, 바뀔 때만 씀)와 상태 인터페이스(실제 전류 → `/joint_states` effort) 추가
   - `hardware_controller_manager.yaml`, `base.launch.py`: `gripper_current_controller`(ForwardCommandController) 추가
   - 쓰는 법: `ros2 topic pub --once /gripper_current_controller/commands std_msgs/msg/Float64MultiArray "{data: [10]}"`
2. **바퀴 주행거리** (`hardware_controller_manager.yaml`): `open_loop: false` — 명령 속도 대신 바퀴 엔코더로 odom 계산
3. (11-16) `hardware.launch.py`에 LDS-03 분기 — 이 폴더에는 없음(라즈베리파이에서 직접 수정)

## 적용
```bash
cp -r modified/* ~/turtlebot3_ws/src/turtlebot3_manipulation/
cd ~/turtlebot3_ws && colcon build --symlink-install --packages-select turtlebot3_manipulation_hardware turtlebot3_manipulation_bringup
```

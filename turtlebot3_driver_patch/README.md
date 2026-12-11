# TurtleBot3 Manipulation 드라이버 수정분

라즈베리파이의 `~/turtlebot3_ws/src/turtlebot3_manipulation`(ROBOTIS 배포판, ROS 2 Humble)에 적용한 변경이다. 원본 전체는 올리지 않고 바뀐 파일만 둔다.

| 폴더 | 내용 |
|---|---|
| `original/` | 수정 전 파일 |
| `modified/` | 수정 후 파일 (같은 상대 경로에 덮어쓴다) |
| `driver_changes.diff` | 전체 변경 내용 |

## 바꾼 것
1. **그리퍼 전류 상한 조절 (2026-11-26)**
   - `opencr.cpp/.hpp`: 그리퍼 전류 상한(OpenCR 주소 340)을 값으로 받아 쓰고, 실제 전류(주소 272)를 읽는 함수 추가
   - `turtlebot3_manipulation_system.cpp/.hpp`: `gripper_left_joint/effort` 명령 인터페이스(0~80, 바뀔 때만 씀)와 상태 인터페이스(실제 전류 → `/joint_states` effort) 추가
   - `hardware_controller_manager.yaml`, `base.launch.py`: `gripper_current_controller`(ForwardCommandController) 추가
   - 쓰는 법: `ros2 topic pub --once /gripper_current_controller/commands std_msgs/msg/Float64MultiArray "{data: [10]}"`
2. **바퀴 주행거리** (`hardware_controller_manager.yaml`): `open_loop: false` — 명령 속도 대신 바퀴 엔코더로 odom 계산
3. **LDS-03 라이다** (`hardware.launch.py`, 11-16): `LDS_MODEL == 'LDS-03'`이면 `coin_d4_driver`의 `single_lidar_node.launch.py`를 켠다
   (원본은 LDS-01/02만 처리해 `lidar_launch referenced before assignment` 오류). 공식 `turtlebot3_bringup`과 같은 방식.
   라즈베리파이 원본 파일과 줄 위치(50·53행)가 같은 것까지 확인. 오린·라즈베리파이를 켜면 파일 전체를 한 번 대조할 것

## 적용
```bash
cp -r modified/* ~/turtlebot3_ws/src/turtlebot3_manipulation/
cd ~/turtlebot3_ws && colcon build --symlink-install --packages-select turtlebot3_manipulation_hardware turtlebot3_manipulation_bringup
```

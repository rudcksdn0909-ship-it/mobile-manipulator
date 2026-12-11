# SLAM 지도 만들기 — 복사해서 붙여 넣기 순서

노트북에서 터미널 5개(A~E)를 연다. 각 블록을 통째로 복사해 해당 터미널에 붙여 넣는다.
Wi-Fi가 바뀌어 주소가 달라지면 `10.110.157.84`(라즈베리파이), `10.110.157.102`(Orin)만 바꾼다.

---

## 0. (손으로) 로봇을 대기 위치에, 대기할 방향으로 놓는다. 배터리로 켠다. 케이블 없음.

## 1. 터미널 A — 라즈베리파이 bringup (끝까지 켜 둔다)
```bash
ssh -t turtlebot@10.110.157.84 'source /opt/ros/humble/setup.bash && source ~/turtlebot3_ws/install/setup.bash && export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-03 && ros2 launch turtlebot3_manipulation_bringup hardware.launch.py'
```
정상: `Joints and wheels torque ON` 이 나온다. 15초쯤 기다린다.

## 2. 터미널 C — 점검
```bash
export ROS_DOMAIN_ID=30; source ~/turtlebot3_ws/install/setup.bash; source ~/pill_ws/install/setup.bash
echo "[시계] 노트북";      timedatectl | grep synchronized
echo "[시계] 라즈베리파이"; ssh turtlebot@10.110.157.84 'timedatectl | grep synchronized'
echo "[시계] Orin";        ssh chae@10.110.157.102 'timedatectl | grep synchronized'
echo "[라이다]";   timeout 8 ros2 topic hz /scan | grep -m1 average
echo "[주행거리]"; timeout 8 ros2 topic hz /odom | grep -m1 average
echo "[팔]";       ros2 run pill_delivery tool joints
```
정상: 시계 세 줄 모두 `yes`, 라이다 약 10, 주행거리 약 18, 팔 관절값 `[0.0, -1.0, 0.7, 0.3]` 근처.
팔이 home이 아닐 때만 (팔이 움직인다):
```bash
ros2 run pill_delivery tool pose home
```

## 3. 터미널 B — Orin Cartographer
(Orin에 인식 launch가 켜져 있으면 그 터미널에서 먼저 Ctrl-C)
```bash
ssh -t chae@10.110.157.102 'source /opt/ros/humble/setup.bash && source ~/turtlebot3_ws/install/setup.bash && export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi && ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false'
```
정상: `Inserted submap (0, 0)`.

## 4. 터미널 D — RViz
```bash
export ROS_DOMAIN_ID=30; source ~/turtlebot3_ws/install/setup.bash
rviz2 -d $(ros2 pkg prefix turtlebot3_manipulation_cartographer)/share/turtlebot3_manipulation_cartographer/rviz/cartographer.rviz
```

## 5. 터미널 E — 키보드 조종
```bash
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=waffle_pi; source ~/turtlebot3_ws/install/setup.bash
ros2 run turtlebot3_teleop teleop_keyboard
```
`w`/`x` 앞뒤 속도, `a`/`d` 회전, `s` 또는 스페이스 = 정지. (이 창을 클릭해 둔 상태에서 누른다)
천천히, 회전도 느리게. 선반 앞과 사람이 설 곳을 지나고, 마지막에 출발한 자리로 돌아온다.

## 6. 터미널 C — 지도 저장 (Cartographer가 켜진 채로)
```bash
ros2 run nav2_map_server map_saver_cli -f ~/map_demo
cat ~/map_demo.yaml
scp ~/map_demo.yaml ~/map_demo.pgm chae@10.110.157.102:~/
eog ~/map_demo.pgm
```
확인: `resolution: 0.05`, 그림에서 벽이 이중이거나 휜 곳이 없는지.

## 7. 끄기
터미널 B, D, E에서 Ctrl-C. **터미널 A(bringup)는 그대로 둔다.**

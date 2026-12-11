#!/bin/bash
# 오린과 라즈베리파이(터틀봇)를 안전하게 끈다. 노트북에서 실행한다.
#   ~/pill_ws/robot_poweroff.sh
# 1) 미션·bringup을 끄고 (팔에 힘이 빠지니 받친다)
# 2) 오린, 라즈베리파이 순서로 shutdown. 각각 sudo 비밀번호를 물으면 그 컴퓨터의 비밀번호를 입력한다.
# 꺼진 뒤(오린 초록 LED, 라즈베리파이 초록 LED가 꺼지면) 전원 스위치/배터리를 뺀다.
PI=turtlebot@10.110.157.84
ORIN=chae@10.110.157.102

echo "[poweroff] 1/3 미션과 bringup 끄기 (팔이 처진다. 받친다)"
~/pill_ws/demo_stop.sh all 2>/dev/null || echo "[poweroff] (미션/bringup 끄기 건너뜀: 이미 꺼졌거나 접속 안 됨)"

echo "[poweroff] 2/3 오린 끄기 — 오린 비밀번호를 입력한다"
ssh -t -o ConnectTimeout=15 "$ORIN" 'sudo shutdown -h now' \
  && echo "[poweroff] 오린 종료 명령 보냄" || echo "[poweroff] 오린: 접속 안 됨 또는 이미 꺼짐"

echo "[poweroff] 3/3 라즈베리파이 끄기 — 라즈베리파이 비밀번호를 입력한다"
ssh -t -o ConnectTimeout=15 "$PI" 'sudo shutdown -h now' \
  && echo "[poweroff] 라즈베리파이 종료 명령 보냄" || echo "[poweroff] 라즈베리파이: 접속 안 됨 또는 이미 꺼짐"

echo "[poweroff] 끝. LED가 꺼지면(약 20초) 전원을 뺀다."

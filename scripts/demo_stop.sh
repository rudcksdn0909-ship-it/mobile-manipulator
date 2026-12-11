#!/bin/bash
# 시연 끄기. Orin 시연(run_demo.sh)을 PID로 끈다.
#   ~/pill_ws/demo_stop.sh         Orin 시연만 끈다 (라즈베리파이 bringup은 둔다. 팔 토크 유지)
#   ~/pill_ws/demo_stop.sh all     bringup도 끈다 (팔 토크가 꺼져 팔이 처진다. 팔을 받친다)
PI=turtlebot@10.110.157.84
ORIN=chae@10.110.157.102
SSH="ssh -o ConnectTimeout=20 -o ConnectionAttempts=3 -o BatchMode=yes"

stop_pid() {   # $1 호스트, $2 PID 파일, $3 이름. setsid로 켰으므로 PID = 프로세스 그룹. 그룹 전체에 보낸다
  $SSH "$1" "f=$2; [ -f \$f ] || { echo '$3: PID 파일 없음'; exit 0; }; p=\$(cat \$f)
    alive() { pgrep -g \$p >/dev/null; }
    alive || { echo '$3: 이미 꺼져 있다'; exit 0; }
    kill -INT -- -\$p
    for i in \$(seq 1 25); do sleep 1; alive || { echo '$3: 껐다 (그룹 '\$p')'; exit 0; }; done
    kill -TERM -- -\$p; sleep 3
    alive && { kill -KILL -- -\$p; echo '$3: 안 꺼져서 KILL (그룹 '\$p')'; exit 0; }
    echo '$3: 25초 안에 안 꺼져서 TERM으로 껐다 (그룹 '\$p')'"
}

stop_pid "$ORIN" '~/demo.pid' 'Orin 시연'
if [ "$1" = all ]; then
  stop_pid "$PI" '~/bringup.pid' '라즈베리파이 bringup'
fi

#!/bin/bash
# Khoi dong AMR Dashboard (backend Flask + SSE + ROS 2).
#
#   ./run_dashboard.sh            chay foreground (Ctrl+C de tat)
#   ./run_dashboard.sh --bg       chay nen, log ra logs/server.out
#
# Mo tren laptop/dien thoai:  http://100.95.111.113:8080
# (khong dung "set -u": /opt/ros/humble/setup.bash khong tuong thich)

HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE" || exit 1

mkdir -p maps logs static
PIDF="$HERE/logs/server.pid"

# ---------------------------------------------------------------- 1. tat dashboard cu (neu con)
if [ -f "$PIDF" ]; then
    OLD="$(cat "$PIDF" 2>/dev/null)"
    if [ -n "$OLD" ] && kill -0 "$OLD" 2>/dev/null; then
        echo "dung dashboard cu (pid $OLD)..."
        kill -TERM "$OLD" 2>/dev/null
        for i in $(seq 1 24); do
            kill -0 "$OLD" 2>/dev/null || break
            sleep 0.5
        done
        kill -0 "$OLD" 2>/dev/null && kill -KILL "$OLD" 2>/dev/null
    fi
    rm -f "$PIDF"
fi
# phong khi mat pid file (server duoc chay tay)
pkill -f 'python3 server.py' 2>/dev/null
command -v fuser >/dev/null 2>&1 && fuser -k 8080/tcp 2>/dev/null
sleep 1

# ---------------------------------------------------------------- 2. don node ROS cu
pkill -f sllidar_node 2>/dev/null
pkill -f ai_navigator 2>/dev/null
pkill -f slam_toolbox 2>/dev/null
pkill -f teleop_twist 2>/dev/null
pkill -f static_transform_publisher 2>/dev/null
# base_controller tat sau cung: gui zero truoc cho xe dung han
if pgrep -f base_controller >/dev/null; then
    source /opt/ros/humble/setup.bash
    source "$HOME/ros2_ws/install/setup.bash"
    timeout 2 ros2 topic pub --rate 20 --times 15 /cmd_vel \
        geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" \
        >/dev/null 2>&1
    sleep 0.4
fi
pkill -f base_controller 2>/dev/null
pkill -f robot_slam.launch 2>/dev/null
sleep 2

# ---------------------------------------------------------------- 3. kiem tra port
if ss -tln 2>/dev/null | grep -q ':8080 '; then
    echo "[!] Cong 8080 van bi chiem (khong phai dashboard cua minh?):"
    ss -tlnp 2>/dev/null | grep ':8080 '
    exit 1
fi

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"

if [ "$1" = "--bg" ]; then
    nohup python3 server.py > logs/server.out 2>&1 &
    echo $! > "$PIDF"
    echo "PID $! (pid file: $PIDF) - log: $HERE/logs/server.out"
    sleep 8
    tail -n 25 logs/server.out
else
    exec python3 server.py
fi

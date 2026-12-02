#!/usr/bin/env bash
# REAL ARM, terminal 1. Connects to the arm, launches MoveIt + >=100 Hz joint_state_relay + dev F/T, builds scene.
#   bash start_real.sh          Ctrl+C stops everything.
ARM_IP="${ARM_IP:-192.168.1.214}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${XARM_WS:-$HOME/xarm_ws}"
[ -d "$WS/install" ] || WS="$HOME/xarm6_ws"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

if ros2 node list 2>/dev/null | grep -q move_group; then
  echo "A MoveIt launch is already running. Stop it first (Ctrl+C there, or: pkill -f ros2)."; exit 1
fi
echo "Checking the arm at $ARM_IP ..."
if ! ping -c 1 -W 2 "$ARM_IP" > /dev/null 2>&1; then
  echo "Cannot reach $ARM_IP. Check the Ethernet cable, control box power, and the laptop static IP."; exit 1
fi

python3 - <<'PY' || exit 1
import sys, os
sys.path.insert(0, os.getcwd())
import build_scene as bs
ok, msg = bs.check_custom_home_srdf()
print(msg)
if not ok:
    sys.exit(1)
PY

ros2 launch "$HERE/xarm6_realmove_v6.launch.py" robot_ip:="$ARM_IP" report_type:=dev add_gripper:=true model1300:=true show_rviz:=true &
LAUNCH_PID=$!
trap 'kill $LAUNCH_PID 2>/dev/null; wait $LAUNCH_PID 2>/dev/null' EXIT INT TERM

echo "Waiting for MoveIt ..."
for i in $(seq 1 90); do
  ros2 service list 2>/dev/null | grep -q "^/get_planning_scene$" && ros2 topic list 2>/dev/null | grep -q "^/joint_states$" && break
  sleep 1
done
sleep 5
cd "$HERE" && python3 build_scene.py
echo "Scene loaded (100 Hz /joint_states + F/T dev enabled). Leave this terminal running."
wait $LAUNCH_PID

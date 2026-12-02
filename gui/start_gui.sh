#!/usr/bin/env bash
# v6: starts the GUI side: optional rosbridge (port 9090) + GUI web & binary WS server (port 8000 / 9091).
source /opt/ros/jazzy/setup.bash
WS="${XARM_WS:-$HOME/xarm_ws}"
[ -d "$WS/install" ] || WS="$HOME/xarm6_ws"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-67}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
cd "$(dirname "$0")"
BRIDGE=""
if ros2 pkg prefix rosbridge_server >/dev/null 2>&1; then
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml > /tmp/rosbridge.log 2>&1 &
  BRIDGE=$!
  sleep 2
  echo "rosbridge running (log: /tmp/rosbridge.log)"
else
  echo "rosbridge_server not installed; twin_gui_server.py built-in /ws/ros bridge active"
fi
trap '[ -n "$BRIDGE" ] && kill $BRIDGE 2>/dev/null; echo "GUI stopped"' EXIT INT TERM
python3 twin_gui_server.py "$@"

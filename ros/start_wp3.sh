#!/usr/bin/env bash
# WP3 link, run AFTER start_sim.sh or start_real.sh is up (Window 1).
#   bash start_wp3.sh              table TF from wp3_table_tf.yaml + multi-block scene bridge
#   bash start_wp3.sh --tf-only    only the table TF (display WP3's markers in RViz, no scene changes)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${XARM_WS:-$HOME/xarm_ws}"
[ -d "$WS/install" ] || WS="$HOME/xarm6_ws"
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-67}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
for shm in "$HERE/../wp3_perception/versions/v3/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml" \
           "$HOME/engr7001-perception/versions/v3/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml"; do
  if [ -f "$shm" ]; then
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$shm"
    break
  fi
done
cd "$HERE"

if [ ! -f wp3_table_tf.yaml ]; then
  echo "wp3_table_tf.yaml missing: run fiducial_self_calib.py or fit_table_tf.py first."; exit 1
fi
if ! ros2 topic list 2>/dev/null | grep -q "^/wp3_live/markers$"; then
  echo "WARNING: /wp3_live/markers not visible yet. Check ROS_DOMAIN_ID and that WP3 is running."
fi

python3 wp3_table_tf.py &
TF_PID=$!
trap 'kill $TF_PID 2>/dev/null; wait $TF_PID 2>/dev/null' EXIT INT TERM
sleep 1

if [ "${1:-}" == "--tf-only" ]; then
  echo "TF published. Ctrl+C to stop."
  wait $TF_PID
else
  python3 wp3_scene_bridge.py "$@"
fi

#!/usr/bin/env bash
# Merged perception launcher: table frame (validated, hot-reload) + wp3 / depth / hybrid / mock.
#   bash start_perception.sh                           simulation: 3 mock blocks
#   bash start_perception.sh --wood                    mock with 45 mm wooden props
#   bash start_perception.sh --no-mock                 simulation without blocks
#   bash start_perception.sh --live [--perception wp3|depth|hybrid]
#   bash start_perception.sh --live-depth              alias for --live --perception depth
#   bash start_perception.sh --hybrid                  alias for --live --perception hybrid
TABLE_XYZ="${TABLE_XYZ:-0.30 0.00 -0.008}"
TABLE_YAW="${TABLE_YAW:-180}"
cd "$(dirname "$0")"
# FastDDS SHM profile + ROCm libraries must be in the environment before any node starts
source ./perception_env.sh
LIVE=0; MANUAL=0; AUTO_CALIB=0; WAIT_CALIB=0; MOCK=1; PERCEPTION="wp3"; MOCK_ARGS=(); BRIDGE_ARGS=(); DEPTH_ARGS=(); MAX_POSE_AGE_MS=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --live) LIVE=1 ;;
    --perception) PERCEPTION="${2:-wp3}"; shift ;;
    --live-depth) LIVE=1; PERCEPTION="depth" ;;
    --hybrid) LIVE=1; PERCEPTION="hybrid" ;;
    --manual-table) MANUAL=1 ;;
    --auto-calibrate) AUTO_CALIB=1 ;;
    --wait-for-calibration) WAIT_CALIB=1 ;;
    --min-object-mm) DEPTH_ARGS+=(--min-height-mm "${2:-10}"); shift ;;
    --no-mock) MOCK=0 ;;
    --max-pose-age-ms) MAX_POSE_AGE_MS="${2:?missing pose-age limit}"; shift ;;
    --board-thickness-mm) shift ;;
    *) MOCK_ARGS+=("$1") ;;
  esac
  shift
done

TF_FILE="wp3_table_tf.yaml"
VALID=0
if python3 -c "import calib_store as c,sys; sys.exit(0 if c.consumer_accepts(c.load(c.HERE/c.ACTIVE))[0] else 1)" 2>/dev/null; then
  VALID=1
elif [ -f "$HOME/twin_calibration/wp3_table_tf.yaml" ] && \
     python3 -c "import calib_store as c,pathlib,sys; sys.exit(0 if c.consumer_accepts(c.load(pathlib.Path('$HOME/twin_calibration/wp3_table_tf.yaml')))[0] else 1)" 2>/dev/null; then
  TF_FILE="$HOME/twin_calibration/wp3_table_tf.yaml"
  VALID=1
fi

TF_ARGS=(--file "$TF_FILE")
if [[ $VALID == 1 && $MANUAL == 0 ]]; then
  echo "table frame: VALIDATED $TF_FILE (new epochs hot-reload)"
elif [[ $LIVE == 1 && $MANUAL == 0 && $AUTO_CALIB == 0 ]]; then
  echo "ERROR: live perception needs a validated wp3_table_tf.yaml (calib_wizard.py or fiducial_self_calib.py)." >&2
  echo "       Calibrate first, or pass --auto-calibrate or --manual-table." >&2
  exit 2
else
  TF_ARGS+=(--xyz $TABLE_XYZ --yaw $TABLE_YAW)
  if [[ $LIVE == 1 ]]; then
    echo "WARNING: LIVE perception with MANUAL table frame (epoch 0: $TABLE_XYZ, ${TABLE_YAW} deg)"
  else
    echo "SIMULATION: manual table frame (epoch 0) until validated wp3_table_tf.yaml exists"
  fi
fi

# Live WP3: read the atomic /wp3_live/scene_observation contract (calibration epoch, status, track states,
# gpu_only filtering) instead of rebuilding the scene from RViz markers. The mock publisher only emits markers,
# so simulation keeps the marker path. Override with WP3_SCENE_JSON=0|1.
if [[ "${WP3_SCENE_JSON:-$LIVE}" == 1 ]]; then
  BRIDGE_ARGS+=(--use-scene-json)
fi
[[ $LIVE == 1 ]] && BRIDGE_ARGS+=(--max-pose-age-ms "$MAX_POSE_AGE_MS")

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; wait 2>/dev/null || true; echo "perception stopped"; }
trap cleanup EXIT INT TERM

python3 wp3_table_tf.py "${TF_ARGS[@]}" & pids+=($!)
sleep 1

case "$PERCEPTION" in
  depth)
    python3 depth_objects.py --clear-wp3 "${DEPTH_ARGS[@]}" & pids+=($!)
    ;;
  hybrid)
    python3 wp3_scene_bridge.py --remove-demo-block "${BRIDGE_ARGS[@]}" & pids+=($!)
    python3 depth_objects.py --hybrid "${DEPTH_ARGS[@]}" & pids+=($!)
    ;;
  *)
    python3 wp3_scene_bridge.py --remove-demo-block --clear-depth-objects "${BRIDGE_ARGS[@]}" & pids+=($!)
    if [[ $LIVE == 0 && $MOCK == 1 ]]; then
      sleep 2
      python3 mock_wp3_publisher.py "${MOCK_ARGS[@]}" & pids+=($!)
    fi
    ;;
esac

echo "perception ($PERCEPTION) running (Ctrl+C stops all of it)"
wait

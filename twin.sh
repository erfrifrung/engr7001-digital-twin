#!/usr/bin/env bash
# ENGR7001 Digital Twin v8.2 (Merged v6.1 Safety + Hazem v8.1 UX) + WP3 Three-Camera Perception
DEFAULT_LIVE_PERCEPTION="wp3"   # Default live perception source: wp3 | depth | hybrid (override with --perception)
#
#   bash twin.sh                          = --sim: simulated arm, 3 mock blocks, top speed 50 mm/s
#   bash twin.sh --sim --fake-cameras     = simulation + 3 simulated RGB/depth cameras
#   bash twin.sh --sim --wood             = simulation with the 45 mm wooden props
#   bash twin.sh --live [--perception wp3|depth|hybrid] [--gpu auto|on|off]
#                                         = simulated arm + LIVE cameras (default: WP3 V4)
#   bash twin.sh --real [--live]          = REAL xArm6 (192.168.1.214): explicit flag + typed YES (30 mm/s)
#   bash twin.sh --calibrate              = guided camera + touch-off table calibration (bounded F/T-guarded lease)
#   bash twin.sh --replay BAG [--gpu ..]  = ISOLATED replay: simulated arm only, private domain, bag -> WP3 V4
#   bash twin.sh --auto-calibrate         = active self-calibration through MotionGate (sim-validated 8-pose set)
#   --wp3-blocks / --live-depth / --hybrid  aliases for --perception wp3|depth|hybrid
#   --pc-detail normal|high               3-camera point cloud detail (high: full-res, 2/5 mm voxels, 120k points)
#   --wp3-profile jenga|wood              WP3 block model: jenga (default) or wood (45 mm cubes, safety ON)
#   --min-object-mm N                     depth|hybrid: smallest object height above table/board (default 10)
#   --no-temporal-skip                    WP3 recomputes every frame even when still
#   --manual-table  --board-thickness-mm MM  --speed M_S  --rviz  --no-mock
#   --bind ADDR --allow-origin HOST --rosbridge --etee-bind ADDR --etee-allow-ip IP
#   --gui-port P --pc-port P --etee-port P --rosbridge-port P --allow-wp3-bootstrap
#   --cleanup                             = stop ONLY processes recorded by a previous twin.sh run
#   --live camera positions: wrist_mount_tf.py (wrist on the arm) from WP3_BOARD_TF, last_camera_cal.txt or newest fit; --fixed-wrist
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS="$HERE/ros"
LOG_ROOT="${TWIN_LOG_ROOT:-$HOME/twin_logs}"
PIDFILE="$LOG_ROOT/twin.pids"
SESSION_JSON="$LOG_ROOT/active_session.json"

MODE=""; SPEED=""; MOCK=1; LIVE=0; WP3=0; RVIZ=0; MANUAL_TABLE=0; AUTO_CALIB=0; CALIBRATE=0
FAKECAM=0; BLOCKS=printed; GPU_MODE="auto"; GPU_SET=0
PERCEPTION="$DEFAULT_LIVE_PERCEPTION"; PERCEPTION_SET=0
BOARD_THICK="0.0"; MOCK_FLAGS=(); DO_CLEANUP=0; REPLAY=""; REVIEWED=""
BIND="127.0.0.1"; ORIGINS=(); ROSBRIDGE=0
ETEE_BIND="127.0.0.1"; ETEE_ALLOW_IPS=()
GUI_PORT=8000; PC_PORT=9091; ETEE_PORT=5005; ROSBRIDGE_PORT=9090
ALLOW_WP3_BOOTSTRAP=0
WP3_ADVISORY_MODE=""
WP3_CROSS_VIEW_MAX_SKEW_S=0.070
WP3_PLANE_MAX_OFFSET_MM=15.0
WP3_STITCH_MIN_PERIOD_S=2.0
WP3_SEMANTIC_MIN_PERIOD_S=-1.0
WP3_MAX_POSE_AGE_MS=0
SEMANTIC_WEIGHTS="${WP3_SEMANTIC_WEIGHTS:-}"
VISUAL_PROMPTS="${WP3_VISUAL_PROMPTS:-}"
SEMANTIC_PROMPTS="${WP3_SEMANTIC_PROMPTS:-}"
NO_HAND_SLOWDOWN=0
PC_DETAIL=normal
WP3_PROFILE=jenga
FIXED_WRIST=0
MIN_OBJECT_MM=""
TEMPORAL_SKIP=on

die() { printf '\033[1;31m[twin] %s\033[0m\n' "$*" >&2; [ -n "${RUNLOG:-}" ] && echo "FATAL: $*" >> "$RUNLOG"; exit 1; }
need() { [ $# -ge 2 ] && [ -n "$2" ] || die "$1 needs a value"; }

while [ $# -gt 0 ]; do
  case "$1" in
    --sim) [ "$MODE" = real ] && die "--sim and --real together"; MODE=sim ;;
    --real) [ "$MODE" = sim ] && die "--sim and --real together"; MODE=real ;;
    --replay) need "$@"; REPLAY="$2"; shift ;;
    --speed) need "$@"; SPEED="$2"; shift ;;
    --no-mock) MOCK=0 ;;
    --wood) BLOCKS=wood; MOCK_FLAGS+=(--wood) ;;
    --wp3|--live) LIVE=1; WP3=1; MOCK=0 ;;
    --fake-cameras) FAKECAM=1 ;;
    --calibrate) CALIBRATE=1 ;;
    --perception) need "$@"; PERCEPTION="$2"; PERCEPTION_SET=1; shift ;;
    --wp3-blocks) PERCEPTION="wp3"; PERCEPTION_SET=1 ;;
    --live-depth) PERCEPTION="depth"; PERCEPTION_SET=1 ;;
    --hybrid) PERCEPTION="hybrid"; PERCEPTION_SET=1 ;;
    --manual-table) MANUAL_TABLE=1 ;;
    --auto-calibrate) AUTO_CALIB=1 ;;
    --reviewed-poses) need "$@"; REVIEWED="$2"; shift ;;
    --gpu) need "$@"; GPU_MODE="$2"; GPU_SET=1; shift ;;
    --board-thickness-mm) need "$@"; BOARD_THICK="$2"; shift ;;
    --bind) need "$@"; BIND="$2"; shift ;;
    --allow-origin) need "$@"; ORIGINS+=(--allow-origin "$2"); shift ;;
    --rosbridge) ROSBRIDGE=1 ;;
    --etee-bind) need "$@"; ETEE_BIND="$2"; shift ;;
    --etee-allow-ip) need "$@"; ETEE_ALLOW_IPS+=("$2"); shift ;;
    --gui-port) need "$@"; GUI_PORT="$2"; shift ;;
    --pc-port) need "$@"; PC_PORT="$2"; shift ;;
    --etee-port) need "$@"; ETEE_PORT="$2"; shift ;;
    --rosbridge-port) need "$@"; ROSBRIDGE_PORT="$2"; shift ;;
    --advisory-mode) need "$@"; WP3_ADVISORY_MODE="$2"; shift ;;
    --plane-max-offset-mm) need "$@"; WP3_PLANE_MAX_OFFSET_MM="$2"; shift ;;
    --cross-view-max-skew-s) need "$@"; WP3_CROSS_VIEW_MAX_SKEW_S="$2"; shift ;;
    --stitch-min-period-s) need "$@"; WP3_STITCH_MIN_PERIOD_S="$2"; shift ;;
    --semantic-min-period-s) need "$@"; WP3_SEMANTIC_MIN_PERIOD_S="$2"; shift ;;
    --max-pose-age-ms) need "$@"; WP3_MAX_POSE_AGE_MS="$2"; shift ;;
    --allow-wp3-bootstrap) ALLOW_WP3_BOOTSTRAP=1 ;;
    --semantic-weights) need "$@"; SEMANTIC_WEIGHTS="$2"; shift ;;
    --visual-prompts) need "$@"; VISUAL_PROMPTS="$2"; shift ;;
    --semantic-prompts) need "$@"; SEMANTIC_PROMPTS="$2"; shift ;;
    --no-hand-slowdown) NO_HAND_SLOWDOWN=1 ;;
    --fixed-wrist) FIXED_WRIST=1 ;;
    --pc-detail) need "$@"; PC_DETAIL="$2"; shift ;;
    --wp3-profile) need "$@"; WP3_PROFILE="$2"; shift ;;
    --tier-c) WP3_TIER_C=1 ;;
    --wp3-rate-hz) need "$@"; WP3_RATE_HZ="$2"; shift ;;
    --min-object-mm) need "$@"; MIN_OBJECT_MM="$2"; shift ;;
    --no-temporal-skip) TEMPORAL_SKIP=off ;;
    --rviz) RVIZ=1 ;;
    --cleanup) DO_CLEANUP=1 ;;
    -h|--help) sed -n '2,19p' "$0"; exit 0 ;;
    *) die "unknown option $1 (try --help)" ;;
  esac
  shift
done

# ---------------------------------------------------------------- cleanup: ONLY what twin.sh recorded
if [ $DO_CLEANUP = 1 ]; then
  [ -f "$PIDFILE" ] || { echo "[twin] no $PIDFILE: nothing recorded to stop"; rm -f "$SESSION_JSON"; exit 0; }
  TO_KILL=()
  while read -r pid pgid start cmd; do
    [ -n "${pid:-}" ] || continue
    [ -d "/proc/$pid" ] || continue
    [ "$(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null || true)" = "$start" ] || continue
    echo "[twin] stopping $cmd (pid $pid, group $pgid)"
    kill -TERM -- "-$pgid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
    TO_KILL+=("$pid:$pgid:$start")
  done < "$PIDFILE"
  sleep 0.5
  for item in "${TO_KILL[@]}"; do
    IFS=: read -r pid pgid start <<< "$item"
    kill -0 -- "-$pgid" 2>/dev/null || continue
    kill -KILL -- "-$pgid" 2>/dev/null || true
  done
  rm -f "$PIDFILE" "$SESSION_JSON"
  echo "[twin] cleanup completed."
  exit 0
fi

# ---------------------------------------------------------------- validate options
[ -z "$MODE" ] && MODE=sim
case "$GPU_MODE" in auto|on|off) ;; *) die "--gpu expects auto|on|off" ;; esac
case "$PERCEPTION" in wp3|depth|hybrid) ;; *) die "--perception expects wp3|depth|hybrid" ;; esac
case "$PC_DETAIL" in normal|high) ;; *) die "--pc-detail expects normal|high" ;; esac
case "$WP3_PROFILE" in jenga|wood) ;; *) die "--wp3-profile expects jenga|wood" ;; esac
if [ -n "$MIN_OBJECT_MM" ]; then
  python3 -c "import sys; v=float(sys.argv[1]); sys.exit(0 if 3.0 <= v <= 100.0 else 1)" "$MIN_OBJECT_MM" 2>/dev/null \
    || die "--min-object-mm expects a number of mm between 3 and 100"
fi
if [ -z "$WP3_ADVISORY_MODE" ]; then
  if [ "$PC_DETAIL" = high ]; then WP3_ADVISORY_MODE=on
  elif [ $LIVE = 1 ] || [ -n "$REPLAY" ]; then WP3_ADVISORY_MODE=throttled
  else WP3_ADVISORY_MODE=off; fi
fi
case "$WP3_ADVISORY_MODE" in off|throttled|on) ;; *) die "--advisory-mode expects off|throttled|on" ;; esac

if [ "$ETEE_BIND" != "127.0.0.1" ] && [ "$ETEE_BIND" != "localhost" ] && [ "$ETEE_BIND" != "::1" ]; then
  [ ${#ETEE_ALLOW_IPS[@]} -gt 0 ] || die "refusing non-loopback --etee-bind $ETEE_BIND without --etee-allow-ip"
fi

for pname_val in "gui-port:$GUI_PORT" "pc-port:$PC_PORT" "etee-port:$ETEE_PORT" "rosbridge-port:$ROSBRIDGE_PORT"; do
  pname="${pname_val%%:*}"; pval="${pname_val#*:}"
  [[ "$pval" =~ ^[0-9]+$ ]] && [ "$pval" -ge 1 ] && [ "$pval" -le 65535 ] || die "--$pname must be 1..65535"
done

if [ -n "$REPLAY" ]; then
  [ "$MODE" = real ] && die "--replay never runs with --real: bag playback must not share a graph with hardware"
  [ $AUTO_CALIB = 1 ] && die "--replay with --auto-calibrate is not supported"
  [ -e "$REPLAY" ] || die "--replay: $REPLAY not found"
  LIVE=1; WP3=1; MOCK=0
fi

[ $GPU_SET = 1 ] && [ $LIVE = 0 ] && echo "[twin] note: --gpu only affects --live/--replay (WP3 V4); ignored"
if [ $AUTO_CALIB = 1 ] && [ "$MODE" = real ]; then
  [ -n "$REVIEWED" ] || die "--real --auto-calibrate also needs --reviewed-poses <id>"
  ACTUAL_ID="$(cd "$ROS" && python3 -c 'import motion_gate as m; print(m.CALIB_POSE_SET_ID)' 2>/dev/null || true)"
  [ "$REVIEWED" = "$ACTUAL_ID" ] || die "--reviewed-poses $REVIEWED does not match motion_gate.py ($ACTUAL_ID)"
fi
[ $MANUAL_TABLE = 1 ] && [ $LIVE = 0 ] && die "--manual-table only applies with --live"
python3 -c "import math,sys; v=float('$BOARD_THICK'); sys.exit(0 if math.isfinite(v) and abs(v)<=50 else 1)" 2>/dev/null \
  || die "--board-thickness-mm must be a number within +/-50"
[ -z "$SPEED" ] && { [ "$MODE" = real ] && SPEED=0.03 || SPEED=0.05; }
ROBOT_IP="${ROBOT_IP:-${WP3_ROBOT_IP:-192.168.1.214}}"

# ---------------------------------------------------------------- environment
set +u
source /opt/ros/jazzy/setup.bash || die "ROS 2 Jazzy not found"
XARM_WS="${XARM_WS:-$HOME/xarm_ws}"; [ -d "$XARM_WS/install" ] || XARM_WS="$HOME/xarm6_ws"
[ -f "$XARM_WS/install/setup.bash" ] && source "$XARM_WS/install/setup.bash" || die "xArm workspace not found in ~/xarm_ws or ~/xarm6_ws"
set -u

if [ -n "$REPLAY" ]; then
  export ROS_DOMAIN_ID="${TWIN_REPLAY_DOMAIN_ID:-97}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
else
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-67}"
  if [ -f "$HOME/fastdds_shm_profile.xml" ] && [ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_shm_profile.xml"
  fi
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-$([ "$MODE" = real ] || [ $LIVE = 1 ] && echo SUBNET || echo LOCALHOST)}"
fi

# Resolve local WP3 V4 checkout (no runtime git clone / git apply unless --allow-wp3-bootstrap)
WP3_DIR="${WP3_DIR:-}"
for c in \
  "$WP3_DIR" \
  "$HERE/wp3_perception/versions/v3" \
  "$HERE/../engr7001-perception/versions/v3" \
  "$HOME/engr7001-perception/versions/v3"
do
  [ -n "$c" ] && [ -f "$c/scripts/launch_live.sh" ] && { WP3_DIR="$(cd "$c" && pwd)"; break; }
done

if [ -z "$WP3_DIR" ] && [ $LIVE = 1 ] && [ "$PERCEPTION" != "depth" ]; then
  if [ $ALLOW_WP3_BOOTSTRAP = 1 ]; then
    git clone --branch v4-gpu-twin-v6 https://github.com/erfrifrung/engr7001-perception.git "$HOME/engr7001-perception" \
      || die "WP3 bootstrap git clone failed"
    WP3_DIR="$HOME/engr7001-perception/versions/v3"
  else
    die "--live (perception=$PERCEPTION) needs a local WP3 checkout; set WP3_DIR=<engr7001-perception>/versions/v3 (runtime clone refused without --allow-wp3-bootstrap)"
  fi
fi

WP3_COMMIT="none"; WP3_BRANCH="none"
if [ -n "$WP3_DIR" ]; then
  WP3_COMMIT="$(git -C "$WP3_DIR" rev-parse --short HEAD 2>/dev/null || echo unknown)"
  WP3_BRANCH="$(git -C "$WP3_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
  export WP3_DIR
fi

RUN_ID="$(date +%Y%m%d_%H%M%S)_$MODE${REPLAY:+_replay}"
LOGS="$LOG_ROOT/$RUN_ID"; mkdir -p "$LOGS"; ln -sfn "$LOGS" "$LOG_ROOT/latest"
RUNLOG="$LOGS/startup.log"
say() { printf '\033[1;36m[twin]\033[0m %s\n' "$*"; echo "$(date +%T) $*" >> "$RUNLOG"; }
warn() { printf '\033[1;33m[twin] %s\033[0m\n' "$*"; echo "$(date +%T) DEGRADED: $*" >> "$RUNLOG"; }

python3 - <<PY
import json, pathlib
m = {
  "run_id": "$RUN_ID",
  "mode": "$MODE",
  "live": bool($LIVE),
  "perception": "$PERCEPTION",
  "fake_cameras": bool($FAKECAM),
  "calibrate": bool($CALIBRATE),
  "auto_calibrate": bool($AUTO_CALIB),
  "replay": "$REPLAY" or None,
  "gpu_mode": "$GPU_MODE",
  "speed_m_s": float("$SPEED"),
  "ros_domain_id": int("$ROS_DOMAIN_ID"),
  "discovery": "$ROS_AUTOMATIC_DISCOVERY_RANGE",
  "wp3_dir": "$WP3_DIR" or None,
  "wp3_commit": "$WP3_COMMIT",
  "wp3_branch": "$WP3_BRANCH",
  "ports": {"gui": $GUI_PORT, "pc": $PC_PORT, "etee": $ETEE_PORT, "rosbridge": $ROSBRIDGE_PORT if $ROSBRIDGE else None},
}
pathlib.Path("$LOGS/manifest.json").write_text(json.dumps(m, indent=2) + "\n")
PY

say "run $RUN_ID: mode=$MODE live=$LIVE perception=$PERCEPTION replay=${REPLAY:-none} gpu=$GPU_MODE speed=$SPEED domain=$ROS_DOMAIN_ID gui=$BIND:$GUI_PORT pc=$PC_PORT etee=$ETEE_BIND:$ETEE_PORT"
[ -n "$WP3_DIR" ] && say "WP3: $WP3_DIR ($WP3_BRANCH @ $WP3_COMMIT)"

# ---------------------------------------------------------------- pre-flight checks (no collateral kills!)
if [ $LIVE = 1 ] && [ -z "$REPLAY" ] && [ $MANUAL_TABLE = 0 ] && [ $AUTO_CALIB = 0 ] && [ $CALIBRATE = 0 ]; then
  (cd "$ROS" && python3 -c "import calib_store as c,sys; ok,w=c.consumer_accepts(c.load(c.HERE/c.ACTIVE)); print('table calibration:',w); sys.exit(0 if ok else 1)") \
    || die "--live needs a VALIDATED ros/wp3_table_tf.yaml. Calibrate first (--calibrate / --auto-calibrate) or pass --manual-table."
fi

if ros2 node list 2>/dev/null | grep -q '/move_group$'; then
  mg_gone=0
  for i in $(seq 1 10); do
    ros2 node list --no-daemon --spin-time 1 2>/dev/null | grep -q '/move_group$' || { mg_gone=1; break; }
    [ $i = 1 ] && say "a move_group is listed on domain $ROS_DOMAIN_ID: checking it is really running (up to 20 s) ..."
    sleep 1
  done
  [ $mg_gone = 1 ] || die "a move_group is already running on domain $ROS_DOMAIN_ID. Stop it (bash twin.sh --cleanup if it was ours)."
fi

CHECK_PORTS=("$GUI_PORT" "$PC_PORT" "$ETEE_PORT")
[ $ROSBRIDGE = 1 ] && CHECK_PORTS+=("$ROSBRIDGE_PORT")
for port in "${CHECK_PORTS[@]}"; do
  if ss -ltnH "sport = :$port" 2>/dev/null | grep -q .; then
    owner="$(ss -ltnpH "sport = :$port" 2>/dev/null | sed -n 's/.*users:((\([^)]*\)).*/\1/p' | head -1)"
    die "port $port is already in use${owner:+ by $owner}. Stop it cleanly (or use bash twin.sh --cleanup if it was ours)."
  fi
done

if [ "$MODE" = real ]; then
  ping -c 1 -W 2 "$ROBOT_IP" >/dev/null 2>&1 || die "cannot reach the arm at $ROBOT_IP"
  echo "REAL ARM ($ROBOT_IP) at up to $(python3 -c "print(round($SPEED*1000))") mm/s."
  echo "Supervisor present, E-stop in reach, workspace clear, simulated first?"
  [ $AUTO_CALIB = 1 ] && echo "ACTIVE CALIBRATION will request the reviewed pose set $REVIEWED through MotionGate."
  read -r -p "Type YES to start: " ok; [ "$ok" = "YES" ] || exit 0
elif [ $AUTO_CALIB = 1 ]; then
  read -r -p "Simulated active calibration through MotionGate. Type YES to start: " ok; [ "$ok" = "YES" ] || exit 0
fi

# ---------------------------------------------------------------- ephemeral single-use confirm token (Fix 4b.5)
CONFIRM_TOKEN_FILE="$LOGS/confirm.token"
(umask 077 && python3 -c 'import secrets; print(secrets.token_hex(16))' > "$CONFIRM_TOKEN_FILE")

# ---------------------------------------------------------------- process bookkeeping (setsid PGID + /proc start time)
: > "$PIDFILE"
CHILDREN=()
spawn() {
  local name="$1" log="$2"; shift 2
  setsid "$@" > "$LOGS/$log" 2>&1 < /dev/null &
  local pid=$!
  CHILDREN+=("$pid")
  local start_t
  start_t="$(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null || echo 0)"
  echo "$pid $pid $start_t $name" >> "$PIDFILE"
  python3 - <<PY
import json, pathlib
p = pathlib.Path("$SESSION_JSON")
data = json.loads(p.read_text()) if p.exists() else {"run_id": "$RUN_ID", "domain": int("$ROS_DOMAIN_ID"), "processes": []}
data["processes"].append({"name": "$name", "pid": $pid, "pgid": $pid, "start_ticks": "$start_t"})
p.write_text(json.dumps(data, indent=2) + "\n")
PY
  say "started $name (pid $pid) -> $LOGS/$log"
}
stop_all() {
  trap - EXIT INT TERM
  say "stopping ..."
  for pid in "${CHILDREN[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${CHILDREN[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  rm -f "$PIDFILE" "$SESSION_JSON" "$CONFIRM_TOKEN_FILE"
  say "stopped"
}
trap stop_all EXIT INT TERM
alive() { kill -0 "$1" 2>/dev/null; }

# ---------------------------------------------------------------- 0. RealSense cameras (live only; Publisher-count guarded)
if [ $LIVE = 1 ] && [ -z "$REPLAY" ]; then
  if [ -n "$WP3_DIR" ] && [ -f "$WP3_DIR/scripts/start_camera.sh" ]; then
    declare -A SERIAL=([wrist]="${WRIST_SERIAL:-243222076754}" [tripod]="${TRIPOD_SERIAL:-244222070837}" [third]="${THIRD_SERIAL:-317222074678}")
    for cam in wrist tripod third; do
      if ros2 topic info "/perception/$cam/color/camera_info" 2>/dev/null | grep -q 'Publisher count: [1-9]'; then
        say "camera: $cam already publishing"; continue
      fi
      spawn "camera_$cam" "camera_$cam.log" bash "$WP3_DIR/scripts/start_camera.sh" "$cam" "${SERIAL[$cam]}"
    done
  else
    warn "no WP3 checkout: cameras not started (start them with WP3 scripts/start_camera.sh)"
  fi
fi

# ---------------------------------------------------------------- 1. arm + MoveIt
RVIZ_ARG="show_rviz:=$([ $RVIZ = 1 ] && echo true || echo false)"
if [ "$MODE" = real ]; then
  spawn arm arm.log ros2 launch "$ROS/xarm6_realmove_v6.launch.py" robot_ip:="$ROBOT_IP" add_gripper:=true report_type:=dev "$RVIZ_ARG"
else
  spawn arm arm.log ros2 launch xarm_moveit_config xarm6_moveit_fake.launch.py add_gripper:=true model1300:=true "$RVIZ_ARG"
fi
ARM_PID=${CHILDREN[-1]}
ready=0
for i in $(seq 1 120); do
  alive $ARM_PID || die "the arm launch stopped: see $LOGS/arm.log"
  ros2 service list 2>/dev/null | grep -q '^/get_planning_scene$' && ros2 topic list 2>/dev/null | grep -q '^/joint_states$' && { ready=1; break; }
  sleep 1
done
[ $ready = 1 ] || die "MoveIt did not come up in 120 s: see $LOGS/arm.log"
say "MoveIt up"
cd "$ROS"
[ "$MODE" = sim ] && spawn joint_relay joint_relay.log python3 joint_state_relay.py --mode auto --no-retire-slow-jsp

# ---------------------------------------------------------------- 2. motion authority (ONLY node sending goals)
HOLD_ARGS=(--speed "$SPEED" --confirm-token-file "$CONFIRM_TOKEN_FILE")
[ "$MODE" = sim ] && HOLD_ARGS+=(--sim)
[ "$MODE" = real ] && HOLD_ARGS+=(--real)
[ $AUTO_CALIB = 1 ] && HOLD_ARGS+=(--allow-active-calibration)
[ $NO_HAND_SLOWDOWN = 1 ] && HOLD_ARGS+=(--no-hand-slowdown)
if [ "$MODE" = real ]; then
  timeout 60 python3 build_scene.py > "$LOGS/scene.log" 2>&1 || die "build_scene failed: see $LOGS/scene.log"
fi
spawn etee_hold etee_hold.log python3 "$ROS/etee_hold.py" "${HOLD_ARGS[@]}"
HOLD_PID=${CHILDREN[-1]}
for i in $(seq 1 60); do
  ros2 topic info /twin/motion_authority 2>/dev/null | grep -q 'Publisher count: [1-9]' && break
  alive $HOLD_PID || die "the motion authority stopped: see $LOGS/etee_hold.log"
  sleep 1
done
if [ "$MODE" = sim ]; then
  say "homing simulated arm through MotionGate (source=launcher)"
  timeout 150 python3 go_home.py --launcher-sim > "$LOGS/go_home.log" 2>&1 || die "go_home failed: see $LOGS/go_home.log"
  timeout 60 python3 build_scene.py > "$LOGS/scene.log" 2>&1 || die "build_scene failed: see $LOGS/scene.log"
fi
say "scene built (baseplate, AC box, E-stop, fence)"

# ---------------------------------------------------------------- 2b. live camera positions (wrist camera on the arm)
# WP3's publish_board_tf.py puts all three cameras FIXED on the board; the wrist camera rides on the arm, so its
# detections land in the wrong place once the arm leaves Home. wrist_mount_tf.py publishes tripod/third like WP3 and
# hangs wrist_link under link_eef (WP3 V4 then looks it up at each image stamp).
if [ $LIVE = 1 ] && [ -z "$REPLAY" ]; then
  # Auto-select the same usable reference as the wizard. An explicit override
  # is qualified by wrist_mount_tf when loading its transforms.
  CAM_BOARD_TF="${WP3_BOARD_TF:-}"
  if [ -z "$CAM_BOARD_TF" ]; then
    CAM_BOARD_TF="$(python3 -c 'from calib_launcher import current_camera_cal; from pathlib import Path; d = current_camera_cal(); print(Path(d) / "current_board_tf.json" if d else "")')"
  fi
  if ros2 node list 2>/dev/null | grep -q '/wp3_hazem_static_board$'; then
    die "WP3's publish_board_tf.py is running: stop it first (twin.sh now publishes the camera positions, wrist on the arm)"
  fi
  # a wrist_mount_tf.py left from an earlier run or started by hand would publish a second (maybe older) camera fit
  if ros2 node list 2>/dev/null | grep -q '/twin_camera_positions$'; then
    die "a camera-position publisher (wrist_mount_tf.py, node twin_camera_positions) is already running: stop it first (pgrep -af wrist_mount_tf)"
  fi
  if [ -n "$CAM_BOARD_TF" ] && [ -f "$CAM_BOARD_TF" ]; then
    CAM_TF_ARGS=("$CAM_BOARD_TF"); [ $FIXED_WRIST = 1 ] && CAM_TF_ARGS+=(--fixed-wrist)
    # follow last_camera_cal.txt (GUI Recalibrate writes it) unless the operator pinned a fit with WP3_BOARD_TF
    [ -z "${WP3_BOARD_TF:-}" ] && CAM_TF_ARGS+=(--follow "$HOME/twin_calibration/last_camera_cal.txt")
    spawn camera_tf camera_tf.log python3 "$ROS/wrist_mount_tf.py" "${CAM_TF_ARGS[@]}"
    say "camera positions: $CAM_BOARD_TF ($([ $FIXED_WRIST = 1 ] && echo 'wrist FIXED on the board' || echo 'wrist on the arm'))"
  else
    warn "no current_board_tf.json (set WP3_BOARD_TF or run register_board.py): camera positions must come from elsewhere"
  fi
fi

# FastDDS SHM profile (falls back to WP3's) + ROCm LD_LIBRARY_PATH, exported before WP3/perception start
source "$ROS/perception_env.sh"

# ---------------------------------------------------------------- 3. WP3 live / replay (when perception uses wp3 or hybrid)
if [ $LIVE = 1 ] && { [ "$PERCEPTION" = "wp3" ] || [ "$PERCEPTION" = "hybrid" ] || [ -n "$REPLAY" ]; }; then
  say "WP3 advisory mode: $WP3_ADVISORY_MODE (pc-detail=$PC_DETAIL, profile=$WP3_PROFILE)"
  WP3_ARGS=(--v4 on --gpu "$GPU_MODE" --third-ns /perception/third --save-dir "$LOGS/wp3_live"
    --advisory-mode "$WP3_ADVISORY_MODE" --cross-view-max-skew-s "$WP3_CROSS_VIEW_MAX_SKEW_S" --plane-max-offset-mm "$WP3_PLANE_MAX_OFFSET_MM"
    --stitch-min-period-s "$WP3_STITCH_MIN_PERIOD_S" --semantic-min-period-s "$WP3_SEMANTIC_MIN_PERIOD_S"
    --temporal-skip "$TEMPORAL_SKIP")
  export WP3_STITCH_HZ="${WP3_STITCH_HZ:-10}"
  if [ "$PC_DETAIL" = high ]; then
    export WP3_STITCH_STRIDE=1 WP3_STITCH_VOXEL_ROI_MM=2 WP3_STITCH_VOXEL_ENV_MM=5 WP3_STITCH_MAX_POINTS=120000
    say "point cloud detail: high (full resolution, 2 mm / 5 mm voxels, up to 120k points)"
  fi
  [ -n "$SEMANTIC_WEIGHTS" ] && WP3_ARGS+=(--semantic-weights "$SEMANTIC_WEIGHTS")
  [ -n "$VISUAL_PROMPTS" ] && WP3_ARGS+=(--visual-prompts "$VISUAL_PROMPTS")
  [ -n "$SEMANTIC_PROMPTS" ] && WP3_ARGS+=(--semantic-prompts "$SEMANTIC_PROMPTS")
  if [ "$WP3_TIER_C" = 1 ]; then
    WP3_ARGS+=(--cpp-ingest on --advisory-oop on --rate-hz "${WP3_RATE_HZ:-30.0}" --publish-overlay off)
    say "WP3 Tier-C C++ mode: ON (cpp_ingest SHM + _wp3_cpp_core + off-GIL parallel advisory, rate=${WP3_RATE_HZ:-30.0} Hz)"
  elif [ -n "$WP3_RATE_HZ" ]; then
    WP3_ARGS+=(--rate-hz "$WP3_RATE_HZ")
  fi
  WOOD_CFG="$WP3_DIR/ros2_ws/src/wp3_live_perception/config/wooden_cubes_live.json"
  if [ "$WP3_PROFILE" = wood ]; then
    if [ -f "$WOOD_CFG" ]; then
      WP3_ARGS+=(--config "$WOOD_CFG"); say "WP3 profile: wooden cubes ($WOOD_CFG)"
    else
      warn "--wp3-profile wood: $WOOD_CFG not found: using the Jenga profile"
    fi
  elif [ "$BLOCKS" = "wood" ] && [ -f "$WP3_DIR/ros2_ws/src/wp3_live_perception/config/historical_props_19nov_board.json" ]; then
    WP3_ARGS+=(--config "$WP3_DIR/ros2_ws/src/wp3_live_perception/config/historical_props_19nov_board.json")
  fi
  if [ -n "$REPLAY" ]; then
    # The bag holds the REAL arm's /joint_states and /tf; they would fight the simulated arm, so they are
    # never replayed (/tf_static, cameras and IMU still are).
    spawn bag_replay bag_replay.log ros2 bag play "$REPLAY" --loop --clock 100 --exclude-topics /joint_states /tf
    WP3_ARGS+=(--calibration-check off)
  fi
  if ros2 topic list 2>/dev/null | grep -q '^/wp3_live/health$'; then
    warn "a WP3 node is already publishing; not starting another"
  else
    spawn wp3_live wp3_live.log bash "$WP3_DIR/scripts/launch_live.sh" "${WP3_ARGS[@]}"
    WP3_PID=${CHILDREN[-1]}
    for _w in $(seq 1 20); do
      alive $WP3_PID || break
      if [ "$WP3_TIER_C" = 1 ] && [ -e "/dev/shm/wp3_ingest_v1_d${ROS_DOMAIN_ID:-67}" ] && grep -q "wp3_cpp_ingest READY" "$LOGS/wp3_live.log" 2>/dev/null; then
        break
      fi
      if [ "$WP3_TIER_C" = 0 ] && grep -q "advisory_mode=" "$LOGS/wp3_live.log" 2>/dev/null; then
        break
      fi
      sleep 0.5
    done
    if ! alive $WP3_PID; then
      grep -h -m1 -E "requested but unavailable|FATAL|Error" "$LOGS/wp3_live.log" >> "$RUNLOG" || true
      die "WP3 live node stopped (see $LOGS/wp3_live.log)"
    fi
    grep -h -m1 "V4 backend" "$LOGS/wp3_live.log" 2>/dev/null | sed 's/^/backend: /' >> "$RUNLOG" || true
    grep -h -m1 -E "stitcher runs in its own process|stitch process could not start" "$LOGS/wp3_live.log" 2>/dev/null | sed 's/^/stitch: /' >> "$RUNLOG" || true
    grep -q "FALLBACK" "$LOGS/wp3_live.log" 2>/dev/null && warn "WP3 V4 is running on CPU fallback (--gpu auto)"
  fi
fi

# ---------------------------------------------------------------- 4. calibration, perception, Etee, fake cameras
CALIB_ARGS=(--board-thickness-mm "$BOARD_THICK" --out "$ROS/wp3_table_tf.yaml")
[ -n "${WP3_BOARD_TF:-}" ] && CALIB_ARGS+=(--board-tf "$WP3_BOARD_TF")
[ $AUTO_CALIB = 1 ] && CALIB_ARGS+=(--auto-calibrate --yes)
spawn self_calib self_calib.log python3 fiducial_self_calib.py "${CALIB_ARGS[@]}"
# GUI "Recalibrate" button: runs calib_wizard.py on request (typed YES / TABLE in the app); every motion still gated
# RC 4 Dec: also in --sim (with --fake-cameras the wizard can be rehearsed; its motion is the simulated arm's)
if { [ $LIVE = 1 ] || [ "$MODE" = sim ]; } && [ -z "$REPLAY" ] && [ -n "$WP3_DIR" ]; then
  spawn calib_launcher calib_launcher.log python3 calib_launcher.py --wp3 "$WP3_DIR" --log-dir "$LOGS"
fi

ETEE_ARGS=(--bind "$ETEE_BIND" --port "$ETEE_PORT")
for ip in "${ETEE_ALLOW_IPS[@]}"; do ETEE_ARGS+=(--allow-ip "$ip"); done
spawn etee_bridge etee_bridge.log python3 etee_bridge.py "${ETEE_ARGS[@]}"

[ $FAKECAM = 1 ] && spawn fake_cameras fake_cameras.log python3 fake_cameras.py

PERC_FLAGS=(--perception "$PERCEPTION")
[ $LIVE = 1 ] && PERC_FLAGS+=(--live --max-pose-age-ms "$WP3_MAX_POSE_AGE_MS")
[ $MANUAL_TABLE = 1 ] && PERC_FLAGS+=(--manual-table)
[ $AUTO_CALIB = 1 ] && PERC_FLAGS+=(--auto-calibrate)
[ $CALIBRATE = 1 ] && [ $LIVE = 1 ] && PERC_FLAGS+=(--wait-for-calibration)
[ -n "$MIN_OBJECT_MM" ] && PERC_FLAGS+=(--min-object-mm "$MIN_OBJECT_MM")
[ $MOCK = 1 ] && [ ${#MOCK_FLAGS[@]} -gt 0 ] && PERC_FLAGS+=("${MOCK_FLAGS[@]}")
[ $MOCK = 0 ] && [ $LIVE = 0 ] && PERC_FLAGS+=(--no-mock)
spawn perception perception.log bash start_perception.sh "${PERC_FLAGS[@]}"
spawn recorder recorder.log python3 demo_recorder.py

# ---------------------------------------------------------------- 5. GUI (local by default)
if [ $ROSBRIDGE = 1 ]; then
  ros2 pkg prefix rosbridge_server >/dev/null 2>&1 || die "--rosbridge: rosbridge_server is not installed"
  warn "rosbridge on 127.0.0.1:$ROSBRIDGE_PORT publishes ANY topic with no Origin check; open GUI with ?rosbridge=1"
  spawn rosbridge rosbridge.log ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1 port:="$ROSBRIDGE_PORT"
else
  say "GUI uses built-in /ws/ros endpoint (Origin-checked, allow-listed topics)"
fi
cd "$HERE/gui"
# mode banner: the backend says which mode this is (never guessed by the browser)
export TWIN_MODE="$([ -n "$REPLAY" ] && echo replay || echo "$MODE")" TWIN_RUN_MANIFEST="$LOGS/manifest.json"
spawn gui gui.log python3 twin_gui_server.py --bind "$BIND" --port "$GUI_PORT" --pc-port "$PC_PORT" "${ORIGINS[@]}"
for i in $(seq 1 30); do curl -s -o /dev/null "http://127.0.0.1:$GUI_PORT/" && break; sleep 0.5; done
alive $HOLD_PID || die "the motion authority stopped: see $LOGS/etee_hold.log"
say "ready: http://localhost:$GUI_PORT   logs: $LOGS"
[ -z "${TWIN_NO_BROWSER:-}" ] && command -v cmd.exe >/dev/null 2>&1 && cmd.exe /c start "http://localhost:$GUI_PORT" >/dev/null 2>&1 || true

# Optional guided calibration wizard (runs in foreground using touch_off lease, no hold-node restart!)
if [ $CALIBRATE = 1 ]; then
  [ -n "$WP3_DIR" ] || die "--calibrate needs WP3_DIR for register_board.py and board reference"
  REF="$(find "$WP3_DIR/.." "$WP3_DIR/../.." ~ -maxdepth 5 -name '*board_orientation_reference.json' 2>/dev/null | head -1 || true)"
  # no saved reference: the current camera fit's diagnostics seed register_board.py's corner order just as well
  [ -f "$REF" ] || REF="${CAM_BOARD_TF:-$(ls -t "$HOME"/wp3_board_*/current_board_tf.json 2>/dev/null | head -1)}"
  [ -f "$REF" ] || die "no board orientation reference (board_orientation_reference.json or a previous current_board_tf.json)"
  say "Starting guided calibration wizard (touch_off lease active during Step B only)"
  (cd "$ROS" && python3 calib_wizard.py --wp3 "$WP3_DIR" --ref "$REF") || warn "calib_wizard exited with non-zero status"
fi

while alive $ARM_PID && alive $HOLD_PID; do sleep 2; done
alive $ARM_PID || die "the arm launch stopped: see $LOGS/arm.log"
die "the motion authority stopped: see $LOGS/etee_hold.log"

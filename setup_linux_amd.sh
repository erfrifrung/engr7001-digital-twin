#!/usr/bin/env bash
# Bootstrap ENGR7001 Digital Twin v8.2 + WP3 V4 on Ubuntu 24.04 (ROS 2 Jazzy + AMD ROCm / CPU)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PARENT_DIR="$(cd "$HERE/.." && pwd)"
WP3_REPO_URL="${WP3_REPO_URL:-https://github.com/erfrifrung/engr7001-perception.git}"
WP3_BRANCH="${WP3_BRANCH:-v4-gpu-twin-v6}"
WP3_REPO_DIR="${WP3_REPO_DIR:-$PARENT_DIR/engr7001-perception}"

SKIP_TESTS=0
NO_BUILD=0
REBUILD=0
CUSTOM_WP3=""

while [ $# -gt 0 ]; do
  case "$1" in
    --skip-tests) SKIP_TESTS=1 ;;
    --no-build) NO_BUILD=1 ;;
    --rebuild) REBUILD=1 ;;
    --wp3-dir)
      [ $# -ge 2 ] || { echo "[setup] --wp3-dir needs a path" >&2; exit 2; }
      CUSTOM_WP3="$2"; shift ;;
    -h|--help)
      sed -n '2,25p' "$0"
      exit 0 ;;
    *)
      echo "[setup] unknown option: $1" >&2
      exit 2 ;;
  esac
  shift
done

say() { printf '\033[1;34m[setup]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[setup]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[setup] ERROR:\033[0m %s\n' "$*" >&2; exit 1; }

command -v git >/dev/null 2>&1 || die "git is not installed (sudo apt install -y git)"
command -v python3 >/dev/null 2>&1 || die "python3 is not installed"

# 1. ROS 2 Jazzy + xArm workspace
[ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash"
set +u
source /opt/ros/jazzy/setup.bash
XARM_WS="${XARM_WS:-$HOME/xarm_ws}"
[ -d "$XARM_WS/install" ] || XARM_WS="$HOME/xarm6_ws"
[ -f "$XARM_WS/install/setup.bash" ] || die "xArm workspace not found at ~/xarm_ws or ~/xarm6_ws"
source "$XARM_WS/install/setup.bash"
set -u
say "ROS 2 Jazzy + xArm workspace sourced ($XARM_WS)"

# 2. WP3 V4 perception checkout
if [ -n "$CUSTOM_WP3" ]; then
  WP3_V3="$(cd "$CUSTOM_WP3" && pwd)"
else
  if [ ! -d "$WP3_REPO_DIR/.git" ]; then
    say "Cloning $WP3_REPO_URL ($WP3_BRANCH) -> $WP3_REPO_DIR"
    git clone --branch "$WP3_BRANCH" "$WP3_REPO_URL" "$WP3_REPO_DIR"
  else
    say "Found existing WP3 repo at $WP3_REPO_DIR"
    if git -C "$WP3_REPO_DIR" status --porcelain | grep -q .; then
      warn "WP3 repo has local edits; leaving current checkout untouched"
    else
      git -C "$WP3_REPO_DIR" fetch origin "$WP3_BRANCH" || true
      git -C "$WP3_REPO_DIR" checkout "$WP3_BRANCH"
    fi
  fi
  WP3_V3="$WP3_REPO_DIR/versions/v3"
fi
[ -f "$WP3_V3/scripts/launch_live.sh" ] || die "WP3 launch_live.sh not found under $WP3_V3"
say "WP3 V4 ready: $WP3_V3 ($(git -C "$WP3_V3" rev-parse --short HEAD 2>/dev/null || echo unknown))"

# 3. Build WP3 ros2_ws overlay if needed
if [ $NO_BUILD = 0 ]; then
  if [ $REBUILD = 1 ] || [ ! -f "$WP3_V3/ros2_ws/install/setup.bash" ]; then
    command -v colcon >/dev/null 2>&1 || die "colcon not found (sudo apt install -y python3-colcon-common-extensions)"
    say "Building WP3 V4 ROS 2 overlay..."
    (cd "$WP3_V3/ros2_ws" && colcon build --symlink-install)
  else
    say "WP3 ros2_ws overlay already built ($WP3_V3/ros2_ws/install/setup.bash)"
  fi
fi

# 4. Python deps + AMD ROCm / CPU probe
python3 - << 'PY' "$WP3_V3"
import sys
v3 = sys.argv[1]
missing = []
for mod in ('numpy', 'scipy', 'cv2', 'yaml'):
    try:
        __import__(mod)
    except ImportError:
        missing.append(mod)
if missing:
    print(f'[setup] ERROR: missing Python modules: {missing}. Install python3-numpy python3-scipy python3-opencv python3-yaml.', file=sys.stderr)
    sys.exit(1)

sys.path.insert(0, v3)
try:
    from wp3_live.rocm_venv_bridge import select_gpu_backend
    rep = select_gpu_backend('auto')
    print(f"[setup] GPU probe: active={rep.get('active')} use_gpu={rep.get('use_gpu')} device={rep.get('device') or 'none'} reason={rep.get('reason') or 'ok'}")
except Exception as exc:
    print(f'[setup] WARN: ROCm GPU probe skipped: {exc}')
PY

# 5. Offline + unit test verification
if [ $SKIP_TESTS = 0 ]; then
  say "Running offline verification suites..."
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-98}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export WP3_DIR="$WP3_V3"
  export PYTHONPATH="$HERE/ros:$HERE/gui:$WP3_V3:${PYTHONPATH:-}"
  (cd "$HERE/ros" && python3 test_offline.py && python3 test_twin_grasp.py && python3 test_wp3_offline.py)
  if python3 -m pytest --version >/dev/null 2>&1; then
    (cd "$HERE/ros" && python3 -m pytest -q test_self_calib.py test_v6_features.py test_v6_gate_calib.py test_merged_v8_v6.py test_wrist_mount.py test_recalibrate.py)
  else
    warn "pytest not installed; skipped pytest suites (sudo apt install -y python3-pytest)"
  fi
fi

cat <<EOM

[setup] Ready on $(uname -m)! Next commands:
  1) Isolated simulation + fake cameras:
     bash twin.sh --sim --fake-cameras
  2) Simulated arm + live RealSense cameras + ROCm/CPU WP3 V4:
     bash twin.sh --live --gpu auto
  3) Optional — Enable ROCm YOLOE-26s-seg semantic classifier + hand-caution:
     /home/engr7001/wp3-lab-staging/gpu-check/.venv/bin/pip install -U ultralytics
     python3 ../engr7001-perception/versions/v3/scripts/prepare_yoloe_rocm.py
     bash twin.sh --live --gpu auto --semantic-weights auto
  4) Real xArm6 (explicit consent + E-stop ready):
     bash twin.sh --real --live --gpu auto --semantic-weights auto
EOM

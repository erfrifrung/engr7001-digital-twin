# shellcheck shell=bash
# Pre-launch environment for perception processes. SOURCE it (twin.sh, start_perception.sh); safe under `set -u`.
#
# FastDDS shared memory: every process that exchanges depth/RGB images must use the same Fast DDS profile, set
# BEFORE the process starts (rclpy reads it at init). Uses an already-set FASTRTPS_DEFAULT_PROFILES_FILE, else
# ~/fastdds_shm_profile.xml, else WP3's config/fastdds_shm_profile.xml (the one WP3's lab_env.sh uses).
#
# ROCm: the dynamic linker reads LD_LIBRARY_PATH once, at process start, so setting ROCM_PATH from inside Python
# (rocm_venv_bridge.py) is too late for the HIP runtime libraries. ROCM_PATH/lib is prepended here instead.
# HSA_OVERRIDE_GFX_VERSION is NOT set by default: the lab RX 7650 GRE (gfx1102) must run without it
# (WP3 amd_hw_check.sh treats an override as an unsupported route). Opt in with WP3_HSA_OVERRIDE_GFX_VERSION=11.0.0.

_pe_warn() { printf '\033[1;33m[perception-env] %s\033[0m\n' "$*" >&2; }

if [ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
  _pe_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  for _pe_c in \
    "$HOME/fastdds_shm_profile.xml" \
    "${WP3_DIR:+$WP3_DIR/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml}" \
    "$_pe_here/../wp3_perception/versions/v3/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml" \
    "$_pe_here/../../engr7001-perception/versions/v3/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml" \
    "$HOME/engr7001-perception/versions/v3/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml"
  do
    if [ -n "$_pe_c" ] && [ -f "$_pe_c" ]; then
      FASTRTPS_DEFAULT_PROFILES_FILE="$(cd "$(dirname "$_pe_c")" && pwd)/$(basename "$_pe_c")"
      export FASTRTPS_DEFAULT_PROFILES_FILE
      break
    fi
  done
  unset _pe_c _pe_here
fi
if [ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
  if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  elif [ "$RMW_IMPLEMENTATION" != rmw_fastrtps_cpp ]; then
    _pe_warn "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION ignores the Fast DDS SHM profile $FASTRTPS_DEFAULT_PROFILES_FILE"
  fi
fi

export ROCM_PATH="${ROCM_PATH:-/opt/rocm}"
if [ -d "$ROCM_PATH/lib" ]; then
  case ":${LD_LIBRARY_PATH:-}:" in
    *":$ROCM_PATH/lib:"*) ;;
    *) export LD_LIBRARY_PATH="$ROCM_PATH/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
  esac
fi
if [ -n "${WP3_HSA_OVERRIDE_GFX_VERSION:-}" ]; then
  export HSA_OVERRIDE_GFX_VERSION="$WP3_HSA_OVERRIDE_GFX_VERSION"
  _pe_warn "HSA_OVERRIDE_GFX_VERSION=$HSA_OVERRIDE_GFX_VERSION (opt-in; unsupported ROCm route on gfx1102)"
elif [ -n "${HSA_OVERRIDE_GFX_VERSION:-}" ]; then
  _pe_warn "HSA_OVERRIDE_GFX_VERSION=$HSA_OVERRIDE_GFX_VERSION inherited from the shell (gfx1102 should not need it)"
fi
unset -f _pe_warn

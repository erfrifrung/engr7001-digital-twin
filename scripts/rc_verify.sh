#!/usr/bin/env bash
# RC 4 Dec one-shot verification (offline). Exit 0 = all ran and passed, 1 = something failed.
#   bash scripts/rc_verify.sh [WP3_DIR=<engr7001-perception>/versions/v3] [BAG=<raw bag dir>] [CALIB=<current_board_tf.json>]
# Runs: new twin tests (depth_objects regressions, PR #4 tier-1, calibration session, recalibrate),
#       scorer selftest, and a 5-set CPU replay benchmark smoke test (skipped, not failed, if the bag is absent).
set -u
HERE="$(cd "$(dirname "$0")/.." && pwd)"
WP3_DIR="${WP3_DIR:-$(cd "$HERE/../engr7001-perception/versions/v3" 2>/dev/null && pwd || echo "$HOME/wp3_rc/versions/v3")}"
BAG="${BAG:-/mnt/c/Users/CEX/Downloads/lab_data_20261202/bags/raw_20261202_201409}"
CALIB="${CALIB:-$(dirname "$BAG")/../calibration/wp3_board_20261201_131549/current_board_tf.json}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-88}"
[ "$ROS_DOMAIN_ID" = 67 ] && { echo "refusing ROS_DOMAIN_ID=67 (lab robot domain)"; exit 1; }
set +u; source /opt/ros/jazzy/setup.bash; set -u
FAIL=0
step() { echo; echo "== $*"; }
ok()   { echo "   PASS: $*"; }
bad()  { echo "   FAIL: $*"; FAIL=1; }

step "twin unit/regression tests"
( cd "$HERE/ros" && python3 -m pytest -q test_depth_objects_regressions.py test_depth_tier1.py \
    test_calib_session.py test_recalibrate.py 2>&1 | tail -3 ) | tee /tmp/rc_verify_pytest.txt
grep -qE "^[0-9]+ passed" /tmp/rc_verify_pytest.txt && ! grep -qE "failed|error" /tmp/rc_verify_pytest.txt \
  && ok "pytest" || bad "pytest"

step "scorer selftest (+5 mm x, +10 deg yaw, 1 missing block)"
python3 "$HERE/scripts/score_trials.py" --selftest | tail -2 | grep -q "SELFTEST PASS" && ok "scorer" || bad "scorer"

step "WP3 5-set CPU replay benchmark smoke ($WP3_DIR)"
if [ -d "$BAG" ] && [ -f "$CALIB" ] && [ -f "$WP3_DIR/scripts/replay_v4_bench.py" ]; then
  OUTJ=/tmp/rc_verify_bench.json
  timeout 600 python3 "$WP3_DIR/scripts/replay_v4_bench.py" "$BAG" --calib "$CALIB" --gpu off --max-sets 5 \
      --warmup 1 --max-bag-seconds 4 --out "$OUTJ" > /tmp/rc_verify_bench.log 2>&1
  python3 - "$OUTJ" <<'EOF' && ok "bench smoke" || bad "bench smoke (see /tmp/rc_verify_bench.log)"
import json, sys
d = json.load(open(sys.argv[1]))
print(f"   sets={d['measured_sets']} compute_p50={d['latency_ms']['total']['p50']} ms points_p50={d['points_p50']} io/set={d['io_decode']['ms_per_set_amortised']} ms")
sys.exit(0 if d['measured_sets'] >= 3 and d['points_p50'] > 1000 else 1)
EOF
else
  echo "   SKIP: bag/calibration not present here ($BAG) - not a failure"
fi

echo; [ $FAIL = 0 ] && echo "RC VERIFY: PASS" || echo "RC VERIFY: FAIL"
exit $FAIL

# RUNBOOK 4 Dec — twin + WP3 RC, lab PC, fully offline

**Safety:** REAL-arm motion only as the lab risk assessment allows (supervisor present, e-stop in reach, `twin.sh --real` asks for a typed YES and caps at 30 mm/s). Every step below up to §3 works in `--sim` / `--replay`.

## 0. Unpack (USB `RC_4DEC_lab_package/` → lab PC, no network)
```bash
P=/media/$USER/<USB>/RC_4DEC_lab_package            # adjust the mount point
cd /home/engr7001/engr7001-digital-twin && git status --short   # must be clean; else: git switch -c lab-wip-4dec && git commit -am wip
git fetch "$P/twin_rc-4dec.bundle" rc-4dec:rc-4dec && git switch rc-4dec
cd /home/engr7001/engr7001-perception && git status --short
git fetch "$P/wp3_rc-4dec.bundle" rc-4dec:rc-4dec && git switch rc-4dec
bash /home/engr7001/engr7001-digital-twin/scripts/rc_verify.sh   # exit 0 = RC healthy offline
```

## 1. Preflight (tick each)
| # | Check | How | ✓ |
|---|---|---|---|
| P1 | Prop config matches props | printed 75×25×15 mm → **no flag** (`printed_jenga_live.json`); 45 mm wooden cubes → `--wood`. Wrong one = phantom blocks (2 Dec) | |
| P2 | `Δz_board` measured | callipers on the checkerboard: ____ mm → pass `--board-thickness-mm <Δz>` | |
| P3 | Active board fit | GUI *Calibration* panel shows `wp3_board_20261201_131549` (NOT `..._20261127_144057`) or a fit made today | |
| P4 | Table fit | GUI shows measured table fit; if it says **MANUAL TABLE** (≈1.3 cm / 2.4° off on 1 Dec) do not score accuracy, re-run *Recalibrate → table* | |
| P5 | Mode banner | top banner reads `SIM` / `REPLAY` / `REAL` exactly as intended | |
| P6 | Receiver ack | Calibration panel: camera fit *applied by WP3* (epoch match) or explicit *acknowledgement unavailable* | |

## 2. Launch
```bash
cd /home/engr7001/engr7001-digital-twin
export WP3_DIR=/home/engr7001/engr7001-perception/versions/v3
bash twin.sh --sim                                      # dry: GUI on http://localhost:8000
bash twin.sh --live --perception wp3 --gpu auto --board-thickness-mm <Δz>   # cameras, arm simulated
bash twin.sh --replay <bag_dir> --gpu off               # replay: private domain 97, bag /joint_states + /tf excluded
```

## 3. First trial — one independently measured printed block
1. Place one printed block; measure its centre (x, y in `jenga_table`, z, yaw) with ruler/callipers → row in `gt_4dec.csv` (columns: `trial_id,block_id,x_mm,y_mm,z_mm,yaw_deg,measured_by,uncertainty_mm,t_start,t_end`; `t_start/t_end` = `date +%s.%N` before/after).
2. Verify in order: world → robot-base mapping (GUI marker over the block, `ros2 run tf2_ros tf2_echo world jenga_table`), active twin calibration (P3/P4), pose the receiver gets (`ros2 topic echo --once /wp3_live/scene_observation` → `pose_table_m`).
3. Score: `python3 scripts/score_trials.py gt_4dec.csv ~/twin_logs/<run>/wp3_live/live_predictions.jsonl.gz --json trial1.json`
4. Only if T1 passes: 4 positions (near-left, near-right, far-left, far-right) × yaw 0/30/60/90° (16 rows), same scorer.

## 4. Results (Predicted from RC evidence; fill Measured tomorrow)
| Test | Predicted | Measured | Pass/Fail |
|---|---|---|---|
| T1 single block XY error | ≤ 10 mm (fails if MANUAL TABLE: ~13 mm) | | |
| T1 Z error (after `Δz_board`) | ≤ 5 mm | | |
| T1 yaw error (mod 180°) | ≤ 5° | | |
| Grid 16 poses XY median / p95 | ≤ 6 / ≤ 12 mm | | |
| Grid yaw median / p95 | ≤ 3 / ≤ 8° | | |
| Pose age p95 | ≤ 300 ms (2 Dec replay slice 184 ms) | | |
| Misses / duplicates | 0 / 0 | | |
| V3.2-1 block at 45°, 3 min | track IDs single digits; `snapshot_commit_eligible` ≥ 90 % | | |
| V3.2-2 4-corner 15 mm removal | clears in 0.2–1 s at all 4 corners | | |
| V3.2-3 hidden > 10 s under arm | stays `STALE` (grey in MoveIt), retires 0.2–1 s after clear | | |
| V3.2-4 bumped camera (> 6° / > 15 mm) | that camera `calibration.status = mismatch`, others keep fusing | | |
| Wizard: refresh mid-calibration | same step, waiting-for and one next action shown | | |

Off-switches if a V3.2 check misbehaves: `--calibration-check off` (healthy cam trips mismatch), `--retire-on-observed-free off` (pick-spot ghost).

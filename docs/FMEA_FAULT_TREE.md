# ENGR7001 digital twin: fault tree and FMEA

Scope: the xArm 6 digital twin as merged on `main` (v8.2 safety/calibration + v8.3 YOLOE semantic caution + wrist
camera mount), operated by Etee / keyboard hold-to-move teleop through `etee_hold.py`, with WP3 RGB-D block perception
feeding the MoveIt planning scene.

Where a mitigation is a piece of code, it is named so the claim can be checked. Where an occurrence rating is backed by
the Monte Carlo suite, the row points at the table in
[`report_benchmarks/REPORT_BENCHMARKS.md`](report_benchmarks/REPORT_BENCHMARKS.md) (regenerate with
`python3 scripts/generate_report_benchmarks.py`). Every other S / O / D number is an engineering judgement and is
marked as such; they are a starting point for the team to argue over, not measured values.

## 1. Top events

| ID | Top event (hazard) | Harm |
|---|---|---|
| TE1 | Tool or wrist camera strikes the table / base plate | Damaged gripper, F/T sensor or D435i; scratched table |
| TE2 | Arm strikes a person's hand in the workspace | Minor injury (the xArm 6 is a cobot; speeds ≤ 0.15 m/s in the twin) |
| TE3 | Arm strikes a block, fence or fixed fixture that the twin believed elsewhere | Knocked-over stack, damaged fixture |
| TE4 | Arm moves without a current operator command | Any of the above, plus loss of trust in the system |

## 2. Fault tree

The tree is written for TE1 and TE2, the two the benchmarks speak to. OR gates: any child causes the parent. AND
gates: all children are needed. Leaves carry the FMEA row that covers them.

```mermaid
flowchart TD
  TE1["TE1 Tool strikes table"]:::top
  TE1 --- G1{{OR}}
  G1 --> A1["Table plane wrong in the twin"]
  G1 --> A2["Arm passes the floor limit"]
  G1 --> A3["Tool geometry wrong<br/>(lowest point not where the twin thinks)"]

  A1 --- G2{{OR}}
  G2 --> L1["Hand-eye calibration error<br/>(pixel noise, few poses, divergence) [F1, F2]"]
  G2 --> L2["Stale / mixed calibration epoch [F3]"]
  G2 --> L3["Board moved after Stage A [F4]"]

  A2 --- G3{{AND}}
  G3 --> L4["Stop demanded inside the slow zone"]
  G3 --> G4{{OR}}
  G4 --> L5["Speed too high for latency + deceleration [F5]"]
  G4 --> L6["Joint-state stall / stale clearance [F6]"]
  G4 --> L7["Envelope disabled (--no-envelope) [F7]"]

  A3 --- G5{{OR}}
  G5 --> L8["Gripper opening or tilt ignored [F8]"]
  G5 --> L9["TCP offset / F/T stack length wrong [F9]"]

  TE2["TE2 Arm strikes a hand"]:::top
  TE2 --- H1{{AND}}
  H1 --> B1["Hand in workspace"]
  H1 --> H2{{OR}}
  H2 --> B2["Hand not in the collision scene<br/>(depth occlusion / gating) [F10, F11]"]
  H2 --> B3["Semantic caution misses or is stale [F12]"]
  H2 --> B4["Operator drives toward the hand [F13]"]
  H1 --> B5["F/T contact stop too late or mis-tared [F14, F15]"]

  classDef top fill:#fde2e2,stroke:#ec4647,color:#191919
```

Reading the tree: TE2 needs a hand in the workspace **and** a missed or late perception layer **and** a late contact
stop, so the three layers (depth occupancy, YOLOE caution, F/T limit) are independent barriers. TE1 has a single OR at
the top: any one of a wrong table, a passed limit or a wrong tool model is enough, which is why the calibration gates
and the 3D lowest-point model carry most of its weight.

## 3. FMEA

S = severity, O = occurrence, D = detection (1 = certain to be caught before harm, 10 = not caught). RPN = S·O·D.
"MC" in the evidence column means the occurrence rating is backed by the Monte Carlo suite; everything else is
judgement.

| # | Item / function | Failure mode | Effect | Cause | Current controls (code) | S | O | D | RPN | Evidence | Recommended action |
|---|---|---|---|---|---|---|---|---|---|---|---|
| F1 | Hand-eye self-calibration (`self_calib_core.solve_hand_eye_se3`) | Camera pose off by several mm | Blocks and table placed wrongly; grasps miss; table plane offset (TE1, TE3) | Corner noise ≥ 1 px (blur, small tag, far camera) | `calib_store.validate` fit-RMS ≤ 1.5 mm, held-out ≤ 2.5 mm, rotation spread ≥ 15°; `EncoderStabilityGate`; sharpness check | 6 | 3 | 3 | 54 | MC §1: at σ ≤ 0.5 px, 95% of accepted solves put table points within 1.9 mm; at 1 px only 61% pass the fit gate, at 2 px none | Log `rms_px` per run; warn the operator when it exceeds 0.5 px |
| F2 | Hand-eye solve with few poses | Solver converges to a wrong minimum (metres off) | Wrong camera pose (TE1, TE3) | Fewer than 6 usable poses; IPPE mirror flip in the PnP initial guess | Fit-RMS gate; `MIN_SAMPLES = 5`; 4-way tag-mount hypothesis sweep in `solve_with_validation` | 8 | 2 | 2 | 32 | MC §1 pose ablation: 7.5% of 4-pose and 0.3% of 8-pose solves diverge; none of the diverged solves in 10,000 trials passed the fit gate | Keep all 8 gate poses; raise `MIN_SAMPLES` to 6 |
| F3 | Calibration epoch hand-over (`calib_store`, `wp3_scene_bridge`) | Poses computed under an old table transform kept in the scene | Phantom or misplaced blocks (TE3) | Re-calibration while perception is running | Epoch latch; bridge clears old-epoch poses; `consumer_accepts(min_epoch)` | 5 | 2 | 2 | 20 | Judgement (code review) | None |
| F4 | Stage A board fit | Checkerboard moved after registration | Table frame wrong (TE1) | Board bumped; board left on table for `--real` | `compute_live_drift_residual` drift monitor; `chain_world_to_table` z-floor residual ≤ 4 mm | 7 | 3 | 4 | 84 | Judgement | Pre-flight check that the board is still where Stage A saw it before arming `--real` |
| F5 | Envelope speed scaling (`evaluate_envelope`) | Stop demanded near the floor overshoots | Tool touches table (TE1) | High commanded speed, long latency, low deceleration, shallow approach angle (scaling ∝ inward component) | Slow zone 45 mm, `min_scale 0.15`, `max(0.10, frac·scale)`; `max_length` caps planned moves at the limit; `--speed` capped at 0.15 m/s | 5 | 4 | 5 | 100 | MC §3: contact in 8.7% of trials with the envelope vs 13.4% without; ~0.5% vs ~5% at 40 ms latency, ~16% vs ~18% at 180 ms | Make `min_scale` latency-aware, or cap speed so that v·L + v²/2a < clearance |
| F6 | Joint-state stream | Clearance computed from stale pose | Late slowdown or stop (TE1, TE4) | Driver stall, DDS hiccup | `JS_GAP_STOP_S = 0.10` stall stop; `watchdog` hold-here; fast `/xarm/joint_states` topic | 6 | 3 | 2 | 36 | MC §3 sweeps 20-200 ms latency | Publish js age in GUI |
| F7 | Operator flags | Envelope switched off | No speed scaling near limits (TE1) | `--no-envelope` left on from testing | Hard limits and `max_length` still apply | 5 | 2 | 6 | 60 | MC §3 "envelope off" arm | Refuse `--no-envelope` together with `--real` |
| F8 | Tool model (`lowest_tool_z`) | Tilted gripper or D435i bracket below fingertip height | Bracket strikes table (TE1) | Wrist pitched; gripper open | `tool_envelope_bounds` uses both fingertip edges and 8 bracket corners | 6 | 2 | 3 | 36 | Covered by `test_merged_v8_v6` T3 | None |
| F9 | TCP offset | Fingertip length wrong | Floor limit applied to the wrong point (TE1) | F/T stack changed; gripper swapped | Coin-test constants `FINGERTIP_CLOSED/OPEN`; `MIN_CLEARANCE` 1.5 mm | 6 | 2 | 6 | 72 | Judgement | Re-measure after any hardware change; record in `CHANGES.md` |
| F10 | Depth fusion (`fast_frames_to_height_map`) | Object under an overhanging hand not seen | Block hidden; hand reported in its place (TE3) | 2.5D height map averages all cameras per cell, so the hand's height dominates the block beneath it | Hand itself is boxed as an `obj_*` obstacle; YOLOE caution | 4 | 4 | 4 | 64 | MC §2: a block under a hovering hand is boxed in ≤ 7% of scenes with any camera set, while the hand itself is boxed in 98.6% (3 cameras) | Accept as a known limitation; optionally hold the last block pose while a hand box covers it |
| F11 | Wrist depth gating (`wrist_depth_allowed`) | Wrist view dropped while the arm moves | Less coverage; single-camera accuracy (TE2, TE3) | Arm away from home without a dynamic wrist TF | `wrist_mount_tf.py` publishes `link_eef → wrist_link`; `MAX_MOUNT = 0.30 m` sanity check | 4 | 3 | 3 | 36 | MC §2: any two cameras box an unoccluded block 100% of the time; the oblique tripod alone manages only 46% (side faces widen the footprint) | None |
| F12 | YOLOE semantic caution (`evaluate_semantic_caution`) | Hand missed or detection stale | No 0.35x slowdown near a hand (TE2) | Low confidence, ROCm node down | Decays to 1.0 after 0.6 s (fails to "no caution", by design advisory); hand still enters the scene as depth occupancy | 7 | 3 | 5 | 105 | Judgement | Distance-graduated cap (in progress in another thread); show "caution offline" in the GUI |
| F13 | Operator input | Operator pushes toward a hand or a glitch reverses direction | Motion toward hazard (TE2, TE4) | Human error; Etee packet glitch | Hold-to-move (release = stop); `InputSpikeFilter`; `CMD_VEL_TIMEOUT 0.3 s` | 7 | 3 | 3 | 63 | Judgement | None beyond training |
| F14 | F/T contact stop | Contact force reaches the limit late | Higher impact force (TE2) | 12 N limit; single-sample dropouts | `FTSpikeFilter` median; 2.5 N limit during touch-off lease | 6 | 2 | 4 | 48 | Judgement | Lower `--force-limit-n` for human-shared sessions |
| F15 | F/T tare | Tare latched while loaded | Offset hides real contact (TE2) | Tare while touching or holding | `check_ft_tare_guard` five-check guard (stationary, fresh, empty, settled, < 15 N) | 6 | 2 | 2 | 24 | `test_merged_v8_v6` 4a.2 | None |
| F16 | Motion authority (`motion_gate`, `authority_guard`) | Second node commands the arm | Uncoordinated motion (TE4) | Bench tool run beside the twin | `refuse_if_twin_authority`; single gate with approval, freshness, idle checks | 8 | 1 | 3 | 24 | Judgement | None |

### Ranking

Highest RPN first: F12 semantic caution (105), F5 envelope overshoot (100), F4 board moved (84), F9 TCP offset (72),
F10 hand-over-block occlusion (64), F13 operator (63), F7 envelope off (60), F1 calibration noise (54).
F5 and F10 are the two where the Monte Carlo data moved the rating; F12 and F4 are the two where the team has no
data yet and the next measurements would do the most good.

## 4. How the benchmarks map onto this table

| Benchmark | FMEA rows | What it shows |
|---|---|---|
| §1 calibration noise vs pose error | F1 | Error grows roughly linearly with pixel noise; the `calib_store` fit gate decides how much of it reaches the robot |
| §1 pose-count ablation | F2 | Fewer poses: higher error and occasional divergence; the gate is the barrier |
| §2 occlusion resilience | F10, F11 | Extra cameras recover a block occluded from one view; nothing recovers a block under a hovering hand, but the hand itself is boxed |
| §3 envelope braking | F5, F6, F7 | Paired with/without envelope: contact probability vs latency |

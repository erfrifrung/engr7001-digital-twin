# RC 4 Dec — STATUS (twin + WP3 lab-offline release candidate)

Host for all RC work: shadi's PC, WSL Ubuntu-24.04, ROS 2 Jazzy, **Intel i7-1185G7 (4C/8T), 7 GB RAM in WSL**.
Sim / replay only. `ROS_DOMAIN_ID=88` for every test (never 67). Real mode never started.

## Revisions

| Repo | RC path | Branch | Baseline | Notes |
|---|---|---|---|---|
| twin | `/home/cex/twin_orch_work_20261201/twin_rc` (worktree of `publish_digital_twin`) | `rc-4dec` | `739d23a` | see commits below |
| WP3 | `/home/cex/wp3_rc` (offline clone of the `ChatGPT/7001` repo) | `rc-4dec` | `308f663` (`v4-gpu-twin-v6`) | |

### Open draft PRs — reconciliation (all twin PRs are based on `2e774b4`, the parent of `739d23a`, so they cherry-pick cleanly on top of it; `git diff 739d23a <pr>` shows them "deleting" the Recalibrate button only because they predate it)

| PR | Head | Own commits on `2e774b4` | Disposition in `rc-4dec` |
|---|---|---|---|
| Twin #1 control/safety/health (envelope CBF) | `ae9121b` | 3 | **deferred** — control change, out of RC scope; tracked in inventory |
| Twin #2 YOLOE mask outlines + board reminder | `daf7d51` | 1 | P2 — planned cherry-pick (GUI) with Perception #3 |
| Twin #3 F-T / held object / hand-clearance mode | `b9395a4` | 2 (incl. one from #1) | **deferred** — control change; `--hand-clearance-mode` default `flat` |
| Twin #4 depth_objects `tg` + `Duration` fixes | `3c1fdf8` | 1 | **cherry-picked** (Section 1) + counters + real-node regression test |
| Twin #5 Monte Carlo / FMEA | `57ba78e` | 1 | deferred (docs/evidence only; reuse in MARK_GAPS) |
| Twin #6 calibration validity + 180° guard | `9112847` | 2 | P2 — planned cherry-pick |
| WP3 #3 mask outlines in gpu_detections | `998ac80` | 1 | P2 — planned, paired with twin #2 |
| WP3 #4 Z-buffered mask fusion + batched inference | `8c9d4d0` | 1 | P1 — cherry-pick **after** Section 4 baseline (so the benchmark baseline stays `308f663`) |
| WP3 #5 calibration validity + 180° guard | `5045772` | 2 | P2 — planned, paired with twin #6 |

"Combined ROS run passed on lab PC" (earlier claim): **reported, unverified** against these RC SHAs (no matching log found).

## Commands

```bash
# tests (Section 1)
source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=88
cd ~/twin_orch_work_20261201/twin_rc/ros && python3 -m pytest -q test_depth_objects_regressions.py test_depth_tier1.py
```

## Decisions

- D1 Section 1: the two `depth_objects.py` defects were already fixed in Twin PR #4 (`3c1fdf8`); cherry-picked it instead of re-fixing, then added on top: a counter `silent_failures{gpu_dets,wrist_tf}` shown in the `[status]` log line, and a throttled (5 s) warning on the stamped wrist TF path (PR #4 still swallowed it silently).
- D2 WP3 repo has neither pattern: `live_node.py` (v1–v3) already uses `rclpy.duration.Duration`; no `tg.` usage.
- D3 YOLOE weights: only loaded if `~/wp3_models/yoloe-26s-seg.pt` + verified manifest exist (`launch_live.sh` L112); `prepare_yoloe_rocm.py` is the only downloader and is never called at runtime. None present on this host → RC runs `--gpu off`; on the lab PC weights load only if already present locally.

## Evidence

- `rc_evidence/section1/old_code_739d23a.txt` — the new regression tests run against `739d23a`'s `ros/`: **3 failed** (leak filter stays empty; stamped wrist lookup returns None; no counters).
- `rc_evidence/section1/new_code.txt` — RC: **16 passed** (3 new + 13 from PR #4's `test_depth_tier1.py`).

### 2 Dec stuck wizard — root cause (logs read in place, `runs/20261202_195535_real`)

README hypothesis ("home move happened, operator never pressed Continue") is **partly confirmed, and there is also a code defect**:
1. `calib_launcher.log`: `RECALIB_STARTED` 1796241701.30 (20:01:41), mode `full`, ref `wp3_board_20261201_131549`.
2. Home move happened: `arm.log` plan request 1796241705.65 → `xarm6_traj_controller: Goal reached, success!` 1796241706.65 (~5 s after start). The wizard printed no `gated go_home did not complete` warning.
3. No Continue ever reached the wizard: its log (6 lines) ends at `Then continue.`; any Continue would have printed `Measuring the board ...` next. The GUI server does not log `/twin/calib` and the GUI session JSONL only has `sample` rows, so a click is not recorded either way.
4. Operator was not aware the wizard was waiting: 1796241770–1800 (20:02:50–20:03:20) `arm.log` shows 9 trajectory goals, each cancelled, and 31 Cartesian-path requests (jogging), while the wizard still sat at step 1 of 2.
5. Code defect (739d23a `ros/calib_wizard.py` L140–149, L101–104): the prompt with its **Continue** button is published *before* the blocking `go_home_gated()`, and `wait()` starts with `capture.clear()`. A Continue pressed during the home move is **silently discarded**, and the prompt never changes after the move ends (it still says "The arm goes to its home pose now"). From the logs, I can't tell whether the operator pressed during those ~5 s or never pressed; either way the UI gave no signal of what it was waiting for.

## Tomorrow / hardware

- (filled in as sections complete)

## Remaining

- Sections 2–5, gate.

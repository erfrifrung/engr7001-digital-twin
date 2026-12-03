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
| Twin #2 YOLOE mask outlines + board reminder | `daf7d51` | 1 | **deferred**: cherry-pick conflicts in `gui/twin_gui_server.py`, `twin.sh`, `CHANGES.md` with S3 |
| Twin #3 F-T / held object / hand-clearance mode | `b9395a4` | 2 (incl. one from #1) | **deferred** — control change; `--hand-clearance-mode` default `flat` |
| Twin #4 depth_objects `tg` + `Duration` fixes | `3c1fdf8` | 1 | **cherry-picked** (Section 1) + counters + real-node regression test |
| Twin #5 Monte Carlo / FMEA | `57ba78e` | 1 | deferred (docs/evidence only; reuse in MARK_GAPS) |
| Twin #6 calibration validity + 180° guard | `9112847` | 2 | **cherry-picked** → `ba159e3`, `945e5ff` (red-team suite 18 passed, 1 xfailed; its `etee_hold.py` change only makes the envelope check use the enclosing world AABB, which is more conservative) |
| WP3 #3 mask outlines in gpu_detections | `998ac80` | 1 | **deferred** with twin #2 (twin side conflicts with S3) |
| WP3 #4 Z-buffered mask fusion + batched inference | `8c9d4d0` | 1 | **cherry-picked** → `e98ca5a` (note: it was staged in the WP3 worktree from ~15:27, so the profile run and both "after" benchmark runs include it; baseline runs 1–2 are pure `308f663` + instrumentation) |
| WP3 #5 calibration validity + 180° guard | `5045772` | 2 | **cherry-picked** → `069d1be`, `fd08344` |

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

- Sim GUI (RC `140f4d5`, `twin.sh --sim --fake-cameras --gui-port 8010`, domain 88):
  - (b) `rc_evidence/screens/after_b1_missing_prerequisite.jpg`: banner `MODE: SIM`; panel **FAILED**, "no current_board_tf.json to use as orientation reference", one action "Fix it, then Retry", and MANUAL TABLE in red. Recovery: I pointed `~/twin_calibration/last_camera_cal.txt` at the bundle's `wp3_board_20261201_131549` (read in place). Retry then failed on a second real prerequisite, "cameras not publishing: /perception/{wrist,tripod,third}/color/image_raw". After I started camera topics from the 2 Dec bag (`ros2 bag play --topics` cameras only), Retry gave run `5bcdb696`, WAITING EQUIPMENT ("wizard process starting"), then WAITING OPERATOR step 1 of 2 with one Continue.
  - (c) refresh mid-wizard: the Browser pane reload hung (the MJPEG streams kept the page loading, and the pane was hidden on this remote session), so the refresh is shown with what a reloaded page fetches, `/rc_state.json`, in `rc_evidence/gui_sim/session_transcript.txt`: same run, step 1/2, waiting_for, next action Continue.
  - (a) happy path: Continue → PROCESSING "cameras: measuring the board" → `register_board.py` succeeded on the replayed frames → WAITING OPERATOR "Check corner 0" → Cancel → IDLE "calibration cancelled; previous fits stay active". **Not taken to `completed`**: step 2 needs 4 fingertip touch-offs, which I didn't drive in sim in the time left.
  - Stale run id → visible no-op notice (launcher log). Two requests sent with `ros2 topic pub --once` never reached the launcher (discovery race), so double-click and stale-step are covered by unit tests only.
  - "Before" (`739d23a`) screenshots not taken: at `739d23a` the launcher only starts with `--live`, so in sim there is no Recalibrate flow to compare against (and the screenshot budget went to the RC).

- `rc_evidence/section1/old_code_739d23a.txt` — the new regression tests run against `739d23a`'s `ros/`: **3 failed** (leak filter stays empty; stamped wrist lookup returns None; no counters).
- `rc_evidence/section1/new_code.txt` — RC: **16 passed** (3 new + 13 from PR #4's `test_depth_tier1.py`).

### 2 Dec stuck wizard — root cause (logs read in place, `runs/20261202_195535_real`)

README hypothesis ("home move happened, operator never pressed Continue") is **partly confirmed, and there is also a code defect**:
1. `calib_launcher.log`: `RECALIB_STARTED` 1796241701.30 (20:01:41), mode `full`, ref `wp3_board_20261201_131549`.
2. Home move happened: `arm.log` plan request 1796241705.65 → `xarm6_traj_controller: Goal reached, success!` 1796241706.65 (~5 s after start). The wizard printed no `gated go_home did not complete` warning.
3. No Continue ever reached the wizard: its log (6 lines) ends at `Then continue.`; any Continue would have printed `Measuring the board ...` next. The GUI server does not log `/twin/calib` and the GUI session JSONL only has `sample` rows, so a click is not recorded either way.
4. Operator was not aware the wizard was waiting: 1796241770–1800 (20:02:50–20:03:20) `arm.log` shows 9 trajectory goals, each cancelled, and 31 Cartesian-path requests (jogging), while the wizard still sat at step 1 of 2.
5. Code defect (739d23a `ros/calib_wizard.py` L140–149, L101–104): the prompt with its **Continue** button is published *before* the blocking `go_home_gated()`, and `wait()` starts with `capture.clear()`. A Continue pressed during the home move is **silently discarded**, and the prompt never changes after the move ends (it still says "The arm goes to its home pose now"). From the logs, I can't tell whether the operator pressed during those ~5 s or never pressed; either way the UI gave no signal of what it was waiting for.

### Section 3 — calibration UX (commit `cb60e13`)

Path traced: GUI `Recalibrate` (app.js) → `/twin/calib_cmd` (GUI server allow-list) → `calib_launcher.py` (spawns `calib_wizard.py --no-terminal`) → wizard prompts on `/twin/calib_prompt`, answers on `/twin/calib`, home move via `/twin/motion_request` gate.
- `ros/calib_session.py` is the single server-side state (idle | waiting_operator | waiting_equipment | processing | failed | completed; run_id, step i of N, waiting_for, one next action, timestamps, history). `calib_launcher.py` owns it and publishes `/twin/calib_session` (TRANSIENT_LOCAL); GUI server latches it and serves `/rc_state.json` (mode + session). The page renders only that, so a refresh rebuilds the view.
- Operator requests are `{cmd: calib_session, action, run_id, step}`; stale/duplicate → no-op with a visible `notice`; one wizard; cancel at any step; retry resumes at the failed step (`table` mode for step 2).
- Wizard: `waiting_equipment` (motion: arm moving home) during `go_home_gated`, then the Continue prompt only after the move ends. A Continue during the move is now refused visibly instead of vanishing.
- Mode banner: `TWIN_MODE` exported by `twin.sh` (sim | replay | real) → `/rc_state.json` → fixed top banner.
- Fits: camera fit = `current_camera_cal()` file + mtime, ack from WP3 `/wp3_live/health` `calibration_epoch` (V4 still publishes it: `wp3_live/contract.py:101`; it changes `#rN` on reload). Table fit = `/twin/table_calibration` (`wp3_table_tf.py`, epoch 0 = manual → loud MANUAL TABLE). States: saved on disk / applied by receiver / receiver acknowledgement unavailable. Per the two-fit rule, the WP3 epoch acknowledges **only the camera fit**; the table fit's consumer is the twin TF publisher, and MoveIt does not acknowledge, which the panel says.
- Tests: `ros/test_calib_session.py`, 11 pass (happy path, Continue during home move, double-click, stale run/step, single wizard, cancel at each step, retry from failed step, in-wizard retry, missing prerequisite then recovery, refresh rebuild, ack states).
- P2: Twin #6 (`b81294b`, `9112847`) cherry-picked → `ba159e3`, `945e5ff`; its red-team suite: 18 passed, 1 xfailed. Twin #2 (`daf7d51`) **deferred**: it conflicts with S3 in `gui/twin_gui_server.py`, `twin.sh` and `CHANGES.md`.

### Section 4 — one measured CPU optimisation (WP3): NEGATIVE result, reverted

Workload: `replay_v4_bench.py raw_20261202_201409 --calib wp3_board_20261201_131549 --gpu off --max-sets 120 --warmup 3 --max-bag-seconds 15` (first 15 s of the bag so the decoded frames fit 7 GB WSL RAM; same frames/calib/settings every run). Instrumented (WP3 `13015b4`): bag read+decode is one eager pass reported as `io_decode` (amortised per set), compute = stitch+encode+detect+boundary per set; `--dump-sets` per-set outputs; `--profile` cProfile of the compute loop only.

| Host | Run | Sets | Compute p50 ms | Compute p95 ms | I/O ms/set (amortised) |
|---|---|---|---|---|---|
| i7-1185G7, WSL 7 GB | baseline #1 | 117 | 207.2 | 414.1 | 1590 |
| | baseline #2 | 117 | 157.1 | 240.3 | 1215 |
| | sparse `_extract_view` #1 | 117 | 209.1 | 490.1 | 1005 |
| | sparse `_extract_view` #2 | 117 | 255.0 | 547.9 | 1744 |

- Profile (`rc_evidence/bench/baseline_profile_top.txt`): `MultiViewEnvironmentStitcher._extract_view` is the largest cost (11.3 s self of 23.0 s total over 117 sets), then `_voxel_fuse_tier` (2.2 s), `argsort`/`unique` (1.2 s).
- Change tried: back-project and compute normals only at pixels surviving the edge-veil mask. Equivalence **PASS** (117/117 sets: detection + boundary counts identical, max |Δ| 0 on every pose field). But baseline noise is 27.5 % (range/mean of p50), and the candidate was not faster (−27 % mean; other RC work ran on the host at the same time as both "after" runs). The ≥ 10 % beyond noise rule fails, so the change is **reverted** (`99dca92`). Lab PC reference (CPU, 20 sets): ~221 ms/set, ~44k points; here the point count matches (43,647 p50).
- Lesson for the report: on this laptop host, thermal/background noise (±27 %) is larger than any single-function gain; benchmark on the lab Ryzen with nothing else running.

### Mandatory gate — PASSED (15:58 UTC)

- Bundles → clean `/tmp/rc_gate/{engr7001-digital-twin,engr7001-perception}` via the RUNBOOK flow (`git fetch <bundle> rc-4dec:rc-4dec && git switch rc-4dec`).
- `bash scripts/rc_verify.sh` → **exit 0** (`rc_evidence/gate_rc_verify.txt`): 44 passed, 1 skipped; scorer selftest PASS; 5-set bench smoke PASS (4 measured sets, compute p50 159 ms, 43,998 points).
- The first gate run failed on `test_recalibrate.py::test_lab_fit_is_a_usable_reference`. Cause: my sim wizard rehearsal left `~/wp3_board_20261203_155227` (no diagnostics), and the test picks the newest `~/wp3_board_*`. I moved it to `~/rc_sim_artifacts/` and the rerun passed. **Unrelated bug, not fixed:** a cancelled wizard leaves a fit without diagnostics as the newest `wp3_board_*`, so `current_camera_cal()`'s newest-by-mtime fallback would hand Recalibrate an unusable reference.
- RUNBOOK sim launch from the gate clone: `twin.sh --sim` reached `ready: http://localhost:8020`, `MODE: SIM` from the backend (`rc_evidence/gate_sim_launch.log`).
- Package: `C:\Users\CEX\Downloads\RC_4DEC_lab_package\` = `twin_rc-4dec.bundle`, `wp3_rc-4dec.bundle`, `RUNBOOK_4DEC.md`, `STATUS.md`. Nothing pushed.
- Host-local change outside the repos: `~/twin_calibration/last_camera_cal.txt` now points at the bundle's `wp3_board_20261201_131549` (it did not exist before). Delete it to restore.

## Tomorrow / hardware

- Real-arm checks only under the lab risk assessment: home move inside the wizard (now shown as `waiting_equipment`), touch-off at 5 mm/s.
- Physical: `Δz_board` callipers; one measured printed block, then 4 positions × 0/30/60/90°; V3.2 rows (45° duplicates, > 10 s STALE, 4-corner 15 mm removal, bumped-camera mismatch). See RUNBOOK_4DEC.md §4.
- Receiver ack on hardware: after Recalibrate, confirm the panel flips camera fit to *applied by receiver* (WP3 `calibration_epoch` gains `#rN`). If WP3 is not running, it must say *receiver acknowledgement unavailable*.
- Table-fit ack is from the twin's TF publisher only; MoveIt has no acknowledgement topic. Check the scene box positions by eye.
- GPU / ROCm questions (Section 4 was CPU only): does the lab Ryzen + Radeon ROCm torch load `~/wp3_models/yoloe-26s-seg.pt` offline with the verified manifest? What is stitch latency with `--gpu on` (the torch path is untouched by the CPU optimisation)? Does batched [tripod, third] inference (Perception #4) fit in VRAM alongside the depth stitcher? Is `HSA_OVERRIDE_GFX_VERSION` needed?
- Replay on the lab PC: `twin.sh --replay` now excludes `/joint_states` and `/tf` from the bag; confirm the sim arm no longer jumps.

## Remaining

- Section 3: (a) happy path to `completed` not shown in sim (step 2 touch-offs); "before" screenshots not taken; only 1 screenshot (Browser pane hidden on the remote session).
- Twin #2 / WP3 #3 (mask outlines) deferred: conflict with S3. Twin #1, #3 (control) and #5 (docs) deferred and tracked here.
- Section 5: run-summary export done (`a050c3a`, verified in sim: `rc_evidence/run_summary/`); `rc_evidence/MARK_GAPS_CLOSURE.md` drafted; replay bookmarks (stretch) not done.
- Unrelated bugs noticed, not fixed: `ros/test_twin_grasp.py` errors at collection (SystemExit); a cancelled wizard leaves an unusable newest `wp3_board_*` (see gate).

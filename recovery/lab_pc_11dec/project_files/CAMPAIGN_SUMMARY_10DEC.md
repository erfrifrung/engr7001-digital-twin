# CAMPAIGN SUMMARY: 10/11 Dec 2026 overnight bare-metal campaign (lab PC engr7001-MS-7C96)

Hardware: Ryzen 5 5600, Radeon RX 7650 GRE 8 GB (ROCm), 3x RealSense (wrist D435i, tripod + third D435). **The xArm was NOT connected:** the wrist transform
comes from the SIMULATED stationary arm in every run. No motion was commanded and no desktop clicks were automated (Firefox tabs were opened from the CLI only).
Every 3-camera run checked /wp3_live/ingest_health all_three_ready=true first. 848x480@30 unless stated. Raw data paths are in campaign_state.json.

## Phase 0: lock-in
- Commits 5f3f410 nearest-stamp pairing, 9fa5f16 layered cloud v3 + ingest_health on lab-10dec-v3.3, tag v3.3-tierc-10dec. Pushed: tag `v3.3-tierc-10dec`, branch as `claude/lab-10dec-v3.3`
  (GitHub rejected any non-`claude/` branch name from this PC's credentials). Zero-MoveIt audit PASS. Tests: 196 passed; 1 timing-flaky test; 7 errors in tools/ground_truth_jig, which already fail at 429a704.
- Not included (stays opt-in or dropped): the multi-core tick worker, v4 fused_voxel_reduction, and the Phase 2 pipeline.
- ros/etee_hold.py (twin repo): has a PRE-EXISTING uncommitted diff (+5/-2, file dated 4 Dec 18:04). It was not touched tonight.
- Drive: rclone copy of ~/lab_capture_20261210 to shadi:ENGR7001/lab_capture_20261210 is still running (slow: many small overlay PNGs). rclone check runs automatically when it finishes (~/lab_capture_20261210_rclone_check.txt).
- Gantt % column: BLOCKED. The Master Schedule is a team sheet owned by Anthony, and the WP3 % table was not available to this session. Approvals of the 3311/P1 calls are left to shadi.

## Phase 1: tick tail (pose-only vs full stack)
| run | poses Hz | glass->publish p50/p95 | tick p50/p95 | policy p50 |
|---|---|---|---|---|
| pose-only baseline | 20.2 | 108/125 | 46.4/65.0 | 35.8 |
| full stack (+ layered cloud 24/s) | 14.1 | 130/165 | 66.0/95.1 | 49.1 |
- Levers: A (skip markers/detections if unsubscribed) 0.5 ms; B (GC) nothing to gain (0.01 ms); C (CPU pinning) <=3 ms; D (TF) 0 ms. All rejected (<3 ms).
- Tail = policy compute (35-49 ms, ~8 ms unnamed) + calib-check spikes (10-30 ms) + SHM copies (4.5-12 ms). WP3 --gpu off did not change the full-stack p95, so the slowdown is
  CPU/memory contention, not the GPU. Targets (<=70 / <=125 ms p95) NOT met. Caveat: tonight's pose-only p95 is 121-125 ms. The 89 ms figure from 16:55 had the cloud and detector OFF, and may have run with only 2 cameras.

## Phase 2: cloud + browser
- The pipelined layered cloud (prepare/stitch/publish threads) was worse in the live A/B (9.9 vs 15.9 clouds/s, gap p95 298 vs 111 ms), so it was DROPPED by the guardrail; v3 stride 3 stays.
- The browser port on GUI v=18 (:8010, Firefox): kept points identical to the original in 86/86 checks, ~2-3 ms faster per cloud, but Firefox still accepts ~16 clouds/s with glass->accept ~220 ms p50.
  The browser/render side under ~95% CPU load is now the visible bottleneck.

## Phase 3: 5-minute soaks
| soak | pose Hz | pose p50/p95/p99 | cloud Hz, gap p95, age p50 | GPU busy / VRAM max / temp max | CPU busy, Tctl max |
|---|---|---|---|---|---|
| S1 pose-only | 20.4 | 99/121/130 | - | 9.9% / 2243 MB / 51.0 C | 74.4%, 79.0 C |
| S2 + layered cloud + Firefox :8010 | 12.6 | 131/177/205 | 19.4, 81 ms, 117 ms | 23.5% / 2748 MB / 53.0 C | 93.3%, 81.125 C |
| S3 + YOLOE (out of process) | 15.9 | 102/182/220 | 5.7, 227 ms, 408 ms | 39.4% / 4190 MB / 61.0 C | 93.0%, 83.875 C |
- No OOM (VRAM max 4.2 of 8 GB), no thermal throttling seen. RSS deltas include start-up ramps, so they are not leak evidence. In S3 the cloud column is the in-node stitcher feeding YOLOE;
  the layered cloud (separate topic) fell to ~5 Hz when YOLOE + the in-node stitch ran alongside it.

## Phase 4: camera physics (CSV: phase4/p2_real_4res_matrix.csv, phase4/p2_disparity_laser_sweep.csv)
- depth fx (depth/camera_info): 424x240 214.9, 640x480 389.2, 848x480 429.7, 1280x720 648.6 (wrist); predicted MinZ fx*50/126 = 85/154/171/257 mm
- delivered depth Hz ~15/30 at every profile except 1280x720@30: 24.3/24.8/21.7 Hz with 40-55 drops in 10 s (USB/driver limit with 3 cams)
- temporal sigma_Z (central ROI, median): wrist 0.72-1.14 mm @0.48 m, tripod 0.95-1.57 mm @0.64 m, third 1.5-2.3 mm @0.78 m
- manual exposure 8500 us cut tripod sigma_Z 1.54 -> 0.95 mm (848x480@30) and 2.07 -> 1.11 mm (1280x720@15), valid 99.9 -> 98.8/97.2%
- laser power 0/150/360 mW gave no measurable sigma_Z change (textured board; the parameter readback was NOT verified, so treat as unconfirmed)
- 1280x720@15 tripod row missing (stats call returned nothing for that camera)
- BLOCKED: disparity_shift: not exposed as a ROS parameter in realsense2_camera 4.59 (needs an advanced-mode json_file_path at launch)
- BLOCKED: oblique depth bias vs wrist: not computed (no plane-fit ground truth in this harness)
- BLOCKED: MinZ approach sweep: not possible without someone moving an object

## Phase 5: hardware chaos (phase5/chaos_hardware_suite_10dec.md)
- F1 wrist camera killed: detected in 385 ms, side_only fallback, no crash, recovered in 4.0 s.
- F2 C++ ingest SIGKILL: fail-closed in 396 ms, MoveIt kept the blocks, first ok pose 2.8 s after restart.
- F3 cloud + YOLOE SIGKILL: 0 missing pose epochs.
- F4 +8 mm tf_static: calibration_epoch incremented (#r1/#r2) and poses stayed ok.
- F5 tripod offline at start: all_three_ready=false until the tripod came up, then true in 2.5 s.

## Phase 6: restore
- The live twin is back on its original config (main WP3 1b029d3 at 720p15, stitch 10 Hz, simulated arm). The :8010 server, layered cloud, test TF publishers and YOLOE child are stopped.
  Three extra Firefox tabs/windows on :8010 stay open (they can't be closed without clicks) and are idle with no server.
- Patches: patches/v3.3-tierc-10dec/*.patch (tagged), patches/0001-*tick_profile*.patch (Phase 1; pytest 194 passed + the known flaky/jig items), patches/phase2_pipeline_DROPPED.patch,
  patches/gui_v18_port_ab.patch (review only, includes the A/B harness). SHA256SUMS.txt covers everything in this folder.

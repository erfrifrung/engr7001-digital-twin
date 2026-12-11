# OVERNIGHT 11 DEC: executive report (lab PC engr7001-MS-7C96, 02:45-05:00 UTC)

**Setup and caveats.** 3 live RealSense cameras (wrist D435i, tripod and third D435), Ryzen 5 5600 + RX 7650 GRE 8 GB (ROCm). The xArm was NOT connected: every wrist
transform came from the SIMULATED stationary arm. No motion commands, no desktop clicks. Each 3-camera run waited for /wp3_live/ingest_health all_three_ready=true.
Calibration: wp3_board_20261210_163935. Messages to the project thread failed from ~02:15 (hook timeouts), so this report and Drive are the record.
Already done in the 23:42-02:30 campaign (CAMPAIGN_SUMMARY_10DEC.md, Drive ENGR7001/lab_10dec_remote_campaign) and NOT redone: Track 0 (commits, tag
v3.3-tierc-10dec pushed, branch pushed as claude/lab-10dec-v3.3), Track 1 levers A-D (<3 ms each), cloud pipelining (worse, dropped), browser port (identical points, 2-3 ms), Track 4 chaos suite.

## Headline numbers (848x480@30, 3 cameras)
| run | pose Hz | glass->publish p50/p95/p99 ms | 3-cam cloud Hz, gap p95, age p50 |
|---|---|---|---|
| pose-only, serial (60 s) | 23.8 | 87/103/120 | - |
| pose-only, WP3_ASYNC_TICK=1 (60 s) | 26.3 | 90/104/119 | - |
| full stack, serial (60 s) | 19.7 | 97/118/129 | 24.2, 76 ms, 92 ms |
| full stack, async (60 s) | 21.6 | 110/131/139 | 25.7, 61 ms, 89 ms |
| full stack, serial, 30-min soak | 18.0 | 102/129/151 | 24.4, 69 ms, 92 ms |
- Full-stack target (pose p95 <= 125 ms at >= 20 Hz): met in the 60 s serial run (118 ms) but only at 19.7 Hz. The 30-min soak gave 129 ms at 18.0 Hz,
  with an offline build/test job running in parallel. Cloud target (>= 27 Hz, gap p95 <= 48 ms): NOT met (24-26 Hz, 61-76 ms).

## Track 1: glass-to-MoveIt waterfall (new timestamps)
- camera header -> ROS rx: 45-48 ms on every stream. librealsense time_of_arrival -> ROS rx: colour 13-16 ms, aligned depth 37-41 ms (the driver's align step is the extra ~25 ms).
- WP3 tick (/wp3_live/tick_profile): policy 35.8 ms p50, SHM pixel copies + pairing 4.5/12 ms, calibration plane re-check spikes 10-30 ms, publish ~3 ms.
- publish -> MoveIt bridge rx: 3.1/6.5 ms; apply_planning_scene: 2.3/6.7 ms;
  publish -> apply returned: 32.2/64.5 ms (mostly waiting for the bridge flush timer). So glass -> MoveIt is ~130 ms p50.
  The bridge was timed with an instrumented COPY of wp3_scene_bridge.py (same args, markers mode). The original was restored afterwards.
- New opt-in overlapped async tick worker (child reads the C++ ingest SHM directly, no parent pixel copies, latest-only, fallback, no /dev/shm leftovers):
  poses identical to serial in tests; live pose-only +2.5 Hz (passes the >=2 Hz gate) with p95 unchanged; full stack +1.9 Hz poses, cloud 24.2 -> 25.7/s,
  gap p95 76 -> 61 ms, but pose p95 118 -> 131 ms. Kept OPT-IN (default off) in tag v3.4-overnight-11dec (local, not pushed). The rate is now capped by policy compute (~34 ms).

## Track 2: 30-minute full-stack soak (03:43-04:14 UTC)
- 32226 pose frames, 43882 3-camera clouds (36k points), 5399 MoveIt applies. 4 tracks, 0 track-set changes (no ID churn).
- Jitter: B01 xy 0.20 mm / z 0.07 mm / yaw 0.60 deg ... B03 xy 0.37 / z 0.39 / yaw 1.95 deg.
- Thermals flat: GPU 49.7 -> 49.5 C (max 52), CPU Tctl 78.0 -> 78.5 C, no clock drop (CPU >= 3967 MHz). VRAM max ~1.0 GB. plane_offset drift < 0.6 mm.
- FLAG: layered_cloud RSS grew 2.3 -> 3.2 GB in 30 min (possible leak/cache growth); wp3_live_node 395 -> 398 MB and ingest 151 -> 152 MB are stable.
- FLAG: cross_view_disagreement 'suspect' (tripod/third ~27 mm vs wrist), most likely because the simulated wrist pose does not match the real (unpowered) arm position.
- YOLOE excluded by the plan's own rule: the 5-min YOLOE soak earlier gave pose p95 182 ms (> 140 ms). VRAM there was 4.2 GB.

## Track 3: camera physics (p2_real_4res_11dec.csv)
- Board-polygon sigma_Z at 848x480@30: wrist 0.666, tripod 2.11, third 1.508 mm.
  Oblique bias (depth minus the calibrated plane): wrist -1.85, tripod -6.33, third -5.4 mm (the oblique cameras read 4-6 mm closer at every resolution).
- The one-k z^2 noise model does not hold across resolutions (fitted k 0.02 at 424x240 up to 0.10-0.18 at 848/1280).
- IR laser (verified read-back): 0/150/360 mW -> tripod sigma_Z 2.99/1.86/1.55 mm. The 10 Dec laser sweep sent integers, which the driver ignored, so it was NOT valid.
- RGB exposure ladder (tripod): 40 -> brightness 84, 156 -> 177, 600 -> 85% saturated; checkerboard still detected at all (corner jitter 0.014-0.025 px); 1200 rejected by the driver.
- At 640x480@30 and 848x480@30 with 3 cameras + twin: 18-27 depth drops per camera per 10 s (27-28 Hz delivered). 424x240@30 is clean.
- BLOCKED: disparity_shift is not a ROS parameter in realsense2_camera 4.59 (it needs an advanced-mode JSON at launch).

## Track 5
- P1 MoveIt counterfactual: BLOCKED. study/moveit_counterfactual_p1.py (branch study/ukrmw2027-d2p20) exists only on shadi's Windows WSL and is not on GitHub or the lab PC.
- Figures (300 dpi PNG + SVG, built from raw logs by figures/make_figures.py): fig1 glass-to-MoveIt waterfall, fig2 30-min soak, fig3 camera physics. Fig 4 (P1) was not made.
  The figures were not visually checked this session (the image viewer was failing). Please check them before printing.
- Gantt % column: BLOCKED (Anthony's sheet; the WP3 % table was not available).

## Code (all local unless stated)
- v3.3-tierc-10dec (pushed): pairing fix + layered cloud v3 + ingest_health.
- v3.4-overnight-11dec (local tag on lab-11dec-async-tick): + tick_profile + opt-in WP3_ASYNC_TICK. Patches in patches/v3.4-overnight-11dec/. Full pytest: 185 passed, 1 known flaky.
- Live twin restored: main WP3 (1b029d3) at 720p15, original wp3_scene_bridge.py (restarted by hand, so twin.sh --cleanup will not stop it), no test processes, no /dev/shm/wp3_tick_* files.
  ros/etee_hold.py still has its PRE-EXISTING +5/-2 diff from 4 Dec (not touched tonight).

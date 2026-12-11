# Thu 10 Dec 2026 lab results (lab PC, ~/lab_capture_20261210)

No Jenga or calipers, so the tower chain was postponed. Done with the cameras, the board and the real arm (supervisor present).
Predictions were hashed before any capture: PREDICTIONS_THU_10DEC.md, SHA256 3cb62a4d…, 16:34 GMT. They were
written by Claude, not edited or signed by shadi.

## Calibration
- Since 4 Dec the tripod had moved 18.8 mm / 0.9 deg and the third camera 8.6 mm / 2.7 deg (prediction A1 missed).
- New Step A: ~/wp3_board_20261210_163935 (now in ~/twin_calibration/last_camera_cal.txt), smoke gate passed,
  reprojection 0.16-0.22 px. All three cameras match the board to within 0.5 mm. The Step B table fit
  (4 Dec touch-off) is unchanged.
- The wrist was recalibrated at the arm pose [-0.0109, -0.9153, -0.9504, 0.0154, 1.8694, -0.0084] (about 2 cm from Home).
  An earlier attempt (wp3_board_20261210_163210) is BAD: the arm was moved by Keyboard jogging during it. Don't use it.
- The duplicate boxes in the GUI came from the twin keeping that bad wrist mount after the calibration changed. A restart fixed it.

## Tier-C C++ vs Python latency (branch feat/wp3-tier-c-cpp-30hz @ 429a704, worktree ~/engr7001-perception-tierc)
Capture of the newest camera frame -> /wp3_live/health publish. 60 s per run after a 5 s warm-up, twin running, arm still.
| run | p50 | p95 | rate |
|---|---|---|---|
| A0 Python, 4 Dec code in full twin, 720p15 | 234 | 317 | 8.5 Hz |
| A1 Python (tier-c branch, C++ off), 720p15 | 171 | 207 | 14.5 Hz |
| B1 C++ --tier-c, 720p15 | 145 | 186 | 20.1 Hz |
| A2 Python, 848x480@30 | 90 | 120 | 18.9 Hz |
| B2 C++ --tier-c, 848x480@30 | 69 | 89 | 29.3 Hz (oldest-camera p95 113) |
The camera->WP3 transport is about 100 ms at 720p15 and 41 ms at 848x480@30. Raw depth arrives as late as aligned depth,
so the cost is inside the camera, USB and driver, not in ROS.
Follow-ups (measured with a Python subscriber, so use them only as relative numbers): 848x480@60 is WORSE (p50 133-149 ms, under 35 Hz
delivered, overloaded). Sync off at 848x480@30 gives the same p50 (~50 ms) and a worse p95 (79 vs 65 ms). Keep 848x480@30 with sync on.

## Noise soak (71 s, 720p15, depth only): noise_soak_720p15 (7.3 GB)
Temporal std, median over a central 200x200 patch: wrist 1.12 mm @0.48 m, tripod 2.38 mm @0.64 m (B1 predicted
0.8-1.5: MISS), third 2.53 mm @0.80 m (B1 predicted 1.5-3.0: HIT). That is about 2x the z^2*0.08/(fx*B) model. Not yet
redone on the exact board polygon.

## MinZ (tripod camera, book held by hand)
Only 1280x720 caught the book: closest valid depth 0.261-0.265 m vs predicted fx*B/126 = 0.257 m (C1 hit, within 20 mm).
848, 640 and 424 rounds missed the book (timing), and shadi skipped the re-runs. Depth fx: 848x480 429.5, 640x480 389.0,
424x240 214.8 (predicted MinZ 170 / 154 / 85 mm), saved in minz/depth_camera_info_*.yaml.

## Not done
Cube scenes, the tower chain (needs Jenga, calipers and the freeze), the 640/848/424 MinZ rounds.

# WP3 Visual Perception: status vs Gantt (Shadi, 11 Dec 2026)

Gantt = ENGR7001 Project 7 Master Schedule, tasks 3000-3733. The sheet still shows WP3 at 4%, because the % column hasn't been updated. The real position is below.

## Done (Gantt Oct-Dec blocks)
- 3110/3130 Requirements and interfaces: Jenga task and success criteria agreed. WP3-to-twin interface (ICD) written and in use.
- 3120 Concept selection: decision matrix (2 vs 3 cameras, pipeline options) and error-budget model done (3 Dec).
- 3200 Camera and ROS 2 bring-up: 3 RealSense cameras live in ROS 2 (not the 1 planned). Lab recordings on 12 Nov, 19 Nov, 4 Dec and 10 Dec. Bag replay and synthetic test scenes work.
- 3300 Calibration: checkerboard camera registration, table fit and wrist hand-eye. Recalibrated 10 Dec: 0.16-0.22 px reprojection, all 3 cameras agree to within 0.5 mm. Used a checkerboard instead of tagged blocks.
- 3341 M1 calibrated pose stream: WP3 blocks go into the twin/MoveIt scene as objects. The bridge passed 13/13 fake-hardware MoveIt tests.
- 3410 Markerless detection, pose and tracking: V1 to V3.2, plus GPU segmenter and multi-view fusion tracker. 0 wrong blocks out of 190 published on 168 held-out synthetic scenes.
- 3430 Staleness and occlusion: hidden blocks are held until seen as empty, camera frames are dropped if stale, and the 10 Dec timestamp-pairing fix took stale tracks to 0.
- 3441 Twin verification: WP3 runs live in the twin (hybrid mode), with the phantom-object and ghost fixes (4-8 Dec).
- 3512 Jitter and latency test (10 Dec): C++ path at 848x480@30 gives p50 69 / p95 89 ms at 29 Hz (target 150 ms). Python was 207 ms. Jitter 0.1-0.3 mm, all 4 objects held for 60 s.
- Extra: red-team code audit, FMEA and fault tree, report benchmark figures (calibration, occlusion, braking), Colab GPU runs, depth noise and MinZ checks.

## Late or missing against the Gantt
- 3511 Position and orientation accuracy test: not done (no calipers or Jenga on 10 Dec). Cube accuracy scenes not done either.
- 3421 Tower reference and occupancy (tower chain): not done. Needs Jenga blocks, calipers and the arm.
- 3442 WP3 baseline package handover (due 11 Dec): the code is on GitHub branches, but it isn't yet one tagged release. The 10 Dec pairing fix is uncommitted on the lab PC.
- 3112 Block measurement: still needs calipers.
- 3141 Risk register and verification plan: FMEA exists, but it needs folding into the WP3 plan.
- MinZ at the other 3 resolutions. Depth noise is 1.1-2.2x the model, so the model needs refitting.
- 3711/3712 Write-up outline and Design & Analysis section: not started (overdue).
- P1 MoveIt counterfactual redesign. UKRMW 2027 A0 poster (extended abstract done).
- The Gantt % complete column needs updating.

## Plan over the break (no lab needed)
1. Commit the 10 Dec fix, merge the C++ path, and tag one WP3 baseline release (closes 3442).
2. Finish the multi-core speed-up, then soak-test it on recorded bags.
3. Write the Design & Analysis section (3711/3712) from the benchmark figures, FMEA and decision matrix.
4. Draft the camera configuration and method selection reports (3523/3541, due late Jan). The 3-camera vs 2-camera evidence is mostly in hand.
5. Analyse the 10 Dec bags offline: refit the noise model and write up latency and stability.
6. Make the UKRMW poster and do the P1 MoveIt redesign.
7. Prepare the lab sheet for the first January session: accuracy (3511), tower chain (3421), MinZ, occlusion and lighting (3513).

## Needed from others
- Calipers and Jenga blocks for the first January lab session.
- Ant (WP5): acceptance thresholds for 3514 and the WP3 message format check (3611), by mid-January.
- Hazem (WP2): a short arm slot in the first lab session for the tower chain test.

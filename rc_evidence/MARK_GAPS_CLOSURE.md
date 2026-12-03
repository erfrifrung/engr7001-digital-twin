# Coursework evidence gaps — DRAFTS for shadi to edit (RC 4 Dec)

Built from git history (both repos) and the 2 Dec lab bundle. Times are UTC commit times. Edit before submitting: these are drafts, not final text.

## 1. Work tracker & decision log, 25 Nov – 3 Dec (missing entries)

Framing: from 1 Dec, my twin work is **WP3 ↔ Twin integration-seam ownership** (25 % of the WP3 mark): the contract between perception output (`/wp3_live/*`, calibration epochs) and the twin's scene, calibration and motion gates.

| Date | Work (commit) | Decision / why | Evidence |
|---|---|---|---|
| 25 Nov | V3 snapshot imported; V3.1 phases 0, 1, 4: safe live defaults, solver soundness, ROI-only carving (`64180d0`…`a0d0177`) | Freeze a known-good V3 before changing it | WP3 repo |
| 26 Nov | WP3 bridge integrated with twin v5 and tested live against MoveIt (`633c177`); measured table frame by default (`df2ace9`) | Twin uses the measured table, not the manual one | `cc48278` evidence, `5709862` fault-injection matrix + FMEA (17 faults) |
| 26 Nov | Ryzen 5 5600 benchmark, budget sweep, passive live results (`5fc4554`, `68ec2da`) | Budget the CPU path on the lab PC | WP3 `versions/v3` evidence |
| 26–27 Nov | V3.2: fixed 3 safety findings (duplicate tracks, hidden-block retirement, stale calibration) (`6ab8080`); CPU fast paths, `/tf_static` recalibration (`4f34efd`) | Safety findings first, then speed | LAB_SHEET_V32 checks |
| 1 Dec | V4: 3-camera stitched cloud, geometry detections, boundaries for the twin (`5fc2074`); GPU-resident extract (`a936d06`) | Twin receives geometry, not only tracks | — |
| 2 Dec | Twin v8.2 merge (v6.1 safety/calib + Hazem v8.1 UX) (`7bf1bec`); YOLOE semantic caution + gripper-leak filter (`a87b382`); wrist camera hung on the arm (`2e774b4`); Recalibrate button (`739d23a`) | **Seam:** twin consumes WP3 masks and calibration; recalibrate without restarting | `lab_data_20261202` runs 16:56–20:14 |
| 2 Dec lab | 11 runs (4 sim, 7 real), raw bag `raw_20261202_201409`; wizard stuck at step 1 at 20:01:41 | Root cause found 3 Dec: Continue lost during the home move and the UI never changed (STATUS.md) | bundle README, `runs_index.json` |
| 2 Dec | Audit PRs: depth_objects Tier-1 fixes (`3c1fdf8`), red-team calibration/180° guards (`b81294b`, `a091fc8`), Monte Carlo + FMEA (`57ba78e`), CBF/F-T work behind flags (`43d2fb0`, `d8bba3d`) | Control changes stay behind flags; detection/calibration fixes go into the RC | twin PRs #1–#6, WP3 #3–#5 |
| 3 Dec | Lab-offline RC `rc-4dec`: S1 reliability (`6b79488`), scorer + runbook (`474933c`), server-side calibration session + two-fit ack (`cb60e13`), negative CPU-optimisation result (`42d256b`), gate passed (`5fbf5e7`), run-summary export (`a050c3a`) | A refresh-safe wizard; never claim a fit was applied without the receiver's epoch | STATUS.md, `rc_evidence/` |

## 2. Requirements → tests (numbered; links to RUNBOOK_4DEC.md §4)

| ID | Requirement | Tolerance / bound (RC-proposed where no spec existed) | Test tomorrow | Evidence today |
|---|---|---|---|---|
| R1 | Block XY position in `jenga_table` | ≤ 10 mm single, median ≤ 6 / p95 ≤ 12 mm grid | T1, Grid XY | scorer selftest exact (5.0 mm) |
| R2 | Block Z (after `Δz_board`) | ≤ 5 mm | T1 Z | 2 Dec slice stability 0.16 mm median |
| R3 | Yaw (mod 180°) | ≤ 5° single, median ≤ 3 / p95 ≤ 8° | T1, Grid yaw | selftest exact (10.0°) |
| R4 | Pose age at receiver | p95 ≤ 300 ms | Pose age p95 | 2 Dec slice 184 ms; CPU compute p50 157–207 ms (this host) |
| R5 | No misses / duplicates | 0 / 0 | Misses/duplicates; V3.2-1 (45°, 3 min) | scorer counts both |
| R6 | STALE retention | occluded > 10 s stays STALE, retires 0.2–1 s after clear | V3.2-3 | LAB_SHEET_V32 |
| R7 | Removal latency | clears 0.2–1 s at 4 corners | V3.2-2 | — |
| R8 | Calibration fault isolation | bumped cam → `mismatch`, others keep fusing | V3.2-4 | — |
| R9 | Operator can see wizard state after refresh | state, step, waiting-for, one action | Wizard refresh row | `test_calib_session.py` (11), sim transcript |
| R10 | Fit acknowledgement honesty | applied only with receiver epoch, else "unavailable" | P6 preflight | `test_ack_states` |

## 3. Data, privacy and ROS 2 spoofing/safety note (half page)

**Data and privacy.** Lab recordings (RGB-D bags, overlays, videos) can show people's hands, faces at the frame edge, and the lab. They stay on the lab PC and the owner's laptop, are never pushed to GitHub, and are not copied into the repos (the RC reads the 2 Dec bundle in place). Retention: raw bags kept until marks are returned, then deleted; derived numbers (CSV/JSON scores, benchmark JSON) keep no images and may be kept. Anything shared in the report is cropped to the table, or replaced by point clouds or overlays without people. Ground-truth CSVs hold only block poses and the measurer's initials.

**ROS 2 spoofing and safety.** DDS on a shared network has no authentication by default: any host on the same `ROS_DOMAIN_ID` can publish `/wp3_live/*`, `/twin/calib`, `/twin/calib_cmd` or `/joint_states`. Mitigations in the RC: an isolated domain for every non-robot run (88 here, 97 for replay; 67 only for the robot); localhost-only discovery where the stack supports it; the GUI server is Origin-checked and allow-lists the topics a browser may publish; every arm motion goes through the single motion authority with typed approval (`YES`) and speed caps; replay never runs with `--real` and drops the bag's `/joint_states` and `/tf`. Calibration requests now carry run id and step, so a stale or replayed request is a visible no-op. Residual risk: a malicious host on the robot domain could still spoof perception, so the real arm stays under supervision with the e-stop in reach. SROS2 (DDS security) is the follow-up if the lab network is shared.

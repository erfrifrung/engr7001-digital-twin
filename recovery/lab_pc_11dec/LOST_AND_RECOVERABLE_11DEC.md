# Lab PC (engr7001-MS-7C96) loss: what survives and what is gone (11 Dec 2026)

Checked on 11 Dec 2026 ~14:00 against GitHub (erfrifrung/*), Google Drive (My Drive/ENGR7001 and the 4 Dec uploads) and the Claude project files.
Assumption: the lab PC disk is unreadable. If it later mounts read-only, copy the RED items first (list at the end).

## 1. Safe: code on GitHub (full history, also in git_bundles/ in this folder)

| What | Where | Notes |
|---|---|---|
| Twin, newest | engr7001-digital-twin `feat/wp3-tier-c-cpp-30hz` @ dd33aa9 | = `release/wp3-twin-8dec-verified` (9ca42cc: 4 Dec v9.4 + 8 Dec v9.5 depth_objects/GUI merged) + `twin.sh --tier-c --wp3-rate-hz` |
| Twin older | `main` 739d23a, tags v8.2-merged, v8.3-yoloe-rocm, `lab-4dec-p0` | |
| WP3, newest | engr7001-perception `claude/project-thread-m6p397` @ c6962bc (draft PR #15) | Tier-C C++ (429a704) + 10 Dec pairing fix 5f3f410 + layered cloud v3 9fa5f16 + 11 Dec speed-up levers + lab robustness fixes |
| WP3 10 Dec as run in the lab | tag `v3.3-tierc-10dec` (31d38d0), branch `claude/lab-10dec-v3.3` (9fa5f16) | |
| WP3 older | `release/wp3-twin-8dec-verified`, `feat/wp3-tier-c-cpp-30hz` (429a704), `v4-gpu-twin-v6`, `lab-4dec-p0`, main | |
| shadi repo | main + 8 claude/* branches | Unrelated to the lab PC |

## 2. Safe: only on Drive (NOT on GitHub). Keep these.

| What | Drive location | Why it matters |
|---|---|---|
| WP3_ASYNC_TICK + tick_profile (v3.4-overnight-11dec, was a local tag on the lab PC) | ENGR7001/overnight_11dec_master_pack/patches/v3.4-overnight-11dec/ 0001-0004 *.patch | 0001 and 0002 equal GitHub 5f3f410 and 9fa5f16. **0003 (tick_profile) and 0004 (async tick worker) exist only here.** Apply with `git am` on 9fa5f16. |
| Live twin code snapshot, 4 Dec ~18:15 | drive_upload_4dec_small/code_digital_twin_v5/ (ros/, gui/, keyboard/, twin.sh, setup_linux_amd.sh, CLAUDE.md, .git/) | Contains the **live etee_hold.py (109,643 bytes, 4 Dec 18:04)** with the Etee right-hand mirror and the "+5/-2" lab diff. GitHub's etee_hold.py is the older 104,305-byte RC version. Arm motion code: restore only as-is, with Hazem. |
| 8 Dec twin + WP3 patches | ENGR7001/lab_8dec.zip (also project files lab_8dec/) | Already merged into GitHub release/wp3-twin-8dec-verified, so only needed for comparison |
| 10 Dec lab-opt patches | project files wp3_lab10dec_opt.patch, wp3_lab10dec_opt_v2.patch | The pairing fix is on GitHub (5f3f410); keep for reference |
| 11 Dec speed-up + lab fixes patches | ENGR7001/wp3_speedup_11dec/, ENGR7001/wp3_lab_fixes_11dec/ | Same code as GitHub c6962bc |
| Calibration, 4 Dec (STALE) | drive_upload_4dec_small/calibration_4dec/ (wp3_board_20261204_130001/current_board_tf.json, wp3_table_tf.yaml) | Tripod moved 19 mm and third cam 9 mm on 10 Dec, so do not use for live runs; good as a sanity reference |
| Calibration, 1-2 Dec | ENGR7001/lab_data_20261202/ (wp3_board_20261201_131549, wrist_mount.json, wrist_mount_v8.json, wp3_table_tf*.yaml) | Wrist hand-eye reference |
| 10 Dec lab capture (PARTIAL) | ENGR7001/lab_capture_20261210/ | Results md, twin console logs, stepA_dir.txt, camera logs, RESTORE_11DEC_main_720p15 (live_predictions.jsonl 71 MB, overlays PNG), soak folders. The rclone copy was still running when the PC was last seen; no bags or video found on Drive. |
| 10-11 Dec overnight campaign | ENGR7001/lab_10dec_remote_campaign/, ENGR7001/overnight_11dec_master_pack/ | Reports, CSVs, patches, figures |
| Older lab data / bags | ENGR7001/lab_bags_archive, lab_data_20261202, RC_4DEC_lab_package, colab_out, WP3/ | |
| YOLOE weights | Only the manifest (drive_upload_4dec_small/wp3_models/yoloe-26s-seg.pt.manifest.json) | Weights re-download: `scripts/prepare_yoloe_rocm.py` |
| Reports, figures, 1080p twin tour video | Claude project files (copied into project_files/ here) | fig1-3, RESULTS/CAMPAIGN/OVERNIGHT reports, xarm_digital_twin_tour_1080p_share.mp4 |

## 3. Lost (only on the lab PC; no copy found)

| Item | Impact | Recovery |
|---|---|---|
| Camera calibration ~/wp3_board_20261210_163935 (the 10 Dec Step A, 0.16-0.22 px) | Live runs need it | Redo Step A (~15 min). Cameras will have been bumped anyway. |
| Step B table fit ros/wp3_table_tf.yaml as of 10 Dec, ~/twin_calibration/, last_camera_cal.txt | `twin.sh --live` refuses to start without a validated table fit | Redo Step B touch-off (~15 min, needs Hazem on the arm) or `--manual-table` for sim/bench only |
| ~/lab_capture_20261210 raw: rosbags, 4K twin video (video/), anything rclone had not copied | 10 Dec bag analysis (noise refit, latency write-up) | Not recoverable. Use the Drive results/CSVs; re-record in January |
| ~/campaign_logs_10dec, ~/twin_logs/*, ~/depth_capture_*.npz | Raw logs behind the reports | Summaries survive in the reports and Drive CSVs |
| ~/digital_twin_v5 exact tree after 4 Dec 18:15 | Low: GitHub release/feat branch has the merged 4 Dec v9.4 + 8 Dec v9.5 code; live etee_hold.py is on Drive | See runbook step 5 |
| Untracked local tools in ~/engr7001-perception-tierc (lab-10dec-opt, uncommitted) | Low: the pairing fix is committed as 5f3f410 | - |
| Patches folder ~/Downloads/patches_4dec | None: merged into GitHub | - |
| Environment: ~/xarm_ws (xarm_ros2 build), ROCm torch venv ~/wp3-lab-staging/gpu-check/.venv, ~/etee-env, render group, RealSense udev rules, SteamVR/etee setup | Must rebuild | Runbook steps 1-4 |
| Lab PC git identity, GitHub credentials, Claude app / Remote Control pairing | Re-login | Runbook step 0 |

## 4. Elsewhere, not checked
- Windows PC "PC" (WSL Ubuntu-24.04, /home/cex): twin_rc @91b17b9, wp3_rc @99dca92, `study/moveit_counterfactual_p1.py` (branch study/ukrmw2027-d2p20) is only there. Back it up.
- Hazem's laptop (192.168.1.10) may hold older twin copies and logs.

## 5. If the lab PC disk mounts again, copy these first (RED)
1. ~/wp3_board_20261210_163935/  2. ~/digital_twin_v5/ros/wp3_table_tf.yaml, ~/twin_calibration/, ~/digital_twin_v5/ros/last_camera_cal.txt
3. ~/lab_capture_20261210/ (bags + video/)  4. ~/campaign_logs_10dec/, ~/twin_logs/  5. ~/engr7001-perception-tierc (git bundle --all) and the local tag v3.4-overnight-11dec
6. ~/digital_twin_v5/ whole folder

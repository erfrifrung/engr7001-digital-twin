# Overnight Colab run, 8 Dec 2026: launch sheet

Four notebooks, four browser tabs, all running at the same time. They read your 4 Dec lab capture
(`My Drive/lab_capture_20261204`, 25 takes, twin v9.4 + WP3 1b029d3, 4 Dec calibration) and write results into
`My Drive/ENGR7001_overnight_8dec/out_A_segmenter`, `out_B_timing_depth`, `out_C_grasp` and `out_D_profile_ab`.

| Tab | Notebook | Runtime to pick | Rough time | What you get in the morning |
|---|---|---|---|---|
| 1 | `A_wp3_segmenter_gpu.ipynb` | GPU: **L4** (A100 is faster but uses compute units much faster), High-RAM on | 3 to 6 h | A fast shape-agnostic segmenter trained on your own frames: `.pt`, ONNX 640/480, scores on held-out takes, previews |
| 2 | `B_timing_depth_calib.ipynb` | **CPU**, High-RAM | 1 to 2 h | Camera rates/latency/sync, depth noise, table-plane check per camera, cross-camera disagreement (mm) |
| 3 | `C_grasp_tolerance_mujoco.ipynb` | **CPU** (more cores = faster) | 30 to 90 min | Grasp success vs pose error per shape: how many mm of WP3 error the gripper tolerates |
| 4 | `D_wp3_profile_ab.ipynb` | **CPU**, High-RAM | 1 to 2 h | Your 4 Dec WP3 code on the real static + hand frames, printed-Jenga vs new wooden-cubes profile: poses, abstentions, ms. Decides whether to add `--wp3-profile wood` tomorrow |

## Steps (about 5 minutes)
1. Open `My Drive/ENGR7001_overnight_8dec/` in Drive. Double-click a notebook, then choose **Open with > Google Colaboratory**.
2. **Runtime > Change runtime type**: pick the runtime from the table. Save.
3. **Runtime > Run all**. Accept the Google Drive access prompt (it mounts your Drive).
4. Repeat for the other three notebooks, each in its own tab. Start A first, since it is the longest.
5. Leave the tabs open and the computer awake (plugged in; sleep off). On Colab Pro, closing the tab can stop the run.

## If something stops
Run **Runtime > Run all** again. Every notebook skips the work it already saved on Drive (A per take and per training
checkpoint, B and D per take, C per shape).

## In the morning
Each output folder has a `SUMMARY.md`. Bring these to the lab:
- A: `export/wp3_seg_n_640.onnx` and `wp3_seg_n_best.pt` (run on the RX 7650 GRE through the ROCm torch venv, `half=True`).
- B: `plane_check_per_camera.csv` (target <= 3 mm) and `cross_camera_disagreement.csv` (calibration bias per camera pair).
- C: `tolerance_table.csv`: compare its `r95_xy_mm` with B's p95 disagreement.
- D: `SUMMARY.md`: use the profile whose poses match the expected cube count with no extra poses.

D needs `wp3_8dec.patch` in the same Drive folder (it is there) and the 4 Dec code mirror `drive_upload_4dec_small/code_wp3_engr7001-perception`.

## Notes
- Notebook A's labels are automatic (depth plane + SAM 2, hands/arm removed), so its score says how well the fast model
  copies the slow pipeline. Check `label_previews/` and `val_predictions/` before trusting it.
- Validation takes for A (never trained on): 26_tight_gaps, 33_rotated_45, 42_hand_remove.
- Takes read: all except 00_test_ext4_4s. The big arm runs (50, 51, 60) are sampled more sparsely.

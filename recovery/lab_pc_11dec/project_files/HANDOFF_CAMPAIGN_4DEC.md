# Handoff: ENGR7001 final lab campaign, 4 Dec 2026 (state at ~16:55)

Read first: `CLAUDE.md` (safety rules), `PROJECT_HANDOFF.md` (whole project, code changes today), this file (campaign
state). Shadi's full campaign brief ("ENGR7001 Final Lab Campaign — Cleanup, ≤150 ms Pose-Age Closure, Real
Dataset V1, 2-Min Autonomous Arm Sweep, Conference Twin Videos & 5 TB Drive Archive") is in the project thread; the
step numbers below follow it.

## 1. Decisions (from Shadi, 4 Dec ~16:50)

- **Code:** keep the code that is running: `~/digital_twin_v5` (now a local git repo, branch `lab-pose-age-fix`,
  commit de8cd78 = v9.4) plus WP3 `~/engr7001-perception` branch `lab-pose-age-fix` (commit 1b029d3 = 308f663 + today's
  local edits). The brief's twin c0d6444 / WP3 a12c2a4 are on GitHub branches `origin/lab-4dec-p0` (fetched, not
  checked out). They don't have today's phantom/permanence/GPU-rate work. If `--advisory-mode` or
  `--max-pose-age-ms` are needed, port them from there (`git show c0d6444:twin.sh`, a12c2a4 `wp3_live/advisory.py`).
- **Calibration:** 4 Dec. Step A `~/wp3_board_20261204_130001`, Step B touch-off epoch 1 (RMS 1.9 mm, max 3.1 mm, on
  the MDF board), `ros/wp3_table_tf.yaml`, `~/twin_calibration/last_camera_cal.txt` -> 4 Dec. The brief's 1 Dec fit
  (`~/wp3_board_20261201_131549`) was on the bare table, so don't use it with the board in place. Never delete either.
- **Drive uploads run tonight**, not during lab time. Clean the SSD first, then do the tests and the arm runs.
- **Step 4 (forward X–Y explorer + sim dry-run)** is done in a separate Claude session on ROS domain 70, GUI port 8003.
  Leave domain 70 alone.
- **Real-arm motion only after Shadi's explicit GO in the thread**, after the sim dry-run has been shown. Hazem or Shadi
  start `--real` themselves.

## 2. What is running / machine state

- Real run (started by Shadi at ~15:17):
  `sg render -c "bash twin.sh --real --live --perception hybrid --pc-detail high"`
  Domain 67, GUI http://localhost:8000, logs `~/twin_logs/20261204_151748_real` (= `latest`). WP3 on `torch_rocm`.
- **That run writes about 1.5 MB/s** (WP3 overlay PNGs in `.../wp3_live/overlays`, about 5 GB/h). Watch `df -h /`.
- Tools now installed: rclone (remote **`shadi:`** = Shadi's 5 TB Google Drive), ffmpeg, lm-sensors. The session is
  X11 (ffmpeg x11grab works). The internet link is Wi-Fi; Drive upload is 13.5 MB/s for big files but very slow for
  thousands of small files (pack them in a tar first).
- Disk: SSD `/` 41 GB free (was 5 GB). The Windows partition `/media/engr7001/92A8D984A8D9676F` (NTFS, rw) has 135 GB
  free, so record big bags there: `.../ubuntu_overflow/lab_campaign_20261204/`.
- WP3 plane check (live, ~16:20): tripod 5.2 mm, third 5.5 mm, wrist 7.7 mm off ("suspect", tilted 2.5°). The brief's
  target is <= 3 mm.
- Baseline + telemetry: `~/lab_campaign_20261204/baseline/` (`hw_baseline.txt`, `telemetry_live_baseline.csv`).
  Logger: `python3 ~/digital_twin_v5/scripts/log_sys_telemetry.py --out X.csv --duration 60 --cams wrist tripod third`
  (sysfs only; needs ROS env + SHM profile for `--cams`). Live: CPU ~78 %, 4.25 GHz, Tctl 79 °C; GPU 50 %, 37 W;
  cameras 12–16 Hz; WP3 tick ~107 ms; stitcher ~265 ms (CPU/GIL bound).

## 3. Data moved / deleted (nothing lost)

| What | Where now | Verified | SSD copy |
|---|---|---|---|
| `~/twin_logs/20261202_*` (12 runs, 29.3 GB) | `/media/engr7001/92A8D984A8D9676F/ubuntu_overflow/twin_logs_archive/` | rsync --checksum, 0 differences | deleted |
| `~/lab_data_20261202` (33.3 GB, 8091 files, incl. 2 Dec bag 9.9 GB) | `.../ubuntu_overflow/lab_data_20261202/` | rsync --checksum 0 diffs, file count equal, bag SHA256SUMS OK | deleted |
| `~/twin_logs/20261204_*` except the running one (18 runs) | `.../ubuntu_overflow/twin_logs_archive/` | 1 diff: `20261204_115648_real/camera_third.log` still being written (a camera driver from that run is still running) | **not yet deleted**: re-sync, re-verify, then delete |

Logs of all of this: `~/lab_campaign_20261204/archive_logs/`.

**Not on Drive yet** (Drive has partial copies only):
- Nov recordings on the Windows partition, `.../ubuntu_overflow/WP3-Lab-Recordings` (67 GB). `rclone check` against
  `shadi:7001/output/WP3-Lab-Recordings` found 379 files missing and 2 different. **Do not delete them yet.**
- `.../ubuntu_overflow/live_20261127_150001`, `live_20261127_152431`, `live_20261201_121927` (10 GB): not found on
  Drive.
- `.../ubuntu_overflow/lab_data_20261202` (33 GB): the Drive folder `ENGR7001/lab_bags_archive/lab_data_20261202` has
  only part of it (the upload was stopped). The older `ENGR7001/lab_data_20261202` has 3.4 GB of it.
- `.../ubuntu_overflow/twin_logs_archive` (2 Dec + 4 Dec logs).

**Junk on the SSD with no copy, waiting for Shadi's yes before deleting:** `~/.cache/pip` 6.0 GB (re-downloadable),
`~/Downloads/ubuntu-22.04.5-desktop-amd64.iso` 4.5 GB, `~/Downloads/*.deb` 0.8 GB, `~/.cache/codex-runtimes`
1.7 GB. **Keep** `~/wp3-lab-staging/gpu-check` (14 GB): it is the ROCm torch venv that WP3 uses for the GPU.

## 4. Tonight's Drive upload (run on the lab PC; it takes hours)

```bash
O=/media/engr7001/92A8D984A8D9676F/ubuntu_overflow; A=shadi:ENGR7001/lab_bags_archive
# small-file folders: pack first (thousands of files upload at ~1 file/s)
cd $O/lab_data_20261202 && tar cf $O/lab_data_20261202_overlays_png.tar overlays_png && sha256sum $O/lab_data_20261202_overlays_png.tar > $O/lab_data_20261202_overlays_png.tar.sha256
rclone copy $O/lab_data_20261202 $A/lab_data_20261202 --exclude "overlays_png/**" --transfers 4 --drive-chunk-size 128M -P
rclone copy $O/lab_data_20261202_overlays_png.tar $A/ --drive-chunk-size 128M -P && rclone copy $O/lab_data_20261202_overlays_png.tar.sha256 $A/
rclone copy $O/WP3-Lab-Recordings shadi:7001/output/WP3-Lab-Recordings --transfers 4 --drive-chunk-size 128M -P
for d in live_20261127_150001 live_20261127_152431 live_20261201_121927 twin_logs_archive; do
  (cd $O && tar cf $O/$d.tar $d && sha256sum $d.tar > $d.tar.sha256) && rclone copy $O/$d.tar $A/ --drive-chunk-size 128M -P && rclone copy $O/$d.tar.sha256 $A/
done
# verify (must say 0 differences) BEFORE deleting anything:
rclone check $O/lab_data_20261202 $A/lab_data_20261202 --one-way --exclude "overlays_png/**"
rclone check $O/WP3-Lab-Recordings shadi:7001/output/WP3-Lab-Recordings --one-way
rclone check $O $A --one-way --include "*.tar" --include "*.sha256"
```
Only delete a local copy after its `rclone check` reports 0 differences. Then add the campaign data (Step 7) the
same way under `shadi:ENGR7001/WP3_DATASET_V1_20261204/`.

## 5. Campaign steps: done vs remaining

| Step | State |
|---|---|
| 1 Archive old bags, >= 60 GB free | SSD at 41 GB free; Drive uploads tonight (section 4); junk list waiting for Shadi |
| 2.1 Checkouts / calibration / plane offsets | Decided (section 1); plane offsets 5–8 mm, above 3 mm. Consider a Step A re-check if accuracy matters |
| 2.2 Hardware baseline + telemetry logger | Done (`~/lab_campaign_20261204/baseline/`) |
| 2.3 Latency closure (≤ 150 ms p95) | **Not started.** `scripts/latency_profile.py` is only on Drive (`ENGR7001/colab_out/.../step1_latency_profile`), works on bags, and has an import typo (`AnyReade`). Live timings: `~/twin_logs/latest/wp3_live/live_predictions.jsonl` (`stage_timings_ms`) and `/wp3_live/health`. Measure one lever at a time on `lab-pose-age-fix` |
| 2.4 Test suites | Last full pass at ~15:05 (twin 67 pytest + offline suites; WP3 105 passed) |
| 3 Static dataset + resolution ladder | Not started. **Pause for Shadi to place props.** Record to the Windows partition |
| 4 Forward X–Y explorer + sim dry-run | Separate session (domain 70). Pause for GO |
| 5 Run A / Run B on the real arm | Not started. Needs Shadi's explicit GO; no screen recording during A/B |
| 6 Conference videos | Not started (ffmpeg present; X11 session; Playwright Chromium for the GUI at 1920×1080) |
| 7 Analysis, reports, Drive archive | Not started |

## 6. Safety rules (short form; CLAUDE.md wins)

- Never start or stop `--real` or anything that moves the real arm, and never restart the live run yourself. Real
  motion only after Shadi's explicit GO in the thread, with a supervisor present, the E-stop in reach, a typed YES and
  a sim dry-run shown first.
- All arm motion goes through `/twin/motion_request` (motion gate). Never edit `etee_hold.py`. Never loosen speed caps,
  limits, watchdog, gate or F/T guards. Autonomous sweep: X–Y only at home Z, home orientation,
  0.22 <= x <= 0.45 m, |y| <= 0.16 m, r_xy <= 0.48 m, <= 30 mm/s.
- Isolate tests: real run = domain 67 (:8000, Etee 5005); mirror sim = 68 (:8001, 5006); this campaign's sim = 69
  (:8002, 9093, 5007); Step 4 session = 70 (:8003, 9094, 5008). Check `/proc/<pid>/environ` before killing anything.
- Delete only after a verified copy (rclone check, or rsync --checksum to the Windows partition). Never delete
  calibration (`~/wp3_board_*`, `~/twin_calibration`, `ros/wp3_table_tf.yaml`), repos or `~/wp3_models`.
- No pushes or PRs; Shadi wants `.patch` files (`~/Downloads/patches_4dec/`). Edit `twin.sh` only by atomic replace.
  Sudo is Shadi's.
- Shadi pasted the rclone Google token in chat. After the uploads, revoke rclone at myaccount.google.com/permissions
  and set it up again if needed.

## 7. Prompt for the next Claude

```text
You are continuing Shadi's ENGR7001 final lab campaign on the lab PC (Ubuntu 24.04, ROS 2 Jazzy, xArm 6, 3 RealSense,
RX 7650 GRE). Read ~/digital_twin_v5/CLAUDE.md, ~/digital_twin_v5/PROJECT_HANDOFF.md and
~/digital_twin_v5/HANDOFF_CAMPAIGN_4DEC.md first, and follow their safety rules strictly: never start/stop --real or
move the real arm yourself; real motion only after Shadi's explicit GO in chat after a sim dry-run; all motion via
/twin/motion_request; never edit etee_hold.py; never loosen limits; delete data only after a verified copy; never
delete calibration, repos or ~/wp3_models; no pushes (Shadi wants .patch files in ~/Downloads/patches_4dec).

Decisions already made: keep the running code (~/digital_twin_v5 and WP3 on branch lab-pose-age-fix) and the 4 Dec
calibration; Drive uploads run tonight with rclone remote "shadi:" (commands in section 4 of the campaign handoff);
Step 4 (forward X–Y explorer) runs in a separate session on ROS domain 70.

Next, in order:
1. Finish the SSD cleanup: re-sync and re-verify the 4 Dec twin logs to the Windows partition, then delete their SSD
   copies; ask Shadi before deleting the junk list (pip cache, ISO, .debs, codex runtimes).
2. Step 2.3 latency closure (≤150 ms p95 pose age): measure the live waterfall, fix one lever at a time on
   lab-pose-age-fix, re-run the test suites.
3. Step 3: pause so Shadi can place props, then record the static dataset + resolution ladder to
   /media/engr7001/92A8D984A8D9676F/ubuntu_overflow/lab_campaign_20261204/ with the 1 Hz telemetry logger running.
4. Steps 5–7 per the brief, pausing for Shadi's GO before any real-arm motion and before Clip 2 of Step 6.
Report in short plain messages; keep a checklist.
```

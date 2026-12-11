# ENGR7001 Project 7 "Shared Autonomy": project handoff for the next Claude (state on 4 Dec 2026, ~15:15)

Read this first, then `CLAUDE.md` (hardware, frames, topics, file layout and the **safety rules**), then
`CHANGES.md` (every code change, newest first). Older detail: `HANDOFF_2026-12-04.md` (morning lab session),
`MIRROR_HANDOFF.md` (Etee right-hand mirror), `ARCHITECTURE_AND_CALIBRATION.md`, `INTERFACE.md`.

---

## 1. Goal and scope

Lancaster University ENGR7001 MEng group project 2026-27, Project 7. An operator drives a UFACTORY xArm 6
(+ xArm Gripper on a 7 cm extension) with Etee controllers or a keyboard. The system assists the operator, and a
browser digital twin mirrors the cell live (arm, gripper, 3-camera point cloud, perceived objects).

| WP | Owner | What |
|---|---|---|
| WP2 digital twin (this folder) | Hazem (project manager) | ROS 2 twin, the single motion authority, GUI, calibration |
| WP3 perception | Shadi | 3 RealSense cameras -> objects. Long-term aim: **shape-agnostic** perception as the primary object source |
| WP4 / WP5 | Iain (Etee + SteamVR motion), Ant (planning, fixtures) | use `/twin/cmd_vel`, `/twin/state`, `INTERFACE.md` |

Priorities right now: shape-agnostic objects that are steady and complete (WP3 primary), with the twin supporting
WP2/4/5 (operator control, planning interface, safety).

## 2. People, machines, repos, folders

- **Hazem**: PM, WP2 lead. Starts every real-arm run himself. **Shadi**: WP3 and the person running this Claude
  project. He wants changes as **.patch files** (never PRs or pushes). The lab users are Hazem and Shadi.
- **Lab PC** (runs everything): Ubuntu 24.04, ROS 2 Jazzy, AMD RX 7650 GRE (ROCm), user `engr7001`,
  192.168.1.215, 12 cores, 15 GB RAM. xArm 6 at 192.168.1.214. Hazem's laptop (Windows + WSL) 192.168.1.10.
- **Twin**: `~/digital_twin_v5` (NOT a git repo; v9-merged = Shadi's v8.2 + Hazem's v9 fixes, then v9.1-v9.4 today).
  Backups of pre-edit files: `~/digital_twin_v5_backup_2026-12-04/` (incl. `pre_phantom_fix/`), `~/twin_backups/`.
- **WP3**: `~/engr7001-perception` = github.com/erfrifrung/engr7001-perception, branch `v4-gpu-twin-v6` @ 308f663,
  with **uncommitted local edits** (see section 6). The ROS package is a develop install that symlinks to `src`, so
  edits take effect on the next start without a rebuild. Twin copy on GitHub: erfrifrung/engr7001-digital-twin (v8.2).
- ROCm torch for WP3: `~/wp3-lab-staging/gpu-check/.venv` (WP3 attaches it itself). Etee readers: `~/etee-env` venv.
- Logs: `~/twin_logs/latest/` (startup, perception, wp3_live, etee_hold, gui ...). Patches for Shadi:
  `~/Downloads/patches_4dec/`. Calibration: `~/wp3_board_<time>/`, `~/twin_calibration/`, `ros/wp3_table_tf.yaml`.
- Overnight Colab results (Drive, `colab_out/`): audit, MANIFEST, PARETO_SUMMARY, benchmark CSV, P0 patches.

## 3. Safety rules (from CLAUDE.md; non-negotiable)

- **Never start or stop anything that moves the real arm** (`--real`), or restart the real run. Give Hazem/Shadi
  the exact command instead. Simulation first, always.
- Never raise speed caps or loosen limits (table clearance, workspace box, 50 deg tilt), and never disable the
  watchdog, motion gate or F/T guards unless Hazem asks for that exact change.
- No pushes or PRs. Don't delete calibration files or recordings without asking.
- `twin.sh` may be running: edit it only by writing a new file in the same folder and `mv`-ing it over.
- Don't type user passwords (sudo etc.). The steps that needed sudo are already done.
- Isolate your tests: real run = ROS domain 67, GUI :8000, Etee :5005. Mirror sim = domain 68, :8001, Etee :5006.
  Use **domain 69** for your own sim (`--gui-port 8002 --pc-port 9093 --etee-port 5007`, own `TWIN_LOG_ROOT`). A
  `pgrep -f` can match your own shell, so check `/proc/<pid>/environ` (ROS_DOMAIN_ID) before killing anything.

## 4. How to run

```bash
cd ~/digital_twin_v5
bash twin.sh --sim --fake-cameras                     # simulation, nothing real moves
ROS_DOMAIN_ID=69 TWIN_LOG_ROOT=/tmp/simlogs bash twin.sh --sim --fake-cameras --perception depth \
  --gui-port 8002 --pc-port 9093 --etee-port 5007     # isolated sim next to a real run
ROS_DOMAIN_ID=69 TWIN_LOG_ROOT=/tmp/simlogs bash twin.sh --cleanup                      # stop only that sim
# REAL ARM (Hazem/Shadi only; typed YES, supervisor, E-stop in reach, workspace clear):
pkill -f realsense2_camera_node; cd ~/digital_twin_v5 && sg render -c "bash twin.sh --real --live --perception hybrid --pc-detail high"
```
- `sg render` gives WP3 the GPU without logging out (the login session predates `usermod -aG render`). The panel
  must say `torch_rocm`, not `cpu_numpy (fallback)`.
- `pkill -f realsense2_camera_node` first: drivers left running for hours slowed to 0.2-2 fps on 4 Dec, and a stale
  duplicate "third" driver was still running. twin.sh starts any camera that has no camera_info publisher.
- Perception modes: `wp3` (WP3 blocks; printed Jenga 75x25x15 profile), `depth` (twin's any-shape finder),
  `hybrid` (both; WP3 blocks suppress depth boxes around them). On 4 Dec the table holds 45x45x38 mm wooden cubes,
  which WP3's Jenga profile can't track, so **use `hybrid`**.
- Useful options: `--min-object-mm N` (default 10), `--no-temporal-skip`, `--pc-detail high`, `--calibrate`.

Tests after any change (all pass as of 15:10):
```bash
cd ~/digital_twin_v5/ros && python3 test_integration.py && python3 test_offline.py && python3 test_twin_grasp.py \
  && python3 test_wp3_offline.py && python3 test_depth_phantoms.py && python3 test_mirror_offline.py \
  && python3 -m pytest -q test_self_calib.py test_v6_features.py test_v6_gate_calib.py test_merged_v8_v6.py \
     test_wrist_mount.py test_recalibrate.py test_depth_phantoms.py          # 67 passed
cd ~/engr7001-perception/versions/v3 && ROS_DOMAIN_ID=69 python3 -m pytest -q -p no:launch_testing -p no:launch_ros tests/
# 105 passed, 2 skipped, 2 xfailed
```
(Plain `pytest -q` in `ros/` can't collect: some script-style tests call `sys.exit` on import. Use the list.)

## 5. Architecture in one screen

- `ros/etee_hold.py` is the **only** node that moves the arm (hold-to-move MoveIt Cartesian paths, limits,
  watchdog, gripper, auto-grasp, go-home). The single motion authority is motion_gate / authority_guard /
  envelope_protection. `ros/build_scene.py` holds the table, plate, power box, E-stop and fence walls.
- Calibration: Step A cameras -> checkerboard (WP3 `register_board.py`, `~/wp3_board_*/current_board_tf.json`,
  arm joints recorded). Step B board -> robot touch-off (`fit_table_tf.py`, ACCEPT if RMS < 3 mm, max < 5 mm;
  `ros/wp3_table_tf.yaml`). Current: Step A `wp3_board_20261204_130001`, Step B epoch 1 (RMS 1.9 / max 3.1 mm),
  jenga_table at (0.2930, -0.0076, +0.0173) m, yaw -177.94 deg. The wrist camera rides on link_eef.
- WP3 live node (`wp3_live_perception/live_node.py`): a 15 Hz tick runs the block policy. The V4 GPU pipeline adds
  a 3-camera stitcher -> `/wp3_live/stitched_cloud_bin` (WP3C binary, max 120k points) -> GUI point cloud, plus a
  detector and boundaries. `ros/wp3_scene_bridge.py` puts WP3 blocks into MoveIt as `wp3_*`.
- Twin depth finder `ros/depth_objects.py` (`DepthPipeline`, v9.2-v9.4) puts any-shape objects into MoveIt as
  `obj_*`, plus the raised `board` fixture. Details in section 6.
- GUI: `gui/twin_gui_server.py` serves http://localhost:8000 (`/scene.json`, `/health.json`, `/cameras.json`,
  point cloud WS :9091).

## 6. What changed on 4 Dec (by theme)

**Morning (v9.1, see HANDOFF_2026-12-04.md):** cameras restarted by twin.sh, WP3's SHM DDS profile everywhere,
`--wait-for-calibration`, a cloud speckle filter, WP3 `dwell_gate.py` thread-race crash fixed, `--pc-detail high`,
user added to the render group, recalibration.

**Phantom objects -> fixed (v9.2).** depth_objects reported 17-32 churning boxes, because the cameras disagreed on
the table by about 5 mm, more than the 4 mm threshold. Now:
- per-camera RANSAC levelling to the touched-off surface (capped +-15 mm / 3 deg; a camera beyond the caps is
  flagged and used raw; if no camera sees the touched-off surface, the cameras are levelled to each other)
- 10 mm / 16 cells minimum
- >= 2 cameras must agree where >= 2 see a cell
- the raised board (MDF, really only ~6 mm above the table) is the support surface and the `board` fixture
- the floor-guard mask bug (deleted everything below +8 mm) and the base-column self-mask gap are fixed
- the watched region is clipped to inside the fence walls

On replays: old 18-39 boxes/frame and 23-73 ids, new 5-8 stable objects (exactly 3 cubes on the board).

**Speed (twin.sh + local WP3 edits, v9.3):**
- WP3 was on the CPU (`sg render` fixes that).
- The cloud waited behind the block solver, which spends 130-290 ms per frame on wooden cubes. `live_node.py` now
  runs the stitcher on its own timer (`WP3_STITCH_HZ`, twin.sh sets 10). Test: 2.7 -> 7 Hz with a slow tick.
- twin.sh passes `--temporal-skip on` (WP3 reuses the last result while the arm is still and the depth is
  unchanged; at most 8 frames, 3.5 mm).
- Live stitcher 224 ms vs 28 ms isolated means CPU/GIL starvation (load ~30 on 12 cores). Close SteamVR room setup
  and spare Firefox tabs.
- `gpu_env_stitcher.py` gives the 120k-point budget to the workspace ROI (2 mm voxels) first.

**Steadiness and object permanence (v9.3-v9.4, depth_objects Tracker):**
- Published boxes hold within a deadband: 10 mm centre, max(12 mm, 10 %) size, 20 % height, 12 deg yaw
  (square footprints are treated modulo 90 deg). A change must last 3 updates, but a taller reading shows at once.
  Only changed boxes are sent to MoveIt (full resend every 5 s). The board is smoothed harder.
- A new object needs a score of 3 (hits minus 2 x misses), so flicker does not confirm.
- **Permanence:** a confirmed object with no detection is kept in place if its footprint is hidden (the arm's 85 mm
  self-mask makes it unseen) or unclear. It is removed only after 6 updates in which the cameras see the spot
  empty.
- A part-view while partly hidden doesn't shrink or move the box. Held (attached) objects are left alone, and on
  release the tracker adopts the twin's placed box under the same id.
- Tests: `test_object_permanence_when_the_arm_hides_it`, `test_boxes_hold_still_within_noise_and_follow_real_moves`.

**Local WP3 edits (not pushed; patches in ~/Downloads/patches_4dec):** `wp3_live/dwell_gate.py` (lock + snapshot),
`wp3_live/gpu_env_stitcher.py` (WP3_STITCH_* detail knobs, ROI-first point budget),
`ros2_ws/src/wp3_live_perception/wp3_live_perception/live_node.py` (stitch timer, 4 executor threads), new tests
`tests/test_stitch_decoupled.py`, `tests/test_stitch_roi_budget.py`.

**Etee right-hand mirror (another session, MIRROR_HANDOFF.md):** the code is in and tested offline and in sim. Left
pad moves the arm; left index curled = up/down; right squeeze = clutch, and the fingertip mirrors the right
tracker; hand roll = gripper twist; right top button = gripper toggle. Squeeze thresholds ON 100 / OFF 85.
Still to confirm with someone holding the controllers: `etee_reader_mirror.py --print` (normal hold < 85, index
threshold, the top button reads `grip btn` 1, roll direction). Only one SteamVR base station is seen, so tracking
drops; a second base station is needed before any real-arm use. Readers must use `--port 5006` for tests.
Housekeeping is done (etee_check shows the mirror, CLAUDE.md layout updated).

## 7. Overnight Colab campaign (4 Dec, T4; results on Drive `colab_out/`)

- **Measure before tuning.** Pose age wasn't slow geometry (about 28 ms). Advisory work (stitcher + learned
  detector) competed with the 15 Hz tick for the same Python process and GPU, and throttling doesn't fix it
  (a 414 ms job at 5 Hz still keeps the process 100 % busy). Their P0 v2 patch
  (`P0_integration/wp3_p0_v2_advisory_off_measured_dims.patch`) adds `advisory_mode` off/throttled/on. The
  next step is a separate-process advisory node (no shared GIL). The lab measurements on 4 Dec match this.
- Perception error was dominated by **calibration drift**, not the segmentation model.
- Detection3D should send measured L/W/H (`dims_measured`); the bridge patch drops the 75x25 default (falls back
  to a conservative 140x140 box). Not yet applied here.
- Grasping (MuJoCo, sim only): a neighbour on the jaw axis needs a free gap >= 20 mm (about 30 mm to tolerate 6 mm /
  10 deg error), and touching blocks can't be grasped across the jaw. A neighbour on the free axis gives 89-94 %
  success. Inflate obstacles only when an object moves or its pose is stale (static fresh objects: 5-10 mm).

## 8. Open issues / next steps (roughly in priority order)

1. **Verify v9.4 on the real run**: no flicker, a block stays put while the gripper is over it, it disappears
   about 1.5 s after it is really removed, and pick/release keeps one id. Watch perception.log status lines.
2. WP3 still runs the printed-Jenga block solver on wooden cubes (wasted CPU). Decide with Shadi: printed Jenga
   blocks, or a wooden profile copy with `enable_robot_self_filter` and `require_fk_for_moving_wrist` turned back on
   (the stock `historical_props_19nov_board.json` turns both off; unsafe with the arm moving). Longer term: make
   WP3 shape-agnostic (merge the twin's depth pipeline ideas: levelling, multi-view agreement, permanence).
3. Advisory work in a separate process (Colab P0 v2 + audit plan) to stop GIL starvation.
4. The third camera dropped frames ("Incomplete video frame") and was silent once. All 3 cameras share one USB 3
   controller (bus 4).
5. The power box in `build_scene.py` seems ~5 cm further in (y about -0.20) than modelled; the depth finder sees a
   long box there. Measure before changing (it is a fixed obstacle; never shrink it without Hazem).
6. Secondary (ask Hazem first): the all-zero SRDF home warning (`ros/patches/xarm_ros2-custom-home.patch` into
   `~/xarm_ws`); the MoveIt "max_velocity_scaling_factor 0.0" warning during sim homing; whether the arm has an F/T
   sensor (`ft_tare refused (arm_not_settled)`).
7. The sim's `fake_cameras.py` sometimes renders a stale scene (it kept the removed demo jenga_block and ignored
   new boxes), so sim object tests can mislead. Offline replay (`depth_objects.py --replay ~/depth_capture_*.npz`)
   is more reliable. New captures: `cd ros && python3 capture_depth.py` (during a live run) or
   `capture_depth.py --from-calibration` (only the cameras running). `~/depth_capture_151650.npz` is corrupt.
8. test_self_calib under OpenCV 5 (passes on the lab PC); WP3 oblique depth bias +5..+9 mm (now absorbed by
   levelling); WP3 free-space retirement hazard in side_only mode (Shadi's ICD section 8).

## 9. Gotchas

- `ros2 topic list` with LOCALHOST discovery sometimes misses nodes; use a small rclpy probe with the SHM profile
  (`FASTRTPS_DEFAULT_PROFILES_FILE=~/engr7001-perception/versions/v3/ros2_ws/src/wp3_live_perception/config/fastdds_shm_profile.xml`).
- etee_hold log lines use `\r`; `tr '\r' '\n'` before grepping.
- Saving a sim capture into `~/depth_capture_*.npz` will break `test_depth_phantoms.py` (it replays every file
  there): save sim captures elsewhere.
- WP3 live timings: `~/twin_logs/latest/wp3_live/live_predictions.jsonl` (`stage_timings_ms`) and `/wp3_live/health`
  (`gpu_telemetry.stitcher_ms`, `stitch_frame_age_ms`).

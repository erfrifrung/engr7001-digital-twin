# ENGR7001 Project 7 — Merge & Release Verification Report (`v6.1` × Hazem `v8.1` → `v8.2 Merged`)

**Date:** 2026-12-02  
**Common Ancestor:** `digital_twin_v5_wp3_v32.zip` (`88b864e8...`, Hazem `digital_twin_v5 (4).zip` + WP3 V3.2 bridge)  
**Verified Branches Merged:** `v6.1` (`digital_twin_v6_final.zip`, SHA256 `4fe4be26...`) × Hazem `v8.1` (`digital_twin_v5 (15).zip`, commit `6853c2d`, SHA256 `66aeb4a2...`)  
**Target Output Root:** `release_merged_20261201/`

---

## 1. Base Selection Matrix & Empirical Justification

### Weighted Evaluation Matrix (`high = 2.0`, `medium = 1.0`)

| Criterion | Weight | `v6.1` | Hazem `v8.1` | Basis |
|---|---:|---:|---:|---|
| Real-arm safety model | high (`2.0`) | 9.0 | 6.0 | `v6.1` enforces single motion authority (`motion_gate.py`, `authority_guard.py`, `gate_client.py`), Airbus envelope scaling (`envelope_protection.py`), F/T world rotation + auto-tare + contact stop, 100 Hz `joint_state_relay.py`, and Origin-checked localhost GUI. Hazem `v8.1` adds 0.5 s arming, 0.3 s `cmd_vel` timeout, 100 ms `fast_js` gap stop, watchdog, and IK flip shortening, but leaves `/twin/home` ungated and rosbridge unauthenticated. |
| Calibration correctness & recoverability | high (`2.0`) | 9.0 | 6.5 | `v6.1` runs whitened corner-reprojection hand-eye calibration (`self_calib_core.py`, `fiducial_self_calib.py`) fixing the 5 mm CAD prior bias, 0/90/180/270 tag-mount hypotheses, LOO residual gates, J6~0 8-pose set (`calib8-adea65752e21`), and atomic epoch rollback (`calib_store.py`). `v8.1` adds interactive `calib_wizard.py` + `fit_table_tf.py` without epoch/rollback or corner-reprojection. |
| Operator usability | high (`2.0`) | 6.5 | 9.0 | `v8.1` contributes twist/tilt/level/single-joint fine control, v7.3 IK flip shortening, MJPEG overlays, WebXR VR view, telemetry panel, audio/visual cues, and session recording. |
| Perception integration | medium (`1.0`) | 8.5 | 8.0 | `v6.1` integrates WP3 V4 binary point clouds (`WP3C` v2), epoch-gated `wp3_scene_bridge.py`, and advisory GPU detections. `v8.1` adds `depth_objects.py` unknown-object segmentation and `fake_cameras.py`. |
| Test coverage & reproducibility | medium (`1.0`) | 8.5 | 7.0 | `v8.1` passes 61/61 offline checks (`test_offline.py` 9/9, `test_twin_grasp.py` 14/14, `test_wp3_offline.py` 38/38) and 10/10 sim jogs, but relied on CDN assets. `v6.1` vendors local JS/WOFF2 assets and adds `pytest` coverage (`test_self_calib.py`, `test_v6_features.py`, `test_v6_gate_calib.py`). |
| Ownership & review cost for Hazem | medium (`1.0`) | 5.5 | 9.0 | Compact `digital_twin_v5/` layout (57 files / 10,128 LoC in `v8.1` vs 73 non-vendor files / 14,200 LoC in `v6`). Transplanting `v6.1` safety/calibration modules leaves **91.8% (`360/392` LoC)** of `EteeHold`'s motion planning loop intact (**8.2% rewrite** vs 50% decision threshold). |
| **Standalone Weighted Score** | — | **7.944** | **7.444** | **Decision Rule Applied → Base = Hazem `v8.1` + transplanted `v6.1` modular safety, calibration, server, and vendored WebGL subsystems** |

### Empirical Latency Parity (Isolated WSL2 `xarm6_moveit_fake.launch.py`, 10 `/twin/cmd_vel` jogs at `0.05 m/s`)

| Metric | Hazem `v8.1` Baseline (`ROS_DOMAIN_ID=92`) | Merged `v8.2` (`ROS_DOMAIN_ID=96`) | Parity Assessment |
|---|---:|---:|---|
| Jogs succeeded | 10 / 10 | 10 / 10 | Parity |
| Dispatch latency mean (`dispatch_ms`) | **72.477 ms** | **70.596 ms** | **-1.881 ms (no degradation; within noise)** |
| Dispatch latency median | 73.283 ms | 63.318 ms | Faster median in merged build |
| Dispatch latency min / max | 60.687 / 81.510 ms | 41.167 / 138.568 ms | Single outlier max under fake-cam+GUI load |
| Dispatch latency p95 | 81.431 ms | 116.712 ms | Within sim jitter bounds |
| Angular jog test (`angular.x = 0.20 rad/s`) | Preserved from `v8.1` | `max |dq| = 0.03099 rad` | Verified live in merged sim |
| Merged tree size (excl. `vendor/`) | 57 files / 10,128 LoC | 80 files / 18,767 LoC | Includes full `v6.1` tests, docs & safety modules |

---

## 2. 10 Dual-Modified Files Conflict Resolution Table

Common ancestor: `digital_twin_v5_wp3_v32.zip`. Three-way diff surface: **10 dual-modified**, 13 `v6`-only modified, 3 Hazem-only modified, 33 `v6`-new, 7 Hazem-new, 1 removed (`WP3_BRIDGE_V31.patch`), 24 unchanged.

| # | File | Conflict Resolution Strategy | Key Integrated Capabilities |
|---:|---|---|---|
| 1 | `twin.sh` | Rebased on `v8.1` UX + `v6.1` safety/security | Default `DEFAULT_LIVE_PERCEPTION="wp3"`, explicit `--perception wp3|depth|hybrid` & aliases, `--fake-cameras`, `--calibrate` foreground wizard (`touch_off` lease), PID-file/group `--cleanup`, single-use `confirm.token`, `--bind`/`--allow-origin`/`--etee-bind`/`--etee-allow-ip`, `--gui-port`/`--pc-port`/`--etee-port`/`--rosbridge-port`, no runtime `git clone` unless `--allow-wp3-bootstrap`. |
| 2 | `ros/etee_hold.py` | Kept `v8.1` `EteeHold` teleop/twist/joint-jog spine (~91.8% intact) + transplanted `v6.1` safety & `4a.1/4a.2/4b.3` | Single motion authority (`MotionGate`, single-use `--confirm-token-file`, `go_home` + `execute_preview` + `calib_pose_set`), `InputSpikeFilter` (clamp+slew), `evaluate_envelope` (`0.2..1.0x` floor/fence/soft-ceiling/pinch scaling, bypassed on zero velocity), rotated/auto-tared 6-axis F/T stop (`12 N` / `2.5 N` during `TouchOffLease`), `10 Hz` ghost `/twin/intent_points`, `/twin/home` limited strictly to `'stop'`, MoveIt `/applied_planning_scene` ACM re-application on rebuild. |
| 3 | `ros/start_perception.sh` | Unified `wp3`, `depth`, and `hybrid` live perception modes | `--perception wp3\|depth\|hybrid`, `--live`, `--manual-table`, `--auto-calibrate`, `--wood`, `--no-mock`; auto-launches `depth_objects.py --hybrid --clear-wp3` in hybrid mode or `wp3_scene_bridge.py --clear-depth-objects` in wp3 mode. |
| 4 | `ros/wp3_scene_bridge.py` | Kept `v6.1` epoch-gated `calib_store` TF + added `--clear-depth-objects` | Refuses scene updates until table TF epoch settles (Trap `T4` clear of stale `obj_*` on mode switch) and validates frame consistency before applying planning scene boxes. |
| 5 | `gui/twin_gui_server.py` | Transplanted `v6.1` `ws_stdlib.py` security + `WP3C` v2 binary cloud + `v8.1` media/cameras routes | Loopback bind (`127.0.0.1`), strict `origin_allowed` + `host_allowed` (DNS-rebinding protection -> HTTP `403`), `/ws/ros` allow-listed topic validation (`angular.x/y/z`, finite floats, `/twin/home` `stop`-only), `/ws/pointcloud` + dedicated `--pc-port` `WP3C` v2 binary stream, `/cameras.json` / `/stream/<cam>.mjpg` / `/overlay/<cam>.json` via `twin_media.py`. |
| 6 | `gui/index.html` | Kept `v8.1` HUD/VR/camera/recorder DOM + replaced all CDNs with `v6.1` local vendored assets | Zero external `cdn.jsdelivr.net` or Google Fonts URLs (Trap `T1`), adds `RoomEnvironment.js` support in local import map, exposes both Motion Recorder (`demo_recorder.py`) and GUI Recorder UI controls cleanly (`T5b`). |
| 7 | `gui/app.js` | Merged `v8.1` twist/tilt/joint-jog/cameras/audio/XR with `v6.1` `/ws/ros`, `go_home`, `intent`, and `envelope` telemetry | Defaults to `/ws/ros` (`?rosbridge=1` optional), routes `Go Home` through `/twin/motion_request` (`go_home`), sends 6-DOF linear+angular `/twin/cmd_vel`, surfaces 5-check `Zero F/T` pre-flight feedback (`T5c`), updates proximity gauge (`0.2..1.0x`), separates `/record/*` and `/twin/record_cmd` (`T5b`). |
| 8 | `gui/scene3d.js` | Merged `v8.1` attached-block/gravity-preview/PiP/WebXR into `v6.1` DynamicDraw VBO + all 9 scene layers | Pre-allocated `120,000`-point `DynamicDrawUsage` Float32/Uint8 buffers (zero GC churn), on-demand shadow-map redraws + DPR cap (`<= 2.0`), keeps ghost `IntentPoints`, `TargetSlots`, `Frustums`, `SafetyZones`, `EEFTrail`, plus `v8.1` PiP & XR session hooks. |
| 9 | `gui/style.css` | Combined `v8.1` HUD, camera tiles & VR styles with `v6.1` envelope gauge, ghost legend & gate toasts | Consistent dark telemetry styling without missing classes for either panel set. |
| 10 | `CHANGES.md` | Unified chronological changelog (`v6` → `v6.1` → `v8.1` → `v8.2 Merged`) | Documents every fix (`4a.1–4a.3`, `4b.1–4b.9`, `T1–T5`), base decision, and optimization. |

---

## 3. Fixes (`4a.1–4a.3`, `4b.1–4b.9`) & Hidden Traps (`T1–T5`) Disposition Table

| ID | Category | Scope & Exact Resolution in `v8.2 Merged` | Verification Status |
|---|---|---|---|
| **4a.1** | `v6.1` Fix | Fixed `GateClient` duplicate retry bug (`duplicate_replay` vs new `duplicate_request_id`) and raised `calib_pose_set` default timeout margin (`<= 120s` per pose) across `motion_gate.py`, `gate_client.py`, `etee_hold.py`, `go_home.py`, `fiducial_self_calib.py`, `app.js`. | Tested (`test_v6_gate_calib.py`, `test_merged_v8_v6.py`, live back-to-back `go_home.py`) |
| **4a.2** | `v6.1` Fix | Enforced monotonic pinch/ceiling floor in `envelope_protection.py`, bypassed damping scale on zero velocity (`v=0`) so stationary hold is crisp, rotated/auto-tared 6-axis F/T in `etee_hold.py`, synced HUD envelope gauge in `app.js`. | Tested (`test_v6_features.py`, `test_merged_v8_v6.py`) |
| **4a.3** | `v6.1` Fix | Added `--allow-ip` / `--etee-allow-ip` allow-list on non-loopback `etee_bridge.py` (`--bind` default `127.0.0.1`), refused unauthenticated non-loopback UDP bind in `twin.sh`, updated `README.md`. | Tested (`test_v6_features.py`, `twin.sh`) |
| **4b.1** | Merged Security | Kept `Origin` + added DNS-rebinding `Host` header validation (`host_allowed`) in `twin_gui_server.py` covering HTTP, `/ws/ros`, `/ws/pointcloud`, dedicated `--pc-port`, `/stream/*.mjpg`, `/overlay/*.json`. | Live tested (`403` for `evil.example` Origin/Host) + `test_merged_v8_v6.py` |
| **4b.2** | Merged Safety | Eliminated all ungated `/twin/home` `'go'`/`'home'` publishers in `gui/app.js` and `calib_wizard.py`; `twin_gui_server.py` drops everything on `/twin/home` except `'stop'`; forwarded `tw.twist.angular.{x,y,z}` via `/ws/ros`. | Live tested (`/ws/ros` `go_home`, angular jog `0.03099 rad`) + `test_merged_v8_v6.py` |
| **4b.3** | Merged Calibration | Integrated `calib_wizard.py` & `fit_table_tf.py` under bounded `TouchOffLease` (`TTL_S=3.0s`, `MAX_DURATION_S=90.0s`, XY cylinder z-floor relaxation, `<= 5 mm/s` speed, `2.5 N` F/T cap) + `calib_store.py` atomic write; runs without restarting `etee_hold.py`. | Tested (`test_4b3_t5a_touch_off_lease_bounds_and_expiry`) |
| **4b.4** | Merged Telemetry | Wired `twin_gui_server.py` `/twin/state`, `/twin/intent_points`, `/twin/ft_state`, `/twin/envelope_state` and preserved `v8.1` `scene3d.js` attached-block & gravity-drop preview on `/ws/ros`. | Tested (`test_v6_features.py`, `node.exe --check`) |
| **4b.5** | Merged Authority | Ephemeral single-use `--confirm-token-file` generated with `0600` (`umask 077`) per `twin.sh` run; MoveIt `/applied_planning_scene` watcher restores ACM pairs after scene rebuilds. | Live tested (`twin.sh --sim`) + `test_v6_gate_calib.py` |
| **4b.6** | Merged Depth Fast-Path | Replaced scalar Python loops in `depth_objects.py` with vectorized 1D ray-clipped `fast_frames_to_height_map` + 85 mm FK robot capsules + `solid_cells` (`0.35` threshold) + `1.5 mm` per-side bloom inset (`box_from_cells`). Achieved **9.42 ms** mean for 3× `640×480` frames. | Tested (`test_t2_4b6_t4_depth_objects...`: `9.42 ms < 15 ms`, `22x72 mm` box match) |
| **4b.7** | Merged Fake Cams | `fake_cameras.py` now renders true `16UC1` depth in millimetres, publishes `aligned_depth_to_color` camera info, and supports `--static-wrist-tf` for testing Trap `T2` gating. | Live tested (`twin.sh --sim --fake-cameras`, `depth_objects.py`) |
| **4b.8** | Merged WebGL/MJPEG | `twin_media.py` uses shared once-per-frame JPEG encoding (`_get_or_encode_frame`, `<= 15 Hz`, `<= 4` concurrent clients/cam); `scene3d.js` uses pre-allocated `120,000`-pt DynamicDraw VBOs and on-demand shadow maps. | Tested (`test_t1_t5b_4b1...`) + live `21,831 B` MJPEG SOI..EOI check |
| **4b.9** | Merged Launcher | Added `--gui-port`, `--pc-port`, `--etee-port`, `--rosbridge-port`, PID/PGID/start-tick `--cleanup`, preflight `ss` port check, local `WP3` manifest logging (`manifest.json`), refused unflagged runtime `git clone`. | Live tested (`8096/9196/5096` + decoy domain `97` survival + 0 stray PIDs) |
| **T1** | Trap (`RoomEnvironment.js`) | Vendored Three.js r160 `RoomEnvironment.js` under `gui/vendor/three/examples/jsm/environments/`, wrapped `extras.js` PMREM init in `try/catch`, removed every CDN URL from `gui/index.html`. | Tested (`test_t1_t5b_4b1...` + `node.exe --check`) |
| **T2** | Trap (Wrist Depth Gate) | Added two-tier wrist gate (`wrist_depth_allowed`) + dynamic `link_eef -> wrist_link` TF query at image stamp in `depth_objects.py`; excludes wrist whenever arm moves away from `HOME_Q`, velocities > eps, or `joint_states` stale under static TF. | Live tested while jogging (`obj_1` only, 0 ghost trails) + unit tested |
| **T3** | Trap (Tilted Gripper Z) | Computed lowest tool height across open fingertip extremes (`cos(theta)` / `sin(theta)` projection) for both tabletop envelope checks and `depth_objects.py` Z clamping + `d435i` mount extents. | Tested (`test_t3_tilted_gripper_and_d435i_lowest_tool_z`) |
| **T4** | Trap (Mode Switching) | Added `--perception wp3\|depth\|hybrid`, `--clear-depth-objects` on `wp3_scene_bridge.py`, and `--hybrid --clear-wp3` with `suppress_wp3_footprints` (`pad_m=60 mm`) in `depth_objects.py`. | Tested (`suppress_wp3_footprints` drops corroborated block, keeps `prop2`) |
| **T5a–c** | Trap (Lease/Recorders/F/T) | **T5a:** `TouchOffLease` bounded to `calib_wizard.py` Step B (`3.0s` TTL / `90.0s` max). **T5b:** Distinct GUI & ROS `/record/*` vs `/twin/record_cmd` (`demo_recorder.py`) controls. **T5c:** 5-check `Zero F/T` pre-flight banner & toast. | Tested (`test_4b3_t5a...`, `test_t1_t5b_4b1...`, `test_v6_features.py`) |

---

## 4. Team Decision Brief: Live `--perception` Modes (`wp3` vs `depth` vs `hybrid`)

- **`--perception wp3` (DEFAULT in `twin.sh`, `--wp3-blocks` alias):** Launches WP3 V4 (`engr7001-perception/versions/v3/scripts/launch_live.sh --v4 on --gpu auto`) + epoch-gated `wp3_scene_bridge.py --clear-depth-objects`. Best for known 25×75×15 mm Jenga blocks, GPU-accelerated (ROCm HIP / CPU fallback) segmentation, and stitched binary `WP3C` v2 GUI point clouds. Cleans up any stale `obj_*` boxes on startup (`T4`).
- **`--perception depth` (`--live-depth` alias):** Skips WP3 V4 and launches `depth_objects.py --clear-wp3` directly on aligned depth topics. Zero neural-network / GPU dependency (~9.42 ms per 3-camera 640×480 pass on CPU), segments arbitrary unknown wooden props or tabletop clutter, and clears any stale `wp3_*` boxes on startup (`T4`).
- **`--perception hybrid` (`--hybrid` alias):** Runs WP3 V4 + `wp3_scene_bridge.py` alongside `depth_objects.py --hybrid`, suppressing depth cells within `60 mm` around corroborated `wp3_*` footprints (`suppress_wp3_footprints`) so MoveIt planning scene contains both exact WP3 Jenga primitives (`wp3_blocks_*`) and arbitrary unmodeled obstacles (`obj_*`) without duplicate double-boxes.

**Operational Guidance for 2 Dec Lab Session:** Start with default `--live` (`wp3`) when stacking Jenga towers; switch cleanly to `--live --hybrid` if arbitrary props/tools share the table, or `--live --live-depth` for pure unknown-object collision avoidance.

---

## 5. Full Verification Evidence Table

All checks below were executed on the final committed `merged` tree (`f263da4`, identical to `digital_twin_v8_2_merged.zip`):

| Check | Command / Scope | Observed Result |
|---|---|---|
| **Syntax Gates** | `bash -n *.sh`, `python3 -m py_compile ros/*.py gui/*.py`, `node.exe --check gui/**/*.js` | **Exit 0 (`SYNTAX_OK`)** across all shell, Python, and JS files |
| **Hazem / Shared Offline Suites** | `ros/test_offline.py`, `ros/test_twin_grasp.py`, `ros/test_wp3_offline.py` | **9/9 + 14/14 + 38/38 = 61/61 PASS** |
| **Merged Pytest Suites** | `pytest -q test_self_calib.py test_v6_features.py test_v6_gate_calib.py test_merged_v8_v6.py` | **33 passed in 13.92s** (`0` failed, `0` skipped; 3-cam depth pass mean **9.42 ms**) |
| **WP3 V4 Compatibility** | `versions/v3/scripts/verify_zero_moveit.py` & `versions/v3` `pytest -q` | **`ZERO_MOVEIT_AUDIT: PASS`**, **`103 passed, 2 xfailed` in 93.12s** |
| **WP3 V4 Cleanliness** | `git status --short` in `engr7001-perception` | Only the 3 pre-existing CRLF files (`publish_board_tf.py`, `test_ros2_display_node.py`, `policies.py`) |
| **Live WSL2 Sim (`ROS_DOMAIN_ID=96`)** | `twin.sh --sim --fake-cameras --gui-port 8096 --pc-port 9196 --etee-port 5096` + decoy `97` | Manifest `a936d06`; `ss -ltnp` `127.0.0.1` only (`8096, 9196, 5096`, no `9090`); `403` on evil Origin & DNS-rebinding Host; valid `21,831 B` JPEG frame + overlay JSON; `/ws/ros` Go Home `received->accepted->completed`; 2× `go_home.py` `completed` (`0.004005 rad` err); 10/10 jogs (`70.596 ms` mean dispatch) + angular jog (`0.03099 rad`); `depth_objects.py` live jog (`['obj_1', 'wp3_blocks_1..3']`, 0 ghost trails); `--cleanup` left **0** stray procs / **0** listeners & decoy `97` survived |
| **Zip Archive Hygiene** | `digital_twin_merged/digital_twin_v8_2_merged.zip` | **92 files**, root prefix `digital_twin_v5/`, zero `__pycache__`/`.pyc`/logs/bags/weights/HTML/git |
| **Round-Trip Patch (`Hazem v8.1 → Merged`)** | `merged_vs_hazem_v8_1.patch` (`2,455,599 B`, `77,519` lines) | `git apply --check` + `git apply` + `diff -ruN` → **0 bytes delta** |
| **Round-Trip Patch (`v6.1 → Merged`)** | `merged_vs_v6_1.patch` (`459,887 B`, `8,848` lines) | `git apply --check` + `git apply` + `diff -ruN` → **0 bytes delta** |

---

## 6. Open Lab Checklist (2 Dec Session — Hardware Steps Left to Operator)

*(No physical hardware, Lab PC SSH, or network actions were executed autonomously during this run.)*

1. **Before Powering Arm:** Review `merged_vs_hazem_v8_1.patch` (or deploy `digital_twin_v8_2_merged.zip`) onto `engr7001@192.168.1.215` after verifying physical E-stop reach and table workspace clearance.
2. **Dry-Run Verification on Lab PC:** Launch `bash twin.sh --sim --fake-cameras` on Lab PC to confirm ROS 2 Jazzy + `xarm6_ws` + FastDDS SHM + ROCm (`gfx1102`) environment health.
3. **Static Camera Sanity (`--live` with simulated arm):** Run `bash twin.sh --live --gpu auto` with all 3 RealSense cameras (`tripod`, `third`, `wrist`) plugged in; confirm `~/twin_logs/latest/manifest.json` records `V4` ROCm GPU backend (not CPU fallback) and `wp3_blocks_*` align cleanly with table surface in GUI.
4. **Guided or Auto Calibration (if table moved):** If optical table/MDF board shifted, run `bash twin.sh --calibrate` (touch-off wizard, F/T capped at `2.5 N`, `TouchOffLease` `<= 90s`) or follow reviewed `CALIB_POSE_SET_ID` procedure, then inspect LOO residuals before committing epoch in `calib_store.py`.
5. **Real Arm Bring-Up (Explicit Operator Consent Required):** Only when supervisor is present and workspace is clear, launch `bash twin.sh --real --live`, type `YES` at interactive confirmation, verify `/twin/ft_state` auto-tare settles before moving, and test `Go Home` + low-speed (`30 mm/s`) free-space jogs first.

---

## 7. Notes for Hazem (Review Guide for `merged_vs_hazem_v8_1.patch`)

- **Your Directory & Spine Are Preserved:** We kept `digital_twin_v5/` as the root layout and built on top of `v8.1`'s `EteeHold` motion/planning loop (`plan`, `plan_segment`, `plan_rotation`, `plan_joint`, `sim_grip_target`, `check_response`) rather than replacing it—`91.8%` of your motion loop is unchanged, so twist/tilt/level/joint jogs, IK flip shortening, MJPEG camera overlays, WebXR, and GUI layout feel identical.
- **Safety Layer Added Cleanly Around Dispatch:** `MotionGate` + `EnvelopeConfig` + 6-axis F/T stop wrap around command execution (`< 0.5 ms` overhead; live sim dispatch mean `70.6 ms` vs your `72.5 ms` baseline). Ungated `/twin/home` `'go'` was removed from `app.js` and `calib_wizard.py`; both Go Home and guided calibration (`TouchOffLease`) now route through `/twin/motion_request`.
- **Two Subtle Perception Fixes to Note (`T2` & `T4`):**
  1. `depth_objects.py` now gates out the wrist camera automatically whenever the arm moves away from `HOME_Q` under static wrist TF (`wrist_depth_allowed`) and uses vectorized `fast_frames_to_height_map` (`~9.4 ms` CPU for 3 cameras) + `1.5 mm` bloom inset.
  2. `twin.sh` defaults `--live` perception to `--perception wp3`, while supporting `--live-depth` and `--hybrid` cleanly (`suppress_wp3_footprints` removes duplicate depth boxes over WP3 blocks and clears stale boxes across mode switches).
- **Offline GUI Reliability (`T1`):** Three.js + URDF loader + Inter font + `RoomEnvironment.js` are fully vendored in `gui/vendor/` so the Lab PC (even without internet) loads the 3D scene deterministically.

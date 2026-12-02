# digital_twin_v5: GUI + Safety + WP3 V4 (v8.2-merged-v6.1)

## v8.2-merged-v6.1 (2 Dec) — 3-Way Merge of v6.1 Safety/Calibration/Offline GUI × Hazem v8.1
- **Merged base:** Hazem `v8.1` (`digital_twin_v5/` layout, `etee_hold.py` teleop spine with twist/tilt/joint-jog and pre-flip partial paths, `gui/` UX, `cameras.js`, `extras.js`, `sounds.js`, `twin_media.py`, `depth_objects.py`, `fake_cameras.py`, `calib_wizard.py`) unified with `v6.1` modular safety, calibration, server, and GPU perception subsystems.
- **4a.1 Idempotent Motion-Gate RPC:** `MotionGate` tracks bounded (`256`) `OrderedDict` request-ID state with payload digests, emits `received` before MoveIt planning, re-publishes cached outcomes on identical retries (never rejecting slow >1.5 s plans as `duplicate_request_id`), and emits `completed`/`aborted`.
- **4a.2 5-Check `Zero F/T` Guard:** Startup auto-tare and GUI `Zero F/T` require stationary arm, fresh telemetry, contact-free empty gripper (`>25 mm` above table), settled wrench (`<0.6 N` variation), and `<15 N` sanity ceiling (accepts real `3–8 N` thermal/gravity offsets cleanly).
- **4a.3 Loopback `etee_bridge.py` & Launcher Ports:** Default `127.0.0.1:5005`, `--allow-ip` peer filter, `SO_KEEPALIVE`/`TCP_NODELAY`, `1024 B` line cap, `[-1, 1]` clamping, and `--gui-port`/`--pc-port`/`--etee-port`/`--rosbridge-port`.
- **4b.1–4b.9 & Hidden Traps T1–T5:**
  - `T1`: Offline Three.js r160 `RoomEnvironment.js` vendored in `gui/vendor/` with `try/catch` fallback (zero CDN URLs).
  - `T2` / `4b.6`: `depth_objects.py` gates out static-TF wrist depth when away from `HOME_Q`/moving, adds 85 mm FK robot capsule self-mask, vectorized `<8 ms` 3-cam heightmap, and `1.5 mm` bloom inset.
  - `T3`: `lowest_tool_z()` models 3D open-finger (`±42 mm`) + D435i bracket clearance under `50°` tilts (`~32 mm` drop caught).
  - `T4` / `4b.9`: `DEFAULT_LIVE_PERCEPTION="wp3"` + `--perception wp3|depth|hybrid`; `hybrid` suppresses `obj_*` within 60 mm of `wp3_*` blocks.
  - `T5a` / `4b.3`: Bounded, F/T-guarded `touch_off` lease (`TTL 3 s`, `90 s` max, XY cylinder, `5 mm/s` cap, `2.5 N` F/T stop) replaces `--clearance-mm 0` process restarts; `calib_wizard.py` uses `GateClient` + `calib_store.py`.
  - `T5b`: Dual recorder harmony (topbar `Rec` -> `twin_media.py`; Layers `WP6 Episode` -> `demo_recorder.py`).
  - `4b.1`, `4b.4`, `4b.5`, `4b.8`: Local `127.0.0.1` + strict `Origin`/`Host` 403 across all HTTP/WS/MJPEG routes, shared-encode `<=15 Hz` MJPEG, PGID/start-time cleanup, ephemeral 128-bit `--confirm-token-file`, and local WP3 V4 commit logging (no runtime `git clone`/`git apply`).

## v8.1 (1 Dec)
- Depth objects: the fixed demo block is removed at start; if a camera's depth frame is not calibrated, the same
  camera's colour frame is used; high-resolution depth is sampled sparser (one update ~0.1 s for 3 cameras at
  1280 x 720); a [status] line every 5 s in ~/twin_logs/perception.log says what each camera gives
  (points, depth, position or why not) and how many objects were found. `python3 depth_objects.py --check` prints
  the same for 10 s.

## v8 (1 Dec): objects from depth
- `twin.sh --live` now outlines EVERY object on the table as it really is, from the three cameras' depth images
  (ros/depth_objects.py): one fused height map over the table (5 mm cells, table height measured from the data),
  robot and fixed scene parts removed, everything more than 4 mm high is an object. A flat base with things on it
  (a board with blocks) is split into the base and each thing on top, each its own box at its own height; a thing
  beside the base is recognised as standing on the table. Hands etc. become one object of their own shape. The
  chessboard (flat paper) is not an object. Names stay stable over time; objects in the gripper are left alone.
  Simulated test (3 cameras): board 205 x 307 x 12 mm (true 200 x 300 x 12), blocks 28 x 78 mm (25 x 75), cube
  49 mm (45), all at the right height and position.
- WP3's Jenga-block recognition is still available: `twin.sh --live --wp3-blocks`.
- GUI: depth objects in cyan (boards and other big flat bases in wood), outlined on the camera video, "Object n".

## v7.3 (1 Dec)
- Fewer "IK flip" refusals: a long straight path (e.g. forward from home to the reach limit) is no longer refused
  because MoveIt flips a joint near its far end. The arm drives the smooth part and stops just before the flip, then
  re-plans from there; if the flip is at the very start it tries shorter paths (50 %, 20 %, 8 %). Flips themselves
  are still never executed.

## v7.2 (30 Nov)
- Steadier floor: the line grid (which shimmered while the view turned) is now a smooth, fading floor texture;
  shadow bias set (no striped shadow acne); tighter camera depth range and the table drawn behind things lying on it
  (no flicker between surfaces).

## v7.1 (29 Nov): cleanup
- Title screen: the app is fully hidden behind it; heading on top, the robot turning on its own in the middle,
  compact mode buttons and status dots at the bottom.
- Keyboard panel in Move / Angle / Joint tabs (all keys always work; pressing one shows its tab).
- Smaller icon buttons in the top bar, slim horizontal view bar, help text removed, camera window starts folded
  away when there are no cameras (and opens by itself when they appear).

## v7 (29 Nov)
- Live camera views: the GUI server finds every colour camera on ROS by itself and streams it (MJPEG); camera window
  with thumbnails, enlarge, and the twin's blocks + fingertip drawn on the video (projected with camera_info + TF),
  so you can see whether the twin matches the real table. `twin.sh --fake-cameras` adds three simulated cameras.
- View in VR (WebXR): the twin stands in the room at table height, with a status board and the live camera on a
  screen beside you; controllers shown if SteamVR exposes them.
- Jenga alignment aid: the block under the fingertip glows green when the fingers are square to its short side and
  centred (amber otherwise, with "twist 23 deg (Q)"-style hints and a chime when lined up).
- Gripper's-eye view of the twin (picture in picture), view presets with smooth glides (3D/Top/Side/Front/Close;
  keys V T B M G, Y = gripper view), workspace limits box that glows red near a limit.
- Record / Replay: sessions saved to ~/twin_recordings (JSONL for replay + CSV for graphs); replay in the GUI with
  play, seek and speed (the arm is never moved by a replay).
- Health panel: live joint-state rate, response time (input to motion, measured by the hold node), tracking error at
  the fingertip (from the arm controller), twin status age, with 60 s graphs.
- Look: filmic lighting with reflections, metallic arm, walnut table, robot turning behind the title screen, quiet
  sound cues (grasp, release, limit, home, aligned; Sound button mutes).

- Fine control for picking: twist the gripper (Q/E), tilt it forward/back (I/K) and left/right (J/L) about the
  fingertip, U = back to straight down, and move one joint (pick J1-J6, hold Z/X). Same hold-to-move, table limit and
  collision checks; tilt limited to 50 deg. Straight moves keep the new orientation. Interface: INTERFACE.md (v6).
- WP3 V3.2 support for --live: finds ~/engr7001-perception/versions/v3 (or offers to clone branch v3.2), builds it once,
  applies Shadi's twin_bridge_v31.patch to the two bridge files only, uses V3.2's camera (serials) and launch commands
  (merged_corroborated). Robot IP from ROBOT_IP / WP3_ROBOT_IP (default 192.168.1.214).
- ONE command for live perception on the lab PC: `bash twin.sh --live` starts the real arm, the three cameras,
  WP3's live node and the twin. Calibration is built in (`ros/calib_wizard.py`): if none exists (or with
  `--calibrate`) a guided wizard runs Step A (register_board.py, corner-0 check, --flip re-runs, quality gate) and
  Step B (touch corners 0/7/40/47 from the app with a Capture button, wrong-corner distance check, fit_table_tf.py
  RMS < 3 mm), saves everything in ~/twin_calibration, then starts perception.
- Go home: a Home button (and the H key) in the GUI sends /twin/home; the hold node plans a joint move to the home
  pose and runs it like any other path, so a pad push, a key, STOP or the watchdog cancels it at once.
- Smoother pick and place in the 3D view: robot joints glide between readings; a held block is fixed to the gripper
  link and moves with it every frame; a released block falls onto the table with gravity instead of jumping.
- Simulation only (--sim, set by twin.sh): the gripper closes to the block's width instead of through it.
- Etee motion view in the GUI: both controllers shown in 3D, turning exactly as you turn them (orientation from each
  controller's own motion sensor, /etee/orientation), swaying and leaving a trail when you move them (/etee/accel),
  with a ring that lights up while moving. Only the Etee dongle is needed: no SteamVR or other apps.
- Title screen: live start-up checklist (ROS link, twin, planning scene, robot model) and mode cards.
  Click the top-left logo to return to it. Keyboard commands are only sent after a mode is chosen.
- `gui/`: browser app with a live 3D view (robot from its URDF, MoveIt scene, fingertip marker), Keyboard mode
  (keycaps, hold to move, speed slider, STOP) and Etee mode (live controller view), status, limits and events.
  `twin.sh` starts the whole twin (arm or simulation, scene, hold node, perception, GUI) with no RViz and opens
  the GUI. Keyboard top speed now follows --speed (default 50 mm/s in simulation, 30 mm/s on the real arm).

# digital_twin_v4: perception-driven grasping (builds on v3)

- Automatic grasp: closing the gripper on any scene object (a WP3-perceived block or the demo block) attaches it,
  so it lifts with the arm. Opening releases it and it drops onto the table or the block underneath (`ros/twin_grasp.py`,
  tested by `ros/test_twin_grasp.py`). No more pressing g. `--no-auto-grasp` turns it off.
- WP3 bridge lets the fingers (not the gripper body or the arm) touch perceived blocks, so they can close around them.
- Mock WP3 publisher (`ros/mock_wp3_publisher.py`): fake blocks for testing without cameras; it follows blocks the twin moves.
- `ros/start_perception.sh`: table frame + bridge + mock in one window (`--live` for the real WP3 node).
- Limits: forward x 0.55 -> 0.65 m (`--reach`); fingertips now stop about 3.5 mm above the real table (was ~1 to 1.5 cm):
  clearance 6 -> 1.5 mm, stop margin 4 -> 1 mm, smallest planned path 10 -> 2 mm, modelled table margin 3 -> 1 mm
  (`--clearance-mm`). When MoveIt cuts a path short the node now prints which bodies collide.
- Fingertip length follows the gripper opening: measured 238 mm closed, 224 mm open (coin tests 24 Nov). The fingers
  may come close to the table in MoveIt's check, because the model's finger shapes reach it ~14 mm early; the fingertip
  limit (about 3 mm above the real table) protects it. Before this the open gripper stopped 16-24 mm up.
- Closing near the table first lifts the arm just enough (up to ~14 mm), because the fingertips swing down as the
  gripper closes; without it the closed fingers scraped the table.
- Joint states read from the driver's 146 Hz topic; the arm stops if they pause > 100 ms while moving.
- Velocity interface for WP5 (`INTERFACE.md`): `/twin/cmd_vel` (TwistStamped), `/twin/gripper_cmd`, `/twin/state`;
  operator pads always override. Example client `ros/cmd_vel_demo.py`.
- `ros/check_real_arm.py`: checks the real-arm link (network, driver, controller error/mode/motors, all-zero joints,
  twin vs controller joints); `--fix` clears errors and enables the motors.
- `ros/sync_eval.py`: synchronisation evaluation (rate/jitter/age, command-to-motion latency, twin vs controller
  and twin vs measured fingertip error), saved as CSV in ~/wp2_sync_results/.

# digital_twin_v3: tilt control (builds on v2)

v2 = trackpad + keyboard control. v3 adds Etee tilt steering and moves the gripper to trackpad presses. Tilt is experimental.

# Changes in this version

- `ros/etee_hold.py`: the gripper now opens and closes through the xArm gripper action
  (`/xarm_gripper/gripper_action`, GripperCommand). Going through MoveIt failed with error -26 (start state invalid)
  on the real arm. MoveIt is still the fallback if the action is missing.
- `ros/build_scene.py`: base plate thickness 8 mm (measured), so the table top is at z = -0.008 in the scene.
- `ros/wp3_*.py`, `fit_table_tf.py`, `start_wp3.sh`, `test_wp3_offline.py`, `add_camera.py`: WP3 perception link,
  written by Shadi (WP3). See WP3_HANDOFF.md.
- Keyboard hold-to-move (`keyboard/`) and Etee trackpad hold-to-move (`etee/`) are unchanged and tested on the real arm.

- `etee/etee_reader_windows.py`: gripper moved to trackpad presses (right press = close, left press = open) so the
  squeeze can be the tilt enable. `--tilt-enable` now defaults to `middle` (clicks when you squeeze). Use
  `--grip-source squeeze` for the old behaviour. Tilt steering is still experimental.
- `etee/etee_reader_windows.py`: with `--tilt`, squeeze the RIGHT controller and tilt it for forward/back/left/right, squeeze
  the LEFT controller and tilt it forward/back for up/down (`--no-tilt-z`, `--tilt-z-hand`, `--tilt-z-flip`, `--tilt-z-swap`).
  Tilt axes are built from the pose at the moment of the squeeze, so any grip works. Not yet validated on the real arm.
## Tier 2 safety additions (Dec 2026)
- `ros/ft_gravity_comp.py`: optional tilted-wrist tool gravity compensation on the 6-axis F/T reading. Subtracts only the change in tool weight since the tare pose (`w_comp = w_tared - [w_grav(R_now) - w_grav(R_tare)]`), so the tare pose reading is unchanged. `fit_tool_gravity()` estimates mass, CoM and bias from static poses. **Default OFF**: `etee_hold.py --ft-gravity-comp --tool-mass-kg KG [--tool-com-m X Y Z]` (also via `twin.sh`). It changes what the F/T contact stop sees, so real-arm use needs supervised testing first. With a mass given and compensation off, `plan_rotation` prints the predicted false-contact shift.
- `ros/wp3_health_caution.py`: 0.40x advisory speed cap while `/wp3_live/health` reports a stale/frozen camera, single-view fallback, a non-ok status, or stops arriving after it was seen (1 s hold after recovery). Idle when WP3 never published (sim/mock). Combined by min() with the envelope and YOLOE hand caution. `--no-health-caution` / `--health-caution-scale`.
- `ros/held_object_feedback.py`: Twin → WP3 `/twin/held_object` (latched JSON `twin_held_object_v1`) on grasp/release plus a 1 Hz heartbeat, with WP3 track id and a fingertip keep-out box. WP3 does not consume it yet.
- Tests: `ros/test_tier2_safety.py` (31 tests, pure Python; stubs ROS to drive the real `etee_hold.py` methods).
- Hand clearance wiring for envelope PR #1: `etee_hold.py --hand-clearance-mode flat|ramp|cbf` (default `flat` = unchanged 0.35x cap). ramp/cbf pass the TCP, move direction and the `/twin/table_calibration` table→world transform into `evaluate_semantic_caution`, drop the 0.10 speed floor, and stop the hold below 2 % speed. Needs PR #1 merged; without it the flag warns and stays flat.

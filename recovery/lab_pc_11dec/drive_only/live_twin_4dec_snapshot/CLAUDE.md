# CLAUDE.md: ENGR7001 Project 7 digital twin (WP2)

Context for Claude Code working in this folder. Read this before changing or running anything.

## Project and people
- Lancaster University ENGR7001 MEng group project 2026-27, Project 7 "Shared Autonomy": an xArm 6 driven by an
  operator (Etee controllers or keyboard) with assistance, mirrored live by a digital twin.
- Hazem: project manager and WP2 lead (this digital twin). The user you are working with.
- Shadi: WP3 perception (three RealSense cameras -> block poses). Repo: github.com/erfrifrung/engr7001-perception
  (V4 = branch `v4-gpu-twin-v6`). He also kept a twin copy (github.com/erfrifrung/engr7001-digital-twin, v8.2).
  THIS folder is the merged master: Shadi's v8.2 + Hazem's v9 fixes ("v9-merged", 4 Dec 2026).
- Ant: WP5 planning and fixtures (uses /twin/cmd_vel, /twin/state, INTERFACE.md).
- Iain: Etee motion integration with SteamVR.

## Hardware and network
- UFACTORY xArm 6 + xArm Gripper V1 on a 7 cm extension. Fingertips 238 mm from the flange closed, 224 mm open
  (coin tests). Arm IP 192.168.1.214.
- Lab PC (runs everything): Ubuntu 24.04, ROS 2 Jazzy, AMD RX 7650 GRE (ROCm, gfx1102), user `engr7001`,
  192.168.1.215. xArm workspace at ~/xarm_ws (or ~/xarm6_ws).
- Hazem's laptop: Windows + WSL Ubuntu 24.04, 192.168.1.10. Runs the Etee / keyboard readers (Windows Python).
- Cameras: RealSense D435/D435i, namespaces /perception/wrist, /perception/tripod, /perception/third,
  colour + aligned depth 1280x720 @ 15 Hz. Serials (defaults): wrist 243222076754, tripod 244222070837,
  third 317222074678. The wrist camera rides on the arm (link_eef); tripod and third are fixed.
- Calibration board: 8x6 inner corners, 20 mm squares; corners 0, 7, 40, 47 are used for the touch-off.

## ROS conventions
- ROS_DOMAIN_ID=67, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, rmw_fastrtps_cpp with WP3's SHM profile. Everything
  runs on the lab PC (no cross-machine ROS).
- Frames: world == link_base (z up). jenga_table = centre of the checkerboard. Table top Z_FLOOR = -0.008 m.
  TF tree: world -> link1..link6 -> link_eef -> wrist_link (static, on the arm) -> wrist_color_optical_frame;
  world -> jenga_table (static) -> tripod_link / third_link -> their optical frames.
- /joint_states: 150 Hz in simulation; on the real arm UFactory's launch is only 10 Hz, so joint_state_relay.py
  relays /xarm/joint_states (~146 Hz). Nodes MERGE partial joint-state messages.
- Twin topics: /twin/cmd_vel (TwistStamped, 0.3 s timeout; angular = twist/tilt about the fingertip),
  /twin/joint_jog, /twin/gripper_cmd, /twin/home, /twin/state (JSON, 5 Hz), /twin/object_events, /twin/calib*.
  WP3 topics: /wp3_live/scene_observation (JSON v2.1), /wp3_live/health, /wp3_live/markers,
  /wp3_live/object_boundaries, /wp3_live/gpu_detections, /wp3_live/stitched_cloud_bin. See INTERFACE.md and
  ARCHITECTURE_AND_CALIBRATION.md.

## Layout (main files)
- twin.sh: one-command launcher (sim / live / real / calibrate / replay / cleanup). Logs: ~/twin_logs/latest/.
- setup_linux_amd.sh: one-time setup on the lab PC (clones + builds WP3 V4, checks ROCm, runs tests).
- ros/etee_hold.py: the ONLY node that moves the arm. Hold-to-move, MoveIt Cartesian paths, limits, IK-flip
  shortening, twist/tilt/joint jog, gripper, auto-grasp, go-home, watchdog, touch-off lease.
- ros/motion_gate.py, authority_guard.py, gate_client.py, envelope_protection.py: single motion authority and
  safety envelope (Shadi's v6.1). ros/build_scene.py: table, plate, power box, fences, geometry constants.
- ros/wp3_scene_bridge.py + wp3_link.py: WP3 blocks -> MoveIt (health gating, snapshot semantics, epochs).
- ros/depth_objects.py: any-shape objects from depth (board, blocks, hands) -> MoveIt 'obj_*'.
- ros/wrist_mount_tf.py: camera TF from Step A; wrist camera on link_eef using the Step A arm pose.
- ros/joint_state_relay.py, xarm6_realmove_v6.launch.py: fast joint states / real-arm launch.
- ros/calib_wizard.py, calib_store.py, fit_table_tf.py, wp3_table_tf.py: calibration (Step A cameras, Step B
  touch-off table). ros/fake_cameras.py, mock_wp3_publisher.py: simulation inputs.
- gui/: browser app (http://localhost:8000): twin_gui_server.py + twin_media.py (scene, cameras/MJPEG, overlay,
  recording, health), index.html/app.js/scene3d.js/extras.js/cameras.js/etee3d.js/sounds.js; three.js vendored
  in gui/vendor (works offline).
- etee/, keyboard/: Windows readers -> etee_bridge.py (TCP 127.0.0.1:5005; use an SSH tunnel from the laptop).
- Right-hand mirror (4 Dec): etee/etee_reader_mirror.py (lab PC, ~/etee-env, SteamVR tracker + both controllers),
  etee/hand_mirror.py (clutch/alignment logic), etee/hand_align.py (~/twin_calibration/hand_align.json),
  etee/squeeze_check.py, ros/etee_mirror.py (MirrorFollower in etee_hold), ros/test_mirror_offline.py. Test readers
  with --port 5006 (5005 may be the real arm). See MIRROR_HANDOFF.md.
- Tests: ros/test_*.py (plain python) and pytest tests (test_wrist_mount.py, test_recalibrate.py, ...).

## Calibration
- Step A (cameras -> board): WP3 register_board.py writes ~/wp3_board_<time>/current_board_tf.json; the wizard
  now records the arm's joint angles in it (joint_positions). Chosen by: $WP3_BOARD_TF, else
  ~/twin_calibration/last_camera_cal.txt, else the newest current_board_tf.json by FILE time.
- Step B (board -> robot): touch corners 0/7/40/47 with the fingertip; fit_table_tf.py must say ACCEPT
  (RMS < 3 mm, max < 5 mm); writes ros/wp3_table_tf.yaml (back it up before replacing this folder).
- Redo both if the board, a camera or the table moves. `bash twin.sh --calibrate` runs the guided wizard.

## How to run (lab PC)
```bash
cd ~/digital_twin_v5
bash setup_linux_amd.sh                 # once
bash twin.sh --sim --fake-cameras       # simulation, nothing real moves
bash twin.sh --live                     # cameras + perception, simulated arm
bash twin.sh --calibrate                # only if something moved
bash twin.sh --real --live              # REAL ARM: typed YES, 30 mm/s
bash twin.sh --real --live --perception depth    # outline every object (depth) instead of WP3 blocks
bash twin.sh --cleanup                  # stop leftovers
```

## Safety rules for Claude Code (must follow)
- NEVER start anything with `--real` (or anything that moves the real arm) unless Hazem says in this session that
  a supervisor is present, the emergency stop is in reach and the workspace is clear. Simulation first, always.
- Never raise speed caps, loosen limits (table clearance, workspace box, tilt limit 50 deg), disable the watchdog,
  the motion gate or the F/T guards without Hazem explicitly asking for that exact change.
- Do not push to GitHub, delete calibration files (~/wp3_board_*, ~/twin_calibration, ros/wp3_table_tf.yaml) or
  recordings (~/twin_recordings) without asking.
- After any code change: run the offline tests (`cd ros && python3 test_integration.py && python3 test_offline.py
  && python3 test_twin_grasp.py && python3 test_wp3_offline.py && python3 -m pytest -q`) and a simulation run.

## History and current state (4 Dec 2026)
- Measured on the real arm (v5): command-to-motion latency 78 ms mean; twin-vs-controller model error 3.9 mm mean.
- 2 Dec lab: blocks jumped ~7 cm when the arm moved because the wrist camera was published fixed to the board.
  Fixed (wrist on link_eef); residual ~7 mm observed. v9 also fixed: calibration chosen by folder time; 10 Hz
  joint states; hold node dropping messages (one per loop pass); depth_objects image-time lookup crash
  (wrong Duration type -> wrist "NO POSITION"); Step A arm pose not recorded; GUI server single-threaded.
- Not yet run on the real arm since the merge: treat the next lab session as a test.
- Open: test_self_calib.py fails under OpenCV 5 (check on the lab PC's OpenCV 4.x before using --auto-calibrate);
  WP3 oblique depth bias +5 to +9 mm; whether this arm has an F/T sensor (motion works without one, only taring
  needs it); WP3 free-space retirement hazard in side_only mode (Shadi's ICD section 8).

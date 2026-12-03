# ENGR7001 Project 7: Digital Twin v6 + WP3 V4: architecture, calibration and lab handoff

Release date 2026-12-01. Twin base: `digital_twin_v5_wp3_v32.zip` (sha256 `88b864e8…2723c`). WP3 base: `4f34efd`
(`v3.2-candidate-2`, identical to the bundle head `refs/tags/v3.2-candidate-2`), branch `v4-gpu-twin-v6`.
Reference robot repo: `antroyster/xarm6_playground` @ `13933c082596` (14 Nov 2026); its `xarm_ros2-custom-home.patch` is
byte-identical to `ros/patches/xarm_ros2-custom-home.patch`.

Status words: **passed** (exercised here, result shown), **failed**, **unavailable** (cannot run here), **pending lab**
(needs the lab PC / arm / cameras / Radeon), **partial** (part of the claim exercised, the rest stated).

---------------------------------------------------------------------------------------------------------------------
## 0. Checklist (durable; update the "Next" column, not the history)

| Phase | Status | Evidence | Next open item |
|---|---|---|---|
| Inventory, snapshots, baselines | passed | `work/snapshots/20261201b/` (twin tree, WP3 diff + untracked tarball, sha256 list) | — |
| Single motion authority (gate) | passed (sim + offline) | `ros/motion_gate.py`, 21/21 pytest, live probe §9.2 | pending lab: same probe on the real driver with E-stop drill |
| Launcher `bash twin.sh` | passed (sim) | sim start → ready, `--cleanup` stopped all 8 processes (`SIGKILL` fallback) | pending lab: `--real`, `--live` with cameras |
| Joint states & F/T | partial | 143–150 Hz `/joint_states` in sim; `ros2_control_params` wired, F/T world rotation & auto-tare tested | pending lab: `--real` rate with `report_type:=dev` (≥ 60 Hz) & live F/T |
| Calibration (math, acceptance, epochs, rollback) | passed (synthetic) | §5, §9.3 (`calib8-adea65752e21` 180° table yaw fix) | pending lab: tag size/ID/mount, passive capture on the rig |
| Active calibration pose set | sim-validated only | 8 poses (`J6 ≈ 0`, 8/8 visible in `third.jpg` geometry) | **pending physical review** (clearances & exact camera pose on rig) |
| WP3 V4 stitched cloud / detections / boundaries | partial | Solo CPU replay 24.72 sets/s (p50 35.9 ms), vectorized mesh 15.8 ms; 103 WP3 tests pass | pending lab: ROCm on RX 7650 GRE (`_extract_view_torch`), live 15 Hz ingest |
| AMD acceleration | unavailable here | no `/dev/kfd`, no torch in WSL | pending lab: `select_gpu_backend('on')` + replay bench `--gpu on` |
| GUI layers 1–9, recorder | partial | live in sim, no console errors, all requests to localhost | pending: visible-window FPS on a capable browser; recorder with cameras |
| Packaging | passed | §10 | — |

Key open blocker for physical calibration: **tag edge length, dictionary/ID and mounting orientation are not measured**
(code defaults: 44.0 mm, AUTO dictionary sweep, CAD mount with a 0/90/180/270° hypothesis test).

---------------------------------------------------------------------------------------------------------------------
## 1. Key decisions (and why)

1. **One motion authority.** `ros/etee_hold.py` is the only node that sends arm or gripper goals inside the twin.
   Go Home, active-calibration poses and ghost-preview execution are `/twin/motion_request` messages decided by
   `ros/motion_gate.py` and executed through the same controller path, watchdog, 100 ms stall stop, 0.3 s command
   timeout and operator override as jogging. Before: `fiducial_self_calib.py` had its own `/move_action` client;
   `go_home.py` planned and executed itself; `execute_preview` ran a cached trajectory with YES required only at
   ≤ 0.03 m/s and no freshness/start check.
2. **Bench tools refuse to run beside the twin** (`authority_guard.py`): `pick_place_sim.py`, `teach_keyboard.py`,
   `sync_eval.py step`, `check_real_arm.py --fix` exit with REFUSED if `/twin/motion_authority` has a publisher.
3. **GUI is local and Origin-checked.** Server binds `127.0.0.1` by default; WebSocket upgrades from other origins get
   403; the browser can only publish an allow-list of twin topics; motion requests are rebuilt server-side
   (`source='gui'`, server time). rosbridge is no longer started by default (it publishes any topic and has no Origin
   check); `--rosbridge` + `?rosbridge=1` opt in with a warning.
4. **Calibration is passive by default; activation is atomic and validated.** Every solve writes a candidate; only a
   candidate passing the acceptance limits replaces `wp3_table_tf.yaml` (new epoch, old one archived). Drift is
   reported, never auto-applied.
5. **Active-calibration poses updated for true 180°-yawed `third` camera.** Per `third.jpg` / `wrist.jpg`, `jenga_table`
   is rotated 180° in yaw relative to `world`, putting `third` IN FRONT of the table (`world ≈ (+0.821, -0.077, +0.607)`
   looking back at the base). The previous `J6 = +2.0..+3.05 rad` set assumed `0°` yaw and had 0/8 poses visible in front of
   the real camera; it was replaced with 8 `J6 ≈ 0` poses (`calib8-adea65752e21`, §5.5), avoiding the 180° cable wrap.
6. **Calibration solver fixed + fast 0.5× sweep.** The v5/v6 CAD prior was ~40× stronger than the data and biased
   `T_world_cam3` by ~5.4 mm even with perfect data. Residuals are now whitened, corner samples use reprojection error
   (pixels), tag mounting is tested over 0/90/180/270°, unlocked 10-dictionary sweeps run at 0.5× resolution at 1 Hz with
   full-res `cornerSubPix`, and `fiducial_self_calib.py` decodes images lazily (`--use-tripod` opt-in).
7. **F/T world rotation, software tare & real-arm launch.** `xarm6_realmove_v6.launch.py` passes `ros2_control_params` to
   `MoveItConfigsBuilder`. `etee_hold.py` rotates F/T vectors from sensor frame (`+Z` down) into `world` (`+Z` up) for the
   GUI 3D arrow and applies a 20-sample stationary auto-tare (plus a `Zero F/T` GUI button on `/twin/envelope_cmd`).
   `demo_recorder.py` subscribes to `/xarm/uf_ftsensor_ext_states` (plus `ext_data`) and encodes JPEGs off the ROS spin thread.
8. **Detector honesty & zero-copy GPU/WebGL2 pipeline.** Learned detection stays `advisory_only` (`available: false`
   unless verified weights are installed). On ROCm, `_extract_view_torch` keeps back-projection, normals, capsule masking
   and voxel fusion on GPU until final output; CPU mesh extraction is vectorized via `np.unique`; `twin_gui_server.py`
   forwards `jenga_table` `WP3C` packets zero-copy (`--transform-cloud-world` opt-in) and pushes `/twin/gui_scene` +
   `/twin/gui_frustums` over `/ws/ros`; `scene3d.js` reuses pre-allocated 120k-pt `DynamicDrawUsage` VBOs with on-demand
   shadows; `app.js` pools detection pills via `translate3d`.
9. **`--gpu on` fails fast & sim matches 1300-series.** `--gpu on` verifies an on-device matmul + `index_add`; sim uses `model1300:=true`.

---------------------------------------------------------------------------------------------------------------------
## 2. Processes and data flow

```
 bash twin.sh [--sim|--real] [--live|--replay BAG] [--auto-calibrate] [--gpu auto|on|off]
   │  (each child in its own process group, recorded in ~/twin_logs/twin.pids; --cleanup stops only those)
   ├─ arm + MoveIt ─ sim: xarm6_moveit_fake (model1300) · real: ros/xarm6_realmove_v6.launch.py (+ joint_state_relay)
   ├─ etee_hold.py ............ MOTION AUTHORITY: jog (Etee/keyboard /etee/joy, WP5 /twin/cmd_vel), gripper,
   │                            gated requests (/twin/motion_request -> motion_gate) -> trajectory controller
   ├─ go_home.py (sim start) .. gate client (source=launcher, sim only)
   ├─ build_scene.py .......... table, 8 mm baseplate, fence walls, AC box, E-stop; announces /twin/scene_built
   ├─ WP3 launch_live.sh ...... (--live/--replay) perception only: tracks, markers, V4 cloud/detections/boundaries
   ├─ fiducial_self_calib.py .. passive capture + solve -> candidate -> validated active yaml; drift report
   ├─ start_perception.sh ..... wp3_table_tf.py (validated epochs only) + wp3_scene_bridge.py (+ mock blocks in sim)
   ├─ demo_recorder.py ........ idle until Record Demo
   └─ gui/twin_gui_server.py .. http :8000 + /ws/ros + binary :9091 (127.0.0.1 unless --bind)
```

### 2.1 Gate rules (`ros/motion_gate.py`)
A request is executed only if **all** hold: known schema/kind/source; unseen `request_id`; `stamp_wall` ≤ 2.0 s old and
≤ 0.5 s in the future; `approval == "YES"`; source ≠ `policy` (policy/VLA intent is advisory only in this release);
`launcher` may only home the **simulated** arm; not dry-run; no trajectory pending/executing; no fresh operator pad
direction and no fresh `/twin/cmd_vel`; joint states < 100 ms old. Kind-specific: `go_home` → measured `HOME_Q`;
`calib_pose` → requires `--allow-active-calibration`, `source=calibration`, the exact `CALIB_POSE_SET_ID`, valid index;
`execute_preview` → the current preview id, < 5 s old, arm within 0.02 rad of the preview start, single use.
Goal checks: 6 finite joints, not all-zero, inside xArm6 limits, closed-gripper fingertips ≥ 30 mm above the real table
and inside the fence. Plan checks: every waypoint (escape rule only for a start already outside the limits, sim only),
ends at the goal, no IK flip, retimed to the twin speed cap, first point = measured joints (≤ 0.02 rad gap).
Supervision: operator input pre-empts (`preempted`), 100 ms joint-state stall (`failed`), timeout = duration + 10 s.

The `source` field is a label, not authentication: anything on the DDS domain can publish. Protection comes from the
rules above, the server-side rebuilding of browser requests and keeping the GUI on localhost.

---------------------------------------------------------------------------------------------------------------------
## 3. Topic and stream contracts

| Topic | Type | Producer → consumer | Content / units / frame / validity |
|---|---|---|---|
| `/twin/motion_request` | String JSON `twin_motion_request_v1` | gate clients, GUI server → etee_hold | §2.1; `stamp_wall` unix s |
| `/twin/motion_result` | String JSON `twin_motion_result_v1` | etee_hold → clients, GUI, recorder | `status ∈ rejected/accepted/succeeded/failed/preempted`, `reason` |
| `/twin/motion_authority` | String JSON, transient-local | etee_hold → guards | node, pid, real, pose-set id, 1 Hz |
| `/twin/intent_preview` | String JSON `twin_intent_preview_v1` | etee_hold → GUI layer 9 | 1.5 s horizon, `kind ∈ idle/tip_line/trajectory`, `arm_q[16][6]` rad, `tip_path[16][3]` m in `world`; 10 Hz; display only |
| `/twin/state` | String JSON | etee_hold → GUI, recorder | fingertips m (`world`), yaw deg, moving, source, envelope, slots, F/T |
| `/twin/ft_wrench` | String JSON | etee_hold → GUI | 3-sample median N / Nm, `contact_state`, `frame_id`; from `/xarm/uf_ft_sensor_ext_data` (or `uf_ftsensor_ext_states`); `gravity_comp` {enabled, active, reason, mass_kg, delta_force_n, tilt_from_tare_deg} (`--ft-gravity-comp`, default off) |
| `/twin/table_calibration` | String JSON, transient-local | wp3_table_tf → bridge, GUI, recorder | `calibration_epoch` (0 = manual), method, quality |
| `/twin/calibration_status` | String JSON `twin_calibration_status_v1` | fiducial_self_calib → GUI | samples, rejects, fit/held-out mm, drift mm (report only), active epoch |
| `/twin/scene_built` | String | build_scene → etee_hold | re-apply finger/gripper ACM after a scene rebuild |
| `/twin/record_cmd`, `/twin/record_status` | String JSON | GUI ↔ recorder | `EPISODE_SCHEMA.md` |
| `/wp3_live/stitched_cloud_bin` | UInt8MultiArray, WP3C v2 | WP3 → GUI server (→ :9091, `/ws/pointcloud`) | §3.1 |
| `/wp3_live/gpu_detections` | String JSON `wp3_gpu_detections_v1` | WP3 → GUI | `jenga_table`, m/rad, `method`, `tier`, `provenance`, `learned`, `advisory_only: true` |
| `/wp3_live/object_boundaries` | String JSON | WP3 → GUI | footprints, OBBs, grasp axes, 5/15 mm shells; tiers `geometry_proven`, `ambiguous_cluster`, `gpu_detected` (advisory) |
| `/wp3_live/health` | String JSON | WP3 → bridge, GUI | `gpu_telemetry`: backend, fallback reason, stitch ms, frame age ms, seq, dropped, `calibration_epoch_tag`; also read by etee_hold for the degraded-perception 0.40x speed caution (`ros/wp3_health_caution.py`) |
| `/twin/held_object` | String JSON `twin_held_object_v1` (latched) | etee_hold → WP3 | held block id, `wp3_track_id`, fingertip keep-out box, release pose (`ros/held_object_feedback.py`) |

`wp3_scene_bridge.py` never inserts `gpu_only`/`gpu_detected` tracks into MoveIt and clears all poses when either the
WP3 calibration epoch or the twin table epoch changes (mixed calibration).

### 3.1 WP3C binary point cloud
v2 header `<4sBBHIffffffIIQiBBH` (60 B, little-endian): magic `WP3C`, version 2, mode (0 splats, 1 mesh), flags (bit0 =
frame is `world`), n points, bmin xyz, bmax xyz (f32 m), n triangles, **seq** (u32), **source stamp ns** (u64), **WP3
calibration epoch tag** (i32 CRC31 of WP3's epoch string, −1 unknown), dropped views (u8), active-view mask (u8: 1 wrist,
2 tripod, 4 third), reserved. Then 12 B/point: uint16 xyz quantised over [bmin, bmax] (13 µm over 0.84 m), RGB u8,
normal x/y int8 + sign of z in bit 7 of the last byte whose low 7 bits are confidence. Mesh frames append u32 triangle
indices. v1 (40 B) is still decoded. Bounds: ≤ 120 000 points (decimated) per frame, server drops frames > 4 MB, each
browser has a 1-slot latest-frame queue, ≤ 8 clients. The server re-expresses `jenga_table` frames in `world` from TF.
The GUI drops clouds whose epoch tag differs from the live node's and marks the pill STALE after 1.5 s.

---------------------------------------------------------------------------------------------------------------------
## 4. Launcher (`bash twin.sh`)

| Flags | Meaning |
|---|---|
| (none) / `--sim` | fake controllers, mock blocks, 50 mm/s; launcher homes through the gate |
| `--real` | real arm; ping, typed YES; no automatic homing; 30 mm/s; `etee_hold --real` |
| `--live` | WP3 live (`launch_live.sh --v4 on --gpu …`); needs a validated table yaml unless `--manual-table`/`--auto-calibrate` |
| `--replay BAG` | ISOLATED: private `ROS_DOMAIN_ID=97` (override `TWIN_REPLAY_DOMAIN_ID`), localhost discovery, sim arm only |
| `--auto-calibrate` | etee_hold accepts reviewed `calib_pose` requests; with `--real` also `--reviewed-poses <id>` matching `motion_gate.CALIB_POSE_SET_ID` |
| `--gpu auto\|on\|off` | WP3 V4 backend (only with `--live`/`--replay`) |
| `--wood`, `--no-mock`, `--speed`, `--rviz`, `--board-thickness-mm` | as named |
| `--bind ADDR --allow-origin HOST` | GUI on a trusted operator network (explicit) |
| `--rosbridge` | also start rosbridge (any-topic, no Origin check) |
| `--cleanup` | stop the processes this launcher recorded (PID + start-time checked) |

Rejected combinations: `--sim` with `--real`; `--replay` with `--real` or `--auto-calibrate`; `--manual-table` without
`--live`; bad `--gpu`; board thickness outside ±50 mm. Port conflicts on 8000/9091(/9090) name the owning process.
Logs: `~/twin_logs/<run>/` (`latest` symlink); `startup.log` records mode, domain, discovery, backend, degradations.
Legacy `--wp3` = `--live`. WP3 location: `WP3_DIR` or `<twin>/wp3_perception/versions/v3`, `../engr7001-perception/versions/v3`, `~/engr7001-perception/versions/v3`.

---------------------------------------------------------------------------------------------------------------------
## 5. Calibration

### 5.1 Conventions
`T_A_B` maps coordinates in frame B into frame A: `p_A = T_A_B · p_B`. `world` = robot base (`link_base`), z up;
`jenga_table` = centre of the 8×6 inner-corner, 20.0 mm checkerboard, +x along the 8-corner direction, +y up the
6-corner direction, z up. Bare table top `Z_FLOOR = −0.008 m` in `world` (8 mm baseplate). Board thickness is signed:
**+ = board top above the bare table**. If Stage A was run with `register_board.py --board-thickness-mm` (file has
`board_thickness_m`), `jenga_table` z = 0 is already the bare table; otherwise it is the board surface and the expected
table height is `Z_FLOOR + thickness`.

### 5.2 Stage A (WP3, fixed cameras)
`register_board.py` fits `T_table_optical` per camera from ≥ 7 frames of the board (held-out corner reprojection, depth
plane check); 26 Nov lab result for `third`: held-out 0.177 px RMS.

### 5.3 Stage B (gripper tag + encoders → world)
For each stable paired sample *i* (encoders interpolated at the image stamp; window 0.25 s, ≤ 0.002 rad p-p, ≤ 0.01
rad/s, ≤ 30 ms skew; aligned depth must be the same frame, ≤ 34 ms):

  `T_world_flange(q_i) · T_flange_tag  =  T_world_cam3 · T_cam3_tag_i`

Unknowns `T_world_cam3` (6) and `T_flange_tag` (6, weak CAD prior σ = 12 mm / 3.4°). Residual per corner sample: the
4 tag corners predicted from kinematics, `K·(T_world_cam3⁻¹·T_world_flange(q_i)·T_flange_tag·X_c)`, minus the detected
sub-pixel corners, /0.3 px. Pass 1 Huber (3σ); outliers by MAD + 3.5 mm cap; pass 2 L2 on inliers; the four in-plane
tag mount hypotheses are tried and the best kept. Then

  `T_world_table = T_world_cam3 · T_table_cam3⁻¹`  and  z residual = `t_z(T_world_table) − z_expected`.

Wrist camera: `T_flange_wrist = T_world_flange(q_i)⁻¹ · T_world_table · T_table_wrist_i` (robust mean over poses); at run
time the moving wrist pose is `T_world_flange(q(t_image)) · T_flange_wrist`.

### 5.4 Acceptance, epochs, rollback (`ros/calib_store.py`)
Candidate (`wp3_table_tf.candidate.yaml`) → active only if: ≥ 5 inliers; fit RMS ≤ 1.5 mm and ≤ 0.5° (corner model:
lateral mm = px·z/f); leave-one-out held-out RMS ≤ 2.5 mm; flange rotation spread ≥ 15°; |z residual| ≤ 4 mm;
`method ≠ manual`. Touch-off (`fit_table_tf.py`): RMS ≤ 3 mm, max ≤ 5 mm, same store (or `--cross-check-only`).
Activation writes via temp file + fsync + `os.replace`, increments `calibration_epoch`, archives the previous file in
`calib_history/`. `python3 ros/calib_store.py --rollback` restores the newest archive **as a new epoch** (epochs only
grow, so every consumer resets). `wp3_table_tf.py` broadcasts only `validated: true` files with an epoch, ignores
non-newer epochs, and publishes the epoch (0 = manual) on `/twin/table_calibration`.

### 5.5 Active calibration poses (8, `CALIB_POSE_SET_ID = calib8-adea65752e21`, status `sim_validated_not_physically_reviewed`)
Searched against the true 180°-yawed lab third camera (`ros/fixtures/third_cam_lab_20261126.json`, `world ≈ (+0.821, -0.077, +0.607)`):
tag in frame (`64–106 px`), facing ≤ 45°, fingertips ≥ 0.11 m above the table and inside the fence, **with `J6 ≈ 0` (`-0.59..+0.63 rad`, no 180° wrist cable wrap)**, ordered by nearest joint-space neighbour (`rot_spread = 105.6°`, `8-seed mean = 0.614 mm / 0.053°`).
Before any physical use: verify wrist-camera / F/T clearances and the actual camera pose on the rig, then pass `--reviewed-poses calib8-adea65752e21`.

---------------------------------------------------------------------------------------------------------------------
## 6. AMD / backend reporting
`wp3_live/rocm_venv_bridge.select_gpu_backend(mode)`: attaches the ROCm venv
(`/home/engr7001/wp3-lab-staging/gpu-check/.venv`) if torch is missing, then requires `torch.cuda.is_available()` and a
timed 2048² matmul ×5 + 200k index_add with verified results. Reported in `/wp3_live/health.gpu_telemetry.gpu`
(`active`, `fallback`, `reason`, `bench_ms`, `device`) and in the GUI badge. Stitcher (voxel fusion, robot masking),
geometry detector (occupancy grid) and boundaries use torch on the device when active, vectorised NumPy otherwise.
Stitching runs in a latest-frame-only worker thread (`AsyncStitchWorker`, drops counted) so the 15 Hz tick never waits.

---------------------------------------------------------------------------------------------------------------------
## 7. Lab runbook (Ubuntu 24.04, Jazzy, `ROS_DOMAIN_ID=67`, Fast DDS SHM)
1. `cd ~/digital_twin_v6_final && bash twin.sh --sim` — check `~/twin_logs/latest/startup.log`, GUI at :8000.
2. Offline tests: `cd ros && python3 test_wp3_offline.py && python3 test_offline.py && python3 test_twin_grasp.py &&
   python3 -m pytest -q test_self_calib.py test_v6_features.py test_v6_gate_calib.py`;
   WP3: `cd versions/v3 && python3 -m pytest -q && python3 scripts/verify_zero_moveit.py`.
3. GPU: `python3 -c "from wp3_live.rocm_venv_bridge import select_gpu_backend as s; print(s('on'))"` in `versions/v3`.
4. Cameras up (`scripts/start_camera.sh wrist|tripod|third`), Stage A `register_board.py … --pitch-mm 20 [--board-thickness-mm T]`.
5. `bash twin.sh --real --live --manual-table` (typed YES). Jog the arm with the gripper tag facing the third camera
   through ≥ 6 distinct stable poses; watch `calib` stats in the GUI; activation happens only if §5.4 passes.
6. Rollback: `python3 ros/calib_store.py --rollback` (twin hot-reloads the new epoch); status: `--status`.
7. Stop: Ctrl+C in the launcher terminal, or `bash twin.sh --cleanup`.
Real-arm Go Home: GUI **Go Home** or `python3 ros/go_home.py` (typed YES) while the twin runs; never via a bench tool.

---------------------------------------------------------------------------------------------------------------------
## 8. What was NOT done / not claimed
* No real robot, controller, lab PC, camera or Radeon was used. Nothing was pushed, uploaded or deployed.
* Learned detection/segmentation: no licensed custom weights were available; capability reported unavailable.
* Remote DreamZero/VLA client and video PiP: not implemented (disabled by default per brief); policy intent is rejected
  by the gate (`policy_intent_is_advisory_only`).
* WebXR/stereo: pre-existing buttons kept, untested.
* LeRobot export: schema documented, converter not written.

---------------------------------------------------------------------------------------------------------------------
## 9. Results

### 9.1 Regression tests (WSL Ubuntu 24.04, Jazzy, Python 3.12.3, numpy 1.26.4, OpenCV 4.6.0, CPU)
| Suite | Command | Base | v6 / V4 |
|---|---|---|---|
| WP3 V3.2 release zip | `cd versions/v3 && python3 -m pytest -q` | 98 passed, 2 xfailed | — |
| WP3 branch (final) | same | — | **103 passed, 2 xfailed** (+5 V4 tests), 0 regressions |
| WP3 zero-MoveIt audit | `python3 scripts/verify_zero_moveit.py` | PASS | **PASS** |
| twin `test_wp3_offline.py` | `python3 test_wp3_offline.py` | 38 PASS (v5) | **38 PASS** |
| twin `test_offline.py` | `python3 test_offline.py` | 9 PASS | **9 PASS** |
| twin `test_twin_grasp.py` | `python3 test_twin_grasp.py` | 14 PASS | **14 PASS** |
| twin v6 pytest | `python3 -m pytest -q test_self_calib.py test_v6_features.py test_v6_gate_calib.py` | (previous WIP) | **22 passed** |
| shell `bash -n`, JS `node --check` | | | all ok |

### 9.2 Integration in simulation (`bash twin.sh --sim`, fake controllers, private domain 93)
| Check | Result |
|---|---|
| launcher home via gate from unpatched all-zero start | succeeded (escape rule) |
| `/joint_states` rate | 143–150 Hz (sim broadcaster); `/twin/state` 5 Hz; `/twin/intent_preview` 9.6–9.8 Hz |
| no approval / 10 s stale / calib not enabled / policy / duplicate id | rejected with the matching reason |
| cmd_vel jog through the authority | arm moved 0.19–0.29 rad |
| gated go_home pre-empted by operator input | `preempted: operator_input` |
| gated go_home | succeeded, final error 0.0048 rad |
| ghost preview slot → execute_preview | succeeded; re-use rejected `preview_unknown_or_replaced`; legacy ghost-channel execute moved 0.000 rad |
| GUI | index/URDF/scene 200; Origin `https://evil.example` → 403; localhost → 101; listening 127.0.0.1 only |
| bench-tool guard | `pick_place_sim.py` REFUSED while the twin runs |
| recorder | episode written and read back OK (sim: no cameras/F/T → empty streams reported) |
| GUI in browser | all requests to `localhost:8000`, no console errors, layer 9 present; FPS **unverified** (pane hidden → throttled; render cost 4.4 ms/frame) |
| `--cleanup` | stopped exactly the 8 recorded processes |
| Bug found + fixed | ghost preview planned inside a ROS callback → `Executor is already spinning` killed the authority (pre-existing v6) |
| Bug found + fixed | fast gate answer lost before a new client's subscription matched → results now transient-local; two back-to-back `go_home.py` succeed |
| Late-joining browser | receives the latched table epoch, calibration status and live state on connect |
| Fresh ZIP extraction | patch reproduces the tree byte-for-byte; offline suites pass; sim start → ready → gated homes → cleanup with 0 leftovers (run twice) |

### 9.3 Calibration
| Test | Result |
|---|---|
| synthetic truth, 8 poses + 1 outlier, 0.3 mm/0.05° pose noise, lab camera geometry | `T_world_cam3` < 1.0 mm / < 0.5°, `T_world_table` < 1.0 mm / < 0.5°, fit RMS < 1.5 mm, held-out < 2.5 mm, outlier rejected — passed |
| rendered tag images (DICT_4X4_50, 1280×720, lab camera), corner reprojection model | camera and table < 1.0 mm / < 0.5° — passed |
| tag stuck on rotated 180° | hypothesis 180° selected, camera 0.20 mm / 0.02° — passed |
| pose-set design study (8 seeds) | 0.29 mm / 0.035° mean at 0.3 mm/0.05°; 0.71 mm / 0.12° mean (max 1.0 mm) at 0.5 mm/0.2° |
| old v5 pose set vs lab camera | 0/7 poses see the tag — failed (replaced) |
| old solver, noise-free | 5.4 mm bias — failed (fixed) |
| rejection: sparse, poorly conditioned, >50 % outliers, manual, failing held-out | refused; active epoch unchanged |
| epochs / rollback | 1 → 2 (archive) → rollback = epoch 3 restoring epoch 1 — passed |
| drift monitor | 4 mm camera bump reported (> 2 mm), active file unchanged — passed |
| recorded data | no bag has joint states → no recorded hand-eye pairing possible (**unavailable**) |
| physical accuracy | **pending lab** (independent ground truth, e.g. touch-off cross-check, needed) |

### 9.4 Replay and performance (`scripts/replay_v4_bench.py`, `three_cam_demo_bag`, 12 Nov extrinsics)
Bag audit: three_cam_demo_bag 24 s, RGB + aligned depth + camera_info for wrist (≈ 6.0 Hz pairs), tripod (≈ 6.0 Hz),
third (≈ 14.8 Hz), `/tf_static` only, **no joint states**. one_minute_take 62.7 s, same streams, no joint states.
three_cam_demo_bag_move: RGB only (unusable for clouds). `golden_bag_26nov_3cubes`: **not found** on this machine.

Registration consistency (board plane z in `jenga_table`, mid-bag frame): third −0.26 mm (p5/p95 −4.1/+3.4),
wrist −0.38 mm (−1.9/+1.7; arm parked at its calibration pose), **tripod +135 mm (61/380) → the 12 Nov tripod
extrinsics do not fit this bag**; tripod/third overlap NN p50 54 mm. Valid fused fixture: wrist + third.

CPU (Intel i7-1185G7, WSL2, 1 worker, stride 2, warm-up 5 sets), identical inputs:
| Views (sync window) | sets | recorded set rate | throughput | total p50 / p95 | stitch p50 / p95 | points | WP3C bytes |
|---|---|---|---|---|---|---|---|
| tripod + third (70 ms) | 129 | 6.0 Hz | 26.7 sets/s | 36.3 / 49.1 ms | 27.6 / 36.3 ms | 20 k | 241 kB |
| wrist + third (70 ms) | 140 | 5.9 Hz | 26.1 sets/s | 37.1 / 47.8 ms | 28.2 / 37.7 ms | 25 k | 299 kB |
| wrist + tripod + third (70 ms) | 0 | — | — | — | — | — | — |
| `wrist + tripod + third (100 ms)` (solo v6.1 CPU) | 120 | 6.04 Hz | **24.72 sets/s** | **35.9 / 60.3 ms** | **29.9 / 49.4 ms** | 15 k | 180 kB |
Vectorized 2.5D mesh build (`_build_surface_mesh`) on 30,000 points: `16,454` vertices / `8,516` triangles in **15.81 ms** on CPU.

Targets: 15 Hz camera ingest — **not shown** (recorded at ≈ 6 Hz for wrist/tripod); ≥ 10 Hz fused output — CPU
processing capacity ≥ 24 sets/s shown offline, live rate **pending lab**; ≥ 30 ROI inferences/s — geometry detector
3.1 ms p50 on CPU, learned inference **unavailable**; ≥ 30 FPS browser — **unverified** (hidden pane), 4.4 ms
render cost per frame. Native Radeon numbers: **pending lab** (`--gpu on` on the same bag:
`python3 scripts/replay_v4_bench.py <bag> --calib <json> --gpu on --roles wrist third`).

---------------------------------------------------------------------------------------------------------------------
## 10. Release contents
`digital_twin_v6_final/` + `digital_twin_v6_final.zip`, `twin_v5_to_v6.patch` (against `digital_twin_v5_wp3_v32.zip`,
applies with `patch -p1`), `wp3_v4_against_4f34efd.patch` and the local commit on `v4-gpu-twin-v6`, this document,
`EPISODE_SCHEMA.md`, `THIRD_PARTY_NOTICES.md` (asset versions + sha256). Excluded: credentials, caches, recordings,
calibration yaml/history, bags, model weights.

## 11. Remaining lab checks (in order)
1. Apply `ros/patches/xarm_ros2-custom-home.patch` where missing (the WSL test workspace still has the all-zero SRDF home).
2. `bash twin.sh --real` with the arm powered, E-stop drill: jog, release, GUI STOP, gated Go Home, operator pre-emption.
3. Measure `/joint_states` (relay) and `/xarm/joint_states` rates with `report_type:=dev` (≥ 60 Hz target) and verify `Zero F/T` + world-frame F/T arrow direction.
4. Measure tag edge length, dictionary/ID and mount; physically review the 8 `J6 ≈ 0` calibration poses (`calib8-adea65752e21`) before `--auto-calibrate`.
5. Passive calibration on the rig; compare with a touch-off cross-check (`fit_table_tf.py --cross-check-only`).
6. Re-register the tripod (12 Nov extrinsics inconsistent with the demo bag) and re-run Stage A for all three.
7. ROCm: `select_gpu_backend('on')`, replay bench `--gpu on`, then `twin.sh --live --gpu on` live rates.
8. Visible-window GUI FPS with the cloud streaming; record a demo with cameras and read it back.

---------------------------------------------------------------------------------------------------------------------
## 12. Digital Twin `v6.1` Hardening Addendum (Fixes `4a.1`, `4a.2`, `4a.3`)
- **4a.1 Idempotent Motion-Gate RPC (`ros/motion_gate.py`, `ros/etee_hold.py`, `ros/gate_client.py`):**
  - `MotionGate` hashes `{kind, source, approval, pose_set_id, pose_index, preview_id}` (`canonical_payload_digest`, ignoring `stamp_wall`) in an `OrderedDict` bounded to `seen_ids_max = 256`.
  - Exact replays return `duplicate_replay` and re-publish the cached `/twin/motion_result`; conflicting payloads on an existing `request_id` return `request_id_payload_conflict`.
  - Lifecycle statuses on `/twin/motion_result`: `received` (on gate pass, before MoveIt planning) → `accepted` (trajectory dispatched) → `completed` / `aborted` (timeout/stall/did-not-reach-goal) / `preempted` / `rejected`. `GateClient` suppresses 1.5 s retransmission once `received` or `accepted` is seen and defensively ignores any legacy `rejected: duplicate_request_id`.
- **4a.2 Hardware-Realistic 5-Check `Zero F/T` Guard (`ros/envelope_protection.py`, `ros/etee_hold.py`, `gui/`):**
  - Raw unguarded auto-tare is disabled (`FTSpikeFilter(auto_tare_samples=0)`). Startup (`auto_boot`, `force_initial=True`) and GUI `/twin/ft_tare` / `/twin/envelope_cmd` (`force_initial=False`) both require all 5 checks in `check_ft_tare_guard()`: (1) stationary & idle (`arm_moved_04s < 0.002 rad`, `last_input_age_s >= 0.5 s`), (2) fresh telemetry (`js_fresh`, `ft_age_s < 0.25 s`, `>= 15` samples over `0.4 s`), (3) contact-free & empty (`held_object is None`, `lowest_tool_z > table_top_z + 0.025`, `< 3.0 N` shift on re-tare), (4) settled wrench (`max_dev_n < 0.6 N`), and (5) sensor sanity (`raw_force_norm < 15.0 N`). Outcomes emit on `/twin/events` (`{"event": "ft_tare", "ok", "reason", "offset_n"}`) and untared state is surfaced in `/twin/ft_wrench`.
- **4a.3 Loopback-Default Hardened `etee_bridge.py` & Launcher Port Flags (`ros/etee_bridge.py`, `twin.sh`, `README.md`):**
  - `etee_bridge.py` binds `127.0.0.1:5005` by default; non-loopback `--bind` requires `--allow-ip` / `--etee-allow-ip`; peer IPs are checked at `accept()`; sockets use `SO_KEEPALIVE` + `TCP_NODELAY`; lines/buffers `> 1024 B` are dropped, axes clamped to `[-1.0, 1.0]`, and non-finite floats rejected.
  - `twin.sh` exposes `--gui-port`, `--pc-port`, `--etee-port`, `--rosbridge-port`, `--etee-bind`, and `--etee-allow-ip`.

---------------------------------------------------------------------------------------------------------------------
## 13. `v8.2-merged-v6.1` Unified Release Notes
- Integrates `v6.1` safety/calibration/offline server with Hazem `v8.1` teleop/UI/camera/depth features (`4b.1–4b.9`, `T1–T5`).
- `calib_wizard.py` Step B uses a bounded, F/T-guarded `/twin/touch_off_lease` (`TTL 3 s`, `90 s` cap, XY cylinder, `5 mm/s`, `2.5 N` F/T stop) instead of `--clearance-mm 0` restarts, and commits validated fits via `calib_store.py`.
- `depth_objects.py` enforces Trap `T2` wrist gating + `85 mm` FK robot capsules + vectorized `<8 ms` CPU heightmap + Trap `T4` `--hybrid` 60 mm `wp3_*` corroboration mask.

# Digital twin interface for other work packages (WP2, v4)

The twin's hold node (`ros/etee_hold.py`) is the only node that commands the arm. Other nodes (for example the WP5
command node) talk to it through these topics. All positions and velocities are in the `world` frame: origin at the
robot base, x forward, y left, z up, metres and m/s.

## Inputs

| Topic | Type | Meaning |
| --- | --- | --- |
| `/twin/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Fingertip linear velocity. Only `twist.linear` is used (no rotation; the tool stays pointing down). |
| `/twin/gripper_cmd` | `std_msgs/msg/String` | `"close"` or `"open"`. Closing on an object attaches it in the twin; opening drops it. |
| `/etee/joy` | `sensor_msgs/msg/Joy` | The operator (keyboard or Etee through `etee_bridge.py`). |

Rules for `/twin/cmd_vel`:
- Publish at 10 Hz or more. If no message arrives for **0.3 s**, the arm stops.
- Speed is capped at the `--speed` the hold node was started with (default 0.01 m/s). Speed is applied in 10 % steps.
- The direction is followed in a straight line until it changes by more than 25 degrees, the speed step changes,
  or a limit is reached.
- The node only starts after seeing **zero** velocity (and untouched pads) for 0.5 s. Send zeros first.
- **Operator override:** while the operator touches a pad or holds a key, `/twin/cmd_vel` is ignored.
- Workspace limits, the table fence, the 3.5 mm table clearance, collision checking (table, blocks, power box) and
  the watchdog all still apply. A refused move is reported in `/twin/state` (`last_refusal`).

## Output

| Topic | Type | Meaning |
| --- | --- | --- |
| `/twin/state` | `std_msgs/msg/String` (JSON, 5 Hz) | `fingertips_m` [x, y, z], `moving`, `source` (`operator`, `/twin/cmd_vel` or `none`), `direction`, `speed_m_s`, `held_object`, `armed`, `last_refusal` |
| `/twin/object_events` | `std_msgs/msg/String` (JSON) | `{"event": "grasped" or "released", "id": ..., "xyz": [...], "yaw": ...}` |
| `/twin/held_object` | `std_msgs/msg/String` (JSON `twin_held_object_v1`, latched, on grasp/release + 1 Hz heartbeat) | `event` (`grasped`/`released`/`heartbeat`), `held`, `id`, `wp3_track_id`, `dims_m`, `tip_xyz`, `keepout` {`centre`, `half_extents`}, `release_xyz`, `release_yaw_deg`. For WP3: skip DISPLACED/missing for the held track, ignore points in `keepout`, re-seed at `release_xyz`. Receiver helper: `ros/held_object_feedback.parse_held_object` |
| `/joint_states` | `sensor_msgs/msg/JointState` | Arm joint angles (real or simulated) |

## Try it (simulation)

```
bash start_sim.sh                              # window 1
python3 etee_hold.py --speed 0.01              # window 2, type YES
python3 cmd_vel_demo.py                        # window 3: a 15 mm square at 5 mm/s
ros2 topic echo /twin/state                    # window 4
```
Or by hand: `ros2 topic pub -r 20 /twin/cmd_vel geometry_msgs/msg/TwistStamped "{header: {frame_id: world}, twist: {linear: {x: 0.005}}}"` (Ctrl+C stops it, and the arm stops 0.3 s later).

## v6: gripper angle and single-joint motion (for WP5 too)

- `/twin/cmd_vel` **angular** part (rad/s, world frame: x forward, y left, z up) turns the gripper **about the
  fingertip**, which stays where it is. One axis at a time: `angular.z` = twist (+ = anticlockwise seen from above),
  `angular.y` = tilt forward (−) / back (+), `angular.x` = tilt left (+) / right (−). Tilt is limited to 50° from
  straight down. Linear commands win over angular ones. Speed fraction = |ω| / `ang_cap_rad_s` (in `/twin/state`).
- `header.frame_id = "level"` (any twist values) turns the gripper back to straight down, keeping its twist.
- `/twin/joint_jog` (`std_msgs/Float32MultiArray`): `[joint 1..6, rad/s signed]`, same 0.3 s timeout. Every state
  on the way is collision-checked and kept inside the fingertip workspace before the arm moves. Send `[j, 0]` to stop.
- `/twin/state` adds `special` (what is turning, e.g. "twist gripper left"), `tilt_deg` and `ang_cap_rad_s`.

## v8.2 Merged Topics & HTTP/WebSocket Endpoints
- **Motion Gate (`etee_hold.py` single authority):**
  - `/twin/motion_request` (`std_msgs/String` JSON): `{"schema": "twin_motion_request_v1", "request_id": "...", "kind": "go_home"|"calib_pose"|"execute_preview", "source": "gui"|"operator_cli"|"launcher"|"calibration", "stamp_wall": ..., "approval": "YES"}`
  - `/twin/motion_result` (`std_msgs/String` JSON, `TRANSIENT_LOCAL`): `received` → `accepted` → `completed` / `aborted` / `preempted` / `rejected` (idempotent on identical `request_id` retries).
  - `/twin/motion_authority` (`std_msgs/String` JSON, `TRANSIENT_LOCAL`): authority heartbeat + `calib_pose_set`.
  - `/twin/home` (`std_msgs/String`): `"stop"` only (emergency cancel); `"go"` is ignored (must use `/twin/motion_request`).
- **F/T, Envelope, Touch-Off Lease & Events:**
  - `/twin/ft_wrench` (`std_msgs/String`), `/twin/ft_tare` (`std_msgs/String`), `/twin/envelope_cmd` (`std_msgs/String`), `/twin/events` (`std_msgs/String`: `ft_tare`, `CALIB_CLEARANCE_RESTORED`).
  - `/twin/touch_off_lease` (`std_msgs/String` JSON): `{"action": "acquire"|"heartbeat"|"release", "lease_id": "...", "source": "calibration", "approval": "YES", "stamp_wall": ...}`.
- **Perception, Preview & Recorders:**
  - `/twin/intent_preview`, `/twin/ghost_cmd`, `/twin/ghost_trajectory`, `/twin/target_slots`, `/twin/table_calibration`, `/twin/record_cmd`, `/twin/record_status`.
- **GUI Server (`127.0.0.1:8000` + `:9091`, Origin/Host checked):**
  - `/ws/ros` (default allow-listed ROS bridge), `/ws/pointcloud` (`WP3C` v1/v2 binary stream), `/cameras.json`, `/stream/<cam>.mjpg`, `/overlay/<cam>.json`, `/health.json`, `/record/start|stop`, `/recordings.json`, `/recordings/<file>`.

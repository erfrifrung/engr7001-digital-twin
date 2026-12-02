# Demo episode schema `twin_episode_v1`

Written by `ros/demo_recorder.py` (GUI **● Record demo**, or `/twin/record_cmd {"cmd":"start","task":"..."}` /
`{"cmd":"stop"}`). Recording is **opt-in** and **local** (`~/twin_recordings/`); nothing is uploaded.

```
episode_<YYYYmmdd_HHMMSS_mmm>/
  meta.json                       schema, task, start/stop wall time, calibration_epoch_start/end, streams, cameras,
                                  counts, dropped, complete (false until a clean stop; stays false after a crash)
  streams/joint_states.jsonl      {t_ns, name[], position[], velocity[]}           measured (driver / sim)
  streams/gripper.jsonl           {t_ns, drive_joint, open}                         measured
  streams/ft_wrench.jsonl         {t_ns, frame_id, force[3] N, torque[3] Nm}        measured, raw
  streams/operator_intent.jsonl   {t_ns, source: etee_joy|twin_cmd_vel|motion_request, ...}   REQUESTED
  streams/accepted_command.jsonl  {t_ns, kind: twin_state|motion_result, ...}       ACCEPTED / EXECUTED
  streams/calibration.jsonl       {t_ns, calibration_epoch, method}
  images/<wrist|tripod|third>/<t_ns>.jpg   + index.jsonl {t_ns, file, w, h}         RGB, JPEG q85, <= 15 Hz/camera
```

* `t_ns` is the source header stamp when the message has one (camera, joint states, F/T), else ROS receive time.
* **Intent vs accepted are separate on purpose.** `operator_intent` is what the operator / WP5 / GUI asked for;
  `accepted_command` is what the motion authority accepted and executed (`/twin/state` while moving, gate results).
  A LeRobot `action` should be taken from `accepted_command` (or joint targets derived from it), never from intent.
* Missing streams are empty files (reported as `rows: 0`); overflow of the bounded write queue is counted per stream in
  `meta.json.dropped`; images are decimated to 15 Hz (decimation is not counted as a drop).
* `python3 ros/demo_recorder.py --check <episode>` reads an episode back: schema, completeness, per-stream rows,
  non-monotonic stamps, torn last lines from an interrupted write, missing image files.

## LeRobot export (not implemented here)
Map `images/*` to `observation.images.<cam>` (resample to a common clock, e.g. the third camera), `joint_states`
(+ `gripper`) to `observation.state`, `accepted_command` to `action`, `task` to the episode task string. Tested in this
release: write + readback of the local format only; no LeRobot conversion was run.

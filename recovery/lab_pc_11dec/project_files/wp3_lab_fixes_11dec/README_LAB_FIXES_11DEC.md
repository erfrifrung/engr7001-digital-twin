# WP3 lab fixes, 11 Dec: what changed and how to check it in the lab

Branch `claude/project-thread-ooodcy` (c6962bc) on engr7001-perception. It is one commit on top of the speed-up levers (`claude/project-thread-xe065y`, bd1e7c9).
No arm motion code was touched. `ros/etee_hold.py` and the twin were not changed.

## Files
- `wp3_lab_fixes_11dec.patch`: this commit only. Apply it on top of the speed-up levers branch.
- `wp3_speedup_plus_lab_fixes_11dec.patch`: speed-up levers plus these fixes (3 commits). `git am` it on `claude/lab-10dec-v3.3` (9fa5f16).

Both were checked with `git apply --check` on those bases.

```bash
cd ~/engr7001-perception-tierc
git fetch origin claude/project-thread-ooodcy && git checkout claude/project-thread-ooodcy
#   or: git am wp3_speedup_plus_lab_fixes_11dec.patch   (on claude/lab-10dec-v3.3)
cd versions/v3 && bash cpp/build_cpp_core.sh
cd ros2_ws && colcon build --packages-select wp3_cpp_ingest wp3_live_perception && source install/setup.bash
```
The C++ ingest changed, so rebuild it with colcon. ROS 2 can't be installed in the cloud, so the node was only syntax-checked there against stub headers.

## Bugs fixed
| # | Bug (lab symptom) | Fix | Default |
|---|---|---|---|
| 1 | You relaunch while the old `wp3_cpp_ingest` is still exiting. The old process keeps writing into the new shared-memory segment, and when it exits it sets `ready=2`. The live node then shows `shm_producer_offline` and publishes no poses, even though the new ingest is running. | An ingest stops writing once a newer one owns the segment, and only marks the segment shut down if it still owns it. At start-up it warns if another ingest is alive. | always on (SHM layout unchanged) |
| 2 | The tripod is missing at start-up and nothing says why. | `/wp3_live/ingest_health` now reports `missing`, frame ages, rx counters, `dropped_oversize`, `bad_encoding`, pid and generation. `/wp3_live/health` → `tier_c.cpp_ingest.views` shows each camera's `ready` / `reason`. There is a new tool, `tools/check_ingest.py`, that needs no ROS. | diagnostic only |
| 3 | Any Python exception in the pose tick (a bad frame, a camera changing resolution, a restart race) ended `executor.spin()` and killed the live node. | That tick is skipped and logged, and `gpu_telemetry.tick_errors` counts it. After 50 failures in a row it re-raises and the node stops as before. | on. `WP3_TICK_GUARD=0` gives the old behaviour; `WP3_TICK_GUARD_MAX=N` changes the limit |
| 4 | The same crash could happen in the layered cloud node's render timer. | The same guard, reported as `render_error` on `/wp3_live/layered_cloud_metrics`. It still stops after 200 in a row. | on (same flag) |
| 5 | When the ingest restarted, the SHM wake-up thread could read a closed mmap and die. Poses then only came on the slow timer. | The old mapping is kept until close, and the watcher catches errors. | always |
| 6 | The flaky `test_temporal_skip_refresh_invalidation_and_warm_start` | Its per-frame wall-clock asserts are replaced by deterministic cache-hit checks. The min-time check is still there. It ran 40 times under 8x CPU load with no failures. | test only |

Also removed: some unreachable code in `_select_pair` that referred to an undefined variable.

Tests in the cloud: 187 passed, 8 skipped, 2 xfailed, both with default flags and with `WP3_CPP_POLICY=1 WP3_CPP_CLOUD=1 WP3_CALIB_CHECK_MODE=background`. That includes 8 new tests in `tests/test_ingest_health_11dec.py`, which use a C++ producer built from the real SHM header.

## Lab checklist (about 15 min, before any perception data)
1. **Build.** Run `python3 -c "from wp3_live.cpp_bridge import get_cpp_core as g; print(g().ABI_VERSION)"`. It should print 2. Then run `colcon build` (see above).
2. **Offline tests (2 min).** Run `python3 -m pytest -q tests/test_ingest_health_11dec.py tests/test_speedup_levers_11dec.py tests/test_optimisations.py`. Everything should pass.
3. **The two ROS 2 suites that were never run (new levers).** Run `python3 -m pytest -q tests/test_stitch_decoupled.py tests/test_v4_gpu_and_stitcher.py` with ROS sourced. If anything fails, send me the output.
4. **Start-up.** Launch as usual with `--cpp-ingest on`. Then run `python3 tools/check_ingest.py --wait 20`. You should see 3 × READY and exit code 0. If the tripod shows MISSING, the reason tells you what to do:
   - `no_frames_received`: the camera node isn't up, or the namespace or USB is wrong. Restart the tripod camera.
   - `stream_stalled`: it was running and then dropped. Restart that camera.
   - `frames_dropped_oversize`: the profile is above 1280x720.
5. **Relaunch test (bug 1).** Start the stack, then start it again *without* `pkill`. The new ingest logs "Another wp3_cpp_ingest (pid …) is still running" and the old one logs "superseded". `/wp3_live/health` keeps publishing poses. Afterwards, `pkill -f wp3_cpp_ingest_node` and relaunch cleanly.
6. **Camera dropout (bug 2).** Unplug the tripod USB for 5 s while things are running. `check_ingest.py --watch` should show `tripod MISSING (stream_stalled)`, and `/wp3_live/health` → `tier_c.cpp_ingest.views.side.reason` should match. Replug it and restart the tripod camera node. It should come back to READY with no node restart.
7. **Ingest kill (bug 5).** Run `pkill -9 -f wp3_cpp_ingest_node` and relaunch only the ingest. The live node should resume poses within about 1 s, `generation_changes` in the health block should go up by 1, and the log should show no Python traceback.
8. **Tick guard (bug 3).** Over a 60 s run, `gpu_telemetry.tick_errors` should be absent (no errors). If it appears, send me `last`. It means a real error that used to kill the node.
9. **Calibration-check spikes.** Run with `WP3_CALIB_CHECK_MODE=background` and look at `stage_timings_ms.total_ms` over 60 s. There should be no 10–30 ms spikes, and `camera_health.*.calibration` should still update.

Rollback: check out bd1e7c9, or set `WP3_TICK_GUARD=0` to get only the old crash behaviour back.

## Not fixed (still open)
- Audit: `fit_cuboid_top` snaps yaw up to about 8° toward the row axis, and `envelope_protection` gives full speed inside a block. Both are strict xfails. Changing either the day before a lab session was judged too risky.
- The live twin `~/digital_twin_v5` was not reachable (the lab PC was offline), so I didn't review it. The twin repo's offline tests all pass.

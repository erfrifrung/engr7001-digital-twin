# Lab 8 Dec: morning runbook (twin v5 + WP3)

Your run command does not change:

    pkill -f realsense2_camera_node; cd ~/digital_twin_v5 && sg render -c "bash twin.sh --real --live --perception hybrid --pc-detail high"

For the 45 mm wooden cubes, add `--wp3-profile wood` inside the quotes.

## 1. Apply (2 min, arm not running)

Download `lab_8dec.zip` from the Drive folder `ENGR7001` and unzip it in `~/Downloads` (`cd ~/Downloads && unzip lab_8dec.zip`), then:

    cd ~/Downloads/lab_8dec
    bash apply_8dec.sh --check     # changes nothing; stops if your files differ from what I patched
    bash apply_8dec.sh             # backs up the 7 originals to ~/backup_8dec_<time>/ and applies

It expects `~/digital_twin_v5` and `~/engr7001-perception`. If yours are elsewhere, set `TWIN_DIR=...` or `WP3_REPO=...` in front of the command.
If `--check` fails, nothing has been changed. Run as you did on 4 Dec and tell me which file failed.

## 2. Check before you run the arm (5 min, no arm)

    cd ~/digital_twin_v5/ros && python3 test_depth_phantoms.py
    #   expect 10 PASS; it also replays your ~/depth_capture_*.npz files if they are there
    source /opt/ros/jazzy/setup.bash
    cd ~/engr7001-perception/versions/v3 && python3 -m pytest -q tests/test_stitch_process.py tests/test_stitch_decoupled.py tests/test_v32_node_calibration.py
    #   the last 2 files need real ROS, so I could not run them in the cloud: this is their first run

## 3. Run and look for

- `~/twin_logs/latest/startup.log` has a line `stitch: stitcher runs in its own process (... backend ...)`.
  If it says `could not start`, WP3 has fallen back to the 4 Dec in-process stitcher by itself. It still works.
- GUI, Twin status: new **Objects** row, e.g. `3 (2 WP3, 1 depth)`. Hover it for the names. With the cubes WP3 sees,
  the depth count should be 0 or small. On 4 Dec it showed 22 boxes.
- The WP3 badge (top bar) says `WP3 quiet N s` and dims if WP3 stops sending health.
- `rocm-smi`: the stitcher process adds one GPU context (a few hundred MB of VRAM).

## 4. Fallback, fastest first

| Problem | Do this |
|---|---|
| Point cloud missing or odd | put `WP3_STITCH_PROCESS=0` in front of `bash twin.sh` inside the quotes (same as 4 Dec) |
| Wood profile misses or doubles cubes | leave out `--wp3-profile wood` (Jenga profile, as on 4 Dec) |
| Twin boxes jump or vanish wrongly | `bash revert_8dec.sh ~/backup_8dec_<time>` and restart (undoes all of it) |

`revert_8dec.sh` puts back every original and removes the 3 new WP3 files. I checked apply then revert on a copy of the lab
layout, and the result matched the originals byte for byte.

## What changed

**WP3 (`wp3_8dec.patch`, on lab-pose-age-fix 1b029d3 + your 4 Dec edits)**
- `wp3_live/stitch_process.py` (new): the 3D cloud stitcher runs in its own process, so it no longer fights the block solver
  for Python's lock. On 4 Dec the stitch took 28 ms on its own but 224-265 ms live. Same output: the test checks the points
  match the in-process result exactly. If the process dies, it falls back to the in-process stitcher without stopping.
  `WP3_STITCH_PROCESS=0` switches it off. Bench here on CPU (4 cores): the solver loop got 1.8x more CPU time and
  the cloud rate rose 14%. Expect more on the lab GPU; compare `stitcher_ms` in wp3_live.log with 4 Dec.
- `config/wooden_cubes_live.json` (new): a 45 mm cube block model. Every WP3 safety check stays on (self-filter, FK for
  the moving wrist, unique-square evidence, temporal skip). The old `--wood` config turns those off. Synthetic cubes:
  Jenga profile 0 of 12 placed (all abstained), 24-42 ms; wood profile 9 of 12, 18-25 ms. The touching pair is still
  abstained on purpose. This is still a fixed-size model, not the shape-agnostic path.
- `live_node.py`: uses the new worker; telemetry gains `stitch_worker` and `stitch_ipc_ms`.

**Twin v5 (`twin_v5_8dec.patch`)**
- `ros/depth_objects.py`:
  - **Ghost fix.** A cube moved more than 30 mm used to spawn a new box while the old one lingered about 3 s, giving 4 boxes for 2 cubes.
    Now the same id follows it, but only when its old spot is visibly empty. A hidden object is never pulled away.
  - **Hybrid.** A twin box sitting under a WP3 block now retires within 6 updates instead of being held for ever.
  - **Ghost cap.** A box that is seen but never detected again goes after 8 updates.
  - **Arm mask.** 26 ms → 5 ms with identical output. The whole depth update at 3×1280×720 goes from 44 to 25 ms.
- `ros/test_depth_phantoms.py`: 3 new tests (slide, no pulling of hidden objects, hybrid retire). All 3 fail on the old code.
- `twin.sh`: `--wp3-profile jenga|wood` (default jenga = 4 Dec behaviour). It also logs the stitcher mode to startup.log.
- GUI (same look):
  - The Objects row.
  - Repeated events fold into one line (`STOP pressed ×3`), and repeated toasts no longer stack.
  - The WP3 badge goes stale when WP3 goes quiet.
  - `?` lists the keyboard shortcuts.
  - Checked in headless Chromium with no script errors.

Not tested in the cloud: the real cameras, the real arm, the ROCm GPU, and test_integration.py (it needs the lab's own
wrist_mount_tf.py).

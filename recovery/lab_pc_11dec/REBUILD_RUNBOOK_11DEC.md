# Rebuild the lab PC from backups (written 11 Dec 2026)

Target: fresh Ubuntu 24.04 + ROS 2 Jazzy on the lab PC (Ryzen 5 5600, RX 7650 GRE, user `engr7001`, 192.168.1.215; xArm 6 at 192.168.1.214),
back to the state of the 10-11 Dec lab sessions. Read LOST_AND_RECOVERABLE_11DEC.md first.
Safety rules are unchanged (CLAUDE.md): nothing touches the real arm until Hazem is present; simulation first; no limit changes.
Times are rough, for an install with a fast network.

## 0. OS and accounts (~45 min, needs sudo)
1. Ubuntu 24.04 LTS, user `engr7001` (keep this name: several defaults hard-code /home/engr7001, e.g. `WP3_ROCM_VENV`).
2. Wired NIC for the arm: static 192.168.1.215/24, no gateway (arm 192.168.1.214).
3. `sudo apt install -y git build-essential python3-pip python3-venv python3-pytest python3-colcon-common-extensions python3-pybind11 pybind11-dev rclone`
4. `git config --global user.name "..."; git config --global user.email "..."` (the old PC had none), then `gh auth login` or a PAT.
5. Claude desktop app + Remote Control, and `rclone config` for Drive (remote name `shadi:` was used before).

## 1. ROS 2 Jazzy + RealSense (~30 min)
1. ROS 2 Jazzy desktop from the official apt repo; `sudo apt install -y ros-jazzy-moveit ros-jazzy-realsense2-camera ros-jazzy-realsense2-description python3-rosdep`.
   The lab ran realsense2_camera 4.59.
2. librealsense udev rules (from the librealsense repo `config/99-realsense-libusb.rules` into /etc/udev/rules.d, then `sudo udevadm control --reload-rules && sudo udevadm trigger`).
3. Plug the 3 cameras (wrist D435i, tripod D435, third D435). They shared USB bus 4 before and dropped frames at 848x480@30 and 1280x720@30;
   spread them over two controllers if you can. Check: `rs-enumerate-devices -s`.

## 2. xArm workspace ~/xarm_ws (~30 min)
1. `mkdir -p ~/xarm_ws/src && cd ~/xarm_ws/src && git clone -b jazzy --recursive https://github.com/xArm-Developer/xarm_ros2.git`
2. `cd ~/xarm_ws && rosdep install --from-paths src --ignore-src -r -y && colcon build && source install/setup.bash`
3. After step 4 below (twin clone): `cd ~/digital_twin_v5/ros && python3 add_extension.py && python3 add_camera.py`, then
   `cd ~/xarm_ws && colcon build --packages-select xarm_description xarm_moveit_config`.
4. Optional, ask Hazem first: `ros/patches/xarm_ros2-custom-home.patch` (the SRDF home warning).

## 3. AMD ROCm + torch venv (~40 min, reboot)
1. Install ROCm with AMD's `amdgpu-install` for Ubuntu 24.04 (use the current version on AMD's site; RX 7650 GRE = gfx1102).
2. `sudo usermod -aG render,video engr7001` and log out/in (or keep using `sg render -c "..."`).
3. `python3 -m venv ~/wp3-lab-staging/gpu-check/.venv` and install the ROCm build of torch from pytorch.org into it, plus `ultralytics`.
   Check: `~/wp3-lab-staging/gpu-check/.venv/bin/python -c "import torch;print(torch.cuda.is_available(), torch.version.hip)"`.
4. YOLOE weights are not backed up (only the manifest). After WP3 is cloned: `python3 ~/engr7001-perception/versions/v3/scripts/prepare_yoloe_rocm.py`.

## 4. Clone the code (~5 min)
Keep the old paths so every saved command still works (twin.sh finds WP3 at `../engr7001-perception/versions/v3`).
```bash
cd ~
git clone -b feat/wp3-tier-c-cpp-30hz https://github.com/erfrifrung/engr7001-digital-twin.git digital_twin_v5
git clone -b claude/project-thread-m6p397 https://github.com/erfrifrung/engr7001-perception.git engr7001-perception
```
- Twin `feat/wp3-tier-c-cpp-30hz` (dd33aa9) = 4 Dec v9.4 + 8 Dec v9.5 twin (ghost fix, permanence, levelling, GUI) + `--tier-c`. It is a git repo now (the old one was not).
- WP3 `claude/project-thread-m6p397` (c6962bc, draft PR #15) = Tier-C C++ + 10 Dec pairing fix + layered cloud v3 + 11 Dec speed-up levers + lab robustness fixes.
  To run exactly what ran in the lab on 10 Dec instead: `git checkout v3.3-tierc-10dec`.
  WP3_ASYNC_TICK (11 Dec overnight, was lab-PC only) is restored on branch `claude/project-thread-rbpp9b` (= 9fa5f16 + tick_profile + async tick).
  It does not apply cleanly on top of c6962bc, so treat it as a separate line until someone merges the two.

## 5. Build (~10 min)
```bash
source /opt/ros/jazzy/setup.bash && source ~/xarm_ws/install/setup.bash
cd ~/digital_twin_v5 && WP3_BRANCH=claude/project-thread-m6p397 bash setup_linux_amd.sh   # default WP3_BRANCH is the old v4-gpu-twin-v6
cd ~/engr7001-perception/versions/v3 && bash scripts/build_tier_c.sh                       # = cpp/build_cpp_core.sh (ABI 2) + colcon wp3_cpp_ingest/wp3_live_perception
```
Rebuild `cpp/build_cpp_core.sh` after every WP3 pull.

**Etee hold (arm motion code):** GitHub's `ros/etee_hold.py` is the reviewed 4 Dec RC version. The live 4 Dec 18:04 version with the Etee right-hand
mirror is saved untouched in `drive_only/live_twin_4dec_snapshot/etee_hold.py` (here and on Drive). Do not swap it in without Hazem; the mirror was never
verified on hardware (one SteamVR base station). Etee readers: recreate `~/etee-env` venv with the etee-Python-API.

## 6. Tests, no hardware (~10 min)
```bash
cd ~/digital_twin_v5/ros && python3 test_integration.py && python3 test_offline.py && python3 test_twin_grasp.py \
  && python3 test_wp3_offline.py && python3 test_depth_phantoms.py && python3 -m pytest -q test_self_calib.py test_v6_features.py \
     test_v6_gate_calib.py test_merged_v8_v6.py test_wrist_mount.py test_recalibrate.py test_wp3_twin_combined_contract.py
cd ~/engr7001-perception/versions/v3 && ROS_DOMAIN_ID=69 python3 -m pytest -q -p no:launch_testing -p no:launch_ros tests/
python3 tools/check_ingest.py   # after a live start: exit 0 = all three cameras ready
cd ~/digital_twin_v5 && bash twin.sh --sim --fake-cameras   # GUI http://localhost:8000
```
`test_depth_phantoms.py` replays `~/depth_capture_*.npz`; those captures are lost, so it runs only its synthetic cases until new captures exist.

## 7. Calibrations to redo (all lost or stale)
| Calibration | Status | Fastest route | Time |
|---|---|---|---|
| Step A: cameras -> checkerboard (`~/wp3_board_<time>/current_board_tf.json`) | 10 Dec result lost; 4 Dec copy stale (tripod moved 19 mm, third 9 mm) | `bash twin.sh --sim --live --calibrate` (or the GUI Recalibrate button): board flat on the table, all 3 cameras see it; WP3 `register_board.py` writes the new folder; twin picks the newest automatically. Target: reprojection < 0.3 px, cameras agree < 1 mm (10 Dec: 0.16-0.22 px, 0.5 mm). | 15 min |
| Step B: board -> robot touch-off (`ros/wp3_table_tf.yaml`) | Lost (4 Dec copy in drive_only/calibration_4dec_STALE for comparison: jenga_table 0.2930,-0.0076,+0.0173 m, yaw -177.94 deg) | Needs the real arm + Hazem: 4 fingertip touch-offs, `fit_table_tf.py`. Accept RMS < 3 mm, max < 5 mm. Sim/bench without the arm: `--manual-table` (GUI shows MANUAL TABLE). | 15 min |
| Wrist hand-eye (`wrist_mount_tf.py`, Step A joint positions) | Comes out of Step A; 2 Dec references in drive_only/calibration_2dec_wrist | Done by Step A with the arm parked at the calibration pose; check the wrist cloud lines up with the tripod/third clouds (11 Dec flagged 27 mm disagreement, but that was a simulated wrist pose). | 0 extra |
| URDF extension + wrist camera (`add_extension.py`, `add_camera.py`) | Code on GitHub | Step 2.3 | 5 min |
| Camera settings (848x480@30, manual exposure 8500 us on tripod, laser 360 mW) | In WP3 config/launch on GitHub; laser read-back needs checking | No calibration, just confirm with `ros2 param get` | 5 min |

## 8. First live run (Hazem/Shadi, E-stop in reach, typed YES)
```bash
pkill -f realsense2_camera_node; cd ~/digital_twin_v5 && sg render -c "bash twin.sh --real --live --perception hybrid --pc-detail high --tier-c"
# wooden cubes: add --wp3-profile wood
```
The GUI panel must show `torch_rocm`, not `cpu_numpy (fallback)`.

## 9. Back up as you go (so this never happens again)
- Commit and push from the lab PC (set git identity first). Calibrations are not in git (`.gitignore`): after each Step A/B run
  `rclone copy ~/wp3_board_<time> shadi:ENGR7001/calibration_live/ && rclone copy ~/digital_twin_v5/ros/wp3_table_tf.yaml shadi:ENGR7001/calibration_live/`.
- Push recordings (bags, video) to Drive the same day, before campaigns.

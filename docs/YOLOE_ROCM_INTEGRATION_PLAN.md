# ENGR7001 Project 7 — ROCm `YOLOE-26s-seg` Advisory Semantic Layer: Architecture, Reusable Prompt & Full-Stack Improvement Plan

## 1. Executive Summary & Architectural Fit

Our shared-autonomy manipulation stack separates **geometric collision truth** from **learned semantic awareness**:

1. **Authoritative 3D Geometry Floor (Never Overridden by Learned Models):**
   - **WP3 V4 (`engr7001-perception` `v4-gpu-twin-v6`)** fuses calibrated 3-camera RGB-D (`wrist` D435i, `tripod` D435, `third` D435) for millimeter 6-DOF block poses (`merged_corroborated` / `whole_partition_mv`) and `WP3C` v2 binary point clouds.
   - **`ros/depth_objects.py`** segments arbitrary unmodeled tabletop props in ~9-17 ms on CPU (`--perception depth` or `--perception hybrid`).
2. **Advisory ROCm Semantic Layer (`YOLOE-26s-seg` on PyTorch ROCm, NOT OpenVINO):**
   - Intel OpenVINO's GPU plugin is Intel-only; on the **AMD Radeon RX 7650 GRE (`gfx1102`)** we run `yoloe-26s-seg` natively via **PyTorch ROCm** (`/home/engr7001/wp3-lab-staging/gpu-check/.venv` attached by `rocm_venv_bridge.py`).
   - Fixed text prompts (`["jenga block", "wooden block", "human hand", "robot gripper", "calibration checkerboard", "tool", "box"]`) or 1-2 lab visual-prompt crops (`YOLOEVPSegPredictor`) are **pre-encoded once at startup** (`set_classes` + `get_text_pe` / `vpe`), eliminating CLIP text-encoder cost on live frames.
   - Runs asynchronously inside `AsyncDetectorWorker` (~5-6.6 Hz on `tripod` + `third`) so the 15 Hz perception loop and 50 Hz `etee_hold.py` control loop never block.

```mermaid
flowchart LR
    subgraph Cams["3x RealSense RGB-D"]
        C1["tripod D435"]
        C2["third D435"]
        C3["wrist D435i"]
    end

    subgraph WP3["WP3 V4 (Zero-MoveIt Perception)"]
        S["MultiViewEnvironmentStitcher (ROCm/CPU)"]
        T["Corroborated Seam Solver & Tracker"]
        Y["YOLOESemanticEngine (ROCm yoloe-26s-seg)"]
        G["GPUObjectDetector (3D OBB + 2D Mask Fusion)"]
    end

    subgraph Twin["Digital Twin v8.3 (Control, Safety & GUI)"]
        B["wp3_scene_bridge.py -> MoveIt"]
        D["depth_objects.py (--hybrid + gripper-leak filter)"]
        H["etee_hold.py + evaluate_semantic_caution (0.35x hand cap)"]
        R["demo_recorder.py (semantic_caution events)"]
        UI["WebGL GUI (scene3d.js + app.js + twin_media.py)"]
    end

    C1 & C2 & C3 --> T --> B
    C1 & C2 & C3 --> S --> G
    C1 & C2 --> Y --> G
    G -->|"/wp3_live/gpu_detections"| H & D & R & UI
    S -->|"/wp3_live/stitched_cloud_bin"| UI
```

---

## 2. What Was Wired Across Both Repositories

| Layer / File | Implemented Capability | Safety Invariant |
|---|---|---|
| `wp3_live/gpu_object_detector.py` | `YOLOESemanticEngine` (ROCm HIP / CPU), startup `get_text_pe` + `YOLOEVPSegPredictor` caching, 3D-point-to-2D-mask multi-view voting, direct `"human hand"` depth back-projection (`workspace_intrusion`) | Never deletes a 3D cluster; preserves `geometry_class` alongside `semantic_class`; enforces SHA256 `<weights>.manifest.json` |
| `scripts/prepare_yoloe_rocm.py` | Downloads/verifies `yoloe-26s-seg.pt` into `~/wp3_models/`, benchmarks ROCm HIP latency, writes `.manifest.json` | Keeps `.pt` weights out of Git while guaranteeing hash + licence provenance |
| `launch_live.sh`, `wp3_live.launch.py`, `live_node.py` | `--semantic-weights PATH\|auto`, `--visual-prompts PATH`, `--semantic-prompts CSV`, health telemetry reporting | `verify_zero_moveit.py` stays 100% PASS (zero MoveIt/xArm imports in WP3) |
| `ros/envelope_protection.py` & `ros/etee_hold.py` | `evaluate_semantic_caution()` caps jog speed to `<= 35%` (`0.35x`) when a fresh (`<= 0.6 s`) `human_hand` is detected (`--no-hand-slowdown` opt-out) | Never accelerates; auto-expires to `1.0x` after `0.6 s` if perception stalls |
| `ros/depth_objects.py` | `is_semantic_gripper_leak()` suppresses phantom `obj_*` boxes overlapping high-confidence (`>= 0.70`) `robot_gripper` self-reflections | Never suppresses `human_hand`, `tool`, `box`, `wooden_cube`, or `jenga_block` |
| `gui/scene3d.js`, `gui/app.js`, `ros/demo_recorder.py` | `[+YOLOE]` GPU badge, projected semantic tags, throttled `"Human hand in workspace"` warning toast, episode recording of hand-intrusion transitions | Zero CDN dependencies; preserves `twin_episode_v1` stream schema |

---

## 3. Linux AMD Lab PC Runbook (Ubuntu 24.04 · Ryzen 5 5600 · Radeon RX 7650 GRE)

```bash
# 1. Pull latest on both sibling repositories
cd ~/engr7001-digital-twin && git pull
cd ../engr7001-perception && git fetch origin v4-gpu-twin-v6 && git checkout v4-gpu-twin-v6 && git pull

# 2. Rebuild WP3 ROS 2 overlay once so launch parameter additions take effect
source /opt/ros/jazzy/setup.bash
(cd ~/engr7001-perception/versions/v3/ros2_ws && colcon build --symlink-install)

# 3. Install Ultralytics into your existing ROCm PyTorch venv & prepare verified weights + manifest
/home/engr7001/wp3-lab-staging/gpu-check/.venv/bin/pip install -U ultralytics
python3 ~/engr7001-perception/versions/v3/scripts/prepare_yoloe_rocm.py --model yoloe-26s-seg.pt --out-dir ~/wp3_models

# 4. Launch simulated arm + live RealSense cameras + ROCm WP3 V4 + YOLOE semantic layer
cd ~/engr7001-digital-twin
bash twin.sh --live --gpu auto --semantic-weights auto

# Optional: Hybrid mode (WP3 Jenga blocks + depth_objects unknown props + YOLOE labels)
bash twin.sh --live --hybrid --gpu auto --semantic-weights auto
```

### Optional Visual Prompting (`--visual-prompts`) for Custom Lab Blocks
If text prompts ever confuse 3D-printed PLA Jenga blocks vs. 45 mm wooden cubes under lab lighting, save 1-2 reference snapshots (`printed_ref.jpg`, `wood_ref.jpg`) and create `~/wp3_models/lab_visual_prompts.json`:
```json
{
  "prompts": [
    {"name": "jenga block", "image": "printed_ref.jpg", "bboxes": [[280, 210, 390, 265]]},
    {"name": "wooden block", "image": "wood_ref.jpg", "bboxes": [[300, 220, 365, 285]]}
  ]
}
```
Then launch with:
```bash
bash twin.sh --live --gpu auto --semantic-weights auto --visual-prompts ~/wp3_models/lab_visual_prompts.json
```
`YOLOESemanticEngine` extracts visual embeddings once at startup via `YOLOEVPSegPredictor` and merges them with pre-encoded text embeddings for the remaining classes (`human hand`, `tool`, `robot gripper`, `calibration checkerboard`, `box`).

---

## 4. Full-Stack Improvement Roadmap (Ranked Next-Stage Enhancements)

Based on the complete architecture of `engr7001-perception` + `engr7001-digital-twin`, here are the highest-leverage improvements beyond what is already wired today:

1. **Distance-Graduated Human-Hand Envelope (`envelope_protection.py`) — *High Impact, Low Risk*:**
   - Today `evaluate_semantic_caution` applies a flat `0.35x` speed cap whenever `human_hand` enters the workspace. Next step: transform `hand_xyz_m` (`jenga_table` -> `world`) and compute 3D Euclidean clearance `d_hand = ||p_tcp - p_hand||`, smoothly ramping speed from `1.0x` at `35 cm` down to `0.15x` at `12 cm` and triggering a soft zero-velocity hold (`0.0x`) below `10 cm`.
2. **Semantic Grasp-Assist & Target-Slot Gating (`target_slots.py` + `etee_hold.py`) — *High Shared-Autonomy Value*:**
   - Gate auto-grasp attachment and alignment cues so they only snap to objects semantically corroborated as `jenga_block` or `wooden_cube`, refusing grasp-assist on `tool`, `checkerboard`, or `human_hand`.
3. **2D Mask Contour Overlay in MJPEG Camera Tiles (`gui/twin_media.py`) — *Medium Impact, Great Demo Visuals*:**
   - Publish lightweight 16-vertex polygon contours per `SemanticMaskObs` in `/wp3_live/gpu_detections` and render translucent class-colored mask outlines directly inside `/overlay/<cam>.json` alongside the 3D wireframe boxes.
4. **ONNX + AMD MIGraphX FP16 Export Option (`rocm_venv_bridge.py`) — *Performance Optimization*:**
   - Once your prompt set is frozen, export the prompt-baked `yoloe-26s-seg` graph to `.onnx` and execute via `MIGraphXExecutionProvider` on ROCm for ~2x lower latency (~2.5-4 ms) and lower VRAM footprint alongside `MultiViewEnvironmentStitcher`.
5. **Calibration-Board Left-On-Table Pre-Flight Warning (`calib_wizard.py` / `gui/app.js`) — *Operational Polish*:**
   - When `checkerboard` is detected with high confidence while `mode=real` teleop is armed (outside `--calibrate`), surface a subtle HUD reminder (`Calibration board detected on table — remove before stacking`).

---

## 5. Reusable Master Engineering Prompt (For Future Extensions / Tuning)

Copy-paste this prompt whenever extending or tuning the semantic shared-autonomy layer on the Lab PC:

```markdown
You are extending the ENGR7001 Project 7 dual-repository stack:
- Perception repo (`engr7001-perception`, branch `v4-gpu-twin-v6`): display-only 3-camera RGB-D perception + ROCm `MultiViewEnvironmentStitcher` + `GPUObjectDetector` (`YOLOESemanticEngine`). MUST keep `python3 versions/v3/scripts/verify_zero_moveit.py` at 0 violations.
- Digital Twin repo (`engr7001-digital-twin`, branch `main`): MoveIt 2 / xArm6 single motion authority (`etee_hold.py` + `MotionGate`), `EnvelopeConfig` + `evaluate_semantic_caution`, `depth_objects.py`, and offline-vendored Three.js GUI.

Non-Negotiable Rules:
1. Target hardware is Ubuntu 24.04 + ROS 2 Jazzy + AMD Ryzen 5 5600 + Radeon RX 7650 GRE (`gfx1102`, PyTorch ROCm in `/home/engr7001/wp3-lab-staging/gpu-check/.venv`). Never introduce Intel-only OpenVINO GPU plugins or CUDA-only C++ extensions; always provide deterministic CPU fallback.
2. Keep 3D geometry (`merged_corroborated` + `depth_objects.py`) authoritative for MoveIt collision boxes and 6-DOF block poses. Learned `yoloe-26s-seg` outputs on `/wp3_live/gpu_detections` are strictly advisory: they may enrich `unknown_obstacle` labels, suppress verified `robot_gripper` self-reflection leaks, and tighten `evaluate_semantic_caution` speed caps on `human_hand`, but must NEVER delete a physical obstacle or auto-accelerate the arm.
3. Pre-encode text (`get_text_pe` + `set_classes`) or visual (`YOLOEVPSegPredictor`) prompts once at initialization; never run CLIP text encoding per frame, and keep inference inside `AsyncDetectorWorker` off the 15 Hz critical path.
4. Keep `.pt`/`.onnx` weights out of Git (`~/wp3_models/` with SHA256 `<weights>.manifest.json`). Verify all changes with `verify_zero_moveit.py`, `versions/v3` `pytest -q`, `ros/test_offline.py`, `ros/test_twin_grasp.py`, `ros/test_wp3_offline.py`, and `ros/test_merged_v8_v6.py` before pushing.
```

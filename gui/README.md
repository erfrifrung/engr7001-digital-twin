# Digital twin GUI (v8.2 merged)

A local-first browser app for the xArm6 digital twin: live 3D URDF robot, offline Three.js r160 scene, Keyboard (`Move` / `Angle` / `Joint`) & Etee controller modes, MJPEG cameras with projected 3D block wireframes, Jenga grasp alignment aid, gripper's-eye PiP, WebXR room, 60 s health graphs, GPU 3-camera `WP3C` environment splats/mesh, Airbus envelope ring, 3D F/T arrow, and dual recorders.

## Start
```bash
bash twin.sh              # simulation with 3 mock blocks, built-in Origin-checked /ws/ros
bash twin.sh --sim --fake-cameras
bash twin.sh --real       # real xArm6 (asks YES), 30 mm/s
```
All JavaScript, CSS, and font assets are vendored locally in `gui/vendor/` (zero internet / CDN dependency).

## Architecture & Security
- **Local-only default:** `twin_gui_server.py` binds to `127.0.0.1:8000` (plus `:9091` for binary `WP3C` point clouds) and validates `Origin` and `Host` headers across all HTTP, WebSocket, and MJPEG routes (`403 Forbidden` on cross-site origins).
- **`/ws/ros` default bridge:** Built into `twin_gui_server.py` with a strict topic allow-list and bounded `linear` + `angular` velocity checks. `rosbridge_server` (`:9090`) is opt-in only (`--rosbridge` + `?rosbridge=1`).
- **Motion authority:** `Home` (`H`) sends a gated `/twin/motion_request` (`kind=go_home`) decided by `etee_hold.py`'s `MotionGate`; `/twin/home` `'stop'` acts strictly as an immediate cancel.
- **Dual Recorders (Trap T5b):** Topbar `Rec` / `Replay` uses `twin_media.py` for instant JSONL+CSV browser replay (`~/twin_recordings/`); the Layers drawer `WP6 Episode` button drives `demo_recorder.py` (`/twin/record_cmd`) for synchronized multi-modal dataset capture.

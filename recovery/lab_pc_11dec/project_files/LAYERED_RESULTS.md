# Layered cloud patch (ChatGPT/Codex, against 429a704): lab run Thu 10 Dec 2026 22:20-22:35 GMT

Patch: WP3_Layered_Cloud_Tier_C_AMD.patch (SHA-256 b3dbe6c0...). `git apply --check` was clean in ~/engr7001-perception-layered
(detached 429a704). Built (build_tier_c.sh OK); tests/test_layered_cloud.py: 3 passed, 2 skipped.
Setup: 3x RealSense 848x480@30 sync on, twin running with a SIMULATED arm (the wrist transform came from the simulator), GUI + Firefox open.
Pose node: layered checkout, --tier-c --advisory-mode off (its own stitcher off). Cloud node: wp3_layered_cloud gpu_mode:=rocm
(torch_rocm, stride 3, ROI 3 mm, context 8 mm).

60 s, tools/pc_measure.py (raw: layered/LAY1.json):
| | clouds/s | gap p50/p95 | age p50/p95 | points | poses Hz, latency p50/p95 |
|---|---|---|---|---|---|
| ROS /wp3_live/stitched_cloud_bin | 33.6 | 28/49 ms | 82/102 ms | 19.4k | 18.5 Hz, 114/139 ms |
| GUI websocket :9091 | 33.3 | 28/57 ms | 97/125 ms | 19.4k | |
Previous best (C++ in-node stitcher, stride 3): 9.5 Hz, p95 gap 111 ms, age 225 ms, 55k points, poses 12.2 Hz 137/175 ms.

Metrics topic, 30 s: stitch 14 ms p50 / 24 ms p95; handoff age 66/89 ms; oldest frame age 92/111 ms.
BUT the views used were third+wrist 93%, third only 6%, wrist only 1%, and the TRIPOD WAS NEVER INCLUDED (0 three-view clouds);
background (context) points were always 0, because the context needs both fixed views. With view_skew_ms 70 / max_input_age_ms 150 it was still no tripod,
so this is not a timing-window issue. A likely cause is that the tripod's camera model or TF fails in _read_view (it returns None silently);
not diagnosed yet. So the 33 Hz / 49 ms comes from 2-view clouds of ~19k points: not like for like.
p95 gap target 33.3 ms: not met (49 ms ROS, 57 ms at the websocket). Firefox accept time: not measured.
Live config restored afterwards (main WP3 720p15, the twin's cloud settings).

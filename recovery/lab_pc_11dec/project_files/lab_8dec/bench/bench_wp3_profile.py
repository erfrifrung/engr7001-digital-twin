"""WP3 merged_corroborated on synthetic 45 mm wooden-cube scenes: printed-Jenga profile vs wooden_cubes_live profile."""
import sys, time, statistics as st
V3 = sys.argv[1]; sys.path[:0] = [V3, V3 + '/scripts']
import numpy as np
from wp3_live.config import load_runtime_config
from wp3_live.geometry_cache import CameraModelCache
from wp3_live.policies import run_perception_epoch, ViewInput
from wp3_live.dwell_gate import DwellStatus
from run_printed_jenga_suite import make_synthetic_cameras, render_synthetic_scene

def cube(cx, cy, yaw=0.0, z0=0.0, h=0.038):
    return dict(cx=cx, cy=cy, z0=z0, z1=z0 + h, L=0.045, W=0.045, yaw_rad=yaw, color=(176, 132, 88))
SCENES = {
    'single': [cube(0.0, 0.0)],
    'separated': [cube(-0.06, 0.0), cube(0.06, 0.03)],
    'row_2cm': [cube(-0.065, 0), cube(0.0, 0), cube(0.065, 0)],
    'touching': [cube(-0.0226, 0), cube(0.0226, 0)],
    'rot45': [cube(-0.04, -0.03, 0.785), cube(0.05, 0.04, 0.785)],
    'stack2': [cube(0.0, 0.0), cube(0.0, 0.0, z0=0.038)],
}
cache = CameraModelCache(); cam_w, Tw, cam_s, Ts = make_synthetic_cameras(cache)
dwell = DwellStatus(True, True, True, True, 0.0, 0.1, 0.2, 80.0, "ok")
for prof in sys.argv[2:]:
    cfg = load_runtime_config(f'{V3}/ros2_ws/src/wp3_live_perception/config/{prof}.json')
    cfg.require_fk_for_moving_wrist = False; cfg.enable_temporal_skip = False
    print(f'--- {prof}')
    for name, blocks in SCENES.items():
        rgb_w, d_w, rgb_s, d_s = render_synthetic_scene(cam_w, Tw, cam_s, Ts, blocks)
        ms, res = [], None
        for k in range(5):
            vi_w = ViewInput("wrist", cam_w, rgb_w, d_w, Tw, (k + 1) * 10**9, (k + 1) * 10**9)
            vi_s = ViewInput("tripod", cam_s, rgb_s, d_s, Ts, (k + 1) * 10**9, (k + 1) * 10**9)
            t0 = time.perf_counter()
            res = run_perception_epoch(wrist=vi_w, side=vi_s, config=cfg, policy='merged_corroborated', dwell=dwell, epoch_id=k + 1)
            ms.append((time.perf_counter() - t0) * 1000)
        poses = [(round(p.xy_m[0]*1000), round(p.xy_m[1]*1000)) for p in res.poses] if hasattr(res.poses[0] if res.poses else None, 'xy_m') else len(res.poses)
        print(f'{name:10s} true={len(blocks)} poses={len(res.poses)} ambiguous={len(res.ambiguous_clusters)} '
              f'median {st.median(ms):6.1f} ms  proposals {res.stage_timings_ms.get("proposals_and_rgb_ms")}  {poses}')

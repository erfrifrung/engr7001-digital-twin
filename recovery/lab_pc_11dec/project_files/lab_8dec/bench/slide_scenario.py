"""Hand-slide scenario (like take 41_hand_slide): a 45 mm cube slides 35 mm every 6 updates; another stays put."""
import math, sys, time
import numpy as np
sys.path.insert(0, '.')
import depth_objects as do
import sim_depth_scene as sim

def clouds_for(cubes, seed):
    sim.rng = np.random.default_rng(seed)
    sim.boxes = [(f'c{i}', np.array([x, y, 0.019]), sim.Rz(0.0), np.array([0.045, 0.045, 0.038])) for i, (x, y) in enumerate(cubes)]
    sim.spheres = []
    out = {}
    for name in ('tripod', 'third', 'wrist'):
        eye, tgt, up = sim.CAMS[name]
        dep, R, t = sim.render(eye, tgt, up)
        out[name] = (do.depth_to_points(dep, sim.K) @ R.T + t).astype(np.float32)
    return out

def run(steps=8, per=6, step_m=0.035, verbose=True):
    region = (0.15, 0.75, -0.30, 0.30)
    pl = do.DepthPipeline(region, z_floor=0.0, board_mode='off', log=lambda m: None)
    counts, ms = [], []
    t = 0.0
    for s in range(steps):
        cubes = [(0.33 + s * step_m, -0.06), (0.45, 0.12)]
        for k in range(per):
            cl = clouds_for(cubes, seed=100 * s + k)
            t0 = time.perf_counter()
            res = pl.update(cl, t, arm_still=True)
            ms.append((time.perf_counter() - t0) * 1000)
            t += 0.25
            shown, gone = res
            counts.append(len(shown))
    if verbose:
        print('objects shown per update:', counts)
        print('final:', {k: (round(o['cx'], 3), round(o['cy'], 3)) for k, o in shown.items()})
        print(f'update ms median {np.median(ms):.1f}')
    return counts, shown, ms

if __name__ == '__main__':
    run()

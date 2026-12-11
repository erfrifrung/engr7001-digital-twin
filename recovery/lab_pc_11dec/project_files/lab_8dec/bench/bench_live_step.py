"""Times the twin depth finder's per-update work at lab frame size (3 cameras, 1280x720 uint16, 7 arm capsules)."""
import sys, time, math
import numpy as np, cv2
sys.path.insert(0, '.')
import depth_objects as do
import sim_depth_scene as sim

sim.rng = np.random.default_rng(1)
sim.boxes = [(f'c{i}', np.array([x, y, 0.019]), sim.Rz(0.3 * i), np.array([0.045, 0.045, 0.038]))
             for i, (x, y) in enumerate([(0.35, -0.1), (0.45, 0.1), (0.55, 0.0), (0.40, 0.05)])]
frames = []
for name in ('tripod', 'third', 'wrist'):
    eye, tgt, up = sim.CAMS[name]
    dep, R, t = sim.render(eye, tgt, up)
    h0, w0 = dep.shape
    big = cv2.resize(np.nan_to_num(dep, nan=0.0), (1280, 720), interpolation=cv2.INTER_NEAREST)
    s = 1280 / w0
    K = list(np.array(sim.K).ravel()); K[0] *= s; K[2] *= s; K[4] *= 720 / h0; K[5] *= 720 / h0
    raw = (big * 1000).astype(np.uint16).tobytes()
    frames.append((name, raw, K, R, t))
caps = [((0.0, 0.0, 0.1 * i), (0.05, 0.0, 0.1 * i + 0.1), 0.06) for i in range(7)]
region = (0.15, 0.75, -0.30, 0.30)
pl = do.DepthPipeline(region, z_floor=0.0, board_mode='off', log=lambda m: None)
lazy = 'scale' in do.frame_to_world.__code__.co_varnames
T = {'decode': [], 'to_world': [], 'masks': [], 'update': []}
for it in range(40):
    t0 = time.perf_counter()
    ds = []
    for name, raw, K, R, t in frames:
        a = np.frombuffer(raw, np.uint16).reshape(720, 1280)
        ds.append(a if lazy else a.astype(np.float32) * 0.001)
    t1 = time.perf_counter()
    Ps = []
    for (name, raw, K, R, t), d in zip(frames, ds):
        kw = dict(scale=0.001) if lazy else {}
        Ps.append(do.frame_to_world(d, K, R, t, region, stride=3, z_min=-0.1, z_max=0.4, **kw))
    t2 = time.perf_counter()
    clouds = {}
    for (name, *_), P in zip(frames, Ps):
        clouds[name] = P[~do.near_segments(P, caps)]
    t3 = time.perf_counter()
    pl.update(clouds, it * 0.25, arm_still=True)
    t4 = time.perf_counter()
    if it >= 5:
        for k, a, b in (('decode', t0, t1), ('to_world', t1, t2), ('masks', t2, t3), ('update', t3, t4)):
            T[k].append((b - a) * 1000)
tot = sum(np.median(v) for v in T.values())
print(' '.join(f'{k} {np.median(v):.1f}' for k, v in T.items()), f'| total {tot:.1f} ms', '| points', sum(len(P) for P in Ps))

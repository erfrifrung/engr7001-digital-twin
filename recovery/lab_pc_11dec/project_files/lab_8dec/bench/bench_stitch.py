"""Stitcher in-thread vs child-process under a GIL-heavy 'perception tick' (synthetic 3 x 1280x720 cameras)."""
import os, sys, time, threading, argparse
import numpy as np
V3 = sys.argv[1]; sys.path.insert(0, V3)
from wp3_live.gpu_env_stitcher import MultiViewEnvironmentStitcher, AsyncStitchWorker, encode_wp3c_binary
from wp3_live.stitch_process import make_stitch_worker

H, W = 720, 1280
K = np.array([[918.0, 0, 640], [0, 918.0, 360], [0, 0, 1]])
v, u = np.mgrid[0:H, 0:W].astype(np.float32)
rays = np.dstack(((u - 640) / 918.0, (v - 360) / 918.0, np.ones_like(u))).astype(np.float32)

def look_at(pos):
    pos = np.asarray(pos, float); fwd = -pos / np.linalg.norm(pos)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); down = np.cross(fwd, right)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = right, down, fwd, pos; return T

cams = {'wrist': look_at([0.01, 0.0, 0.45]), 'tripod': look_at([-0.38, -0.38, 0.37]), 'third': look_at([0.4, -0.3, 0.4])}
cubes = [(-0.05, 0.0), (0.0, 0.0), (0.06, 0.04), (-0.08, 0.08)]
def render(T):
    R, t = T[:3, :3], T[:3, 3]; rw = rays @ R.T
    s = -t[2] / rw[..., 2]; hit = t + rw * s[..., None]
    z = s.copy()
    for cx, cy in cubes:                      # 45 mm cubes, top at 38 mm (approximate: top face only)
        st = (0.038 - t[2]) / rw[..., 2]; ht = t + rw * st[..., None]
        m = (np.abs(ht[..., 0] - cx) < 0.0225) & (np.abs(ht[..., 1] - cy) < 0.0225) & (st > 0)
        z = np.where(m & (st < z), st, z)
    rng = np.random.default_rng(1)
    d = (z * 1000 + rng.normal(0, 1.5, z.shape)).clip(0, 65535).astype(np.uint16)
    rgb = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
    return {'depth_raw': d, 'rgb_img': rgb, 'rays_f32': rays, 'depth_scale_m': 0.001, 'T_table_cam': T}
views = {k: render(T) for k, T in cams.items()}

def gil_tick(stop, counter):
    """Pure-Python heavy loop + small numpy calls, like the block solver's hypothesis search."""
    a = np.random.rand(2000, 3)
    while not stop.is_set():
        acc = 0.0
        for i in range(20000):
            acc += i * 0.5
        _ = a @ a.T[:, :50]
        counter[0] += 1

def run(kind, seconds, ticks):
    st = MultiViewEnvironmentStitcher(use_gpu=False, stride=int(os.environ.get('S', '1')))
    w = AsyncStitchWorker(st) if kind == 'thread' else make_stitch_worker(st, log=lambda m: print('  [proc]', m))
    if kind != 'thread':
        time.sleep(4)                           # child start-up (imports)
    stop = threading.Event(); cnt = [0]
    th = [threading.Thread(target=gil_tick, args=(stop, cnt)) for _ in range(ticks)]
    [t.start() for t in th]
    lat, n, t0, seq = [], 0, time.time(), 0
    while time.time() - t0 < seconds:
        seq += 1
        w.submit(views, seq=seq, stamp_ns=time.time_ns(), calib_epoch=1, q6=None, frame_id='jenga_table', mode='splats')
        time.sleep(0.1)                         # 10 Hz stitch timer
        r = w.poll()
        if r is not None:
            n += 1; lat.append(r[0].latency_ms); npts = len(r[0].pts_xyz); pkt = len(r[1])
    stop.set(); [t.join() for t in th]; w.stop()
    dt = time.time() - t0
    print(f'{kind:7s} ticks={ticks}: clouds/s={n/dt:5.2f}  stitch latency median={np.median(lat):6.1f} ms  '
          f'tick loops/s={cnt[0]/dt:6.1f}  points={npts} pkt={pkt/1e6:.2f} MB')

if __name__ == '__main__':
    for kind in sys.argv[2].split(','):
        for ticks in (0, 2):
            run(kind, float(os.environ.get('SECS', '8')), ticks)

#!/usr/bin/env python3
"""Reproducible Monte Carlo benchmark suite for the ENGR7001 final report (digital twin v8.x).

Three ablations, each run against the *current* code in ros/ (nothing is copied or re-implemented, so the
suite can simply be re-run after envelope / depth / calibration changes are merged):

  calib      Fiducial hand-eye self-calibration (self_calib_core.solve_hand_eye_se3):
             corner pixel noise  vs  T_world_cam error, table-point error and calib_store acceptance;
             plus number-of-poses ablation at a fixed noise.
  occlusion  Multi-camera depth fusion (depth_objects.fast_frames_to_height_map + find_objects):
             1 / 2 / 3 camera subsets vs a floating "hand" occluder, ray-cast synthetic depth with
             distance-dependent noise and dropouts.
  envelope   Airbus-style envelope protection (envelope_protection.evaluate_envelope):
             deterministic braking curves + Monte Carlo stopping distance with/without the envelope under
             sensing latency, position noise and finite deceleration.

Outputs (default docs/report_benchmarks/):
  csv/*.csv         per-trial raw data and per-condition summaries
  fig/*.png, *.svg  report-ready figures
  REPORT_BENCHMARKS.md  Markdown tables + figure links + run metadata (seed, commit, versions, runtime)

ROS 2 is NOT needed: rclpy / *_msgs / tf2_ros are stubbed before the ros/ modules are imported.

Usage:
  python3 scripts/generate_report_benchmarks.py                 # all suites, 1,000 trials each
  python3 scripts/generate_report_benchmarks.py --quick         # 60 trials, smoke test (~1 min)
  python3 scripts/generate_report_benchmarks.py --suites envelope --trials 5000 --jobs 8
"""
from __future__ import annotations

import argparse
import csv
import importlib.abc
import importlib.machinery
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import sys
import time
import types
from concurrent.futures import ProcessPoolExecutor

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ROS_DIR = ROOT / 'ros'

# ----------------------------------------------------------------------------------------------- ROS stubs
_STUB_ROOTS = ('rclpy', 'geometry_msgs', 'moveit_msgs', 'shape_msgs', 'std_msgs', 'sensor_msgs', 'tf2_ros',
               'builtin_interfaces', 'control_msgs', 'trajectory_msgs', 'visualization_msgs', 'action_msgs',
               'std_srvs', 'cv_bridge', 'rosidl_runtime_py', 'message_filters')


class _StubModule(types.ModuleType):
    """Any attribute is a harmless placeholder class, so `from moveit_msgs.msg import X` and `class N(Node)` work."""

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        cls = type(name, (), {'__init__': lambda self, *a, **k: None})
        setattr(self, name, cls)
        return cls


class _StubFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, fullname, path, target=None):
        if fullname.split('.')[0] in _STUB_ROOTS:
            try:   # a real ROS install wins
                if fullname == fullname.split('.')[0] and any(
                        f.find_spec(fullname, path) for f in sys.meta_path if f is not self and hasattr(f, 'find_spec')):
                    return None
            except Exception:
                pass
            return importlib.machinery.ModuleSpec(fullname, self, is_package=True)
        return None

    def create_module(self, spec):
        m = _StubModule(spec.name)
        m.__path__ = []
        return m

    def exec_module(self, module):
        return None


def install_ros_stubs() -> None:
    if not any(isinstance(f, _StubFinder) for f in sys.meta_path):
        sys.meta_path.insert(0, _StubFinder())
    if str(ROS_DIR) not in sys.path:
        sys.path.insert(0, str(ROS_DIR))


install_ros_stubs()
import build_scene as bs            # noqa: E402
import calib_store                  # noqa: E402
import depth_objects as dobj        # noqa: E402
import envelope_protection as ep    # noqa: E402
import self_calib_core as sc        # noqa: E402
import cv2                          # noqa: E402

# ----------------------------------------------------------------------------------------------- geometry
CAM_W, CAM_H = 640, 480


def look_at(eye, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """4x4 T_world_optical (z forward, x right, y down) - identical convention to ros/fake_cameras.look_at."""
    z = np.asarray(target, float) - np.asarray(eye, float)
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross(z, (1.0, 0.0, 0.0))
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = eye
    return T


def K_matrix(f: float) -> np.ndarray:
    return np.array([[f, 0.0, CAM_W / 2.0], [0.0, f, CAM_H / 2.0], [0.0, 0.0, 1.0]])


def depth_cameras(f: float) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Camera rig of ros/fake_cameras.CAMS (tripod, overhead third, wrist at HOME_Q). Returns name -> (T_wc, K)."""
    T_wf = sc.fk_flange_exact(bs.HOME_Q)
    T_fw = np.eye(4)
    T_fw[:3, 3] = (0.065, 0.0, 0.03)        # fake_cameras: link_eef -> wrist optical, identity rotation
    K = K_matrix(f)
    return {
        'third': (look_at((0.42, 0.0, 1.15), (0.42, 0.0, 0.0), up=(-1.0, 0.0, 0.0)), K),
        'tripod': (look_at((0.98, -0.62, 0.58), (0.40, 0.0, 0.0)), K),
        'wrist': (T_wf @ T_fw, K),
    }


def rand_se3(rng, sigma_t_m: float, sigma_rot_deg: float) -> np.ndarray:
    return sc.se3_exp(np.concatenate([rng.normal(0, sigma_t_m, 3), rng.normal(0, math.radians(sigma_rot_deg), 3)]))


# ============================================================================================ 1. CALIBRATION
def calib_rig(dist_m: float):
    """Front-facing 'third' camera aimed at the centroid of the 8 gate calibration poses' tag positions."""
    Ts = [sc.fk_flange_exact(q) @ sc.CAD_T_FLANGE_TAG for q in sc.CALIB_POSES_RAD]
    c = np.mean([T[:3, 3] for T in Ts], axis=0)
    n = np.mean([T[:3, 2] for T in Ts], axis=0)
    n /= np.linalg.norm(n)
    return look_at(c + dist_m * n, c)


def table_grid() -> np.ndarray:
    xs, ys = np.meshgrid(np.linspace(0.20, 0.60, 5), np.linspace(-0.20, 0.20, 5))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, bs.Z_FLOOR)])


def calib_trial(args_tuple):
    (seed, sigma_px, n_poses, cfg) = args_tuple
    rng = np.random.default_rng(seed)
    K = K_matrix(cfg['calib_f'])
    obj = sc.tag_object_points(cfg['tag_m'])
    T_wc_true = calib_rig(cfg['calib_dist']) @ rand_se3(rng, 0.02, 2.0)           # unknown camera placement
    T_ft_true = sc.CAD_T_FLANGE_TAG @ rand_se3(rng, cfg['mount_sigma_m'], cfg['mount_sigma_deg'])  # tag mount error
    poses = list(sc.CALIB_POSES_RAD)
    if n_poses < len(poses):
        idx = rng.choice(len(poses), n_poses, replace=False)
        poses = [poses[i] for i in sorted(idx)]
    samples, visible = [], 0
    for q in poses:
        q_true = np.asarray(q, float)
        T_ct = np.linalg.inv(T_wc_true) @ sc.fk_flange_exact(q_true) @ T_ft_true
        rv, _ = cv2.Rodrigues(T_ct[:3, :3])
        px, _ = cv2.projectPoints(obj, rv, T_ct[:3, 3], K, np.zeros(5))
        px = px.reshape(4, 2) + rng.normal(0.0, sigma_px, (4, 2))
        if not (np.all(px[:, 0] > 0) and np.all(px[:, 0] < CAM_W) and np.all(px[:, 1] > 0) and np.all(px[:, 1] < CAM_H)):
            continue
        visible += 1
        ok, rvm, tvm = cv2.solvePnP(obj, px.astype(np.float64), K, np.zeros(5), flags=cv2.SOLVEPNP_IPPE_SQUARE)
        T_m = np.eye(4)
        T_m[:3, :3] = cv2.Rodrigues(rvm)[0]
        T_m[:3, 3] = tvm.ravel()
        q_meas = q_true + rng.normal(0.0, cfg['enc_sigma_rad'], 6)     # encoder noise enters through FK
        samples.append(sc.HandEyeSample(q=q_meas, T_world_flange=sc.fk_flange_exact(q_meas), T_cam_tag=T_m,
                                        corners_px=px, K=K, marker_size_m=cfg['tag_m']))
    row = dict(seed=seed, sigma_px=sigma_px, n_poses=n_poses, n_visible=visible)
    try:
        r = sc.solve_hand_eye_se3(samples)
    except Exception as e:   # noqa: BLE001  (fewer than 4 samples etc.)
        row.update(failed=1, reason=type(e).__name__, cam_err_mm=np.nan, cam_err_deg=np.nan, table_err_mm=np.nan,
                   table_err_max_mm=np.nan, fit_rms_mm=np.nan, fit_rms_px=np.nan, accepted=0)
        return row
    failed = 'failed' in r
    T_wc = r['T_world_cam']
    dt, dr = sc.se3_error(T_wc, T_wc_true)
    # A point seen by the camera is mapped through the estimate: world error at the table = |(T_est T_true^-1 - I) p|
    P = table_grid()
    M = T_wc @ np.linalg.inv(T_wc_true)
    err = np.linalg.norm(P @ M[:3, :3].T + M[:3, 3] - P, axis=1) * 1000.0
    fit_mm = float(r['rms_mm'])
    accepted = int((not failed) and fit_mm <= calib_store.MAX_FIT_RMS_MM and len(r['inlier_indices']) >= calib_store.MIN_SAMPLES)
    row.update(failed=int(failed), reason=r.get('failed', ''), cam_err_mm=dt * 1000.0, cam_err_deg=dr,
               table_err_mm=float(np.sqrt(np.mean(err ** 2))), table_err_max_mm=float(err.max()),
               fit_rms_mm=fit_mm, fit_rms_px=float(r.get('rms_px') or np.nan), n_inliers=len(r['inlier_indices']),
               accepted=accepted)
    return row


# ============================================================================================ 2. OCCLUSION
def _ray_boxes(origin, dirs, boxes):
    """Distance along each unit ray to the nearest yaw-rotated box (cx, cy, cz, lx, ly, lz, yaw); inf on miss."""
    best = np.full(len(dirs), np.inf)
    for cx, cy, cz, lx, ly, lz, yaw in boxes:
        c, s = math.cos(-yaw), math.sin(-yaw)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        o = R @ (np.asarray(origin) - (cx, cy, cz))
        d = dirs @ R.T
        h = np.array([lx, ly, lz]) / 2.0
        with np.errstate(divide='ignore', invalid='ignore'):
            inv = 1.0 / d
            t1 = (-h - o) * inv
            t2 = (h - o) * inv
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (tmax >= tmin) & (tmax > 0)
        t = np.where(tmin > 0, tmin, tmax)
        best = np.where(hit & (t < best), t, best)
    return best


def render_depth(T_wc, K, boxes, table_z, rng, cfg, stride=2):
    """Optical-axis depth image (m). Only the stride-sampled pixels that depth_objects reads are ray-cast."""
    depth = np.full((CAM_H, CAM_W), np.nan, dtype=np.float32)
    v, u = np.mgrid[0:CAM_H:stride, 0:CAM_W:stride]
    rays_c = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], axis=-1).reshape(-1, 3)
    R, o = T_wc[:3, :3], T_wc[:3, 3]
    norms = np.linalg.norm(rays_c, axis=1)
    dirs = (rays_c / norms[:, None]) @ R.T
    with np.errstate(divide='ignore', invalid='ignore'):
        t_tab = (table_z - o[2]) / dirs[:, 2]
    t_tab[t_tab <= 0] = np.inf
    t_box = _ray_boxes(o, dirs, boxes) if boxes else np.full(len(dirs), np.inf)
    t = np.minimum(t_tab, t_box)
    z = t / norms                                  # range -> optical z
    z = z + rng.normal(0.0, 1.0, z.shape) * (cfg['depth_sigma0'] + cfg['depth_sigma2'] * z ** 2)
    z[rng.random(z.shape) < cfg['dropout']] = 0.0  # RealSense holes are 0
    z[~np.isfinite(z)] = 0.0
    depth[::stride, ::stride] = z.reshape(v.shape).astype(np.float32)
    return depth, (t_box < t_tab).reshape(v.shape)


SUBSETS = (('third',), ('tripod',), ('wrist',), ('third', 'tripod'), ('third', 'wrist'), ('tripod', 'wrist'),
           ('third', 'tripod', 'wrist'))


def occlusion_trial(args_tuple):
    seed, cfg = args_tuple
    rng = np.random.default_rng(seed)
    cams = depth_cameras(cfg['depth_f'])
    table_z = bs.Z_FLOOR
    blk_dims = (0.075, 0.025, 0.015)
    bx, by, byaw = rng.uniform(0.28, 0.55), rng.uniform(-0.17, 0.17), rng.uniform(-math.pi / 2, math.pi / 2)
    block = (bx, by, table_z + blk_dims[2] / 2, *blk_dims, byaw)
    occ_cam = 'none'
    boxes = [block]
    occ_h = np.nan
    if rng.random() >= cfg['p_no_occluder']:
        occ_cam = str(rng.choice(list(cams)))
        occ_h = rng.uniform(0.05, 0.25)                         # palm height above the table
        eye = cams[occ_cam][0][:3, 3]
        tgt = np.array([bx, by, table_z + blk_dims[2]])
        s = (occ_h - tgt[2] + table_z) / (eye[2] - tgt[2])
        p = tgt + s * (eye - tgt) + np.r_[rng.normal(0, cfg['occ_offset_m'], 2), 0.0]
        boxes.append((p[0], p[1], table_z + occ_h, 0.09, 0.10, 0.03, rng.uniform(0, math.pi)))   # palm-sized
    frames, vis = {}, {}
    for name, (T_wc, K) in cams.items():
        d_all, _ = render_depth(T_wc, K, boxes, table_z, rng, cfg)
        _, hit_blk = render_depth(T_wc, K, [block], table_z, np.random.default_rng(0), dict(cfg, dropout=0.0))
        n_blk = int(hit_blk.sum())
        if len(boxes) > 1 and n_blk:
            # pixels that would see the block without the occluder and still see it with it
            _, hit_occ = render_depth(T_wc, K, [boxes[1]], table_z, np.random.default_rng(0), dict(cfg, dropout=0.0))
            vis[name] = float((hit_blk & ~hit_occ).sum() / n_blk)
        else:
            vis[name] = 1.0 if n_blk else 0.0
        vis[name + '_px'] = n_blk
        K9 = list(K.ravel())
        frames[name] = (d_all, K9, T_wc[:3, :3], tuple(T_wc[:3, 3]))
    rows = []
    region = (0.05, 0.85, -0.45, 0.45)
    for sub in SUBSETS:
        t0 = time.perf_counter()
        hm, _, _ = dobj.fast_frames_to_height_map([frames[c] for c in sub], region, z_table_guess=table_z)
        dets = dobj.find_objects(hm, region)
        ms = (time.perf_counter() - t0) * 1000.0
        best = min(dets, key=lambda d: math.hypot(d['cx'] - bx, d['cy'] - by)) if dets else None
        scen = 'none' if occ_cam == 'none' else ('beside' if occ_cam == 'tripod' else 'above')
        row = dict(seed=seed, subset='+'.join(sub), n_cams=len(sub), occluder_cam=occ_cam, scenario=scen, occluder_h_m=occ_h,
                   min_visibility=min(vis[c] for c in sub), max_visibility=max(vis[c] for c in sub),
                   n_dets=len(dets), pass_ms=ms)
        if len(boxes) > 1:
            ox, oy = boxes[1][0], boxes[1][1]
            row['hand_flagged'] = int(any(math.hypot(d['cx'] - ox, d['cy'] - oy) <= 0.06 and d['top'] >= 0.5 * occ_h
                                          for d in dets))
        else:
            row['hand_flagged'] = 0
        row['located'] = int(best is not None and math.hypot(best['cx'] - bx, best['cy'] - by) * 1000.0 <= cfg['tol_centre_mm'])
        if best is None:
            row.update(detected=0, centre_err_mm=np.nan, long_err_mm=np.nan, short_err_mm=np.nan, top_err_mm=np.nan)
        else:
            ce = math.hypot(best['cx'] - bx, best['cy'] - by) * 1000.0
            lo, sh = max(best['lx'], best['ly']), min(best['lx'], best['ly'])
            le, se, te = (lo - blk_dims[0]) * 1000, (sh - blk_dims[1]) * 1000, (best['top'] - blk_dims[2]) * 1000
            ok = ce <= cfg['tol_centre_mm'] and abs(le) <= cfg['tol_long_mm'] and abs(se) <= cfg['tol_short_mm'] \
                and abs(te) <= cfg['tol_top_mm']
            row.update(detected=int(ok), centre_err_mm=ce, long_err_mm=le, short_err_mm=se, top_err_mm=te)
        rows.append(row)
    return rows


# ============================================================================================ 3. ENVELOPE
def envelope_scale(d_m: float, inward: float, cfg_env) -> float:
    """speed_scale from the real evaluate_envelope for a TCP approaching the table floor at clearance d_m."""
    tcp = (0.35, 0.0, cfg_env.table_z_min + d_m)
    ang = math.acos(max(-1.0, min(1.0, inward)))
    move = (math.sin(ang), 0.0, -math.cos(ang))
    return float(ep.evaluate_envelope(tcp, move, cfg_env, lowest_z=tcp[2])['speed_scale'])


def envelope_cfg(enabled=True):
    zmin = bs.Z_FLOOR + bs.Z_MARGIN + 0.0015     # etee_hold.normal_z_min() with MIN_CLEARANCE = 1.5 mm
    return ep.EnvelopeConfig(enabled=enabled, table_z_min=zmin)


def envelope_trial(args_tuple):
    seed, cfg = args_tuple
    rng = np.random.default_rng(seed)
    v_cmd = rng.uniform(cfg['v_min'], cfg['v_max'])
    theta = rng.uniform(0.0, math.radians(75.0))           # approach angle from the floor normal
    inward = math.cos(theta)
    d0 = rng.uniform(0.0, 0.045)                           # true clearance when the stop is demanded
    lat = rng.uniform(cfg['lat_min_s'], cfg['lat_max_s'])  # joint_states age + loop period + controller latency
    a = rng.uniform(cfg['decel_min'], cfg['decel_max'])
    noise = rng.normal(0.0, cfg['pos_sigma_m'])
    physical = bs.Z_MARGIN + 0.0015                        # modelled-floor offset + MIN_CLEARANCE above the real table
    rows = []
    for enabled in (True, False):
        c = envelope_cfg(enabled)
        # the speed in force was commanded from a stale, noisy clearance (the arm was further away `lat` ago)
        v_guess = v_cmd
        for _ in range(3):
            d_meas = max(0.0, d0 + v_guess * inward * lat + noise)
            scale = envelope_scale(d_meas, inward, c)
            v_guess = v_cmd * max(0.10, scale)               # etee_hold: env_frac = max(0.10, frac * scale)
        v = v_guess
        v_n = v * inward
        stop = v_n * lat + v_n ** 2 / (2.0 * a)               # along the floor normal
        rows.append(dict(seed=seed, envelope=int(enabled), v_cmd_mm_s=v_cmd * 1000, approach_deg=math.degrees(theta),
                         d0_mm=d0 * 1000, latency_ms=lat * 1000, decel_m_s2=a, scale=v / v_cmd,
                         v_at_stop_mm_s=v * 1000, stop_dist_mm=stop * 1000,
                         contact=int(stop > d0 + physical), penetration_mm=max(0.0, stop - d0 - physical) * 1000))
    return rows


# ============================================================================================ outputs
def write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (f'{v:.6g}' if isinstance(v, float) else v) for k, v in r.items()})


def md_table(header: list[str], rows: list[list]) -> str:
    def fmt(v):
        if isinstance(v, float):
            return 'n/a' if not math.isfinite(v) else f'{v:.3g}' if abs(v) < 100 else f'{v:.0f}'
        return str(v)
    out = ['| ' + ' | '.join(header) + ' |', '|' + '|'.join('---' for _ in header) + '|']
    out += ['| ' + ' | '.join(fmt(v) for v in r) + ' |' for r in rows]
    return '\n'.join(out)


def pct(a, q):
    a = np.asarray([x for x in a if x is not None and math.isfinite(x)], float)
    return float(np.percentile(a, q)) if len(a) else float('nan')


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return float('nan'), float('nan')
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, c - h), min(1.0, c + h)


# palette: dataviz skill reference categorical order (light surface)
SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'


def plt_setup():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        'figure.dpi': 110, 'savefig.dpi': 200, 'font.size': 9.5, 'axes.edgecolor': INK2, 'axes.labelcolor': INK,
        'xtick.color': INK2, 'ytick.color': INK2, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
        'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2.0, 'legend.frameon': False,
        'axes.titleweight': 'bold', 'axes.titlesize': 10.5, 'svg.fonttype': 'none',
    })
    return plt


def save(fig, out: Path, name: str, formats) -> list[str]:
    (out / 'fig').mkdir(parents=True, exist_ok=True)
    paths = []
    for ext in formats:
        p = out / 'fig' / f'{name}.{ext}'
        fig.savefig(p, bbox_inches='tight', metadata={'Date': None} if ext == 'svg' else None)
        paths.append(p)
    return [str(p.relative_to(out)) for p in paths]


# ---------------------------------------------------------------------------------------------- suite runners
def run_parallel(fn, jobs_list, n_jobs):
    if n_jobs <= 1:
        return [fn(j) for j in jobs_list]
    with ProcessPoolExecutor(max_workers=n_jobs) as ex:
        return list(ex.map(fn, jobs_list, chunksize=max(1, len(jobs_list) // (n_jobs * 8))))


def suite_calib(args, out, plt):
    cfg = dict(calib_f=args.calib_f, tag_m=args.tag_mm / 1000.0, calib_dist=args.calib_dist, enc_sigma_rad=args.enc_sigma,
               mount_sigma_m=0.002, mount_sigma_deg=1.0)
    noise_levels = [float(x) for x in args.noise_px.split(',')]
    jobs = [(args.seed * 100003 + i * 7 + int(s * 1000), s, len(sc.CALIB_POSES_RAD), cfg)
            for s in noise_levels for i in range(args.trials)]
    pose_counts = list(range(4, len(sc.CALIB_POSES_RAD) + 1))
    jobs += [(args.seed * 200003 + i * 11 + n, args.pose_noise_px, n, dict(cfg, ablation='poses'))
             for n in pose_counts for i in range(args.trials)]
    rows = run_parallel(calib_trial, jobs, args.jobs)
    n_noise = len(noise_levels) * args.trials
    r_noise, r_pose = rows[:n_noise], rows[n_noise:]
    write_csv(out / 'csv' / 'calib_noise_trials.csv', r_noise)
    write_csv(out / 'csv' / 'calib_poses_trials.csv', r_pose)

    def summarise(rs, key, levels):
        summ = []
        for lv in levels:
            g = [r for r in rs if r[key] == lv]
            ok = [r for r in g if not r['failed']]
            acc = sum(r['accepted'] for r in g)
            lo, hi = wilson(acc, len(g))
            summ.append({key: lv, 'n': len(g), 'solve_fail_rate': 1 - len(ok) / len(g),
                         'cam_err_mm_p50': pct([r['cam_err_mm'] for r in ok], 50),
                         'cam_err_mm_p95': pct([r['cam_err_mm'] for r in ok], 95),
                         'cam_err_deg_p50': pct([r['cam_err_deg'] for r in ok], 50),
                         'cam_err_deg_p95': pct([r['cam_err_deg'] for r in ok], 95),
                         'table_err_mm_p50': pct([r['table_err_mm'] for r in ok], 50),
                         'table_err_mm_p95': pct([r['table_err_mm'] for r in ok], 95),
                         'table_err_max_mm_p95': pct([r['table_err_max_mm'] for r in ok], 95),
                         'fit_rms_mm_p50': pct([r['fit_rms_mm'] for r in ok], 50),
                         'diverged_rate': sum(1 for r in g if (r['table_err_mm'] or 0) > 50.0) / len(g),
                         'diverged_accepted': sum(1 for r in g if (r['table_err_mm'] or 0) > 50.0 and r['accepted']),
                         'accepted_table_err_mm_p95': pct([r['table_err_mm'] for r in g if r['accepted']], 95),
                         'accepted_table_err_max_mm': max([r['table_err_max_mm'] for r in g if r['accepted']] or [float('nan')]),
                         'accept_rate': acc / len(g), 'accept_ci_lo': lo, 'accept_ci_hi': hi})
        return summ
    s_noise = summarise(r_noise, 'sigma_px', noise_levels)
    s_pose = summarise(r_pose, 'n_poses', pose_counts)
    write_csv(out / 'csv' / 'calib_noise_summary.csv', s_noise)
    write_csv(out / 'csv' / 'calib_poses_summary.csv', s_pose)

    figs = []
    fig, axs = plt.subplots(1, 2, figsize=(9.2, 3.5))
    for ax, key, lab in ((axs[0], 'table_err_mm', 'Table-point error, RMS over workspace (mm)'),
                         (axs[1], 'cam_err_deg', 'Camera rotation error (deg)')):
        data = [[r[key] for r in r_noise if r['sigma_px'] == s and not r['failed'] and math.isfinite(r[key])] for s in noise_levels]
        bp = ax.boxplot(data, positions=range(len(noise_levels)), widths=0.5, patch_artist=True, showfliers=False,
                        medianprops=dict(color=INK, linewidth=1.5), whiskerprops=dict(color=INK2), capprops=dict(color=INK2))
        for b in bp['boxes']:
            b.set(facecolor=SERIES[0] + '55', edgecolor=SERIES[0])
        ax.plot(range(len(noise_levels)), [pct(d, 95) for d in data], 'o--', color=SERIES[1], ms=5, lw=1.5, label='95th pct')
        ax.set_xticks(range(len(noise_levels)), [f'{s:g}' for s in noise_levels])
        ax.set_xlabel('Corner noise σ (px)')
        ax.set_ylabel(lab)
        ax.legend(loc='upper left')
    axs[0].axhline(calib_store.MAX_HELDOUT_RMS_MM, color=INK2, lw=1, ls=':')
    axs[0].text(len(noise_levels) - 0.6, calib_store.MAX_HELDOUT_RMS_MM, f'  held-out gate {calib_store.MAX_HELDOUT_RMS_MM} mm',
                color=INK2, va='bottom', ha='right', fontsize=8)
    fig.suptitle(f'Hand-eye self-calibration: pixel noise vs pose error ({args.trials} trials / level)', fontweight='bold')
    fig.tight_layout()
    figs.append(('calib_noise_vs_error', save(fig, out, 'calib_noise_vs_error', args.formats)))
    plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(9.2, 3.4))
    axs[0].plot(pose_counts, [s['table_err_mm_p50'] for s in s_pose], 'o-', color=SERIES[0], ms=6, label='median, all solves')
    axs[0].plot(pose_counts, [s['accepted_table_err_mm_p95'] for s in s_pose], 's--', color=SERIES[1], ms=6,
                label='95th pct, accepted only')
    axs[0].set_xlabel('Calibration poses used')
    axs[0].set_ylabel('Table-point error (mm)')
    axs[0].set_xticks(pose_counts)
    axs[0].legend()
    axs[1].plot(pose_counts, [100 * s['accept_rate'] for s in s_pose], 'o-', color=SERIES[0], ms=6, label='accepted')
    axs[1].plot(pose_counts, [100 * s['diverged_rate'] for s in s_pose], 's--', color=SERIES[7], ms=6, label='diverged (>50 mm)')
    axs[1].set_xlabel('Calibration poses used')
    axs[1].set_ylabel('Trials (%)')
    axs[1].set_xticks(pose_counts)
    axs[1].set_ylim(-3, 103)
    axs[1].legend(loc='center right')
    fig.suptitle(f'Pose-count ablation at σ = {args.pose_noise_px:g} px', fontweight='bold')
    fig.tight_layout()
    figs.append(('calib_pose_count', save(fig, out, 'calib_pose_count', args.formats)))
    plt.close(fig)

    md = ['## 1. Hand-eye self-calibration: pixel noise vs pose error', '',
          f'Solver: `self_calib_core.solve_hand_eye_se3` (corner-reprojection residual, Huber + MAD outlier pass), '
          f'{len(sc.CALIB_POSES_RAD)} gate poses (`CALIB_POSES_RAD`), {args.tag_mm:g} mm tag, f = {args.calib_f:g} px '
          f'{CAM_W}x{CAM_H}, camera {args.calib_dist:g} m in front of the pose cloud, encoder noise σ = {args.enc_sigma:g} rad, '
          'true tag mount perturbed from CAD by σ = 2 mm / 1°. "Table-point error" maps a 5x5 grid of table points '
          '(x 0.20-0.60 m, y ±0.20 m) through the estimated vs true camera pose. "Accepted" = solve succeeded, '
          f'fit RMS ≤ {calib_store.MAX_FIT_RMS_MM} mm and ≥ {calib_store.MIN_SAMPLES} inliers (the `calib_store` fit gates; '
          'the held-out leave-one-out gate is not re-run here to keep 1,000 trials tractable).', '',
          md_table(['σ (px)', 'n', 'cam err p50 (mm)', 'p95 (mm)', 'rot p50 (°)', 'rot p95 (°)',
                    'table err p50 (mm)', 'p95 (mm)', 'diverged (>50 mm)', 'accepted (95% CI)',
                    'accepted: table err p95 / worst (mm)', 'diverged but accepted'],
                   [[s['sigma_px'], s['n'], s['cam_err_mm_p50'], s['cam_err_mm_p95'],
                     s['cam_err_deg_p50'], s['cam_err_deg_p95'], s['table_err_mm_p50'], s['table_err_mm_p95'],
                     f"{s['diverged_rate']:.1%}",
                     f"{s['accept_rate']:.1%} ({s['accept_ci_lo']:.1%}-{s['accept_ci_hi']:.1%})",
                     f"{s['accepted_table_err_mm_p95']:.2f} / {s['accepted_table_err_max_mm']:.2f}",
                     s['diverged_accepted']] for s in s_noise]),
          '', 'Medians / percentiles of error include every solve that returned (diverged ones too); the "accepted" '
          'columns are what would reach the robot after the `calib_store` fit gate.',
          '', f'![calibration noise](fig/calib_noise_vs_error.png)', '',
          f'### Pose-count ablation (σ = {args.pose_noise_px:g} px, random subset of the gate poses)', '',
          md_table(['poses', 'n', 'solver refused', 'diverged (>50 mm)', 'table err p50 (mm)', 'accepted',
                    'accepted: table err p95 / worst (mm)', 'diverged but accepted'],
                   [[s['n_poses'], s['n'], f"{s['solve_fail_rate']:.1%}", f"{s['diverged_rate']:.1%}",
                     s['table_err_mm_p50'], f"{s['accept_rate']:.1%}",
                     f"{s['accepted_table_err_mm_p95']:.2f} / {s['accepted_table_err_max_mm']:.2f}",
                     s['diverged_accepted']] for s in s_pose]),
          '', '![pose count](fig/calib_pose_count.png)', '']
    return md, figs


def suite_occlusion(args, out, plt):
    cfg = dict(depth_f=520.0, depth_sigma0=0.0005, depth_sigma2=0.0015, dropout=args.dropout, p_no_occluder=0.25,
               occ_offset_m=0.025, tol_centre_mm=15.0, tol_long_mm=12.0, tol_short_mm=8.0, tol_top_mm=6.0)
    jobs = [(args.seed * 300007 + i, cfg) for i in range(args.trials)]
    rows = [r for rs in run_parallel(occlusion_trial, jobs, args.jobs) for r in rs]
    write_csv(out / 'csv' / 'occlusion_trials.csv', rows)
    subsets = ['+'.join(s) for s in SUBSETS]
    scen_names = (('none', 'no occluder'), ('beside', 'hand on tripod sight-line (beside block)'),
                  ('above', 'hand over block (third / wrist sight-line)'))

    def rate(g, key):
        k = sum(r[key] for r in g)
        lo, hi = wilson(k, len(g))
        return (k / len(g) if g else float('nan')), lo, hi, len(g)
    summ = []
    for sub in subsets:
        g = [r for r in rows if r['subset'] == sub]
        det = [r for r in g if r['detected']]
        row = dict(subset=sub, n_cams=g[0]['n_cams'], n=len(g))
        for sc_key, _ in scen_names + (('all', ''),):
            gg = g if sc_key == 'all' else [r for r in g if r['scenario'] == sc_key]
            for key in ('detected', 'located', 'hand_flagged'):
                v, lo, hi, n = rate(gg, key)
                row[f'{key}_{sc_key}'] = v
                row[f'{key}_{sc_key}_lo'] = lo
                row[f'{key}_{sc_key}_hi'] = hi
            row[f'n_{sc_key}'] = len(gg)
        row.update(centre_err_mm_p50=pct([r['centre_err_mm'] for r in det], 50),
                   centre_err_mm_p95=pct([r['centre_err_mm'] for r in det], 95),
                   short_err_mm_p95=pct([abs(r['short_err_mm']) for r in det], 95),
                   top_err_mm_p95=pct([abs(r['top_err_mm']) for r in det], 95),
                   pass_ms_p50=pct([r['pass_ms'] for r in g], 50))
        summ.append(row)
    write_csv(out / 'csv' / 'occlusion_summary.csv', summ)

    figs = []
    fig, axs = plt.subplots(1, 3, figsize=(11.5, 3.8), sharey=True)
    x = np.arange(len(subsets))
    colours = [SERIES[0] if s['n_cams'] == 1 else SERIES[1] if s['n_cams'] == 2 else SERIES[2] for s in summ]
    for ax, (sc_key, title) in zip(axs, scen_names):
        rates = np.array([s[f'detected_{sc_key}'] * 100 for s in summ])
        err = np.array([[s[f'detected_{sc_key}'] - s[f'detected_{sc_key}_lo'],
                         s[f'detected_{sc_key}_hi'] - s[f'detected_{sc_key}']] for s in summ]).T.clip(min=0) * 100
        ax.bar(x, rates, color=colours, width=0.66, edgecolor='white', linewidth=2)
        ax.errorbar(x, rates, yerr=err, fmt='none', ecolor=INK, elinewidth=1, capsize=3)
        for xi, r in zip(x, rates):
            ax.text(xi, min(r, 100) + 3, f'{r:.0f}', ha='center', va='bottom', color=INK, fontsize=8)
        ax.set_xticks(x, [s.replace('third', 'T').replace('tripod', 'P').replace('wrist', 'W') for s in subsets],
                      fontsize=8, rotation=0)
        ax.set_title(f'{title}\n(n = {summ[0][f"n_{sc_key}"]})', fontsize=9.5)
        ax.set_ylim(0, 115)
    axs[0].set_ylabel('Block correctly boxed (%)')
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color=SERIES[0], label='1 camera'), Patch(color=SERIES[1], label='2 cameras'),
                        Patch(color=SERIES[2], label='3 cameras')], loc='lower center', ncol=3, bbox_to_anchor=(0.5, -0.04))
    fig.suptitle(f'Depth fusion under hand occlusion: T = third (overhead), P = tripod, W = wrist '
                 f'({args.trials} scenes, 95% Wilson CI)', fontweight='bold', fontsize=10.5)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    figs.append(('occlusion_detection_rate', save(fig, out, 'occlusion_detection_rate', args.formats)))
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.2, 3.6))
    bins = np.linspace(0, 1, 6)
    for i, n in enumerate((1, 2, 3)):
        g = [r for r in rows if r['n_cams'] == n and r['scenario'] != 'none']
        xs, ys = [], []
        for a, b in zip(bins[:-1], bins[1:]):
            gg = [r for r in g if a <= r['max_visibility'] < b or (b == 1 and r['max_visibility'] == 1)]
            if len(gg) >= 10:
                xs.append((a + b) / 2 * 100)
                ys.append(100 * sum(r['located'] for r in gg) / len(gg))
        ax.plot(xs, ys, 'o-', color=SERIES[i], ms=6, label=f'{n} camera' + ('s' if n > 1 else ''))
    ax.set_xlabel('Block visibility in the best camera of the subset (%)')
    ax.set_ylabel('Block located within 15 mm (%)')
    ax.set_ylim(-3, 103)
    ax.set_title('Localisation vs occlusion fraction (occluded scenes)')
    ax.legend(loc='lower right')
    fig.tight_layout()
    figs.append(('occlusion_vs_visibility', save(fig, out, 'occlusion_vs_visibility', args.formats)))
    plt.close(fig)

    def cell(s, key, sc_key):
        return f"{s[f'{key}_{sc_key}']:.1%} ({s[f'{key}_{sc_key}_lo']:.0%}-{s[f'{key}_{sc_key}_hi']:.0%})"
    md = ['## 2. Multi-camera depth fusion: occlusion resilience', '',
          'Pipeline: `depth_objects.fast_frames_to_height_map` → `find_objects`, real code, cameras at the '
          '`fake_cameras.CAMS` poses (tripod, overhead third, wrist at `HOME_Q`), 640x480, f = 520 px. Each scene has a '
          f'75x25x15 mm Jenga block at a random pose and, with probability {1 - cfg["p_no_occluder"]:.0%}, a palm-sized '
          '90x100x30 mm occluder floating 5-25 cm above the table on the line of sight of one random camera '
          f'(± {cfg["occ_offset_m"] * 1000:.0f} mm). On the tripod\'s oblique sight-line the hand lands *beside* the block '
          'in plan view; on the third / wrist (near-vertical) sight-lines it hovers *over* the block. Depth noise '
          f'σ = 0.5 mm + 1.5 mm·z², {args.dropout:.0%} pixel dropouts. "Boxed": a detection within '
          f'{cfg["tol_centre_mm"]:.0f} mm of the true centre with long/short side within ±{cfg["tol_long_mm"]:.0f}/'
          f'±{cfg["tol_short_mm"]:.0f} mm and top within ±{cfg["tol_top_mm"]:.0f} mm. "Located": centre within '
          f'{cfg["tol_centre_mm"]:.0f} mm only.', '',
          md_table(['cameras', 'boxed, no occluder', 'boxed, hand beside', 'boxed, hand over block',
                    'located, hand over block', 'hand itself boxed as obstacle (occluded scenes)', 'centre err p50 / p95 (mm)', '|short-side err| p95 (mm)',
                    '|top err| p95 (mm)', 'pass p50 (ms)'],
                   [[s['subset'], cell(s, 'detected', 'none'), cell(s, 'detected', 'beside'), cell(s, 'detected', 'above'),
                     cell(s, 'located', 'above'), f"{(s['hand_flagged_beside'] * s['n_beside'] + s['hand_flagged_above'] * s['n_above']) / max(1, s['n_beside'] + s['n_above']):.1%}",
                     f"{s['centre_err_mm_p50']:.1f} / {s['centre_err_mm_p95']:.1f}",
                     s['short_err_mm_p95'], s['top_err_mm_p95'], s['pass_ms_p50']] for s in summ]),
          '', '![occlusion](fig/occlusion_detection_rate.png)', '', '![visibility](fig/occlusion_vs_visibility.png)', '',
          'Timing is single-threaded CPU on the machine that generated this report and is indicative only.', '']
    return md, figs


def suite_envelope(args, out, plt):
    cfg = dict(v_min=args.v_min, v_max=args.v_max, lat_min_s=args.lat_min_ms / 1000, lat_max_s=args.lat_max_ms / 1000,
               decel_min=args.decel_min, decel_max=args.decel_max, pos_sigma_m=0.0005)
    c_on = envelope_cfg(True)
    # deterministic braking curves straight from evaluate_envelope
    d_mm = np.linspace(0.0, 60.0, 241)
    inwards = (1.0, 0.75, 0.5, 0.25)
    curve_rows = []
    for inw in inwards:
        for d in d_mm:
            curve_rows.append(dict(inward_cos=inw, clearance_mm=float(d), speed_scale=envelope_scale(d / 1000.0, inw, c_on),
                                   applied_frac=max(0.10, envelope_scale(d / 1000.0, inw, c_on))))
    write_csv(out / 'csv' / 'envelope_braking_curves.csv', curve_rows)

    jobs = [(args.seed * 400009 + i, cfg) for i in range(args.trials)]
    rows = [r for rs in run_parallel(envelope_trial, jobs, args.jobs) for r in rs]
    write_csv(out / 'csv' / 'envelope_trials.csv', rows)
    summ = []
    for on in (1, 0):
        g = [r for r in rows if r['envelope'] == on]
        k = sum(r['contact'] for r in g)
        lo, hi = wilson(k, len(g))
        summ.append(dict(envelope='on' if on else 'off', n=len(g), contact_rate=k / len(g), ci_lo=lo, ci_hi=hi,
                         v_stop_p50=pct([r['v_at_stop_mm_s'] for r in g], 50), v_stop_p95=pct([r['v_at_stop_mm_s'] for r in g], 95),
                         stop_p50=pct([r['stop_dist_mm'] for r in g], 50), stop_p95=pct([r['stop_dist_mm'] for r in g], 95),
                         stop_max=max(r['stop_dist_mm'] for r in g),
                         pen_p99=pct([r['penetration_mm'] for r in g], 99)))
    write_csv(out / 'csv' / 'envelope_summary.csv', summ)
    lat_bins = np.linspace(args.lat_min_ms, args.lat_max_ms, 6)
    lat_rows = []
    for on in (1, 0):
        for a, b in zip(lat_bins[:-1], lat_bins[1:]):
            g = [r for r in rows if r['envelope'] == on and a <= r['latency_ms'] < b]
            if g:
                lat_rows.append(dict(envelope=on, latency_mid_ms=(a + b) / 2, n=len(g),
                                     contact_rate=sum(r['contact'] for r in g) / len(g)))
    write_csv(out / 'csv' / 'envelope_contact_vs_latency.csv', lat_rows)

    figs = []
    fig, axs = plt.subplots(1, 2, figsize=(9.4, 3.6))
    for i, inw in enumerate(inwards):
        ys = [r['speed_scale'] for r in curve_rows if r['inward_cos'] == inw]
        axs[0].plot(d_mm, ys, color=SERIES[i], label=f'cos θ = {inw:g}')
    axs[0].axvline(c_on.slow_zone_m * 1000, color=INK2, lw=1, ls=':')
    axs[0].text(c_on.slow_zone_m * 1000, 0.05, 'slow zone edge ', color=INK2, fontsize=8, ha='right')
    axs[0].set_xlabel('Clearance to table floor limit (mm)')
    axs[0].set_ylabel('Envelope speed_scale')
    axs[0].set_ylim(0, 1.05)
    axs[0].set_title('Braking curve (evaluate_envelope)')
    axs[0].legend(loc='lower right', fontsize=8, bbox_to_anchor=(1.0, 0.1))
    for on, col, lab in ((1, SERIES[0], 'envelope on'), (0, SERIES[1], 'envelope off')):
        g = [r for r in lat_rows if r['envelope'] == on]
        axs[1].plot([r['latency_mid_ms'] for r in g], [100 * r['contact_rate'] for r in g], 'o-', color=col, ms=6, label=lab)
    axs[1].set_xlabel('Sensing + actuation latency (ms)')
    axs[1].set_ylabel('Stops that reach the real table (%)')
    axs[1].set_title('Monte Carlo stop inside the slow zone')
    axs[1].legend(loc='upper left')
    fig.tight_layout()
    figs.append(('envelope_braking', save(fig, out, 'envelope_braking', args.formats)))
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.0, 3.5))
    bins_s = np.linspace(0, max(r['stop_dist_mm'] for r in rows) * 1.02, 40)
    for on, col, lab in ((0, SERIES[1], 'envelope off'), (1, SERIES[0], 'envelope on')):
        ax.hist([r['stop_dist_mm'] for r in rows if r['envelope'] == on], bins=bins_s, color=col, alpha=0.75, label=lab,
                edgecolor='white', linewidth=0.8)
    ax.set_xlabel('Stopping distance along the floor normal (mm)')
    ax.set_ylabel('Trials')
    ax.set_title(f'Stopping distance, {args.trials} trials per arm')
    ax.legend()
    fig.tight_layout()
    figs.append(('envelope_stop_hist', save(fig, out, 'envelope_stop_hist', args.formats)))
    plt.close(fig)

    md = ['## 3. Envelope protection: braking curves and stopping distance', '',
          f'`envelope_protection.evaluate_envelope` with the `etee_hold` floor (`Z_FLOOR + Z_MARGIN + MIN_CLEARANCE` = '
          f'{c_on.table_z_min * 1000:.1f} mm), slow zone {c_on.slow_zone_m * 1000:.0f} mm, min_scale {c_on.min_scale:g}; '
          'etee_hold applies `max(0.10, frac·scale)`. Each Monte Carlo trial: commanded speed '
          f'U({args.v_min * 1000:.0f}, {args.v_max * 1000:.0f}) mm/s, approach angle θ U(0°, 75°) from the floor normal, '
          f'a stop demanded at true clearance U(0, 45) mm, latency U({args.lat_min_ms:.0f}, {args.lat_max_ms:.0f}) ms '
          '(the speed in force was set from the stale, ±0.5 mm noisy clearance), deceleration '
          f'U({args.decel_min:g}, {args.decel_max:g}) m/s². Stopping distance = v·L + v²/2a along the normal; '
          f'"contact" = it exceeds clearance + {(bs.Z_MARGIN + 0.0015) * 1000:.1f} mm physical margin. '
          'The same random draws are used with the envelope on and off (paired ablation). This models a stop demanded '
          'inside the slow zone (operator release, E-stop, a dynamic obstacle); normal moves are also length-limited by '
          '`etee_hold.max_length`, which this does not model.', '',
          md_table(['envelope', 'n', 'contact (95% CI)', 'v at stop p50 (mm/s)', 'p95', 'stop dist p50 (mm)', 'p95', 'max',
                    'penetration p99 (mm)'],
                   [[s['envelope'], s['n'], f"{s['contact_rate']:.1%} ({s['ci_lo']:.1%}-{s['ci_hi']:.1%})", s['v_stop_p50'],
                     s['v_stop_p95'], s['stop_p50'], s['stop_p95'], s['stop_max'], s['pen_p99']] for s in summ]),
          '', '![braking](fig/envelope_braking.png)', '', '![stop hist](fig/envelope_stop_hist.png)', '']
    return md, figs


def git_info() -> str:
    try:
        sha = subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', '--short', 'HEAD'], text=True).strip()
        dirty = subprocess.check_output(['git', '-C', str(ROOT), 'status', '--porcelain', '--', 'ros'], text=True).strip()
        return sha + (' (ros/ modified)' if dirty else '')
    except Exception:
        return 'unknown'


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--suites', default='calib,occlusion,envelope')
    ap.add_argument('--trials', type=int, default=1000, help='Monte Carlo trials per condition')
    ap.add_argument('--quick', action='store_true', help='60 trials per condition (smoke test)')
    ap.add_argument('--seed', type=int, default=7001)
    ap.add_argument('--jobs', type=int, default=os.cpu_count() or 1)
    ap.add_argument('--out', default=str(ROOT / 'docs' / 'report_benchmarks'))
    ap.add_argument('--formats', default='png,svg')
    # calibration
    ap.add_argument('--noise-px', default='0.1,0.25,0.5,1.0,2.0', help='corner noise levels (px)')
    ap.add_argument('--pose-noise-px', type=float, default=0.5)
    ap.add_argument('--tag-mm', type=float, default=44.0, help='fiducial_self_calib --tag-size-mm default')
    ap.add_argument('--calib-f', type=float, default=615.0, help='colour focal length (px), D435-class at 640x480')
    ap.add_argument('--calib-dist', type=float, default=0.70, help='camera distance from the calibration pose cloud (m)')
    ap.add_argument('--enc-sigma', type=float, default=1e-4, help='joint encoder noise (rad)')
    # occlusion
    ap.add_argument('--dropout', type=float, default=0.02)
    # envelope
    ap.add_argument('--v-min', type=float, default=0.01)
    ap.add_argument('--v-max', type=float, default=0.15, help='etee_hold caps --speed at 0.15 m/s')
    ap.add_argument('--lat-min-ms', type=float, default=20.0)
    ap.add_argument('--lat-max-ms', type=float, default=200.0)
    ap.add_argument('--decel-min', type=float, default=0.5)
    ap.add_argument('--decel-max', type=float, default=2.0)
    args = ap.parse_args(argv)
    if args.quick:
        args.trials = 60
    args.formats = [f.strip() for f in args.formats.split(',') if f.strip()]
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    plt = plt_setup()
    timings = {}
    for name, fn in (('calib', suite_calib), ('occlusion', suite_occlusion), ('envelope', suite_envelope)):
        if name not in args.suites.split(','):
            continue
        ts = time.time()
        print(f'[{name}] running {args.trials} trials/condition on {args.jobs} worker(s) ...', flush=True)
        md, _ = fn(args, out, plt)
        timings[name] = time.time() - ts
        (out / 'sections').mkdir(exist_ok=True)
        (out / 'sections' / f'{name}.md').write_text('\n'.join(md))
        (out / 'sections' / f'{name}.json').write_text(json.dumps(
            {'trials': args.trials, 'seed': args.seed, 'commit': git_info(), 'runtime_s': round(timings[name], 1)}) + '\n')
        print(f'[{name}] done in {timings[name]:.1f} s', flush=True)
    import matplotlib
    import scipy
    # assemble the report from every suite section present, so one suite can be re-run on its own after a merge
    sections, suite_meta = [], {}
    for name in ('calib', 'occlusion', 'envelope'):
        f = out / 'sections' / f'{name}.md'
        if f.exists():
            sections.append(f.read_text())
            suite_meta[name] = json.loads((out / 'sections' / f'{name}.json').read_text())
    meta = {
        'suites': suite_meta, 'python': platform.python_version(), 'numpy': np.__version__, 'scipy': scipy.__version__,
        'opencv': cv2.__version__, 'matplotlib': matplotlib.__version__, 'jobs': args.jobs,
        'last_command': 'python3 scripts/generate_report_benchmarks.py ' + ' '.join(argv if argv is not None else sys.argv[1:]),
    }
    (out / 'run_metadata.json').write_text(json.dumps(meta, indent=2) + '\n')
    head = ['# ENGR7001 digital twin: Monte Carlo benchmark results', '',
            '_Generated by `scripts/generate_report_benchmarks.py`; do not edit by hand, re-run the script._', '',
            md_table(['suite', 'commit', 'seed', 'trials / condition', 'runtime'],
                     [[k, v['commit'], v['seed'], v['trials'], f"{v['runtime_s']:.0f} s"] for k, v in suite_meta.items()]),
            '', f"numpy {meta['numpy']}, scipy {meta['scipy']}, OpenCV {meta['opencv']}, {args.jobs} worker(s).", '',
            'All results are **synthetic** (simulated sensors and geometry run through the real ros/ code paths); '
            'they bound algorithmic behaviour, not lab hardware performance. Raw per-trial data is in `csv/`.', '']
    (out / 'REPORT_BENCHMARKS.md').write_text('\n'.join(head + sections))
    print(f'wrote {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

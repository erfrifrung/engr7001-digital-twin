#!/usr/bin/env python3
"""Depth-based objects for the twin (v8.2): outlines unknown objects on the table from depth images.

Fixes & Optimizations (4b.6, Trap T2, Trap T4):
  1. Two-tier wrist depth gating (Trap T2): gates out the `wrist` camera whenever joint_states are stale
     (>0.25 s), moving (|dq| > 0.02 rad/s), or away from HOME_Q (|q - HOME_Q| > 0.03 rad) — unless a
     validated dynamic `link_eef -> wrist_link` TF exists (queried at image stamp). Fixed `tripod` &
     `third` stay active 100% of the time.
  2. Live FK robot-link capsule self-mask (85 mm radius across link2..link6, gripper, D435i bracket).
  3. Vectorized 1D ray-clipped depth -> world -> heightmap fast path (< 8 ms CPU for 3 cameras) + 1.5 mm
     per-side footprint inset correcting depth-bloom oversize (~28x78 mm -> ~25x75 mm).
  4. Hybrid corroboration mask (--hybrid, Trap T4): suppresses heightmap cells within 60 mm around active
     `wp3_*` blocks so unknown props/hands get `obj_*` collision boxes without double-boxing Jenga blocks.
"""
import argparse
import math
import sys
import time

import numpy as np

try:
    import cv2
except ImportError:                                           # pragma: no cover
    cv2 = None

import build_scene as bs
import xarm_kin

CELL = 0.005                # m, height-map cell
MIN_H = 0.010               # m, above the support surface = an object (v9.2: was 4 mm; cameras disagree by ~5 mm)
LAYER_STEP = 0.005          # m, something this much above a flat base stands ON it
FLAT_STD = 0.003            # m, a base this even is flat (a board); a hand is not
MIN_CELLS = 16              # cells (4 cm^2): smaller is noise (v9.2: was 8)
SINGLE_VIEW_FACTOR = 1.5    # v9.2: a cell seen by ONE camera only needs 1.5 x MIN_H
# v9.2 per-camera levelling (see level_camera)
LEVEL_WINDOW = 0.023        # m, points this close to the expected support height take part in the plane fit
LEVEL_MAX_OFFSET = 0.015    # m, a camera needing a bigger height correction is refused (flagged, not merged)
LEVEL_MAX_TILT_DEG = 3.0    # deg, same for tilt
LEVEL_PERIOD_S = 10.0       # s, refit period (only while the arm is still)
LEVEL_AREA_HALF = (0.17, 0.15)   # m, half-size of the levelling patch around jenga_table (the checkerboard's board)
BOARD_MIN_STEP = 0.005      # m, a support this much above the table is a raised board
BOARD_MIN_AREA = 0.03       # m^2, smaller flat patches at board height are not "the board"
BOARD_EDGE_PAD = 0.010      # m, board footprint grown by this for the support map (oblique views of its edge)
CONFIRM_HITS = 3            # v9.2 tracker: shown once its score (hits - empty misses) reaches this
DROP_MISSES = 6             # v9.4: removed after this many consecutive updates in which the cameras SEE the spot empty
SCORE_MAX = 6               # v9.4: score cap (a long-seen object survives a short odd patch)
# v9.5 (8 Dec) ghost removal: permanence keeps a missing object only while its spot is really hidden.
UNCLEAR_MAX = 8             # updates (~2 s at 4 Hz) a missing object may stay "unclear" (seen, partly occupied)
SUPERSEDE_FRAC = 0.30
REACQ_MIN_M = 0.05          # v9.5: re-acquire a moved object within max(this, REACQ_SIZE_MULT x its size)
REACQ_SIZE_MULT = 1.5
REACQ_SIZE_FRAC = 0.35      # size tolerance when re-acquiring a slid object
# v9.4 object permanence: a missing object whose spot the cameras cannot see (the arm in the way, masked as robot)
# is kept where it was; only "seen and empty" counts against it.
SEEN_FRAC_EMPTY = 0.6       # >= this share of its footprint seen ...
OCC_FRAC_EMPTY = 0.15       # ... with < this share occupied = the spot is empty
# v9.3 steady boxes: the published box only changes when the smoothed estimate leaves this deadband
HOLD_POS_M = 0.010          # m, centre (v9.4: 8 -> 10)
HOLD_SIZE_M = 0.012         # m, length / width / height (or HOLD_SIZE_FRAC of the size, whichever is larger)
HOLD_SIZE_FRAC = 0.10
HOLD_PERSIST = 3            # v9.4: a change must last this many updates (was 2)
HOLD_YAW_DEG = 12.0         # deg (symmetry-aware: 90 deg for near-square footprints, 180 deg otherwise)
HOLD_HEIGHT_FRAC = 0.2      # height changes under 20 % of the object's height (or HOLD_SIZE_M) are noise
TRACK_ALPHA = 0.25          # EMA weight of a new detection on a confirmed object
MAX_H = 0.40                # m, ignore points higher than this above the table
ROBOT_RADIUS = 0.085        # m, points this close to arm/gripper/D435i capsules are masked
GRIPPER_RADIUS = 0.085
FIXED_MARGIN = 0.015        # m, around the fixed scene parts
DEFAULT_INSET_M = 0.0015    # m per side, corrects depth-bloom oversize
HYBRID_PAD_M = 0.012        # m, suppress depth cells around corroborated wp3_* blocks (height-gated: keeps hands)
HYBRID_PAD_Z_M = 0.012      # m, ... but only cells no higher than the block top + this (height gate)
WP3_EXPLAINED_FRAC = 0.5    # v9.5: an obj_ track this much inside WP3-explained cells is a duplicate (retired)
WRIST_LINK = 'wrist_link'
ARM_EEF_LINKS = frozenset({'link_eef', 'link6', 'xarm_gripper_base_link'})
GRIPPER_MIN_CONF = 0.70
GRIPPER_LEAK_RADIUS_M = 0.09
GRIPPER_LEAK_GROUND_M = 0.035
GRIPPER_LEAK_Z_TOL_M = 0.045
ARM_LINKS = ['link_base', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6', 'link_eef']

_UV_CACHE: dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray]] = {}
_RAY_CACHE: dict[tuple, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}


def _uv_grid(h: int, w: int, stride: int) -> tuple[np.ndarray, np.ndarray]:
    key = (h, w, stride)
    cached = _UV_CACHE.get(key)
    if cached is None:
        v, u = np.mgrid[0:h:stride, 0:w:stride]
        cached = (u.astype(np.float32).ravel(), v.astype(np.float32).ravel())
        _UV_CACHE[key] = cached
    return cached


def depth_to_points(depth, K, stride=2, near=0.12, far=2.5):
    """Depth image (metres, HxW) -> Nx3 points in the camera's optical frame."""
    h, w = depth.shape[:2]
    d = depth[::stride, ::stride].ravel()
    u, v = _uv_grid(h, w, stride)
    ok = np.isfinite(d) & (d > near) & (d < far)
    z = d[ok].astype(np.float32, copy=False)
    fx, fy, cx, cy = float(K[0]), float(K[4]), float(K[2]), float(K[5])
    out = np.empty((len(z), 3), dtype=np.float32)
    out[:, 0] = (u[ok] - cx) * (z / fx)
    out[:, 1] = (v[ok] - cy) * (z / fy)
    out[:, 2] = z
    return out


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])



def tf_timeout(seconds: float):
    """TF lookup timeout using rclpy.duration.Duration (builtin_interfaces Duration has no seconds= arg)."""
    from rclpy.duration import Duration
    return Duration(seconds=float(seconds))


def wrist_tf_is_dynamic(frames_yaml: str | None, wrist_link: str = WRIST_LINK,
                        arm_links=ARM_EEF_LINKS) -> bool:
    """True when the TF tree hangs wrist_link under an arm link (wrist_mount_tf.py)."""
    if not frames_yaml:
        return False
    lines = frames_yaml.splitlines()
    for i, line in enumerate(lines):
        if line.strip().rstrip(':').strip("'\"") != wrist_link or not line.rstrip().endswith(':'):
            continue
        for sub in lines[i + 1:i + 8]:
            st = sub.strip()
            if st.startswith('parent:'):
                return st.split(':', 1)[1].strip().strip("'\"") in arm_links
            if sub and not sub[0].isspace():
                break
    return False


def gripper_points_world(payload: dict, R_world_frame, t_world_frame,
                         min_conf: float = GRIPPER_MIN_CONF) -> list[tuple[float, float, float]]:
    """High-confidence YOLOE robot_gripper centroids from /wp3_live/gpu_detections, in world."""
    R = np.asarray(R_world_frame, dtype=float)
    t = np.asarray(t_world_frame, dtype=float)
    out = []
    for d in payload.get('detections') or []:
        if not isinstance(d, dict) or d.get('class_name') != 'robot_gripper':
            continue
        if float(d.get('confidence', 0.0)) < min_conf or not d.get('xyz_m') or len(d['xyz_m']) < 3:
            continue
        pw = R @ np.asarray(d['xyz_m'][:3], dtype=float) + t
        out.append((float(pw[0]), float(pw[1]), float(pw[2])))
    return out


def wrist_depth_allowed(q_now, dq_now, js_age_s: float, home_q=bs.HOME_Q,
                        has_dynamic_wrist_tf: bool = False) -> tuple[bool, str]:
    """Trap T2 gate: disable wrist depth whenever arm moves away from HOME_Q under static TF."""
    if has_dynamic_wrist_tf:
        return True, 'dynamic_wrist_tf'
    if q_now is None or js_age_s is None or float(js_age_s) > 0.25:
        return False, 'joint_states_stale'
    if dq_now is not None and len(dq_now) >= 6:
        if float(np.max(np.abs(np.asarray(dq_now, dtype=float)[:6]))) > 0.02:
            return False, 'arm_moving'
    q_arr = np.asarray(q_now, dtype=float)[:6]
    h_arr = np.asarray(home_q, dtype=float)[:6]
    if float(np.max(np.abs(q_arr - h_arr))) > 0.03:
        return False, 'arm_away_from_home'
    return True, 'at_home'


def fk_robot_capsules(q, radius_m: float = ROBOT_RADIUS) -> list[tuple[np.ndarray, np.ndarray, float]]:
    """Live FK robot-link + gripper + D435i bracket capsules (a, b, radius) directly from joint angles q."""
    if q is None or len(q) < 6:
        return []
    M = np.eye(4, dtype=np.float64)
    pts = [np.zeros(3, dtype=np.float64)]
    for (off, d, a, al), qi in zip(xarm_kin.DH, q[:6]):
        M = M @ xarm_kin._T(float(qi) + off, d, a, al)
        pts.append(M[:3, 3].copy())
    segs: list[tuple[np.ndarray, np.ndarray, float]] = []
    for i in range(0, len(pts) - 1):            # v9.2: from 0, the base column (link_base -> link1) was not masked
        segs.append((pts[i], pts[i + 1], float(radius_m)))
    p_flange = M[:3, 3].copy()
    R_wf = M[:3, :3]
    p_tip = p_flange + R_wf[:, 2] * bs.FINGERTIP_CLOSED
    segs.append((p_flange, p_tip, float(radius_m)))
    p_cam = p_flange + R_wf @ np.array([0.0675, -0.0175, 0.0907], dtype=np.float64)
    segs.append((p_flange + R_wf[:, 2] * 0.066, p_cam, float(radius_m)))
    return segs


def near_segments(P, segments):
    """True for points within radius of any segment (a, b, radius).
    v9.5: AABB pre-cull per capsule reduces cost from ~26 ms to ~3 ms with identical output."""
    hit = np.zeros(len(P), bool)
    if len(P) == 0 or not segments:
        return hit
    P_f = np.asarray(P, dtype=np.float32)
    x, y, z = P_f[:, 0], P_f[:, 1], P_f[:, 2]
    for a, b, r in segments:
        a_f = np.asarray(a, dtype=np.float32)
        b_f = np.asarray(b, dtype=np.float32)
        lo, hi = np.minimum(a_f, b_f) - np.float32(r), np.maximum(a_f, b_f) + np.float32(r)
        idx = np.flatnonzero((x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) & (y <= hi[1]) & (z >= lo[2]) & (z <= hi[2]))
        if len(idx) == 0:
            continue
        Q = P_f[idx]
        ab = b_f - a_f
        L2 = float(ab @ ab) or 1e-9
        t = np.clip(((Q - a_f) @ ab) / L2, 0.0, 1.0)
        d = Q - (a_f + t[:, None] * ab)
        hit[idx[np.einsum('ij,ij->i', d, d) < float(r * r)]] = True
    return hit


def inside_boxes(P, boxes, margin):
    """True for points inside any box (centre, R, size) grown by margin."""
    hit = np.zeros(len(P), bool)
    if len(P) == 0 or not boxes:
        return hit
    for c, R, size in boxes:
        local = (P - c) @ R
        hit |= np.all(np.abs(local) <= np.asarray(size) / 2 + margin, axis=1)
    return hit


def table_height(z, guess, window=0.03):
    """The table is the most common height near where we expect it (1 mm bins)."""
    zz = z[np.abs(z - guess) < window]
    if len(zz) < 200:
        return None
    hist, edges = np.histogram(zz, bins=np.arange(guess - window, guess + window + 1e-4, 0.001))
    k = int(np.argmax(hist))
    sel = zz[(zz >= edges[k] - 0.001) & (zz <= edges[k + 1] + 0.001)]
    return float(np.median(sel))


def height_map(P, region, cell=CELL, pct=0.5):
    """Median height per cell over region (x0, x1, y0, y1): NaN = not seen."""
    x0, x1, y0, y1 = region
    nx, ny = int(math.ceil((x1 - x0) / cell)), int(math.ceil((y1 - y0) / cell))
    ix = ((P[:, 0] - x0) / cell).astype(int)
    iy = ((P[:, 1] - y0) / cell).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    idx = ix[ok] * ny + iy[ok]
    z = P[ok, 2]
    hm = np.full(nx * ny, np.nan)
    if len(idx):
        order = np.lexsort((z, idx))
        idx_s, z_s = idx[order], z[order]
        uniq, start, counts = np.unique(idx_s, return_index=True, return_counts=True)
        pick = start + np.minimum((counts * pct).astype(int), counts - 1)
        hm[uniq] = z_s[pick]
    return hm.reshape(nx, ny)


def frame_to_world(depth, K, R_wc, t_wc, region, *, stride=2, near=0.12, far=2.5, z_min=-0.10, z_max=0.40):
    """One depth image -> Nx3 world points inside region (x0, x1, y0, y1) and z_min..z_max (cached rays)."""
    x0, x1, y0, y1 = region
    h, w = depth.shape[:2]
    fx, fy, cx, cy = float(K[0]), float(K[4]), float(K[2]), float(K[5])
    R_f = np.asarray(R_wc, dtype=np.float32)
    t_f = np.asarray(t_wc, dtype=np.float32)
    rkey = (h, w, stride, round(fx, 2), round(fy, 2), round(cx, 2), round(cy, 2), tuple(np.round(R_f.ravel(), 5)))
    cached_r = _RAY_CACHE.get(rkey)
    if cached_r is None:
        u, v = _uv_grid(h, w, stride)
        ray_w = np.column_stack(((u - np.float32(cx)) / np.float32(fx), (v - np.float32(cy)) / np.float32(fy),
                                 np.ones_like(u))) @ R_f.T
        cached_r = (ray_w[:, 0].copy(), ray_w[:, 1].copy(), ray_w[:, 2].copy())
        if len(_RAY_CACHE) > 32:
            _RAY_CACHE.clear()
        _RAY_CACHE[rkey] = cached_r
    rx, ry, rz = cached_r
    ds = np.asarray(depth[::stride, ::stride], dtype=np.float32).ravel()
    wz = rz * ds + t_f[2]
    ok = np.isfinite(ds) & (ds > near) & (ds < far) & (wz > z_min) & (wz < z_max)
    d = ds[ok]
    wx, wy = rx[ok] * d + t_f[0], ry[ok] * d + t_f[1]
    wz = wz[ok]
    keep = (wx >= x0) & (wx < x1) & (wy >= y0) & (wy < y1)
    return np.column_stack((wx[keep], wy[keep], wz[keep]))


def fast_frames_to_height_map(
    frames: list[tuple[np.ndarray, list, np.ndarray, tuple]],
    region: tuple[float, float, float, float],
    *,
    cell: float = CELL,
    stride: int = 2,
    near: float = 0.12,
    far: float = 2.5,
    z_min: float = -0.10,
    z_max: float = 0.40,
    z_table_guess: float = -0.008,
    robot_capsules=(),
    fixed_boxes=(),
    fixed_margin: float = FIXED_MARGIN,
) -> tuple[np.ndarray, int, float]:
    """Vectorized < 8 ms CPU 3-camera depth -> world clipped heightmap."""
    x0, x1, y0, y1 = region
    nx, ny = int(math.ceil((x1 - x0) / cell)), int(math.ceil((y1 - y0) / cell))
    inv_cell = np.float32(1.0 / cell)
    wxs, wys, zs = [], [], []

    for depth, K, R_wc, t_wc in frames:
        h, w = depth.shape[:2]
        fx, fy, cx, cy = float(K[0]), float(K[4]), float(K[2]), float(K[5])
        R_f = np.asarray(R_wc, dtype=np.float32)
        t_f = np.asarray(t_wc, dtype=np.float32)
        rkey = (h, w, stride, round(fx, 2), round(fy, 2), round(cx, 2), round(cy, 2), tuple(np.round(R_f.ravel(), 5)))
        cached_r = _RAY_CACHE.get(rkey)
        if cached_r is None:
            u, v = _uv_grid(h, w, stride)
            ux = (u - np.float32(cx)) / np.float32(fx)
            vy = (v - np.float32(cy)) / np.float32(fy)
            ray_w = np.column_stack((ux, vy, np.ones_like(ux))) @ R_f.T
            cached_r = (ray_w[:, 0].copy(), ray_w[:, 1].copy(), ray_w[:, 2].copy())
            if len(_RAY_CACHE) > 32:
                _RAY_CACHE.clear()
            _RAY_CACHE[rkey] = cached_r
        rx, ry, rz = cached_r

        ds = np.asarray(depth[::stride, ::stride], dtype=np.float32).ravel()
        wz_all = rz * ds + t_f[2]
        ok = np.isfinite(ds) & (ds > near) & (ds < far) & (wz_all > z_min) & (wz_all < z_max)
        if not np.any(ok):
            continue
        z_ok = ds[ok]
        wx = rx[ok] * z_ok + t_f[0]
        wy = ry[ok] * z_ok + t_f[1]
        wz = wz_all[ok]
        in_roi = (wx >= x0) & (wx < x1) & (wy >= y0) & (wy < y1)
        if not np.any(in_roi):
            continue
        wxs.append(wx[in_roi])
        wys.append(wy[in_roi])
        zs.append(wz[in_roi])

    if not zs:
        return np.full((nx, ny), np.nan, dtype=np.float32), 0, float(z_table_guess)

    wx = np.concatenate(wxs)
    wy = np.concatenate(wys)
    wz = np.concatenate(zs)

    if robot_capsules or fixed_boxes:
        P_all = np.column_stack((wx, wy, wz))
        keep = np.ones(len(P_all), dtype=bool)
        if robot_capsules:
            keep &= ~near_segments(P_all, robot_capsules)
        if fixed_boxes:
            keep &= ~inside_boxes(P_all, fixed_boxes, fixed_margin)
        wx, wy, wz = wx[keep], wy[keep], wz[keep]

    n_pts = int(len(wz))
    if n_pts == 0:
        return np.full((nx, ny), np.nan, dtype=np.float32), 0, float(z_table_guess)

    zt = table_height(wz, z_table_guess)
    z_table_est = float(zt) if zt is not None else float(z_table_guess)

    ix = ((wx - np.float32(x0)) * inv_cell).astype(np.int32)
    iy = ((wy - np.float32(y0)) * inv_cell).astype(np.int32)
    ok_cell = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    idx = ix[ok_cell] * ny + iy[ok_cell]
    z_rel = wz[ok_cell] - np.float32(z_table_est)

    counts = np.bincount(idx, minlength=nx * ny)
    sums = np.bincount(idx, weights=z_rel, minlength=nx * ny)
    hm = np.full(nx * ny, np.nan, dtype=np.float32)
    m = counts > 0
    hm[m] = (sums[m] / counts[m]).astype(np.float32)
    return hm.reshape(nx, ny), n_pts, z_table_est


def is_semantic_gripper_leak(
    cx_world: float,
    cy_world: float,
    gripper_world,
    *,
    top_world: float | None = None,
    z_table: float | None = None,
    radius_m: float = GRIPPER_LEAK_RADIUS_M,
    ground_m: float = GRIPPER_LEAK_GROUND_M,
    z_tol_m: float = GRIPPER_LEAK_Z_TOL_M,
) -> bool:
    """True when an uncorroborated depth blob is really the gripper (ground-gated so grounded blocks stay)."""
    for g in gripper_world:
        gx, gy = float(g[0]), float(g[1])
        if math.hypot(float(cx_world) - gx, float(cy_world) - gy) > float(radius_m):
            continue
        if top_world is not None:
            if z_table is not None and float(top_world) - float(z_table) <= float(ground_m):
                continue
            if len(g) >= 3 and float(top_world) < float(g[2]) - float(z_tol_m):
                continue
        return True
    return False


def suppress_wp3_footprints(
    hm: np.ndarray,
    region: tuple[float, float, float, float],
    wp3_boxes,
    *,
    pad_m: float = HYBRID_PAD_M,
    pad_z_m: float = HYBRID_PAD_Z_M,
    z_table: float | None = None,
    cell: float = CELL,
) -> np.ndarray:
    """Trap T4 height-gated hybrid mask: suppress cells within pad_m of corroborated wp3_* blocks up to top+pad_z."""
    if not wp3_boxes:
        return hm
    out = hm.copy()
    x0, _, y0, _ = region
    nx, ny = out.shape
    gx = x0 + (np.arange(nx, dtype=np.float32) + 0.5) * cell
    gy = y0 + (np.arange(ny, dtype=np.float32) + 0.5) * cell
    XX, YY = np.meshgrid(gx, gy, indexing='ij')
    for b in wp3_boxes:
        top_z = None
        if isinstance(b, dict):
            cx, cy = float(b['cx']), float(b['cy'])
            hx, hy = float(b['lx']) * 0.5 + pad_m, float(b['ly']) * 0.5 + pad_m
            yaw = float(b.get('yaw', 0.0))
            top_z = b.get('top_z')
        else:
            cx, cy, lx, ly, yaw = (float(v) for v in b[:5])
            hx, hy = lx * 0.5 + pad_m, ly * 0.5 + pad_m
            if len(b) >= 6:
                top_z = b[5]
        dx = XX - cx
        dy = YY - cy
        c, s = math.cos(-yaw), math.sin(-yaw)
        lx_p = c * dx - s * dy
        ly_p = s * dx + c * dy
        sel = (np.abs(lx_p) <= hx) & (np.abs(ly_p) <= hy)
        if top_z is not None and z_table is not None:
            with np.errstate(invalid='ignore'):
                sel &= ~(out > (float(top_z) - float(z_table) + float(pad_z_m)))
        out[sel] = np.nan
    return out


def fill_gaps(h, passes=3):
    h = h.astype(np.float32, copy=True)
    for _ in range(passes):
        seen = np.isfinite(h).astype(np.float32)
        if seen.all():
            break
        val = np.where(seen > 0, h, 0.0).astype(np.float32)
        num = cv2.blur(val, (3, 3), borderType=cv2.BORDER_CONSTANT)
        den = cv2.blur(seen, (3, 3), borderType=cv2.BORDER_CONSTANT)
        fill = (seen == 0) & (den >= 3.0 / 9.0)
        h[fill] = num[fill] / den[fill]
    return h


def spread(x):
    q1, q3 = np.percentile(x, [25, 75])
    return float(q3 - q1) / 1.35


def solid_cells(reg, h, bottom, top, seen):
    core = reg & seen & (np.where(seen, h, 0.0) >= bottom + 0.35 * (top - bottom))
    c = np.argwhere(core)
    return c if len(c) >= 3 else np.argwhere(reg)


def box_from_cells(cells, region, cell=CELL, inset_m: float = DEFAULT_INSET_M):
    """Cells (k x 2 indices) -> (cx, cy, length_x, length_y, yaw) with 1.5 mm per-side bloom inset."""
    x0, _, y0, _ = region
    pts = np.stack([x0 + (cells[:, 0] + 0.5) * cell, y0 + (cells[:, 1] + 0.5) * cell], axis=1).astype(np.float32)
    (cx, cy), (w, h), ang = cv2.minAreaRect(pts)
    lx = max(cell, float(w) + cell - 2.0 * inset_m)
    ly = max(cell, float(h) + cell - 2.0 * inset_m)
    return float(cx), float(cy), lx, ly, math.radians(ang)


def find_objects(h, region, cell=CELL, min_h=MIN_H, step=LAYER_STEP, flat_std=FLAT_STD,
                 min_cells=MIN_CELLS, inset_m: float = DEFAULT_INSET_M, fill_passes: int = 3):
    h = fill_gaps(h, passes=fill_passes)
    seen = np.isfinite(h)
    mask = (np.where(seen, h, 0.0) > min_h).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    mask &= seen.astype(np.uint8)
    n, lab = cv2.connectedComponents(mask, connectivity=8)
    out = []
    for k in range(1, n):
        reg = lab == k
        cells = np.argwhere(reg)
        if len(cells) < min_cells:
            continue
        H = h[reg & seen]
        if len(H) < min_cells:
            continue
        base = float(np.percentile(H, 35))
        top_mask = (reg & (np.where(seen, h, 0.0) > base + step)).astype(np.uint8)
        base_cells = reg & (top_mask == 0)
        n_top = int(top_mask.sum())
        flat = base_cells.sum() >= max(min_cells, 0.3 * reg.sum()) and spread(h[base_cells & seen]) < flat_std
        if n_top >= min_cells and flat:
            hv = np.where(seen, h, 0.0)
            band = max(0.003, 0.3 * base)
            base_core = reg & seen & (np.abs(hv - base) < band)
            cx, cy, lx, ly, yaw = box_from_cells(np.argwhere(base_core), region, cell, inset_m=inset_m)
            out.append(dict(kind='base', cx=cx, cy=cy, lx=lx, ly=ly, yaw=yaw, bottom=0.0, top=base, cells=len(cells)))
            m, tl = cv2.connectedComponents(top_mask, connectivity=8)
            for j in range(1, m):
                child = tl == j
                tc = np.argwhere(child)
                if len(tc) < min_cells:
                    continue
                ttop = float(np.percentile(h[child & seen], 90))
                ring = cv2.dilate(child.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool) & ~child & seen
                on_base = ring.any() and float(np.median(hv[ring])) > 0.5 * base
                bottom = base if on_base else 0.0
                cx, cy, lx, ly, yaw = box_from_cells(solid_cells(child, h, bottom, ttop, seen), region, cell, inset_m=inset_m)
                out.append(dict(kind='top' if on_base else 'single', cx=cx, cy=cy, lx=lx, ly=ly, yaw=yaw,
                                bottom=bottom, top=ttop, cells=len(tc)))
        else:
            top = float(np.percentile(H, 90))
            cx, cy, lx, ly, yaw = box_from_cells(solid_cells(reg, h, 0.0, top, seen), region, cell, inset_m=inset_m)
            out.append(dict(kind='single', cx=cx, cy=cy, lx=lx, ly=ly, yaw=yaw, bottom=0.0, top=top, cells=len(cells)))
    return out


class Tracker:
    """Stable `obj_<n>` IDs (v9.2): a detection becomes an object only after CONFIRM_HITS consecutive updates and is
    removed after DROP_MISSES consecutive misses (hysteresis). Matching: nearest centroid within max(30 mm, half the
    object's size) or footprint overlap (IoU >= 0.2). Names are given at confirmation, so noise never uses up ids.
    forget_s is a backstop for a stalled pipeline (no update at all for that long)."""

    PUB_KEYS = ('cx', 'cy', 'lx', 'ly', 'yaw', 'bottom', 'top', 'z0', 'kind')

    def __init__(self, forget_s=1.5, alpha=TRACK_ALPHA, confirm=CONFIRM_HITS, drop=DROP_MISSES, hold=True):
        self.objs = {}              # key -> track; key is 'obj_<n>' once confirmed, '_t<n>' before
        self.next = 1
        self._tent = 1
        self.forget_s, self.alpha = forget_s, alpha
        self.confirm, self.drop = int(confirm), int(drop)
        self.hold = hold

    @staticmethod
    def _yaw_diff(a, b, square):
        period = math.pi / 2 if square else math.pi
        return abs((a - b + period / 2) % period - period / 2)

    def _held(self, o):
        """v9.3: the box as published. It follows the smoothed estimate only when that leaves the deadband (pose
        and size within depth noise -> the published box does not move at all). 'ver' counts real changes."""
        pub = o.get('pub')
        if pub is None or not self.hold:
            o['pub'] = {k: o[k] for k in self.PUB_KEYS if k in o}
            o['ver'] = o.get('ver', 0) + 1
            return o['pub']
        square = abs(o['lx'] - o['ly']) < max(0.012, 0.3 * max(o['lx'], o['ly']))
        h_tol = max(HOLD_SIZE_M, HOLD_HEIGHT_FRAC * (pub['top'] - pub['bottom']))
        s_tol = max(HOLD_SIZE_M, HOLD_SIZE_FRAC * max(pub['lx'], pub['ly']))
        moved = (math.hypot(o['cx'] - pub['cx'], o['cy'] - pub['cy']) > max(HOLD_POS_M, 0.5 * HOLD_SIZE_FRAC * max(pub['lx'], pub['ly'])) or
                 max(abs(o['lx'] - pub['lx']), abs(o['ly'] - pub['ly'])) > s_tol or
                 abs((o['top'] - o['bottom']) - (pub['top'] - pub['bottom'])) > h_tol or
                 abs((o.get('z0') or 0.0) + o['bottom'] - (pub.get('z0') or 0.0) - pub['bottom']) > HOLD_SIZE_M or
                 math.degrees(self._yaw_diff(o['yaw'], pub['yaw'], square)) > HOLD_YAW_DEG)
        grew = (o['top'] - o['bottom']) - (pub['top'] - pub['bottom']) > h_tol     # taller: show at once (safe side)
        o['pend'] = o.get('pend', 0) + 1 if moved else 0
        if grew or o['pend'] >= HOLD_PERSIST:   # other changes must last: a few odd frames do not move the box
            o['pub'] = {k: o[k] for k in self.PUB_KEYS if k in o}
            o['ver'] = o.get('ver', 0) + 1
            o['pend'] = 0
        else:
            o['pub']['kind'] = o['kind']
        return o['pub']

    @staticmethod
    def _iou(a, b):
        """IoU of the two footprints' world-axis bounding boxes (yaw taken into account)."""
        def aabb(o):
            c, s = abs(math.cos(o['yaw'])), abs(math.sin(o['yaw']))
            hx, hy = (c * o['lx'] + s * o['ly']) / 2, (s * o['lx'] + c * o['ly']) / 2
            return o['cx'] - hx, o['cx'] + hx, o['cy'] - hy, o['cy'] + hy
        ax0, ax1, ay0, ay1 = aabb(a)
        bx0, bx1, by0, by1 = aabb(b)
        iw, ih = max(0.0, min(ax1, bx1) - max(ax0, bx0)), max(0.0, min(ay1, by1) - max(ay0, by0))
        inter = iw * ih
        union = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter
        return inter / union if union > 0 else 0.0

    def _match(self, d, used):
        best, score = None, None
        for key, o in self.objs.items():
            if key in used or (o['kind'] == 'top') != (d['kind'] == 'top'):
                continue
            dist = math.hypot(o['cx'] - d['cx'], o['cy'] - d['cy'])
            gate = max(0.03, 0.5 * min(max(o['lx'], o['ly']), 0.10))
            iou = self._iou(o, d)
            if dist > gate and iou < 0.2:
                continue
            sc = dist - 0.05 * iou + (0.0 if key.startswith('obj_') else 0.001)   # prefer confirmed tracks on ties
            if score is None or sc < score:
                best, score = key, sc
        return best

    @staticmethod
    def _covered(a, b):
        """Share of a's world-axis footprint box covered by b's (v9.5 ghost test)."""
        def aabb(o):
            c, s = abs(math.cos(o['yaw'])), abs(math.sin(o['yaw']))
            hx, hy = (c * o['lx'] + s * o['ly']) / 2, (s * o['lx'] + c * o['ly']) / 2
            return o['cx'] - hx, o['cx'] + hx, o['cy'] - hy, o['cy'] + hy
        ax0, ax1, ay0, ay1 = aabb(a)
        bx0, bx1, by0, by1 = aabb(b)
        inter = max(0.0, min(ax1, bx1) - max(ax0, bx0)) * max(0.0, min(ay1, by1) - max(ay0, by0))
        area = (ax1 - ax0) * (ay1 - ay0)
        return inter / area if area > 0 else 0.0

    def _reacquire(self, d, used, evidence):
        """v9.5 + 8 Dec review: re-acquire a slid/nudged confirmed track ONLY when its old spot is visibly 'empty'.
        Filters non-empty/occluded candidates INSIDE the loop so a nearby occluded cube never blocks a visible slid
        cube, and an 'unclear' noisy track never steals a newly placed adjacent cube's ID."""
        if evidence is None:
            return None
        best, bd = None, None
        dsz = max(d['lx'], d['ly'])
        for key, o in self.objs.items():
            if key in used or not key.startswith('obj_') or (o['kind'] == 'top') != (d['kind'] == 'top'):
                continue
            osz = max(o['lx'], o['ly'])
            if abs(dsz - osz) > REACQ_SIZE_FRAC * max(dsz, osz) or \
                    abs((d['top'] - d['bottom']) - (o['top'] - o['bottom'])) > max(0.010, 0.3 * (o['top'] - o['bottom'])):
                continue
            dist = math.hypot(o['cx'] - d['cx'], o['cy'] - d['cy'])
            if dist > max(REACQ_MIN_M, REACQ_SIZE_MULT * min(osz, 0.10)) or (bd is not None and dist >= bd):
                continue
            if evidence(o) == 'occluded':
                continue
            best, bd = key, dist
        return best

    def adopt(self, oid, box, now):
        """v9.4: an object the gripper just released: track it (confirmed, same id) where the twin put it down."""
        o = dict(box, seen=CONFIRM_HITS, hits=CONFIRM_HITS, score=CONFIRM_HITS, misses=0, last=now, cells=box.get('cells', 50))
        o.pop('pub', None)
        self.objs[oid] = o
        if oid.startswith('obj_'):
            try:
                self.next = max(self.next, int(oid.split('_')[1]) + 1)
            except ValueError:
                pass

    def update(self, dets, now, evidence=None, held=()):
        """evidence(track) -> 'empty' | 'occluded' | 'unclear' for a track with no detection this update (v9.4);
        None = every miss counts (old behaviour). held: ids the gripper holds (left untouched)."""
        used = set(k for k in held if k in self.objs)
        for d in sorted(dets, key=lambda d: -d['cells']):
            key = self._match(d, used)
            if key is None:
                key = self._reacquire(d, used, evidence)
                if key is not None:                      # v9.5: same object moved (slide / nudge): jump, keep its id
                    o = self.objs[key]
                    for k in ('cx', 'cy', 'lx', 'ly', 'yaw', 'bottom', 'top', 'z0', 'kind', 'cells'):
                        if k in d:
                            o[k] = d[k]
                    o.pop('pub', None)                   # publish the new pose at once
            if key is None:
                key = f'_t{self._tent}'
                self._tent += 1
                self.objs[key] = dict(d, seen=0, hits=0, misses=0, score=0, last=now)
            else:
                o = self.objs[key]
                if o.get('occl_frac', 0.0) > 0.3 and d['lx'] * d['ly'] < 0.7 * o['lx'] * o['ly']:
                    # partly hidden (arm in the way): a smaller part-view must not shrink or shift the box
                    o['seen'] += 1
                    o['hits'] += 1
                    o['score'] = min(SCORE_MAX, o.get('score', 0) + 1)
                    o['misses'], o['last'], o['occluded'] = 0, now, True
                    used.add(key)
                    continue
                a = self.alpha
                dy = (d['yaw'] - o['yaw'] + math.pi / 2) % math.pi - math.pi / 2
                if abs(dy) > math.pi / 4 and abs(d['lx'] - o['ly']) < abs(d['lx'] - o['lx']):
                    d = dict(d, lx=d['ly'], ly=d['lx'])
                    dy = (d['yaw'] + math.pi / 2 - o['yaw'] + math.pi / 2) % math.pi - math.pi / 2
                if abs(o['lx'] - o['ly']) < max(0.012, 0.3 * max(o['lx'], o['ly'])):   # near-square: yaw mod 90 deg
                    dy = (dy + math.pi / 4) % (math.pi / 2) - math.pi / 4
                for k in ('cx', 'cy', 'lx', 'ly', 'bottom', 'top', 'z0'):
                    if k in d and k in o:
                        o[k] = (1 - a) * o[k] + a * d[k]
                o['yaw'] += a * dy
                o['kind'], o['cells'] = d['kind'], d['cells']
            o = self.objs[key]
            o['seen'] += 1
            o['hits'] += 1
            o['score'] = min(SCORE_MAX, o.get('score', 0) + 1)
            o['misses'] = 0
            o['unclear_n'] = 0
            o['last'] = now
            o['occluded'] = False
            used.add(key)
        gone = []
        matched = [self.objs[k] for k in used if k in self.objs and k not in held]
        for key, o in list(self.objs.items()):
            confirmed = key.startswith('obj_')
            if key not in used:
                ev = evidence(o) if (evidence is not None and confirmed) else 'empty'   # permanence: confirmed only
                if ev != 'empty' and confirmed and any(self._covered(o, m) >= SUPERSEDE_FRAC for m in matched):
                    ev = 'empty'               # v9.5: its spot is taken by an object seen now (a slide / re-split)
                if ev == 'unclear':
                    o['unclear_n'] = o.get('unclear_n', 0) + 1
                    if o['unclear_n'] > UNCLEAR_MAX:
                        ev = 'empty'           # v9.5: seen but never detected again: not hidden, a ghost
                else:
                    o['unclear_n'] = 0
                if ev == 'empty':
                    o['misses'] += 1
                    o['score'] = o.get('score', 0) - (1 if confirmed else 2)   # a new one must be there 2 in 3
                    o['occluded'] = False
                else:                                  # hidden or unclear: keep it where it was (permanence)
                    o['occluded'] = True
                    o['last'] = now
            drop = (confirmed and o['misses'] >= self.drop) or (not confirmed and o.get('score', 0) <= 0) or \
                (evidence is None and now - o['last'] > self.forget_s)
            if confirmed and evidence is None:
                drop = drop or o['misses'] >= min(self.drop, 3)
            if drop and key not in held:
                del self.objs[key]
                gone.append(key)
        for key in [k for k, o in self.objs.items() if not k.startswith('obj_') and o.get('score', 0) >= self.confirm]:
            o = self.objs.pop(key)
            self.objs[f'obj_{self.next}'] = o
            self.next += 1
        shown = {}
        for k, o in self.objs.items():
            if k.startswith('obj_'):
                shown[k] = dict(o, **self._held(o))
        return shown, [k for k in gone if k.startswith('obj_')]


# ------------------------------------------------------------------------------------------------ v9.2 pipeline
def fit_plane_ransac(P, iters=120, thr=0.003, max_pts=4000, rng=None):
    """z = a x + b y + c through the dominant plane of P (RANSAC + least squares on inliers).
    Returns (a, b, c, rms, n_inliers) or None."""
    if len(P) < 60:
        return None
    rng = rng if rng is not None else np.random.default_rng(0)
    if len(P) > max_pts:
        P = P[rng.choice(len(P), max_pts, replace=False)]
    P = np.asarray(P, dtype=np.float64)
    A = np.column_stack((P[:, 0], P[:, 1], np.ones(len(P))))
    best, best_n = None, 0
    for _ in range(iters):
        idx = rng.choice(len(P), 3, replace=False)
        try:
            coef = np.linalg.solve(A[idx], P[idx, 2])
        except np.linalg.LinAlgError:
            continue
        if math.hypot(coef[0], coef[1]) > math.tan(math.radians(15)):
            continue
        n = int(np.count_nonzero(np.abs(A @ coef - P[:, 2]) < thr))
        if n > best_n:
            best, best_n = coef, n
    if best is None or best_n < 40:
        return None
    inl = np.abs(A @ best - P[:, 2]) < thr
    coef, *_ = np.linalg.lstsq(A[inl], P[inl, 2], rcond=None)
    rms = float(np.sqrt(np.mean((A[inl] @ coef - P[inl, 2]) ** 2)))
    return float(coef[0]), float(coef[1]), float(coef[2]), rms, int(inl.sum())


def level_camera(P, z_ref, area, *, window=LEVEL_WINDOW, max_offset=LEVEL_MAX_OFFSET,
                 max_tilt_deg=LEVEL_MAX_TILT_DEG, min_inliers=300):
    """Per-camera levelling: fit this camera's view of the support surface inside `area` and return the correction
    that puts it at z_ref, flat.

    area = (cx, cy, half_x, half_y, yaw) in world. Points within `window` of z_ref take part (things standing on the
    surface and the floor beside a raised board are excluded by the window and by RANSAC).
    Returns dict(ok, a, b, c, offset_mm, tilt_deg, rms_mm, n, why); ok=False -> do not use this camera's correction
    (why says so); 'refused' is set when the camera is beyond the caps (it should not be merged)."""
    cx, cy, hx, hy, yaw = area
    c_, s_ = math.cos(yaw), math.sin(yaw)
    dx, dy = P[:, 0] - cx, P[:, 1] - cy
    lx, ly = c_ * dx + s_ * dy, -s_ * dx + c_ * dy
    in_area = (np.abs(lx) <= hx) & (np.abs(ly) <= hy) & (np.abs(P[:, 2] - z_ref) < 0.10)
    sel = in_area & (np.abs(P[:, 2] - z_ref) < window)
    out = dict(ok=False, refused=False, a=0.0, b=0.0, c=0.0, offset_mm=0.0, tilt_deg=0.0, rms_mm=0.0, n=int(sel.sum()),
               why='')
    n_area = int(in_area.sum())
    if n_area >= 1000 and out['n'] < 0.25 * n_area:
        out['refused'] = True           # it sees the patch, but not where the surface is: beyond the window
        out['why'] = f'surface not within {window * 1000:.0f} mm of {z_ref * 1000:+.1f} mm ({out["n"]}/{n_area} pts)'
        return out
    if out['n'] < min_inliers:
        out['why'] = f'too few surface points ({out["n"]})'
        return out
    fit = fit_plane_ransac(P[sel])
    if fit is None or fit[4] < min_inliers:
        out['why'] = 'no plane'
        return out
    a, b, c, rms, n = fit
    offset = a * cx + b * cy + c - z_ref
    tilt = math.degrees(math.atan(math.hypot(a, b)))
    out.update(a=a, b=b, c=c - z_ref, offset_mm=offset * 1000.0, tilt_deg=tilt, rms_mm=rms * 1000.0, n=n)
    if abs(offset) > max_offset or tilt > max_tilt_deg:
        out['refused'] = True
        out['why'] = f'correction beyond caps ({offset * 1000:+.1f} mm, {tilt:.2f} deg)'
        return out
    out['ok'] = True
    return out


def apply_level(P, corr):
    """Subtract a camera's plane error (from level_camera) from its points' heights."""
    if not corr or not corr.get('ok'):
        return P
    Q = np.array(P, dtype=np.float32, copy=True)
    Q[:, 2] -= (corr['a'] * Q[:, 0] + corr['b'] * Q[:, 1] + corr['c']).astype(np.float32)
    return Q


def clip_region(P, region):
    x0, x1, y0, y1 = region
    return P[(P[:, 0] >= x0) & (P[:, 0] < x1) & (P[:, 1] >= y0) & (P[:, 1] < y1)]


def nanmedian0(stack):
    """Median over axis 0 ignoring NaN (NaN where all are NaN), without numpy's per-slice warnings (fast)."""
    st = np.sort(stack, axis=0)                     # NaN sort last
    n = np.isfinite(stack).sum(0)
    lo = np.clip((n - 1) // 2, 0, None)
    hi = np.clip(n // 2, 0, None)
    a = np.take_along_axis(st, lo[None], 0)[0]
    b = np.take_along_axis(st, hi[None], 0)[0]
    return np.where(n > 0, 0.5 * (a + b), np.nan)


def height_map_fast(P, region, cell=CELL):
    """Median height per cell (as height_map, pct 0.5) with one argsort on a combined key."""
    x0, x1, y0, y1 = region
    nx, ny = int(math.ceil((x1 - x0) / cell)), int(math.ceil((y1 - y0) / cell))
    ix = ((P[:, 0] - x0) / cell).astype(np.int64)
    iy = ((P[:, 1] - y0) / cell).astype(np.int64)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    idx = ix[ok] * ny + iy[ok]
    z = P[ok, 2].astype(np.float64)
    hm = np.full(nx * ny, np.nan)
    if len(idx):
        zn = (z - z.min()) / (np.ptp(z) + 1e-9) * 0.999          # 0..0.999: sorts z inside each cell
        order = np.argsort(idx + zn)
        idx_s, z_s = idx[order], z[order]
        start = np.flatnonzero(np.r_[True, idx_s[1:] != idx_s[:-1]])
        counts = np.diff(np.r_[start, len(idx_s)])
        hm[idx_s[start]] = z_s[start + (counts - 1) // 2]
    return hm.reshape(nx, ny)


def rect_mask(shape, region, rect, pad=0.0, cell=CELL):
    """Cells inside a rotated rectangle rect=(cx, cy, lx, ly, yaw) grown by pad."""
    x0, _, y0, _ = region
    nx, ny = shape
    gx = x0 + (np.arange(nx) + 0.5) * cell
    gy = y0 + (np.arange(ny) + 0.5) * cell
    XX, YY = np.meshgrid(gx, gy, indexing='ij')
    cx, cy, lx, ly, yaw = rect
    c, s = math.cos(yaw), math.sin(yaw)
    u = c * (XX - cx) + s * (YY - cy)
    v = -s * (XX - cx) + c * (YY - cy)
    return (np.abs(u) <= lx / 2 + pad) & (np.abs(v) <= ly / 2 + pad)


def rect_mask_points(P, rect, pad=0.0):
    cx, cy, lx, ly, yaw = rect
    c, s = math.cos(yaw), math.sin(yaw)
    u = c * (P[:, 0] - cx) + s * (P[:, 1] - cy)
    v = -s * (P[:, 0] - cx) + c * (P[:, 1] - cy)
    return (np.abs(u) <= lx / 2 + pad) & (np.abs(v) <= ly / 2 + pad)


def detect_board(hw, region, z_board, *, tol=0.006, min_area=BOARD_MIN_AREA, near=None, cell=CELL):
    """The raised board: the biggest flat patch at height z_board (holes where things stand on it are filled).
    hw: merged world-z height map. Returns (cx, cy, lx, ly, yaw) or None."""
    seen = np.isfinite(hw)
    cand = (seen & (np.abs(np.where(seen, hw, -9.0) - z_board) < tol)).astype(np.uint8)
    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))     # cut thin bridges to table noise
    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(cand, connectivity=4)
    if n <= 1:
        return None
    best, best_score = None, 0.0
    for k in range(1, n):
        area = stats[k, cv2.CC_STAT_AREA] * cell * cell
        if area < min_area:
            continue
        score = area
        if near is not None:
            cells = np.argwhere(lab == k)
            ccx = region[0] + (cells[:, 0].mean() + 0.5) * cell
            ccy = region[2] + (cells[:, 1].mean() + 0.5) * cell
            score /= 1.0 + 5.0 * math.hypot(ccx - near[0], ccy - near[1])
        if score > best_score:
            best, best_score = k, score
    if best is None:
        return None
    comp = (lab == best).astype(np.uint8)
    contours, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    filled = np.zeros_like(comp)
    cv2.drawContours(filled, contours, -1, 1, thickness=-1)
    cells = np.argwhere(filled > 0)
    return box_from_cells(cells, region, cell, inset_m=0.0)


SUPPORT_IDS = ('table', 'safety_floor', 'board')


def is_support_box(obj_id, centre_z, size_z):
    """Boxes that ARE the surface things stand on (table, the floor guard, the board fixture): never mask points in
    them (v9.2: the 1 m floor guard + 15 mm margin used to delete every point below +8 mm, incl. the real table)."""
    return obj_id in SUPPORT_IDS or centre_z + size_z / 2 <= bs.Z_FLOOR + 0.003


def fixed_boxes_from_model():
    """(centre, R, size) of the fixed scene parts as build_scene models them (offline replay; live uses MoveIt)."""
    out = []
    for oid, size, centre, _ in bs.scene_boxes():
        if oid == 'jenga_block' or is_support_box(oid, centre[2], size[2]):
            continue
        out.append((np.asarray(centre, float), np.eye(3), np.asarray(size, float)))
    return out


def inside_walls(region):
    """v9.2: clip the watched region to the inside of the fence walls (things beyond the walls are not reachable and
    are the bench clutter that made extra boxes: E-stop, power box sides, camera tripods)."""
    if not getattr(bs, 'FENCE', False):
        return region
    fx0, fx1, fy0, fy1 = bs.fence_rect()
    x0, x1, y0, y1 = region
    return (max(x0, fx0), min(x1, fx1), max(y0, fy0), min(y1, fy1))


def table_region():
    for oid, size, centre, _ in bs.scene_boxes():
        if oid == 'table':
            return inside_walls((centre[0] - size[0] / 2 + 0.01, centre[0] + size[0] / 2 - 0.01,
                                 centre[1] - size[1] / 2 + 0.01, centre[1] + size[1] / 2 - 0.01))
    return inside_walls((0.05, 0.85, -0.45, 0.45))


class DepthPipeline:
    """v9.2 phantom-free depth objects. Per update:
      1. per-camera levelling (refit every LEVEL_PERIOD_S while the arm is still; cameras beyond the caps refused),
      2. the support map: the table, and inside the raised board's footprint the board top,
      3. per-camera height maps above the support; a cell is occupied only if >= 2 of the cameras that see it agree
         (one camera alone: SINGLE_VIEW_FACTOR x min height),
      4. find_objects + the hysteresis Tracker (stable ids).
    clouds: {camera name: Nx3 world points, robot and fixed parts already removed}."""

    def __init__(self, region, *, z_floor=bs.Z_FLOOR, min_h=MIN_H, min_cells=MIN_CELLS, board_mode='auto',
                 level=True, log=print, tracker=None, level_half=LEVEL_AREA_HALF):
        self.region = region
        self.z_floor = float(z_floor)
        self.z_table = float(z_floor)
        self.min_h, self.min_cells = float(min_h), int(min_cells)
        self.board_mode = board_mode
        self.level_on = level
        self.level_half = level_half
        self.log = log
        self.corr = {}                 # camera -> level_camera() result
        self.corr_t = {}               # camera -> time of fit
        self.corr_key = {}             # camera -> pose key of the fit (wrist: joint angles)
        self.board = None              # (cx, cy, lx, ly, yaw) smoothed
        self.board_hits = 0
        self.board_top = None
        self.tracker = tracker or Tracker()
        self.status = {}
        self.last = {}
        self._zt_n = 0

    def _table_level(self, used, area, z_ref):
        """Most common height of the bare table: outside the levelling patch / board, between z_floor - 30 mm and
        (with a touch-off) 4 mm under the board top. None when the table is not seen."""
        zs = []
        for P in used.values():
            if z_ref is not None:
                out = ~rect_mask_points(P, self.board if self.board is not None else
                                        (area[0], area[1], 2 * area[2], 2 * area[3], area[4]))
                zs.append(P[out, 2])
            else:
                zs.append(P[:, 2])
        z = np.concatenate(zs) if zs else np.zeros(0)
        lo = self.z_floor - 0.03
        hi = (z_ref - 0.004) if z_ref is not None else self.z_floor + 0.03
        z = z[(z > lo) & (z < hi)]
        if len(z) < 200 or hi - lo < 0.003:
            return None
        hist, edges = np.histogram(z, bins=np.arange(lo, hi + 1e-4, 0.001))
        k = int(np.argmax(hist))
        sel = z[(z >= edges[k] - 0.001) & (z <= edges[k + 1] + 0.001)]
        return float(np.median(sel))

    # -- levelling
    def _level_area(self, table_pose):
        if table_pose is not None:
            T = np.asarray(table_pose, float)
            return (T[0, 3], T[1, 3], self.level_half[0], self.level_half[1], math.atan2(T[1, 0], T[0, 0])), T[2, 3]
        x0, x1, y0, y1 = self.region
        return ((x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2, 0.0), None

    def _relevel(self, clouds, now, arm_still, table_pose, pose_keys):
        area, z_ref = self._level_area(table_pose)
        if z_ref is None:               # no touch-off: level everyone to the cameras' consensus table height
            hs = [table_height(P[:, 2], self.z_floor) for P in clouds.values() if len(P)]
            hs = [h for h in hs if h is not None]
            if not hs:
                return area, None
            z_ref = float(np.median(hs))
        for name, P in clouds.items():
            key = pose_keys.get(name)
            stale_pose = key is not None and (name not in self.corr_key or self.corr_key[name] is None or
                                              np.max(np.abs(np.asarray(key) - np.asarray(self.corr_key[name]))) > 0.03)
            due = name not in self.corr or now - self.corr_t.get(name, -1e9) > LEVEL_PERIOD_S or stale_pose
            if not due or not arm_still:
                if stale_pose and name in self.corr:
                    self.corr[name] = dict(self.corr[name], ok=False, why='camera moved since its levelling')
                continue
            c = level_camera(P, z_ref, area)
            prev = self.corr.get(name)
            if c['ok'] or c['refused'] or prev is None:
                self.corr[name] = c
                self.corr_t[name], self.corr_key[name] = now, key
                if c['ok']:
                    self.log(f'level {name}: {c["offset_mm"]:+.1f} mm, tilt {c["tilt_deg"]:.2f} deg, '
                             f'rms {c["rms_mm"]:.1f} mm ({c["n"]} pts) -> corrected to {z_ref * 1000:+.1f} mm')
                else:
                    self.log(f'level {name}: {"REFUSED" if c["refused"] else "not levelled"}: {c["why"]}')
        return area, z_ref

    def update(self, clouds, now, *, arm_still=True, table_pose=None, pose_keys=None, wp3_boxes=None, held=()):
        pose_keys = pose_keys or {}
        clouds = {k: clip_region(np.asarray(P, np.float32), self.region) for k, P in clouds.items()}
        clouds = {k: P for k, P in clouds.items() if len(P)}
        if not clouds:
            return None
        area, z_ref = self._relevel(clouds, now, arm_still, table_pose, pose_keys) if self.level_on else \
            self._level_area(table_pose)
        if self.level_on and table_pose is not None and clouds and \
                all(self.corr.get(n, {}).get('refused') for n in clouds):
            # no camera finds the touched-off surface (board moved or removed, or a simulated table): level the cameras
            # to each other instead, and say so. Being blind would be worse than a less exact reference.
            if not getattr(self, '_warned_ref', False):
                self.log('level: NO camera sees the touched-off surface at %+.1f mm (board moved? recalibrate): '
                         'levelling the cameras to each other instead' % (z_ref * 1000))
                self._warned_ref = True
            self.corr, self.corr_t = {}, {}
            table_pose = None
            area, z_ref = self._relevel(clouds, now, arm_still, None, pose_keys)
        used = {}
        for name, P in clouds.items():
            c = self.corr.get(name)
            if c is not None and c.get('refused'):
                # beyond the caps: its correction is refused and the camera flagged; its data still counts, raw,
                # where another camera agrees (multi-view agreement stops it making objects on its own)
                self.status[name] = f'NOT LEVELLED, REFUSED: {c["why"]}'
                used[name] = P
                continue
            used[name] = apply_level(P, c)
            self.status[name] = ('levelled %+.1f mm %.1f deg' % (c['offset_mm'], c['tilt_deg'])) if c and c.get('ok') \
                else ('not levelled' + (f' ({c["why"]})' if c else ''))
        if not used:
            return None

        # the table level (outside a raised board): most common height between the modelled table and the board
        zt = self._table_level(used, area, z_ref) if table_pose is not None else None
        if zt is not None:
            self.z_table = zt if self._zt_n == 0 else 0.8 * self.z_table + 0.2 * zt
            self._zt_n += 1

        maps = {k: height_map_fast(P, self.region) for k, P in used.items()}
        stack = np.stack(list(maps.values()))
        hw = nanmedian0(stack) if len(stack) > 1 else stack[0]

        # support map: table, or the board top inside the board
        if table_pose is None and z_ref is not None:
            self.z_table = z_ref        # no touch-off: the levelled consensus surface IS the table
        support = np.full(hw.shape, self.z_table, dtype=np.float64)
        raised = table_pose is not None and z_ref is not None and (z_ref - self.z_table) >= BOARD_MIN_STEP and self.board_mode != 'off'
        board_now = None
        if raised:
            tol = min(0.006, 0.45 * (z_ref - self.z_table))       # stay clear of the table level
            board_now = detect_board(hw, self.region, z_ref, tol=tol, near=area[:2])
            if board_now is not None:
                if self.board is None or math.hypot(board_now[0] - self.board[0], board_now[1] - self.board[1]) > 0.05:
                    self.board, self.board_hits = board_now, 1
                else:
                    a = 0.1                     # v9.4: the board barely moves; smooth hard
                    dyaw = (board_now[4] - self.board[4] + math.pi / 4) % (math.pi / 2) - math.pi / 4
                    lx, ly = board_now[2], board_now[3]
                    if abs(lx - self.board[3]) + abs(ly - self.board[2]) < abs(lx - self.board[2]) + abs(ly - self.board[3]):
                        lx, ly = ly, lx
                    self.board = tuple((1 - a) * o + a * n for o, n in zip(self.board[:4], (board_now[0], board_now[1], lx, ly))) \
                        + (self.board[4] + a * dyaw,)
                    self.board_hits += 1
                self.board_top = z_ref
            fp = rect_mask(hw.shape, self.region, self.board, pad=BOARD_EDGE_PAD) if self.board is not None else \
                rect_mask(hw.shape, self.region, (area[0], area[1], 2 * area[2], 2 * area[3], area[4]))
            support[fp] = z_ref
        elif z_ref is not None and self.board is None:
            self.board_top = None

        rel = stack - support[None]
        seen = np.isfinite(rel)
        n_seen = seen.sum(0)
        occ_c = seen & (np.where(seen, rel, 0.0) > self.min_h)
        n_occ = occ_c.sum(0)
        occupied = ((n_seen >= 2) & (n_occ >= 2)) | \
                   ((n_seen == 1) & (np.where(seen, rel, -1.0).max(0) > SINGLE_VIEW_FACTOR * self.min_h))
        h_occ = nanmedian0(np.where(occ_c, rel, np.nan))
        h = np.where(n_seen > 0, 0.0, np.nan)
        h = np.where(occupied, h_occ, h).astype(np.float32)
        wp3_mask = None
        if wp3_boxes:
            h_sup = suppress_wp3_footprints(h, self.region, wp3_boxes, pad_m=HYBRID_PAD_M,
                                            pad_z_m=HYBRID_PAD_Z_M, z_table=self.z_table)
            wp3_mask = np.isnan(h_sup) & ~np.isnan(h)     # cells WP3 explains (its blocks + pad), seen by a camera
            h = h_sup
        # one gap-fill pass only: the unseen shadow behind an object must not bridge it to its neighbour
        dets = find_objects(h, self.region, min_h=self.min_h, min_cells=self.min_cells, fill_passes=1)
        x0, _, y0, _ = self.region
        for d in dets:                  # world height of the surface each object stands on
            i = min(max(int((d['cx'] - x0) / CELL), 0), support.shape[0] - 1)
            j = min(max(int((d['cy'] - y0) / CELL), 0), support.shape[1] - 1)
            d['z0'] = float(support[i, j])
        region = self.region

        def footprint(o):
            r = (o['cx'], o['cy'], max(o['lx'] - 2 * CELL, CELL), max(o['ly'] - 2 * CELL, CELL), o['yaw'])
            return rect_mask(n_seen.shape, region, r)

        def evidence(o):
            """v9.4: why a tracked object has no detection: the cameras see its spot empty, or cannot see it."""
            m = footprint(o)
            n = int(m.sum())
            if n == 0:
                return 'unclear'
            if wp3_mask is not None and (m & wp3_mask).sum() >= WP3_EXPLAINED_FRAC * n:
                return 'empty'          # v9.5 hybrid: a wp3_* block stands here now: retire the obj_ duplicate
            seen = m & (n_seen > 0)
            sf = seen.sum() / n
            o['occl_frac'] = 1.0 - sf
            if sf < SEEN_FRAC_EMPTY:
                return 'occluded'
            occ = (occupied & seen).sum() / max(1, int(seen.sum()))
            return 'empty' if occ < OCC_FRAC_EMPTY else 'unclear'

        for o in self.tracker.objs.values():          # how much of each object the cameras can see right now
            m = footprint(o)
            o['occl_frac'] = 1.0 - float((m & (n_seen > 0)).sum()) / max(1, int(m.sum()))
        shown, gone = self.tracker.update(dets, now, evidence=evidence, held=held)
        self.last = dict(dets=dets, h=h, hw=hw, support=support, n_seen=n_seen, z_ref=z_ref, board_now=board_now)
        return shown, gone

    def board_fixture(self):
        """(cx, cy, lx, ly, yaw, bottom_z, top_z) of the raised board once seen CONFIRM_HITS times, else None."""
        if self.board is None or self.board_hits < CONFIRM_HITS or self.board_top is None:
            return None
        return tuple(self.board) + (self.z_table, self.board_top)


def load_capture(path):
    """A capture_depth.py file -> (clouds_per_frame: list of {camera: Nx3}, capsules, table_pose or None).
    One stream per camera (aligned depth preferred, like the live node)."""
    z = np.load(path)
    streams = [str(s).split(':', 1) for s in z['streams']]
    per_ns = {}
    for i, name in streams:
        ns = name.split('/depth')[0].split('/aligned_depth')[0].rstrip('/').split('/')[-1]
        if ns in per_ns and 'aligned' not in name:
            continue
        keys = sorted((k for k in z.files if k.startswith(f'cam{i}_frame')), key=lambda k: int(k.split('frame')[1]))
        if keys:
            per_ns[ns] = [z[k] for k in keys]
    links = z['arm_links'] if 'arm_links' in z.files else np.full((1, 7), np.nan)
    if np.all(np.isfinite(links)) and len(links) >= 2:
        pts = [(l[:3], quat_to_R(l[3:])) for l in links]
        caps = [(pts[i][0], pts[i + 1][0], ROBOT_RADIUS) for i in range(len(pts) - 1)]
        p, R = pts[-1]
        caps.append((p, p + R[:, 2] * 0.25, GRIPPER_RADIUS))
    else:
        caps = fk_robot_capsules(bs.HOME_Q, ROBOT_RADIUS)   # capture without the arm's TF: assume Home
    T = z['world_to_jenga_table'] if 'world_to_jenga_table' in z.files else None
    n = max(len(v) for v in per_ns.values()) if per_ns else 0
    frames = [{k: v[j % len(v)] for k, v in per_ns.items()} for j in range(n)]
    return frames, caps, T


def replay_capture(path, updates=12, rate=4.0, log=None, **kw):
    """Run the v9.2 pipeline over a capture (frames cycled). Returns (pipeline, history of shown-id sets)."""
    frames, caps, T = load_capture(path)
    fixed = fixed_boxes_from_model()
    pl = DepthPipeline(table_region(), log=log or (lambda *_: None), **kw)
    hist = []
    for it in range(updates):
        clouds = {}
        for k, P in frames[it % len(frames)].items():
            P = P[~near_segments(P, caps)]
            clouds[k] = P[~inside_boxes(P, fixed, FIXED_MARGIN)]
        res = pl.update(clouds, it / rate, table_pose=T)
        hist.append(set(res[0]) if res else set())
    return pl, hist


def main():
    import json
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene, PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import ColorRGBA, String
    from tf2_ros import Buffer, TransformListener
    import calib_store

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cams', nargs='*', default=None)
    ap.add_argument('--rate', type=float, default=4.0)
    ap.add_argument('--min-height-mm', type=float, default=MIN_H * 1000)
    ap.add_argument('--no-finger-contact', action='store_true')
    ap.add_argument('--hybrid', action='store_true', help='suppress depth boxes within 60 mm of active wp3_* blocks')
    ap.add_argument('--clear-wp3', action='store_true', help='remove stale wp3_* collision boxes on startup')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--min-cells', type=int, default=MIN_CELLS, help='smallest object footprint in 5 mm cells')
    ap.add_argument('--board', choices=('auto', 'off'), default='auto',
                    help='auto: a raised board under the checkerboard is the support surface and the fixture "board"')
    ap.add_argument('--no-level', action='store_true', help='do not level the cameras (v9.1 behaviour)')
    ap.add_argument('--replay', metavar='CAPTURE_NPZ', help='offline: run on a capture_depth.py file and print')
    args = ap.parse_args()
    if cv2 is None:
        print('depth_objects needs OpenCV: sudo apt install -y python3-opencv')
        return 1
    if args.replay:
        pl, hist = replay_capture(args.replay, min_h=args.min_height_mm / 1000.0, min_cells=args.min_cells,
                                  board_mode=args.board, level=not args.no_level)
        for k, o in sorted(pl.tracker.objs.items()):
            if k.startswith('obj_'):
                print(f"{k:7s} {o['kind']:6s} ({o['cx']:.3f}, {o['cy']:.3f}) {o['lx'] * 1000:4.0f} x {o['ly'] * 1000:4.0f} mm,"
                      f" top {o['top'] * 1000:5.1f} mm")
        print('board:', pl.board_fixture(), '| table z %+.1f mm' % (pl.z_table * 1000), '|', pl.status)
        print('ids per update:', [len(h) for h in hist])
        return 0
    FINGER_LINKS = ['left_outer_knuckle', 'left_inner_knuckle', 'left_finger',
                    'right_outer_knuckle', 'right_inner_knuckle', 'right_finger', 'link_tcp']

    class DepthObjects(Node):
        def __init__(self):
            super().__init__('depth_objects')
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
            self.apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
            self.cams = {}
            self.fixed, self.wp3_boxes, self.region, self.fixed_t = [], [], None, 0.0
            self.z_table = bs.Z_FLOOR
            self.pipeline = None                 # v9.2 DepthPipeline, made once the region is known
            self.board_pub = None                # board fixture as last published
            self.sent_ver = {}                   # v9.3: obj id -> box version last sent to MoveIt
            self.prev_held = set()               # v9.4: ids the gripper held at the last update
            self.published = set()
            self.last_log = 0.0
            self.status = {}
            self.n_points, self.n_objects = 0, 0
            self.demo_removed = False
            self.wp3_cleared = not args.clear_wp3
            self.q_now, self.dq_now, self.js_t = None, None, 0.0
            self._calib_dynamic_wrist = False
            self.has_dynamic_wrist_tf = self._check_dynamic_wrist_tf()
            self._gripper_leak_xy: list[tuple[float, float, float]] = []
            self._gripper_leak_t = 0.0
            self._gpu_dets_err_t = 0.0
            self._wrist_tf_err_t = 0.0
            self.silent_failures = {'gpu_dets': 0, 'wrist_tf': 0}
            self.create_subscription(String, '/wp3_live/gpu_detections', self._on_gpu_dets, 5)
            self.create_subscription(JointState, '/joint_states', self.on_js, 20)
            self.create_subscription(JointState, '/xarm/joint_states', self.on_js, 50)
            qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(String, '/twin/table_calibration', self.on_table_cal, qos_tl)

        def _on_gpu_dets(self, msg):
            try:
                payload = json.loads(msg.data)
                if not any(isinstance(d, dict) and d.get('class_name') == 'robot_gripper'
                           and float(d.get('confidence', 0.0)) >= GRIPPER_MIN_CONF
                           for d in (payload.get('detections') or [])):
                    self._gripper_leak_xy = []
                    return
                t = self.tf.lookup_transform(bs.FRAME, payload.get('frame_id', 'jenga_table'), Time())
                R = quat_to_R((t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w))
                tr = (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
                self._gripper_leak_xy = gripper_points_world(payload, R, tr)
                self._gripper_leak_t = time.monotonic()
            except Exception as e:                               # noqa: BLE001
                self.silent_failures['gpu_dets'] += 1
                now = time.monotonic()
                if now - self._gpu_dets_err_t > 5.0:
                    self._gpu_dets_err_t = now
                    self.get_logger().warning(f'gpu_detections ignored: {type(e).__name__}: {e}')

        def refresh_wrist_tf_mode(self):
            """Dynamic wrist TF = calibration says so, or the TF tree hangs wrist_link on the arm."""
            dyn = self._check_dynamic_wrist_tf() or self._calib_dynamic_wrist
            try:
                dyn = dyn or wrist_tf_is_dynamic(self.tf.all_frames_as_yaml())
            except Exception:                                    # noqa: BLE001
                pass
            if dyn != self.has_dynamic_wrist_tf:
                self.get_logger().info(f'wrist depth: {"follows the arm (stamped TF)" if dyn else "Home-pose gate"}')
            self.has_dynamic_wrist_tf = dyn

        @staticmethod
        def _check_dynamic_wrist_tf() -> bool:
            cfg = calib_store.load(calib_store.HERE / calib_store.ACTIVE)
            return bool(cfg and isinstance(cfg.get('T_flange_wrist_link'), list))

        def on_table_cal(self, msg):
            try:
                d = json.loads(msg.data)
                if isinstance(d.get('T_flange_wrist_link'), list):
                    self._calib_dynamic_wrist = True
                    self.has_dynamic_wrist_tf = True
            except Exception:
                pass

        def on_js(self, msg: JointState):
            pos = dict(zip(msg.name, msg.position))
            vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
            names = ['joint%d' % i for i in range(1, 7)]
            if not all(n in pos for n in names):
                return
            q_new = np.array([float(pos[n]) for n in names], dtype=float)
            now = time.monotonic()
            if all(n in vel for n in names):
                self.dq_now = np.array([float(vel[n]) for n in names], dtype=float)
            elif self.q_now is not None and now - self.js_t > 1e-3:
                self.dq_now = (q_new - self.q_now) / (now - self.js_t)
            self.q_now, self.js_t = q_new, now

        def call(self, client, req, timeout=2.0):
            if not client.wait_for_service(timeout_sec=timeout):
                return None
            fut = client.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
            return fut.result()

        def discover(self):
            for name, types in self.get_topic_names_and_types():
                if 'sensor_msgs/msg/Image' not in types or 'depth' not in name or name in self.cams:
                    continue
                if not (name.endswith('image_raw') or name.endswith('image_rect_raw')):
                    continue
                if args.cams and not any(c in name for c in args.cams):
                    continue
                ns = name.split('/depth')[0].split('/aligned_depth')[0]
                if any(c['ns'] == ns and 'aligned' in c['topic'] for c in self.cams.values()):
                    continue
                for t in [t for t, c in self.cams.items() if c['ns'] == ns]:
                    if 'aligned' in name:
                        del self.cams[t]
                cam = {'topic': name, 'ns': ns, 'msg': None, 'info': None, 't': 0.0}
                self.cams[name] = cam
                self.create_subscription(Image, name, lambda m, c=cam: self.on_depth(c, m), qos_profile_sensor_data)
                self.create_subscription(CameraInfo, name.rsplit('/', 1)[0] + '/camera_info',
                                         lambda m, c=cam: c.__setitem__('info', m), 5)
                self.get_logger().info(f'depth camera: {name}')

        def on_depth(self, cam, msg):
            cam['msg'], cam['t'] = msg, time.monotonic()

        def refresh_fixed(self):
            req = GetPlanningScene.Request()
            req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            res = self.call(self.get_scene, req)
            if res is None:
                return
            fixed, wp3_boxes, region = [], [], None
            for obj in res.scene.world.collision_objects:
                if obj.id.startswith('obj_') or obj.id in ('jenga_block', 'board', 'safety_floor'):
                    continue
                is_wp3 = obj.id.startswith('wp3') or 'block' in obj.id
                for prim, pp in zip(obj.primitives, obj.primitive_poses):
                    if prim.type != SolidPrimitive.BOX:
                        continue
                    op = obj.pose
                    oq = (op.orientation.x, op.orientation.y, op.orientation.z, op.orientation.w)
                    pq = (pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w)
                    Ro = quat_to_R(oq if any(oq) else (0, 0, 0, 1))
                    Rp = quat_to_R(pq if any(pq) else (0, 0, 0, 1))
                    R_obj = Ro @ Rp
                    c = np.array([op.position.x, op.position.y, op.position.z]) + Ro @ np.array(
                        [pp.position.x, pp.position.y, pp.position.z])
                    size = np.array(prim.dimensions[:3])
                    if obj.id != 'table' and is_support_box(obj.id, float(c[2]), float(size[2])):
                        continue                     # v9.2: never mask the surface things stand on
                    if obj.id == 'table':
                        region = (c[0] - size[0] / 2 + 0.01, c[0] + size[0] / 2 - 0.01,
                                  c[1] - size[1] / 2 + 0.01, c[1] + size[1] / 2 - 0.01)
                    elif is_wp3:
                        yaw = math.atan2(R_obj[1, 0], R_obj[0, 0])
                        wp3_boxes.append((float(c[0]), float(c[1]), float(size[0]), float(size[1]), yaw, float(c[2] + size[2] / 2)))
                    else:
                        fixed.append((c, R_obj, size))
            self.fixed = fixed
            self.wp3_boxes = wp3_boxes
            self.region = inside_walls(region or (0.05, 0.85, -0.45, 0.45))
            self.fixed_t = time.monotonic()
            if self.pipeline is None or self.pipeline.region != self.region:
                old = self.pipeline
                self.pipeline = DepthPipeline(self.region, min_h=args.min_height_mm / 1000.0, min_cells=args.min_cells,
                                              board_mode=args.board, level=not args.no_level,
                                              log=self.get_logger().info,
                                              tracker=old.tracker if old is not None else None)

        def robot_capsules(self):
            if self.q_now is not None and (time.monotonic() - self.js_t) < 0.5:
                return fk_robot_capsules(self.q_now, ROBOT_RADIUS)
            pts = []
            for link in ARM_LINKS:
                try:
                    t = self.tf.lookup_transform(bs.FRAME, link, Time())
                except Exception:
                    continue
                tr, ro = t.transform.translation, t.transform.rotation
                pts.append((np.array([tr.x, tr.y, tr.z]), quat_to_R((ro.x, ro.y, ro.z, ro.w))))
            segs = [(pts[i][0], pts[i + 1][0], ROBOT_RADIUS) for i in range(len(pts) - 1)]
            if pts:
                p, R = pts[-1]
                segs.append((p, p + R[:, 2] * 0.25, GRIPPER_RADIUS))
            return segs

        def lookup(self, frame, stamp=None, use_stamp=False):
            tries = [frame]
            if 'depth' in frame:
                tries.append(frame.replace('depth', 'color'))
            q_time = Time.from_msg(stamp) if (use_stamp and stamp is not None) else Time()
            for f in tries:
                if use_stamp and stamp is not None:
                    try:                                   # where the camera was when the image was taken
                        return self.tf.lookup_transform(bs.FRAME, f, q_time, timeout=tf_timeout(0.05)), f
                    except Exception as e:                 # noqa: BLE001
                        if 'wrist' in f:
                            self.silent_failures['wrist_tf'] += 1
                            now = time.monotonic()
                            if now - self._wrist_tf_err_t > 5.0:
                                self._wrist_tf_err_t = now
                                self.get_logger().warning(f'stamped wrist TF failed ({f}): {type(e).__name__}: {e}')
                            continue                       # a moving camera must not fall back to "now"
                try:                                       # fixed cameras: their transform does not change
                    return self.tf.lookup_transform(bs.FRAME, f, Time()), f
                except Exception:                          # noqa: BLE001
                    continue
            return None, None

        def collect_frames(self):
            frames = []
            js_age = time.monotonic() - self.js_t if self.js_t > 0 else 99.0
            for cam in self.cams.values():
                m, info = cam['msg'], cam['info']
                name = cam['ns'].split('/')[-1] or cam['topic']
                if m is None:
                    self.status[name] = 'no depth images yet'
                    continue
                if info is None:
                    self.status[name] = 'no camera_info'
                    continue
                if time.monotonic() - cam['t'] > 0.6:
                    self.status[name] = f'depth stopped {time.monotonic() - cam["t"]:.0f} s ago'
                    continue
                is_wrist = 'wrist' in name.lower() or 'wrist' in (m.header.frame_id or '').lower()
                if is_wrist:
                    ok_w, why_w = wrist_depth_allowed(
                        self.q_now, self.dq_now, js_age, bs.HOME_Q, self.has_dynamic_wrist_tf
                    )
                    if not ok_w:
                        self.status[name] = f'wrist gated ({why_w})'
                        continue
                enc = m.encoding.lower()
                if enc in ('16uc1', 'mono16'):
                    d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].astype(np.float32) * 0.001
                elif enc == '32fc1':
                    d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].astype(np.float32)
                else:
                    self.status[name] = f'depth encoding {m.encoding} not handled'
                    continue
                frame = m.header.frame_id or info.header.frame_id
                t, used = self.lookup(frame, m.header.stamp, use_stamp=(is_wrist and self.has_dynamic_wrist_tf))
                if t is None:
                    self.status[name] = f'NO POSITION: no transform world -> {frame}'
                    continue
                tr, ro = t.transform.translation, t.transform.rotation
                R_wc = quat_to_R((ro.x, ro.y, ro.z, ro.w))
                t_wc = (tr.x, tr.y, tr.z)
                frames.append((name, d, list(info.k), R_wc, t_wc))
                self.status[name] = 'ok' + (f' (using {used})' if used != frame else '')
            return frames

        def attached(self):
            req = GetPlanningScene.Request()
            req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            res = self.call(self.get_scene, req)
            return set() if res is None else {a.object.id for a in res.scene.robot_state.attached_collision_objects}

        def startup_cleanup(self):
            if self.demo_removed and self.wp3_cleared:
                return
            scene = PlanningScene(is_diff=True)
            if not self.demo_removed:
                scene.world.collision_objects.append(CollisionObject(id='jenga_block', operation=CollisionObject.REMOVE))
                if args.board == 'off':
                    scene.world.collision_objects.append(CollisionObject(id='board', operation=CollisionObject.REMOVE))
            if not self.wp3_cleared:
                req = GetPlanningScene.Request()
                req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
                res = self.call(self.get_scene, req)
                if res is not None:
                    for o in res.scene.world.collision_objects:
                        if o.id.startswith('wp3'):
                            scene.world.collision_objects.append(CollisionObject(id=o.id, operation=CollisionObject.REMOVE))
            res = self.call(self.apply_scene, ApplyPlanningScene.Request(scene=scene))
            if res is not None:
                self.demo_removed = True
                self.wp3_cleared = True

        def report(self):
            st = dict(self.status)
            if self.pipeline is not None:
                for k, v in self.pipeline.status.items():
                    if st.get(k, '').startswith('ok'):
                        st[k] = f'{st[k]}, {v}'
            cams = '; '.join(f'{k}: {v}' for k, v in sorted(st.items())) or 'NO DEPTH CAMERAS FOUND'
            bf = self.pipeline.board_fixture() if self.pipeline is not None else None
            board = (f', board {bf[2] * 1000:.0f} x {bf[3] * 1000:.0f} mm top {bf[6] * 1000:+.1f} mm' if bf else '')
            shown = len([k for k in self.pipeline.tracker.objs if k.startswith('obj_')]) if self.pipeline else 0
            self.get_logger().info(f'[status] {cams} | {self.n_points // 1000}k points on table, '
                                   f'table z={self.z_table * 1000:+.1f} mm{board}, {self.n_objects} candidates, '
                                   f'{shown} objects, {getattr(self, "step_ms", 0.0):.0f} ms/update' + (f' | silent_failures={self.silent_failures}' if any(self.silent_failures.values()) else ''))

        def table_pose(self):
            try:
                t = self.tf.lookup_transform(bs.FRAME, 'jenga_table', Time())
            except Exception:                    # noqa: BLE001
                return None
            tr, ro = t.transform.translation, t.transform.rotation
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = quat_to_R((ro.x, ro.y, ro.z, ro.w)), [tr.x, tr.y, tr.z]
            return T

        def arm_still(self):
            if self.q_now is None or time.monotonic() - self.js_t > 0.5:
                return self.q_now is None        # no joint states at all: cameras are all fixed ones
            return self.dq_now is None or float(np.max(np.abs(self.dq_now[:6]))) < 0.01

        def step(self):
            self.startup_cleanup()
            refresh_period = 1.0 if args.hybrid else 10.0
            if self.region is None or time.monotonic() - self.fixed_t > refresh_period:
                self.refresh_fixed()
                self.refresh_wrist_tf_mode()
            frames = self.collect_frames()
            if not frames or self.region is None or self.pipeline is None:
                self.n_points, self.n_objects = 0, 0
                return
            caps = self.robot_capsules()
            clouds, keys = {}, {}
            for name, d, K, R_wc, t_wc in frames:
                stride = 3 if d.shape[1] >= 1200 else (2 if d.shape[1] >= 600 else 1)   # ~1.5 points per 5 mm cell
                P = frame_to_world(d, K, R_wc, t_wc, self.region, stride=stride,
                                   z_min=bs.Z_FLOOR - 0.10, z_max=bs.Z_FLOOR + MAX_H)
                if caps:
                    P = P[~near_segments(P, caps)]
                if self.fixed:
                    P = P[~inside_boxes(P, self.fixed, FIXED_MARGIN)]
                clouds[name] = P
                if 'wrist' in name.lower():
                    keys[name] = None if self.q_now is None else tuple(self.q_now)
            self.n_points = sum(len(P) for P in clouds.values())
            t0 = time.perf_counter()
            held = self.attached()
            for oid in self.prev_held - held:          # v9.4: released by the gripper: keep tracking it there
                box = self.world_box(oid)
                if box is not None and oid.startswith('obj_'):
                    self.pipeline.tracker.adopt(oid, box, time.monotonic())
                    self.sent_ver.pop(oid, None)
            self.prev_held = held
            res = self.pipeline.update(clouds, time.monotonic(), arm_still=self.arm_still(),
                                       table_pose=self.table_pose(), pose_keys=keys,
                                       wp3_boxes=self.wp3_boxes if args.hybrid else None, held=held)
            if res is None:
                self.n_objects = 0
                return
            self.step_ms = 0.8 * getattr(self, 'step_ms', 0.0) + 0.2 * (time.perf_counter() - t0) * 1000.0
            self.z_table = self.pipeline.z_table
            self.n_objects = len(self.pipeline.last.get('dets', []))
            shown, gone = res
            self.publish(shown, gone, held)

        def world_box(self, oid):
            """The twin's current box for a world object (after a release), as a tracker box, or None."""
            req = GetPlanningScene.Request()
            req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            res = self.call(self.get_scene, req)
            if res is None:
                return None
            for obj in res.scene.world.collision_objects:
                if obj.id != oid or not obj.primitives or obj.primitives[0].type != SolidPrimitive.BOX:
                    continue
                op = obj.pose
                pp = obj.primitive_poses[0] if obj.primitive_poses else Pose()
                oq = (op.orientation.x, op.orientation.y, op.orientation.z, op.orientation.w)
                pq = (pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w)
                Ro = quat_to_R(oq if any(oq) else (0, 0, 0, 1))
                R = Ro @ quat_to_R(pq if any(pq) else (0, 0, 0, 1))
                c = np.array([op.position.x, op.position.y, op.position.z]) + Ro @ np.array(
                    [pp.position.x, pp.position.y, pp.position.z])
                lx, ly, lz = (float(v) for v in obj.primitives[0].dimensions[:3])
                z0 = self.z_table
                return dict(kind='single', cx=float(c[0]), cy=float(c[1]), lx=lx, ly=ly,
                            yaw=math.atan2(R[1, 0], R[0, 0]), bottom=float(c[2] - lz / 2 - z0),
                            top=float(c[2] + lz / 2 - z0), z0=z0)
            return None

        def publish(self, shown, gone, held):
            scene = PlanningScene(is_diff=True)
            new = []
            fresh_grip = self._gripper_leak_xy if (time.monotonic() - self._gripper_leak_t) < 1.0 else []
            now = time.monotonic()
            refresh = now - getattr(self, 'last_full_send', 0.0) > 5.0      # v9.3: full resend every 5 s only
            sent_now = {}
            for oid, o in shown.items():
                if oid in held:
                    self.sent_ver.pop(oid, None)
                    continue
                if fresh_grip and is_semantic_gripper_leak(o['cx'], o['cy'], fresh_grip, top_world=o.get('z0', self.z_table) + o['top'], z_table=self.z_table):
                    continue
                if not refresh and self.sent_ver.get(oid) == o.get('ver'):
                    continue                                 # v9.3: unchanged (held within noise): send nothing
                sent_now[oid] = o.get('ver')
                obj = CollisionObject(id=oid, operation=CollisionObject.ADD)
                obj.header.frame_id = bs.FRAME
                hgt = max(0.003, o['top'] - o['bottom'])
                obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[o['lx'], o['ly'], hgt]))
                p = Pose()
                p.position.x, p.position.y = o['cx'], o['cy']
                p.position.z = o.get('z0', self.z_table) + o['bottom'] + hgt / 2
                p.orientation.z, p.orientation.w = math.sin(o['yaw'] / 2), math.cos(o['yaw'] / 2)
                obj.primitive_poses.append(p)
                scene.world.collision_objects.append(obj)
                col = (0.35, 0.78, 0.98, 0.9) if o['kind'] != 'base' else (0.62, 0.52, 0.42, 0.95)
                scene.object_colors.append(ObjectColor(id=oid, color=ColorRGBA(r=col[0], g=col[1], b=col[2], a=col[3])))
                if oid not in self.published:
                    new.append(oid)
            for oid in gone:
                if oid in self.published and oid not in held:
                    scene.world.collision_objects.append(CollisionObject(id=oid, operation=CollisionObject.REMOVE))
            bf = self.pipeline.board_fixture() if self.pipeline is not None else None
            board_new = False
            if bf is not None and (self.board_pub is None or
                                   math.hypot(bf[0] - self.board_pub[0], bf[1] - self.board_pub[1]) > 0.02 or
                                   max(abs(bf[2] - self.board_pub[2]), abs(bf[3] - self.board_pub[3])) > 0.04 or
                                   abs((bf[4] - self.board_pub[4] + math.pi / 4) % (math.pi / 2) - math.pi / 4) > 0.05 or
                                   abs(bf[6] - bf[5] - (self.board_pub[6] - self.board_pub[5])) > 0.003):
                # v9.2: the raised board under the checkerboard, once, as a fixture the fingers may touch
                cx, cy, lx, ly, yaw, zb, zt = bf
                obj = CollisionObject(id='board', operation=CollisionObject.ADD)
                obj.header.frame_id = bs.FRAME
                obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[lx, ly, max(0.002, zt - zb)]))
                p = Pose()
                p.position.x, p.position.y, p.position.z = cx, cy, (zb + zt) / 2
                p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                obj.primitive_poses.append(p)
                scene.world.collision_objects.append(obj)
                scene.object_colors.append(ObjectColor(id='board', color=ColorRGBA(r=0.62, g=0.50, b=0.36, a=0.55)))
                board_new = self.board_pub is None
                self.get_logger().info(f'board fixture: {lx * 1000:.0f} x {ly * 1000:.0f} mm at ({cx:.3f}, {cy:.3f}), '
                                       f'top {zt * 1000:+.1f} mm, {(zt - zb) * 1000:.0f} mm above the table')
                self.board_pub = bf
            if board_new and not args.no_finger_contact:
                new = new + ['board']
            if new and not args.no_finger_contact:
                req = GetPlanningScene.Request()
                req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
                res = self.call(self.get_scene, req)
                if res is not None:
                    acm = res.scene.allowed_collision_matrix
                    for oid in new:
                        acm = bs.add_acm_pairs(acm, oid, FINGER_LINKS)
                    scene.allowed_collision_matrix = acm
            if not scene.world.collision_objects:
                return
            res = self.call(self.apply_scene, ApplyPlanningScene.Request(scene=scene))
            if res is not None and res.success:
                self.published = (self.published | set(new)) - set(gone) - {'board'}
                self.sent_ver.update(sent_now)
                for oid in gone:
                    self.sent_ver.pop(oid, None)
                if refresh:
                    self.last_full_send = now
            elif bf is not None and self.board_pub == bf:
                self.board_pub = None                # not applied: try again next time

    rclpy.init()
    node = DepthObjects()
    print(f'depth objects v9.2: per-camera levelling, multi-view agreement, min height {args.min_height_mm:.0f} mm, '
          f'min {args.min_cells} cells, {CONFIRM_HITS}-hit/{DROP_MISSES}-miss tracking, board {args.board}. Ctrl+C to stop.')
    last_disc, last_step, last_rep, t_start = 0.0, 0.0, 0.0, time.monotonic()
    try:
        while rclpy.ok():
            if time.monotonic() - last_rep > (2.0 if args.check else 5.0):
                last_rep = time.monotonic()
                node.report()
            if args.check and time.monotonic() - t_start > 10.0:
                break
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if now - last_disc > 3.0:
                node.discover()
                last_disc = now
            if now - last_step >= 1.0 / args.rate:
                last_step = now
                try:
                    node.step()
                except Exception as e:                           # noqa: BLE001
                    node.get_logger().error(f'step failed: {e}')
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

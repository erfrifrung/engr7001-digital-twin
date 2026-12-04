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
  4. Hybrid corroboration mask (--hybrid, Trap T4): suppresses heightmap cells within 12 mm around active
     `wp3_*` blocks, and only up to the block's own top (+12 mm), so a hand or tool reaching over a block still
     gets an `obj_*` collision box while the Jenga block itself is not double-boxed.
  5. YOLOE `robot_gripper` leak filter, ground-gated: a depth blob under a gripper mask is dropped only when it
     reaches up to the gripper; a low object resting on the table (a block about to be grasped) is kept.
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
MIN_H = 0.004               # m, above the table = an object
LAYER_STEP = 0.005          # m, something this much above a flat base stands ON it
FLAT_STD = 0.003            # m, a base this even is flat (a board); a hand is not
MIN_CELLS = 8               # cells (2 cm^2): smaller is noise
MAX_H = 0.40                # m, ignore points higher than this above the table
ROBOT_RADIUS = 0.085        # m, points this close to arm/gripper/D435i capsules are masked
GRIPPER_RADIUS = 0.085
FIXED_MARGIN = 0.015        # m, around the fixed scene parts
DEFAULT_INSET_M = 0.0015    # m per side, corrects depth-bloom oversize
HYBRID_PAD_M = 0.012        # m, suppress depth cells around corroborated wp3_* blocks (was 60 mm: hid hands)
HYBRID_PAD_Z_M = 0.012      # m, ... but only cells no higher than the block top + this (height gate)
GRIPPER_LEAK_RADIUS_M = 0.065   # m, xy radius around a YOLOE robot_gripper centroid
GRIPPER_LEAK_GROUND_M = 0.030   # m, blobs whose top is this low above the table are grounded objects, never leaks
GRIPPER_LEAK_Z_TOL_M = 0.030    # m, a leak blob's top must reach to within this of the gripper centroid height
GRIPPER_MIN_CONF = 0.70
WRIST_LINK = 'wrist_link'
ARM_EEF_LINKS = ('link_eef', 'link6', 'link_tcp')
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
    """TF lookup timeout. tf2_ros.Buffer wants rclpy.duration.Duration; builtin_interfaces.msg.Duration has no
    `seconds` field (it raised inside a swallowed except, so the stamped wrist lookup always failed)."""
    from rclpy.duration import Duration
    return Duration(seconds=float(seconds))


def wrist_tf_is_dynamic(frames_yaml: str | None, wrist_link: str = WRIST_LINK,
                        arm_links=ARM_EEF_LINKS) -> bool:
    """True when the TF tree hangs `wrist_link` under an arm link (wrist_mount_tf.py), i.e. the wrist camera moves
    with the arm. `frames_yaml` is tf2_ros.Buffer.all_frames_as_yaml()."""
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
    """High-confidence YOLOE `robot_gripper` centroids from a /wp3_live/gpu_detections payload, in world."""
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
    for i in range(1, len(pts) - 1):
        segs.append((pts[i], pts[i + 1], float(radius_m)))
    p_flange = M[:3, 3].copy()
    R_wf = M[:3, :3]
    p_tip = p_flange + R_wf[:, 2] * bs.FINGERTIP_CLOSED
    segs.append((p_flange, p_tip, float(radius_m)))
    p_cam = p_flange + R_wf @ np.array([0.0675, -0.0175, 0.0907], dtype=np.float64)
    segs.append((p_flange + R_wf[:, 2] * 0.066, p_cam, float(radius_m)))
    return segs


def near_segments(P, segments):
    """True for points within radius of any segment (a, b, radius)."""
    hit = np.zeros(len(P), bool)
    if len(P) == 0 or not segments:
        return hit
    P_f = np.asarray(P, dtype=np.float32)
    for a, b, r in segments:
        a_f = np.asarray(a, dtype=np.float32)
        ab = np.asarray(b, dtype=np.float32) - a_f
        L2 = float(ab @ ab) or 1e-9
        t = np.clip(((P_f - a_f) @ ab) / L2, 0.0, 1.0)
        d = P_f - (a_f + t[:, None] * ab)
        hit |= np.einsum('ij,ij->i', d, d) < float(r * r)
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
    """True when an uncorroborated depth blob is really the gripper (a YOLOE `robot_gripper` mask leaking into depth).

    Ground gate: when the blob's top height is known, a blob whose top is within `ground_m` of the table is a real
    object lying on the table and is never dropped, and with a 3D gripper centroid the blob must reach up to within
    `z_tol_m` of the gripper's height. A Jenga block under a descending gripper therefore stays a collision object.
    Entries in `gripper_world` are (x, y) or (x, y, z).
    """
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
    """Trap T4 hybrid mask: NaN out cells within `pad_m` around active corroborated `wp3_*` blocks.

    Height gate: when a box carries its top height (6th tuple entry / dict key `top_z`, world z) and `z_table` is
    given, only cells no higher than `top - z_table + pad_z_m` are suppressed (`hm` is height above the table), so a
    hand, tool or gripper above a block is still seen by depth. Boxes without a top height suppress the full column.
    """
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
                sel &= ~(out > (float(top_z) - float(z_table) + float(pad_z_m)))   # NaN cells stay selected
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
                 min_cells=MIN_CELLS, inset_m: float = DEFAULT_INSET_M):
    h = fill_gaps(h)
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
    """Stable `obj_<n>` IDs with exponential smoothing and forget timeout."""

    def __init__(self, forget_s=1.5, alpha=0.5):
        self.objs = {}
        self.next = 1
        self.forget_s, self.alpha = forget_s, alpha

    def update(self, dets, now):
        used = set()
        for d in sorted(dets, key=lambda d: -d['cells']):
            best, bd = None, 0.03
            for oid, o in self.objs.items():
                if oid in used or (o['kind'] == 'top') != (d['kind'] == 'top'):
                    continue
                dist = math.hypot(o['cx'] - d['cx'], o['cy'] - d['cy'])
                if dist < bd:
                    best, bd = oid, dist
            if best is None:
                best = f'obj_{self.next}'
                self.next += 1
                self.objs[best] = dict(d, seen=0, last=now, shown=False)
            else:
                o = self.objs[best]
                a = self.alpha
                dy = (d['yaw'] - o['yaw'] + math.pi / 2) % math.pi - math.pi / 2
                if abs(dy) > math.pi / 4 and abs(d['lx'] - o['ly']) < abs(d['lx'] - o['lx']):
                    d = dict(d, lx=d['ly'], ly=d['lx'])
                    dy = (d['yaw'] + math.pi / 2 - o['yaw'] + math.pi / 2) % math.pi - math.pi / 2
                for key in ('cx', 'cy', 'lx', 'ly', 'bottom', 'top'):
                    o[key] = (1 - a) * o[key] + a * d[key]
                o['yaw'] += a * dy
                o['kind'], o['cells'] = d['kind'], d['cells']
            self.objs[best]['seen'] += 1
            self.objs[best]['last'] = now
            used.add(best)
        gone = [oid for oid, o in self.objs.items() if now - o['last'] > self.forget_s]
        for oid in gone:
            del self.objs[oid]
        return {oid: o for oid, o in self.objs.items() if o['seen'] >= 2}, gone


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
    ap.add_argument('--hybrid', action='store_true',
                    help='suppress depth cells within --hybrid-pad-mm of active wp3_* blocks, up to the block top')
    ap.add_argument('--hybrid-pad-mm', type=float, default=HYBRID_PAD_M * 1000,
                    help='xy pad (and height pad) around wp3_* blocks in --hybrid mode (default 12)')
    ap.add_argument('--clear-wp3', action='store_true', help='remove stale wp3_* collision boxes on startup')
    ap.add_argument('--check', action='store_true')
    args = ap.parse_args()
    if cv2 is None:
        print('depth_objects needs OpenCV: sudo apt install -y python3-opencv')
        return 1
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
            self.tracker = Tracker()
            self.published = set()
            self.last_log = 0.0
            self.status = {}
            self.n_points, self.n_objects = 0, 0
            self.demo_removed = False
            self.wp3_cleared = not args.clear_wp3
            self.q_now, self.dq_now, self.js_t = None, None, 0.0
            self.has_dynamic_wrist_tf = self._check_dynamic_wrist_tf()
            self._gripper_leak_xy: list[tuple[float, float]] = []
            self._gripper_leak_t = 0.0
            self._gpu_dets_err_t = 0.0
            # RC 4 Dec: failures on these two traced paths are counted and shown in the [status] line.
            self.silent_failures = {'gpu_dets': 0, 'wrist_tf': 0}
            self._wrist_tf_err_t = 0.0
            self._calib_dynamic_wrist = False
            self.create_subscription(String, '/wp3_live/gpu_detections', self._on_gpu_dets, 5)
            self.create_subscription(JointState, '/joint_states', self.on_js, 20)
            self.create_subscription(JointState, '/xarm/joint_states', self.on_js, 50)
            qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(String, '/twin/table_calibration', self.on_table_cal, qos_tl)

        def _on_gpu_dets(self, msg):
            try:
                payload = json.loads(msg.data)
                if not any(isinstance(d, dict) and d.get('class_name') == 'robot_gripper'
                           for d in payload.get('detections') or []):
                    self._gripper_leak_xy = []
                    return
                t = self.tf.lookup_transform(bs.FRAME, payload.get('frame_id', 'jenga_table'), Time())
                ro, tr = t.transform.rotation, t.transform.translation
                self._gripper_leak_xy = gripper_points_world(
                    payload, quat_to_R((ro.x, ro.y, ro.z, ro.w)), (tr.x, tr.y, tr.z))
                self._gripper_leak_t = time.monotonic()
            except Exception as e:                               # noqa: BLE001
                self.silent_failures['gpu_dets'] += 1
                now = time.monotonic()
                if now - self._gpu_dets_err_t > 5.0:            # was a silent `pass` (hid a NameError)
                    self._gpu_dets_err_t = now
                    self.get_logger().warning(f'gpu_detections ignored: {type(e).__name__}: {e}')

        def refresh_wrist_tf_mode(self):
            """Dynamic wrist TF = calibration says so, or the TF tree hangs wrist_link on the arm (wrist_mount_tf.py)."""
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
                if obj.id.startswith('obj_') or obj.id == 'jenga_block':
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
                    if obj.id == 'table':
                        region = (c[0] - size[0] / 2 + 0.01, c[0] + size[0] / 2 - 0.01,
                                  c[1] - size[1] / 2 + 0.01, c[1] + size[1] / 2 - 0.01)
                    elif is_wp3:
                        yaw = math.atan2(R_obj[1, 0], R_obj[0, 0])
                        top_z = float(c[2]) + 0.5 * float(abs(R_obj[2, :]) @ size)   # world z of the box top
                        wp3_boxes.append((float(c[0]), float(c[1]), float(size[0]), float(size[1]), yaw, top_z))
                    else:
                        fixed.append((c, R_obj, size))
            self.fixed = fixed
            self.wp3_boxes = wp3_boxes
            self.region = region or (0.05, 0.85, -0.45, 0.45)
            self.fixed_t = time.monotonic()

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
            last = None
            for f in tries:
                try:
                    if use_stamp and stamp is not None:
                        return self.tf.lookup_transform(bs.FRAME, f, q_time, timeout=tf_timeout(0.05)), f
                    return self.tf.lookup_transform(bs.FRAME, f, Time()), f
                except Exception as e:                           # noqa: BLE001
                    last = e
                    continue
            if use_stamp and stamp is not None:                  # stamped (wrist) path: count + throttled warning
                self.silent_failures['wrist_tf'] += 1
                now = time.monotonic()
                if now - self._wrist_tf_err_t > 5.0:
                    self._wrist_tf_err_t = now
                    self.get_logger().warning(f'stamped TF {bs.FRAME} <- {frame} failed '
                                              f'({self.silent_failures["wrist_tf"]} total): {type(last).__name__}: {last}')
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
                frames.append((d, list(info.k), R_wc, t_wc))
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
            cams = '; '.join(f'{k}: {v}' for k, v in sorted(self.status.items())) or 'NO DEPTH CAMERAS FOUND'
            self.get_logger().info(f'[status] {cams} | {self.n_points // 1000}k points on table, '
                                   f'table z={self.z_table * 1000:+.1f} mm, {self.n_objects} objects | '
                                   f'failures gpu_dets={self.silent_failures["gpu_dets"]} '
                                   f'wrist_tf={self.silent_failures["wrist_tf"]}')

        def step(self):
            self.startup_cleanup()
            refresh_period = 1.0 if args.hybrid else 10.0
            if self.region is None or time.monotonic() - self.fixed_t > refresh_period:
                self.refresh_fixed()
            frames = self.collect_frames()
            if not frames or self.region is None:
                self.n_points, self.n_objects = 0, 0
                return
            hm, n_pts, zt = fast_frames_to_height_map(
                frames, self.region,
                z_min=self.z_table - 0.10, z_max=self.z_table + MAX_H, z_table_guess=self.z_table,
                robot_capsules=self.robot_capsules(), fixed_boxes=self.fixed,
            )
            self.n_points = n_pts
            self.z_table = 0.8 * self.z_table + 0.2 * zt
            if args.hybrid and self.wp3_boxes:
                pad = args.hybrid_pad_mm / 1000.0
                hm = suppress_wp3_footprints(hm, self.region, self.wp3_boxes, pad_m=pad, pad_z_m=pad, z_table=zt)
            dets = find_objects(hm, self.region, min_h=args.min_height_mm / 1000.0)
            self.n_objects = len(dets)
            shown, gone = self.tracker.update(dets, time.monotonic())
            self.publish(shown, gone)

        def publish(self, shown, gone):
            held = self.attached()
            scene = PlanningScene(is_diff=True)
            new = []
            fresh_grip = self._gripper_leak_xy if (time.monotonic() - self._gripper_leak_t) < 1.0 else []
            for oid, o in shown.items():
                if oid in held:
                    continue
                if fresh_grip and is_semantic_gripper_leak(o['cx'], o['cy'], fresh_grip,
                                                           top_world=self.z_table + o['top'], z_table=self.z_table):
                    continue
                obj = CollisionObject(id=oid, operation=CollisionObject.ADD)
                obj.header.frame_id = bs.FRAME
                hgt = max(0.003, o['top'] - o['bottom'])
                obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[o['lx'], o['ly'], hgt]))
                p = Pose()
                p.position.x, p.position.y = o['cx'], o['cy']
                p.position.z = self.z_table + o['bottom'] + hgt / 2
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
                self.published = (self.published | set(new)) - set(gone)

    rclpy.init()
    node = DepthObjects()
    print('depth objects: vectorized heightmap + Trap T2 wrist gate + FK self-mask. Ctrl+C to stop.')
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
                node.refresh_wrist_tf_mode()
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

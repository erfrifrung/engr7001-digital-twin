"""labbag.py - shared helpers for the ENGR7001 overnight Colab notebooks (8 Dec 2026).

Reads the 4 Dec lab capture (ROS 2 Jazzy rosbag2 / MCAP, one folder per take) with the pure-Python
`rosbags` library (no ROS install needed), and provides: take discovery, local staging, synced RGB-D
frame iteration, a small TF buffer, timing statistics and a shape-agnostic table-plane / object finder.
"""
from __future__ import annotations

import bisect
import glob
import json
import math
import os
import shutil
import time
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

CAMS = ("tripod", "third", "wrist")
CUBE_M = 0.045           # 45 mm wooden cubes
TABLE_TF = dict(translation=(0.29295, -0.007575, 0.0173), yaw_deg=-177.9408)  # wp3_table_tf.yaml, 4 Dec epoch 1


# ----------------------------------------------------------------------------- discovery / staging
def find_capture_root(name="lab_capture_20261204", base="/content/drive/MyDrive"):
    """Find the capture folder anywhere under My Drive (also checks Shared drives)."""
    for cand in (os.path.join(base, name), *glob.glob(f"{base}/*/{name}"), *glob.glob(f"{base}/*/*/{name}"),
                 *glob.glob(f"/content/drive/Shareddrives/*/{name}"), *glob.glob(f"/content/drive/Shared drives/*/{name}")):
        if os.path.isdir(cand):
            return cand
    raise FileNotFoundError(f"{name} not found under {base}. Check the Drive mount, or set CAPTURE_ROOT by hand.")


def list_takes(root):
    """Return {take_name: folder} for every take folder that holds an .mcap file, sorted by name."""
    out = {}
    for d in sorted(glob.glob(os.path.join(root, "*"))):
        if os.path.isdir(d) and glob.glob(os.path.join(d, "*.mcap")):
            out[os.path.basename(d)] = d
    return out


def stage_take(src_dir, work="/content/work", keep_mcap=True):
    """Copy a take folder from Drive to local disk (much faster random access than the Drive FUSE mount)."""
    dst = os.path.join(work, os.path.basename(src_dir))
    if os.path.isdir(dst) and os.path.exists(os.path.join(dst, "metadata.yaml")):
        return dst
    os.makedirs(dst, exist_ok=True)
    t0 = time.time()
    total = 0
    for f in sorted(os.listdir(src_dir)):
        s = os.path.join(src_dir, f)
        if os.path.isfile(s) and (keep_mcap or not f.endswith(".mcap")):
            shutil.copy2(s, os.path.join(dst, f))
            total += os.path.getsize(s)
    dt = time.time() - t0
    print(f"  staged {os.path.basename(src_dir)}: {total/1e9:.2f} GB in {dt:.0f} s ({total/1e6/max(dt,1e-3):.0f} MB/s)")
    return dst


def unstage(local_dir):
    shutil.rmtree(local_dir, ignore_errors=True)


# ----------------------------------------------------------------------------- bag reading
def _typestore():
    from rosbags.typesys import Stores, get_typestore
    return get_typestore(Stores.ROS2_JAZZY)


def open_reader(bagdir):
    from rosbags.rosbag2 import Reader
    return Reader(bagdir)


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def image_to_numpy(msg):
    """sensor_msgs/Image -> numpy (RGB uint8 HxWx3, or depth uint16 HxW in mm / float32 in m)."""
    enc = msg.encoding.lower()
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    buf = np.frombuffer(bytes(msg.data) if not isinstance(msg.data, np.ndarray) else msg.data.tobytes(), dtype=np.uint8)
    if enc in ("rgb8", "bgr8"):
        a = buf.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        return a[..., ::-1].copy() if enc == "bgr8" else a.copy()
    if enc in ("rgba8", "bgra8"):
        a = buf.reshape(h, step)[:, : w * 4].reshape(h, w, 4)[..., :3]
        return a[..., ::-1].copy() if enc == "bgra8" else a.copy()
    if enc in ("16uc1", "mono16"):
        a = buf.view(np.uint16 if not msg.is_bigendian else ">u2").reshape(h, step // 2)[:, :w]
        return a.astype(np.uint16, copy=True)
    if enc == "32fc1":
        a = buf.view(np.float32).reshape(h, step // 4)[:, :w]
        return a.copy()
    if enc == "mono8":
        return buf.reshape(h, step)[:, :w].copy()
    raise ValueError(f"unsupported encoding {msg.encoding}")


def depth_to_m(depth):
    return depth.astype(np.float32) / 1000.0 if depth.dtype == np.uint16 else depth.astype(np.float32)


def topic_for(cam, kind):
    return {
        "rgb": f"/perception/{cam}/color/image_raw",
        "depth": f"/perception/{cam}/aligned_depth_to_color/image_raw",
        "info": f"/perception/{cam}/color/camera_info",
        "dinfo": f"/perception/{cam}/aligned_depth_to_color/camera_info",
    }[kind]


# ----------------------------------------------------------------------------- TF
def _quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _tf_to_T(tr):
    T = np.eye(4)
    q = tr.rotation
    T[:3, :3] = _quat_to_R(q.x, q.y, q.z, q.w)
    T[:3, 3] = (tr.translation.x, tr.translation.y, tr.translation.z)
    return T


class TFBuffer:
    """Minimal TF tree: static edges + time-indexed dynamic edges (nearest-sample lookup)."""

    def __init__(self):
        self.static = {}                        # child -> (parent, T_parent_child)
        self.dyn = defaultdict(lambda: ([], []))  # child -> (times, [(parent, T)])

    def add(self, msg, static, t_ns=None):
        for tf in msg.transforms:
            child, parent = tf.child_frame_id.lstrip("/"), tf.header.frame_id.lstrip("/")
            T = _tf_to_T(tf.transform)
            if static:
                self.static[child] = (parent, T)
            else:
                ts, vs = self.dyn[child]
                t = stamp_ns(tf.header) or t_ns
                i = bisect.bisect(ts, t)
                ts.insert(i, t)
                vs.insert(i, (parent, T))

    def _edge(self, child, t):
        if child in self.static:
            return self.static[child]
        if child in self.dyn:
            ts, vs = self.dyn[child]
            if not ts:
                return None
            i = bisect.bisect(ts, t)
            cands = [j for j in (i - 1, i) if 0 <= j < len(ts)]
            j = min(cands, key=lambda k: abs(ts[k] - t))
            return vs[j]
        return None

    def chain_to_root(self, frame, t):
        T = np.eye(4)
        path = [frame]
        f = frame.lstrip("/")
        for _ in range(64):
            e = self._edge(f, t)
            if e is None:
                break
            parent, Tpc = e
            T = Tpc @ T
            f = parent
            path.append(f)
        return f, T, path

    def lookup(self, target, source, t):
        """T_target_source (maps points in `source` frame into `target`)."""
        r1, T1, _ = self.chain_to_root(source, t)
        r2, T2, _ = self.chain_to_root(target, t)
        if r1 != r2:
            raise KeyError(f"no TF path {source} -> {target} (roots {r1}, {r2})")
        return np.linalg.inv(T2) @ T1

    def frames(self):
        fs = set(self.static) | set(self.dyn)
        for p, _ in self.static.values():
            fs.add(p)
        return sorted(fs)


# ----------------------------------------------------------------------------- one-pass loader
@dataclass
class TakeIndex:
    """Lightweight index of a take: timings for every topic, camera infos, TF buffer."""
    bagdir: str
    topics: dict = field(default_factory=dict)       # topic -> msgtype
    rec_ns: dict = field(default_factory=lambda: defaultdict(list))   # topic -> bag receive times
    hdr_ns: dict = field(default_factory=lambda: defaultdict(list))   # topic -> header stamps
    info: dict = field(default_factory=dict)         # cam -> dict(K, w, h, frame)
    tf: TFBuffer = field(default_factory=TFBuffer)
    start_ns: int = 0
    end_ns: int = 0


HEADER_TYPES = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CameraInfo", "sensor_msgs/msg/JointState",
                "sensor_msgs/msg/PointCloud2", "geometry_msgs/msg/PoseStamped"}


def index_take(bagdir, decode_headers=True):
    """Scan the whole bag once. Images are NOT decoded fully (header only via cheap CDR parse)."""
    ts = _typestore()
    idx = TakeIndex(bagdir)
    with open_reader(bagdir) as r:
        idx.start_ns, idx.end_ns = r.start_time, r.end_time
        for c in r.connections:
            idx.topics[c.topic] = c.msgtype
        for con, t, raw in r.messages():
            idx.rec_ns[con.topic].append(t)
            mt = con.msgtype
            if mt == "tf2_msgs/msg/TFMessage":
                idx.tf.add(ts.deserialize_cdr(raw, mt), static=con.topic == "/tf_static", t_ns=t)
                continue
            if not decode_headers:
                continue
            if mt == "sensor_msgs/msg/Image":
                # header is at the start of the CDR payload: 4-byte encapsulation, sec(int32), nanosec(uint32)
                sec, nsec = np.frombuffer(raw[4:8], dtype="<i4")[0], np.frombuffer(raw[8:12], dtype="<u4")[0]
                idx.hdr_ns[con.topic].append(int(sec) * 1_000_000_000 + int(nsec))
            elif mt in HEADER_TYPES:
                m = ts.deserialize_cdr(raw, mt)
                idx.hdr_ns[con.topic].append(stamp_ns(m.header))
                if mt == "sensor_msgs/msg/CameraInfo":
                    for cam in CAMS:
                        if con.topic == topic_for(cam, "info") and cam not in idx.info:
                            idx.info[cam] = dict(K=np.array(m.k, dtype=np.float64).reshape(3, 3), w=int(m.width),
                                                 h=int(m.height), frame=m.header.frame_id.lstrip("/"),
                                                 D=list(map(float, m.d)), model=m.distortion_model)
    return idx


def iter_rgbd(bagdir, cams=CAMS, every_s=0.5, max_pair_ms=40.0, t_from=None, t_to=None):
    """Yield dict(cam, t_ns, rgb, depth_m, rec_rgb_ns) for colour frames sampled every `every_s` seconds per camera,
    paired with the nearest aligned-depth frame by header stamp (<= max_pair_ms)."""
    ts = _typestore()
    want = {}
    for cam in cams:
        want[topic_for(cam, "rgb")] = (cam, "rgb")
        want[topic_for(cam, "depth")] = (cam, "depth")
    last_emit = {c: -1e30 for c in cams}
    pend_rgb = {c: [] for c in cams}   # recent rgb msgs (stamp, rec, msg)
    pend_d = {c: [] for c in cams}
    with open_reader(bagdir) as r:
        conns = [c for c in r.connections if c.topic in want]
        for con, t, raw in r.messages(connections=conns):
            if t_from is not None and t < t_from:
                continue
            if t_to is not None and t > t_to:
                break
            cam, kind = want[con.topic]
            if kind == "rgb":
                sec, nsec = np.frombuffer(raw[4:8], "<i4")[0], np.frombuffer(raw[8:12], "<u4")[0]
                st = int(sec) * 1_000_000_000 + int(nsec)
                if (st - last_emit[cam]) / 1e9 < every_s:
                    continue
                pend_rgb[cam].append((st, t, raw, con.msgtype))
            else:
                sec, nsec = np.frombuffer(raw[4:8], "<i4")[0], np.frombuffer(raw[8:12], "<u4")[0]
                st = int(sec) * 1_000_000_000 + int(nsec)
                pend_d[cam].append((st, raw, con.msgtype))
                pend_d[cam] = pend_d[cam][-6:]
            # try to pair any pending rgb
            keep = []
            for (st_rgb, rec, rraw, rmt) in pend_rgb[cam]:
                best = min(pend_d[cam], key=lambda d: abs(d[0] - st_rgb), default=None)
                if best is not None and abs(best[0] - st_rgb) <= max_pair_ms * 1e6:
                    if (st_rgb - last_emit[cam]) / 1e9 >= every_s:
                        rgb = image_to_numpy(ts.deserialize_cdr(rraw, rmt))
                        dep = depth_to_m(image_to_numpy(ts.deserialize_cdr(best[1], best[2])))
                        last_emit[cam] = st_rgb
                        yield dict(cam=cam, t_ns=st_rgb, rec_rgb_ns=rec, rgb=rgb, depth_m=dep,
                                   pair_dt_ms=(best[0] - st_rgb) / 1e6)
                elif best is None or best[0] < st_rgb:
                    keep.append((st_rgb, rec, rraw, rmt))   # depth may still arrive
            pend_rgb[cam] = keep[-3:]


# ----------------------------------------------------------------------------- timing statistics
def timing_stats(idx: TakeIndex):
    """Per-topic rate, inter-arrival jitter and header->record latency (ms)."""
    rows = []
    for topic, rec in sorted(idx.rec_ns.items()):
        rec = np.asarray(rec, dtype=np.int64)
        n = len(rec)
        row = dict(topic=topic, type=idx.topics.get(topic, ""), n=n)
        if n >= 2:
            dt = np.diff(rec) / 1e6
            row.update(rate_hz=1000.0 / np.median(dt) if np.median(dt) > 0 else float("nan"),
                       gap_p50_ms=float(np.median(dt)), gap_p95_ms=float(np.percentile(dt, 95)),
                       gap_max_ms=float(dt.max()), jitter_ms=float(np.std(dt)))
        hdr = idx.hdr_ns.get(topic)
        if hdr is not None and len(hdr) == n and n:
            lag = (rec - np.asarray(hdr, dtype=np.int64)) / 1e6
            ok = np.abs(lag) < 10_000
            if ok.any():
                lag = lag[ok]
                row.update(lag_p50_ms=float(np.median(lag)), lag_p95_ms=float(np.percentile(lag, 95)),
                           lag_max_ms=float(lag.max()))
        rows.append(row)
    return rows


def cross_cam_skew(idx: TakeIndex, cams=CAMS):
    """For each tripod colour frame, |stamp - nearest stamp| of the other cameras (ms): how well-synchronised the
    3 cameras are. Large skew means a fused cloud mixes different instants."""
    st = {c: np.sort(np.asarray(idx.hdr_ns.get(topic_for(c, "rgb"), []), dtype=np.int64)) for c in cams}
    base = cams[0]
    out = {}
    for c in cams[1:]:
        if len(st[base]) == 0 or len(st[c]) == 0:
            continue
        j = np.clip(np.searchsorted(st[c], st[base]), 1, len(st[c]) - 1)
        d = np.minimum(np.abs(st[c][j] - st[base]), np.abs(st[c][j - 1] - st[base])) / 1e6
        out[f"{base}-{c}"] = dict(p50=float(np.median(d)), p95=float(np.percentile(d, 95)), max=float(d.max()))
    return out


# ----------------------------------------------------------------------------- geometry
def backproject(depth_m, K, stride=2, zmin=0.15, zmax=2.0):
    h, w = depth_m.shape
    vs, us = np.mgrid[0:h:stride, 0:w:stride]
    z = depth_m[::stride, ::stride]
    ok = (z > zmin) & (z < zmax) & np.isfinite(z)
    z, us, vs = z[ok], us[ok], vs[ok]
    x = (us - K[0, 2]) * z / K[0, 0]
    y = (vs - K[1, 2]) * z / K[1, 1]
    return np.stack([x, y, z], 1), np.stack([vs, us], 1)


def ransac_plane(P, iters=300, thr=0.006, rng=None):
    """Dominant plane n.x + d = 0 (n unit, pointing towards camera origin). Returns (n, d, inlier_mask, rms)."""
    rng = rng or np.random.default_rng(0)
    n_pts = len(P)
    if n_pts < 100:
        return None
    best = (0, None)
    for _ in range(iters):
        s = P[rng.choice(n_pts, 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        d = -n @ s[0]
        cnt = np.count_nonzero(np.abs(P @ n + d) < thr)
        if cnt > best[0]:
            best = (cnt, (n, d))
    n, d = best[1]
    inl = np.abs(P @ n + d) < thr
    # least-squares refine
    Q = P[inl]
    c = Q.mean(0)
    _, _, vt = np.linalg.svd(Q - c, full_matrices=False)
    n = vt[2]
    d = -n @ c
    if d < 0:   # make the camera origin sit on the positive side
        n, d = -n, -d
    res = P[inl] @ n + d
    inl = np.abs(P @ n + d) < thr
    return n, d, inl, float(np.sqrt(np.mean(res ** 2)))


def objects_above_plane(depth_m, K, n, d, min_h=0.008, max_h=0.30, min_px=150, stride=1):
    """Shape-agnostic object mask: pixels whose 3D point is min_h..max_h above the table plane.
    Returns (label_image, list of dict(id, area_px, bbox, height_max_m, height_med_m, centroid_cam))."""
    import cv2
    h, w = depth_m.shape
    vs, us = np.mgrid[0:h, 0:w]
    z = depth_m
    ok = (z > 0.15) & (z < 2.0) & np.isfinite(z)
    x = (us - K[0, 2]) * z / K[0, 0]
    y = (vs - K[1, 2]) * z / K[1, 1]
    height = x * n[0] + y * n[1] + z * n[2] + d     # signed distance, +ve towards camera = above table
    mask = ok & (height > min_h) & (height < max_h)
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    nlab, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    objs = []
    out = np.zeros_like(lab)
    k = 0
    for i in range(1, nlab):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < min_px:
            continue
        k += 1
        m = lab == i
        out[m] = k
        hh = height[m]
        P = np.stack([x[m], y[m], z[m]], 1)
        objs.append(dict(id=k, area_px=int(area),
                         bbox=[int(stats[i, 0]), int(stats[i, 1]), int(stats[i, 2]), int(stats[i, 3])],
                         height_max_m=float(np.percentile(hh, 98)), height_med_m=float(np.median(hh)),
                         centroid_cam=P.mean(0).tolist(), top_cam=P[hh > np.percentile(hh, 80)].mean(0).tolist()))
    return out, objs


def save_json(obj, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(obj, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))

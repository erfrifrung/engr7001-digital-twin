"""Airbus-style Envelope Protection, Soft Virtual Fixtures, and F/T + Input Spike Filters (ROS-free)."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import time
from typing import Any, Sequence

import numpy as np


OPEN_HALF_GAP_M = 0.042
DRIVE_CLOSED = 0.85
# 8 corners of the D435i wrist camera housing/bracket box in link_eef
# around (+0.0675, -0.0175, +0.0907) with half-extents (0.045, 0.0125, 0.0125).
D435I_CORNERS_EEF = np.array(
    [
        [0.0675 + sx * 0.045, -0.0175 + sy * 0.0125, 0.0907 + sz * 0.0125]
        for sx in (-1.0, 1.0)
        for sy in (-1.0, 1.0)
        for sz in (-1.0, 1.0)
    ],
    dtype=np.float64,
)


def half_gap_from_drive(drive_joint: float | None) -> float:
    """Return single-finger lateral half-gap (m) from drive_joint (0=open -> 0.042 m, 0.85=closed -> 0)."""
    if drive_joint is None:
        return OPEN_HALF_GAP_M
    v = float(drive_joint)
    if not math.isfinite(v):
        return OPEN_HALF_GAP_M
    return OPEN_HALF_GAP_M * max(0.0, min(1.0, 1.0 - v / DRIVE_CLOSED))


def lowest_tool_z(
    p_flange: Sequence[float],
    R_wf: np.ndarray,
    tcp_off: float,
    half_gap_m: float = OPEN_HALF_GAP_M,
) -> float:
    """Exact lowest world Z (m) across both finger tip edges and the D435i wrist camera housing."""
    hg = max(0.0, float(half_gap_m))
    off = float(tcp_off)
    tips_eef = np.array([[0.0, hg, off], [0.0, -hg, off]], dtype=np.float64)
    pts = np.vstack((tips_eef, D435I_CORNERS_EEF))
    R = np.asarray(R_wf, dtype=np.float64)
    return float(p_flange[2]) + float((R[2, :] @ pts.T).min())


def tool_envelope_bounds(
    p_flange: Sequence[float],
    R_wf: np.ndarray,
    tcp_off: float,
    half_gap_m: float = OPEN_HALF_GAP_M,
) -> tuple[np.ndarray, float]:
    """Return (center_tip_xyz, lowest_z) for 3D-aware table clearance enforcement."""
    pf = np.asarray(p_flange, dtype=np.float64)
    R = np.asarray(R_wf, dtype=np.float64)
    center_tip_xyz = pf + R[:, 2] * float(tcp_off)
    low_z = lowest_tool_z(pf, R, tcp_off, half_gap_m=half_gap_m)
    return center_tip_xyz, low_z


@dataclass
class EnvelopeConfig:
    enabled: bool = True
    slow_zone_m: float = 0.045       # start smooth velocity scaling within 45 mm of a boundary
    min_scale: float = 0.15          # minimum speed scale before hard stop
    shell_margin_m: float = 0.015    # repulsive buffer around fixed/confirmed obstacles
    table_z_min: float = -0.0055     # Z_FLOOR + Z_MARGIN + MIN_CLEARANCE
    limits_xy: tuple[float, float, float, float] = (0.12, 0.65, -0.245, 0.245)
    z_max: float = 0.40


def _box_signed_dist_and_grad(pt: np.ndarray, centre: np.ndarray, half_ext: np.ndarray) -> tuple[float, np.ndarray]:
    """Signed distance from point `pt` to axis-aligned box; outward normal points away from box."""
    diff = pt - centre
    q = np.abs(diff) - half_ext
    outside = np.maximum(q, 0.0)
    out_dist = float(np.linalg.norm(outside))
    if out_dist > 1e-9:
        grad = np.sign(diff) * (outside / out_dist)
        return out_dist, grad
    # Inside box: push along shallowest axis
    idx = int(np.argmax(q))
    grad = np.zeros(3, dtype=np.float64)
    grad[idx] = 1.0 if diff[idx] >= 0.0 else -1.0
    return float(q[idx]), grad


def envelope_barriers(
    tcp_xyz: Sequence[float],
    cfg: EnvelopeConfig,
    *,
    fixed_obstacles: Sequence[tuple[str, tuple[float, float, float], tuple[float, float, float]]] = (),
    dynamic_obstacles: Sequence[tuple[str, tuple[float, float, float], tuple[float, float, float]]] = (),
    held_object: str | None = None,
    gripper_open: bool = False,
    lowest_z: float | None = None,
) -> list[tuple[float, np.ndarray, str]]:
    """Return every envelope boundary as (signed_clearance_m, outward_unit_normal, name).

    This is the candidate list `evaluate_envelope` takes the minimum of; it is exposed so the
    directional barrier projection (`cbf_project_velocity`) can brake against all of them at once.
    """
    p = np.asarray(tcp_xyz, dtype=np.float64)
    z_floor_val = float(p[2]) if lowest_z is None else float(lowest_z)
    xmin, xmax, ymin, ymax = cfg.limits_xy
    candidates: list[tuple[float, np.ndarray, str]] = [
        (float(z_floor_val - cfg.table_z_min), np.array([0.0, 0.0, 1.0]), 'table_floor'),
        (float(cfg.z_max - p[2]), np.array([0.0, 0.0, -1.0]), 'ceiling'),
        (float(p[0] - xmin), np.array([1.0, 0.0, 0.0]), 'rear_limit'),
        (float(xmax - p[0]), np.array([-1.0, 0.0, 0.0]), 'fence_far'),
        (float(p[1] - ymin), np.array([0.0, 1.0, 0.0]), 'fence_right'),
        (float(ymax - p[1]), np.array([0.0, -1.0, 0.0]), 'fence_left'),
    ]

    for oid, dims, ctr in fixed_obstacles:
        if oid in ('table', 'base_plate', 'safety_floor', 'jenga_block') or oid.startswith('fence'):
            continue
        d, grad = _box_clearance_no_floor_exit(p, np.asarray(ctr, float), np.asarray(dims, float) * 0.5 + cfg.shell_margin_m)
        candidates.append((d, grad, oid))

    for oid, dims, ctr in dynamic_obstacles:
        if held_object and oid == held_object:
            continue
        c_arr = np.asarray(ctr, float)
        h_arr = np.asarray(dims, float) * 0.5
        # When gripper is open directly over a graspable block, allow vertical descent into the pocket
        if gripper_open and abs(p[0] - c_arr[0]) <= h_arr[0] + 0.015 and abs(p[1] - c_arr[1]) <= h_arr[1] + 0.015:
            continue
        d, grad = _box_clearance_no_floor_exit(p, c_arr, h_arr + cfg.shell_margin_m)
        candidates.append((d, grad, oid))

    return candidates


def _box_clearance_no_floor_exit(pt: np.ndarray, centre: np.ndarray, half_ext: np.ndarray) -> tuple[float, np.ndarray]:
    """Like _box_signed_dist_and_grad, but inside a box the bottom face is never offered as the way out.

    Scene boxes (blocks, towers, fixtures) rest on the table or on each other, so a TCP that is inside one
    and below its centre cannot leave downward; pushing it down would also read 'moving down = backing out'
    and allow full speed (audit E5). In that case the exit is the top face instead.
    """
    d, grad = _box_signed_dist_and_grad(pt, centre, half_ext)
    if d < 0.0 and grad[2] < 0.0:
        d = -float(half_ext[2] - (pt[2] - centre[2]))
        grad = np.array([0.0, 0.0, 1.0])
    return d, grad


def evaluate_envelope(
    tcp_xyz: Sequence[float],
    move_dir: Sequence[float] | None,
    cfg: EnvelopeConfig,
    *,
    fixed_obstacles: Sequence[tuple[str, tuple[float, float, float], tuple[float, float, float]]] = (),
    dynamic_obstacles: Sequence[tuple[str, tuple[float, float, float], tuple[float, float, float]]] = (),
    held_object: str | None = None,
    gripper_open: bool = False,
    lowest_z: float | None = None,
) -> dict[str, Any]:
    """Evaluate minimum signed clearance, nearest boundary, and Airbus velocity scaling factor."""
    p = np.asarray(tcp_xyz, dtype=np.float64)
    candidates = envelope_barriers(
        p, cfg,
        fixed_obstacles=fixed_obstacles,
        dynamic_obstacles=dynamic_obstacles,
        held_object=held_object,
        gripper_open=gripper_open,
        lowest_z=lowest_z,
    )
    d_min, n_out, nearest = min(candidates, key=lambda c: c[0])
    scale = 1.0
    if cfg.enabled and move_dir is not None and d_min < cfg.slow_zone_m:
        u = np.asarray(move_dir, dtype=np.float64)
        un = float(np.linalg.norm(u))
        if un > 1e-9:
            u = u / un
            inward = float(-np.dot(u, n_out))
            if d_min < 0.0 and inward > -0.05:
                # Already inside an obstacle / past a boundary. Deeper than the shallowest face the push normal
                # turns sideways, so `inward` alone would read 0 and allow full speed (audit E5). Anything
                # that is not clearly backing out along the push normal is held at min_scale.
                scale = cfg.min_scale
            elif inward > 0.05:
                t = max(0.0, min(1.0, d_min / max(cfg.slow_zone_m, 1e-6)))
                raw = cfg.min_scale + (1.0 - cfg.min_scale) * math.sqrt(t)
                scale = (1.0 - inward) + inward * raw
                scale = max(cfg.min_scale, min(1.0, scale))

    return {
        'enabled': cfg.enabled,
        'min_clearance_mm': round(d_min * 1000.0, 2),
        'nearest': nearest,
        'speed_scale': round(float(scale), 3),
    }


@dataclass
class FTSpikeFilter:
    """3-sample per-axis median filter rejecting 1-sample ~10 N gravity-comp dropout glitches, with software tare."""

    window: int = 3
    auto_tare_samples: int = 0
    _buf: deque = field(default_factory=lambda: deque(maxlen=3))
    _raw_hist: deque[tuple[float, np.ndarray]] = field(default_factory=lambda: deque(maxlen=256))
    _tare_buf: list = field(default_factory=list)
    tare_offset: np.ndarray = field(default_factory=lambda: np.zeros(6, dtype=np.float64))
    tared: bool = False

    def reset_tare(self, auto_samples: int = 20) -> None:
        """Reset bias and start collecting `auto_samples` stationary samples to zero static load."""
        self._tare_buf.clear()
        self.tare_offset = np.zeros(6, dtype=np.float64)
        self.tared = False
        self.auto_tare_samples = max(0, int(auto_samples))

    def tare_now(self, offset: Sequence[float] | None = None) -> bool:
        """Immediately latch current median wrench (or supplied 6D offset) as zero offset."""
        if offset is not None:
            self.tare_offset = np.asarray(offset[:6], dtype=np.float64).copy()
            self.tared = True
            self._tare_buf.clear()
            return True
        if not self._buf:
            return False
        self.tare_offset = np.median(np.stack(self._buf, axis=0), axis=0).copy()
        self.tared = True
        self._tare_buf.clear()
        return True

    def push(
        self, wrench6: Sequence[float], *, stationary: bool = False, now: float | None = None,
    ) -> tuple[np.ndarray, bool]:
        arr = np.asarray(wrench6[:6], dtype=np.float64)
        t = time.monotonic() if now is None else float(now)
        self._raw_hist.append((t, arr.copy()))
        while len(self._raw_hist) > 64 and (t - self._raw_hist[0][0]) > 1.0:
            self._raw_hist.popleft()
        prev_med = np.median(np.stack(self._buf, axis=0), axis=0) if self._buf else arr
        self._buf.append(arr)
        raw_med = np.median(np.stack(self._buf, axis=0), axis=0)
        is_spike = bool(
            len(self._buf) >= 3
            and np.linalg.norm(arr[:3] - prev_med[:3]) > 4.0
            and np.linalg.norm(raw_med[:3] - prev_med[:3]) < 1.5
        )
        if not self.tared and self.auto_tare_samples > 0 and stationary and not is_spike:
            self._tare_buf.append(raw_med.copy())
            if len(self._tare_buf) >= self.auto_tare_samples:
                self.tare_offset = np.median(np.stack(self._tare_buf, axis=0), axis=0)
                self.tared = True
                self._tare_buf.clear()
        med = raw_med - self.tare_offset if self.tared else raw_med
        return med, is_spike

    def evaluate_tare_window(
        self, now: float | None = None, window_s: float = 0.4,
    ) -> tuple[list[np.ndarray], np.ndarray | None, float, float]:
        """Return (samples, mean6, max_dev_n, raw_force_norm) over the trailing `window_s`."""
        t_now = time.monotonic() if now is None else float(now)
        cutoff = t_now - float(window_s)
        samples = [w for ts, w in self._raw_hist if ts >= cutoff - 1e-9]
        if not samples:
            return [], None, float('inf'), float('inf')
        mat = np.stack(samples, axis=0)
        mean6 = np.mean(mat, axis=0)
        max_dev_n = float(np.max(np.linalg.norm(mat[:, :3] - mean6[:3], axis=1)))
        raw_force_norm = float(np.linalg.norm(mean6[:3]))
        return samples, mean6, max_dev_n, raw_force_norm


def check_ft_tare_guard(
    *,
    moving: bool,
    gated_active: bool,
    arm_moved_04s: float | None,
    last_input_age_s: float,
    js_fresh: bool,
    ft_age_s: float,
    raw_samples: Sequence[np.ndarray],
    held_object: str | None,
    lowest_tool_z: float | None,
    table_top_z: float,
    prior_tared: bool,
    prior_offset: Sequence[float] | None,
    raw_force_norm: float,
    force_initial_tare: bool = False,
) -> tuple[bool, str]:
    """Enforce the 5-check hardware-realistic Zero F/T guard before latching tare offset."""
    # 1. Stationary & idle
    if moving or gated_active:
        return False, 'arm_moving'
    if arm_moved_04s is None or not math.isfinite(arm_moved_04s) or arm_moved_04s >= 0.002:
        return False, 'arm_not_settled'
    if math.isnan(last_input_age_s) or last_input_age_s < 0.5:
        return False, 'operator_input_recent'

    # 2. Fresh telemetry
    if not js_fresh:
        return False, 'joint_states_stale'
    if not math.isfinite(ft_age_s) or ft_age_s >= 0.25:
        return False, 'ft_telemetry_stale'
    if len(raw_samples) < 15:
        return False, f'insufficient_ft_samples({len(raw_samples)}<15)'

    mat = np.stack([np.asarray(s[:6], dtype=np.float64) for s in raw_samples], axis=0)
    if not np.all(np.isfinite(mat)):
        return False, 'ft_non_finite'
    mean_raw = np.mean(mat, axis=0)

    # 3. Contact-free & empty
    if held_object is not None:
        return False, f'holding_object({held_object})'
    if lowest_tool_z is None or not math.isfinite(lowest_tool_z) or lowest_tool_z <= table_top_z + 0.025:
        return False, 'tool_too_close_to_table'
    if prior_tared and not force_initial_tare:
        prev = np.zeros(6, dtype=np.float64) if prior_offset is None else np.asarray(prior_offset[:6], dtype=np.float64)
        delta_n = float(np.linalg.norm(mean_raw[:3] - prev[:3]))
        if delta_n >= 3.0:
            return False, f'load_changed_since_tare({delta_n:.2f}N>=3.0N)'

    # 4. Settled wrench
    max_dev_n = float(np.max(np.linalg.norm(mat[:, :3] - mean_raw[:3], axis=1)))
    if max_dev_n >= 0.6:
        return False, f'ft_not_settled({max_dev_n:.2f}N>=0.6N)'

    # 5. Sensor sanity ceiling
    if not math.isfinite(raw_force_norm) or raw_force_norm >= 15.0:
        return False, f'ft_raw_force_too_high({raw_force_norm:.2f}N>=15.0N)'

    return True, 'ok'


@dataclass
class InputSpikeFilter:
    """Rejects single-frame sudden direction reversals / glitches while keeping release-to-zero instant."""

    cos_thresh: float = -0.35
    _prev_dir: np.ndarray | None = None
    _pending_dir: np.ndarray | None = None
    rejects: int = 0

    def filter(self, d: np.ndarray | None) -> tuple[np.ndarray | None, bool]:
        if d is None:
            self._prev_dir = None
            self._pending_dir = None
            return None, False
        u = np.asarray(d, dtype=np.float64)
        if self._prev_dir is None:
            self._prev_dir = u
            return u, False
        dot = float(np.dot(u, self._prev_dir))
        if dot < self.cos_thresh:
            # Require 2 consecutive reversed samples before switching (blocks single-packet spike)
            if self._pending_dir is not None and float(np.dot(u, self._pending_dir)) > 0.85:
                self._prev_dir = u
                self._pending_dir = None
                return u, False
            self._pending_dir = u
            self.rejects += 1
            return self._prev_dir, True
        self._pending_dir = None
        self._prev_dir = u
        return u, False


@dataclass
class TouchOffLease:
    """Bounded, F/T-guarded lease permitting calibration touch-off inside the checkerboard cylinder."""

    TTL_S: float = 3.0
    MAX_DURATION_S: float = 90.0
    XY_CYLINDER: tuple[float, float, float, float] = (0.16, 0.52, -0.22, 0.22)
    FLOOR_MIN_Z: float = -0.008 - 0.008
    APPROACH_Z: float = -0.008 + 0.025
    APPROACH_SPEED_CAP: float = 0.005
    CONTACT_FORCE_LIMIT_N: float = 2.5

    active: bool = False
    lease_id: str | None = None
    acquired_at: float = 0.0
    last_heartbeat: float = 0.0
    expiry_reason: str = ''

    def _expired_reason(self, now: float) -> str:
        t = float(now)
        if (t - self.acquired_at) > self.MAX_DURATION_S:
            return 'max_duration_expired'
        if (t - self.last_heartbeat) > self.TTL_S:
            return 'heartbeat_ttl_expired'
        return ''

    def _currently_valid(self, now: float) -> bool:
        return self.active and not self._expired_reason(now)

    def acquire(self, lease_id: str, source: str, approval: str, now: float) -> tuple[bool, str]:
        """Acquire the touch-off lease if source=='calibration', approval=='YES', and lease_id is valid."""
        lid = lease_id.strip() if isinstance(lease_id, str) else ''
        if not lid:
            return False, 'missing_lease_id'
        if source != 'calibration':
            return False, 'touch_off_source_must_be_calibration'
        if str(approval).strip() != 'YES':
            return False, 'operator_approval_missing'
        self.check_expiry(now)
        t = float(now)
        if self.active and self.lease_id != lid:
            return False, 'lease_already_active'
        if self.active and self.lease_id == lid:
            self.last_heartbeat = t
            return True, 'refreshed'
        self.active = True
        self.lease_id = lid
        self.acquired_at = t
        self.last_heartbeat = t
        self.expiry_reason = ''
        return True, 'acquired'

    def heartbeat(self, lease_id: str, now: float) -> tuple[bool, str]:
        """Refresh lease TTL if still active and lease_id matches."""
        expired, why = self.check_expiry(now)
        if expired:
            return False, why
        if not self.active:
            return False, 'no_active_lease'
        if (lease_id.strip() if isinstance(lease_id, str) else '') != self.lease_id:
            return False, 'lease_id_mismatch'
        self.last_heartbeat = float(now)
        return True, 'ok'

    def release(self, lease_id: str | None = None) -> tuple[bool, str]:
        """Release an active touch-off lease."""
        if not self.active:
            return False, 'no_active_lease'
        if lease_id is not None and str(lease_id).strip() != self.lease_id:
            return False, 'lease_id_mismatch'
        self.active = False
        self.lease_id = None
        self.acquired_at = 0.0
        self.last_heartbeat = 0.0
        self.expiry_reason = 'released'
        return True, 'released'

    def check_expiry(self, now: float) -> tuple[bool, str]:
        """Return (True, reason) if the lease just expired on TTL or max duration."""
        if not self.active:
            return False, ''
        why = self._expired_reason(now)
        if not why:
            return False, ''
        self.active = False
        self.lease_id = None
        self.acquired_at = 0.0
        self.last_heartbeat = 0.0
        self.expiry_reason = why
        return True, why

    def in_cylinder(self, xy: Sequence[float]) -> bool:
        """True when xy lies inside the bounded calibration cylinder."""
        x, y = float(xy[0]), float(xy[1])
        x0, x1, y0, y1 = self.XY_CYLINDER
        return x0 <= x <= x1 and y0 <= y <= y1

    def effective_z_min(self, normal_z_min: float, xy: Sequence[float], now: float) -> float:
        """Return FLOOR_MIN_Z only when lease is active (unexpired) and xy is inside XY_CYLINDER."""
        if self._currently_valid(now) and self.in_cylinder(xy):
            return float(self.FLOOR_MIN_Z)
        return float(normal_z_min)

    def effective_speed_cap(self, normal_speed: float, lowest_z: float, xy: Sequence[float], now: float) -> float:
        """Cap speed to 5 mm/s inside XY_CYLINDER below APPROACH_Z while lease is active."""
        if self._currently_valid(now) and self.in_cylinder(xy) and float(lowest_z) < self.APPROACH_Z:
            return min(float(normal_speed), float(self.APPROACH_SPEED_CAP))
        return float(normal_speed)

    def effective_force_limit(self, normal_limit_n: float, now: float) -> float:
        """Lower F/T hard-stop limit to CONTACT_FORCE_LIMIT_N while lease is active."""
        if self._currently_valid(now):
            return min(float(normal_limit_n), float(self.CONTACT_FORCE_LIMIT_N))
        return float(normal_limit_n)


# ---------------------------------------------------------------------------
# Hand clearance braking (YOLOE `human_hand` -> TCP distance) and directional
# control-barrier-function (CBF) velocity projection.
#
# Modes (HandClearanceConfig.mode):
#   'flat' (default) : legacy behaviour, a flat `hand_scale` (0.35x) cap whenever a hand is seen.
#   'ramp'           : isotropic 3D clearance ramp on ||p_tcp - p_hand||:
#                        >= far_m (35 cm) -> 1.0x, smoothstep down to near_scale (0.15x) at near_m (12 cm),
#                        linear down to 0.0x (hold) at stop_m (10 cm) and below.
#   'cbf'            : same ramp, but applied only to the velocity component *toward* each hand
#                      (and optionally toward envelope boundaries). Tangential / receding motion keeps
#                      full speed. Inside stop_m the whole vector is additionally capped at
#                      hold_tangential_scale, because hand positions are noisy centroids.
#
# Any mode that cannot locate the hand in the TCP frame falls back to the flat cap (fail-safe).
# ---------------------------------------------------------------------------

HAND_CLEARANCE_MODES = ('flat', 'ramp', 'cbf')

# A barrier is (signed_clearance_m, outward_unit_normal, name, allowed_approach_speed).
# allowed_approach_speed is in the same units as the commanded velocity (fraction of full speed).
Barrier = tuple[float, np.ndarray, str, float]


@dataclass
class HandClearanceConfig:
    mode: str = 'flat'
    far_m: float = 0.35               # full speed at/after this TCP-to-hand distance
    near_m: float = 0.12              # near_scale reached here
    near_scale: float = 0.15
    stop_m: float = 0.10              # 0.0x (approach hold) at/below this distance
    hold_tangential_scale: float = 0.15  # cbf: |v| cap while inside stop_m
    hand_radius_m: float = 0.0        # subtracted from centroid distance (hand is not a point)
    tcp_frame: str = 'world'          # frame of tcp_xyz; hand points in another frame need a transform


def hand_clearance_scale(dist_m: float, cfg: HandClearanceConfig | None = None) -> float:
    """C0-continuous, monotone non-decreasing speed scale in [0, 1] for a TCP-to-hand clearance."""
    c = cfg or HandClearanceConfig()
    d = float(dist_m)
    if not math.isfinite(d):
        return 0.0 if math.isnan(d) or d < 0 else 1.0
    stop = max(0.0, float(c.stop_m))
    near = max(stop, float(c.near_m))
    far = max(near, float(c.far_m))
    lo = max(0.0, min(1.0, float(c.near_scale)))
    if d <= stop:
        return 0.0
    if d >= far:
        return 1.0
    if d <= near:
        # linear from 0 at stop to `lo` at near (degenerate stop==near is handled by d <= stop above)
        return lo * (d - stop) / max(near - stop, 1e-12)
    t = (d - near) / max(far - near, 1e-12)
    return lo + (1.0 - lo) * (t * t * (3.0 - 2.0 * t))


def _apply_transform(pt: np.ndarray, tf: Any) -> np.ndarray:
    """Apply a 4x4 homogeneous matrix or an (R, t) pair to a 3D point."""
    if isinstance(tf, (tuple, list)) and len(tf) == 2:
        R = np.asarray(tf[0], dtype=np.float64).reshape(3, 3)
        t = np.asarray(tf[1], dtype=np.float64).reshape(3)
        return R @ pt + t
    T = np.asarray(tf, dtype=np.float64).reshape(4, 4)
    return T[:3, :3] @ pt + T[:3, 3]


def _finite_xyz(v: Any) -> np.ndarray | None:
    try:
        a = np.asarray(v, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError):
        return None
    if a.size != 3 or not np.all(np.isfinite(a)):
        return None
    return a


def hand_points_from_payload(
    det_payload: dict,
    *,
    min_conf: float = 0.40,
    tcp_frame: str = 'world',
    hand_to_tcp_frame: Any = None,
) -> list[tuple[np.ndarray, Any, float]]:
    """Return [(xyz_in_tcp_frame, original_xyz, confidence)] for every confident `human_hand`.

    Points come from `workspace_intrusion` and from each `detections[]` entry. Without a transform
    the points are used only when the payload `frame_id` already equals `tcp_frame`; the detector
    publishes in `jenga_table` by default, so callers must pass the table->world transform.
    """
    frame = str(det_payload.get('frame_id', 'jenga_table'))
    if hand_to_tcp_frame is None and frame != str(tcp_frame):
        return []
    raw: list[tuple[Any, float]] = []
    intr = det_payload.get('workspace_intrusion') or {}
    if isinstance(intr, dict) and intr.get('human_hand'):
        try:
            conf = float(intr.get('confidence', 1.0))
        except (TypeError, ValueError):
            conf = float('nan')
        if conf >= min_conf:
            raw.append((intr.get('xyz_m'), conf))
    for d in det_payload.get('detections') or ():
        if isinstance(d, dict) and d.get('class_name') == 'human_hand':
            try:
                conf = float(d.get('confidence', 0.0))
            except (TypeError, ValueError):
                continue
            if conf >= min_conf:
                raw.append((d.get('xyz_m'), conf))
    out: list[tuple[np.ndarray, Any, float]] = []
    for xyz, conf in raw:
        a = _finite_xyz(xyz)
        if a is None:
            continue
        if hand_to_tcp_frame is not None:
            try:
                a = _apply_transform(a, hand_to_tcp_frame)
            except (TypeError, ValueError):
                return []
            if not np.all(np.isfinite(a)):
                continue
        out.append((a, xyz, conf))
    return out


def hand_barriers(
    tcp_xyz: Sequence[float],
    hand_points: Sequence[np.ndarray],
    cfg: HandClearanceConfig | None = None,
) -> tuple[list[Barrier], float | None]:
    """Build one CBF barrier per hand point, plus the |v| cap implied by the closest hand.

    Returns (barriers, max_norm). max_norm is None unless some hand is inside stop_m, in which case it
    is hold_tangential_scale (or 0.0 if the TCP sits on the hand centroid and no normal exists).
    """
    c = cfg or HandClearanceConfig()
    p = np.asarray(tcp_xyz, dtype=np.float64)
    out: list[Barrier] = []
    max_norm: float | None = None
    for k, h in enumerate(hand_points):
        diff = p - np.asarray(h, dtype=np.float64)
        dc = float(np.linalg.norm(diff))
        d = dc - float(c.hand_radius_m)
        if dc < 1e-6:
            max_norm = 0.0
            continue
        n = diff / dc
        out.append((d, n, f'human_hand[{k}]', hand_clearance_scale(d, c)))
        if d <= float(c.stop_m):
            cap = max(0.0, float(c.hold_tangential_scale))
            max_norm = cap if max_norm is None else min(max_norm, cap)
    return out, max_norm


def envelope_cbf_barriers(
    candidates: Sequence[tuple[float, np.ndarray, str]], cfg: EnvelopeConfig,
) -> list[Barrier]:
    """Turn `envelope_barriers` output into CBF barriers using the envelope's own sqrt ramp.

    The allowed approach speed follows evaluate_envelope's curve (1.0 outside slow_zone_m, down to
    min_scale at the boundary). Like the existing envelope it never brakes below min_scale; hard
    stops remain the job of MotionGate / the table floor clamp.
    """
    out: list[Barrier] = []
    zone = max(float(cfg.slow_zone_m), 1e-6)
    for d, n, name in candidates:
        if not cfg.enabled or d >= zone:
            a = 1.0
        else:
            t = max(0.0, min(1.0, float(d) / zone))
            a = cfg.min_scale + (1.0 - cfg.min_scale) * math.sqrt(t)
        nn = np.asarray(n, dtype=np.float64)
        out.append((float(d), nn, name, float(a)))
        if cfg.enabled and d < 0.0:
            # Inside: cap the speed along every axis direction except the exit normal at min_scale, so
            # tangential motion cannot run at full speed deeper inside a block (audit E5).
            for w in np.vstack((np.eye(3), -np.eye(3))):
                if float(np.dot(w, nn)) < 0.95:
                    out.append((float(d), -w, f'{name}:inside', float(cfg.min_scale)))
    return out


def _floor4(x: float) -> float:
    """Round a speed scale *down* to 4 dp so display rounding can never loosen a cap."""
    return math.floor(float(x) * 1e4) / 1e4


def _approach(v: np.ndarray, n: np.ndarray) -> float:
    return float(-np.dot(n, v))


def uniform_safe_scale(
    v: Sequence[float], barriers: Sequence[Barrier], max_norm: float | None = None,
) -> float:
    """Largest k in [0, 1] such that k*v satisfies every barrier (pure speed scaling, no redirection)."""
    vv = np.asarray(v, dtype=np.float64)
    if not np.all(np.isfinite(vv)):
        return 0.0
    k = 1.0
    for _, n, _, a in barriers:
        if not np.all(np.isfinite(n)) or not math.isfinite(a):
            return 0.0
        ap = _approach(vv, n)
        if ap > max(a, 0.0):
            k = min(k, max(a, 0.0) / ap)
    if max_norm is not None:
        vn = float(np.linalg.norm(vv))
        if vn > max_norm:
            k = min(k, max(0.0, max_norm) / vn)
    return max(0.0, min(1.0, k))


def cbf_project_velocity(
    v: Sequence[float],
    barriers: Sequence[Barrier],
    *,
    max_norm: float | None = None,
    iters: int = 200,
    tol: float = 1e-9,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Minimally modify commanded velocity `v` so that, for every barrier, approach speed <= allowed.

    Solves  min ||v' - v||  s.t.  -n_i . v' <= a_i  (and ||v'|| <= max_norm)  with Dykstra's
    alternating projections. Because v' = 0 is always feasible, the result is the Euclidean
    projection onto a convex set containing the origin, so ||v'|| <= ||v|| and tangential motion is
    preserved wherever possible.

    Guarantees, checked on every call before returning:
      * every barrier constraint and max_norm hold,
      * ||v'|| <= ||v||,
      * approach speed toward each barrier never exceeds the commanded approach speed
        (max(0, -n.v') <= max(0, -n.v)), i.e. redirection never pushes the TCP toward another hazard.
    If the projection would break any of these (e.g. two hands on opposite sides), the result falls
    back to uniform scaling k*v, which satisfies all of them trivially.
    """
    vv = np.asarray(v, dtype=np.float64).reshape(3)
    info: dict[str, Any] = {'method': 'unchanged', 'binding': [], 'uniform_scale': 1.0}
    if not np.all(np.isfinite(vv)):
        info.update(method='non_finite_input', uniform_scale=0.0)
        return np.zeros(3), info
    clean: list[Barrier] = []
    for d, n, name, a in barriers:
        nn = np.asarray(n, dtype=np.float64).reshape(3)
        nl = float(np.linalg.norm(nn))
        if not np.all(np.isfinite(nn)) or nl < 1e-9 or not math.isfinite(float(a)):
            info.update(method='invalid_barrier', uniform_scale=0.0, binding=[name])
            return np.zeros(3), info
        clean.append((float(d), nn / nl, name, max(0.0, float(a))))
    if max_norm is not None and not math.isfinite(float(max_norm)):
        max_norm = 0.0
    k_uni = uniform_safe_scale(vv, clean, max_norm)
    info['uniform_scale'] = k_uni

    def violated(x: np.ndarray, slack: float) -> list[str]:
        bad = [name for _, n, name, a in clean if _approach(x, n) > a + slack]
        if max_norm is not None and float(np.linalg.norm(x)) > max_norm + slack:
            bad.append('max_norm')
        return bad

    info['binding'] = violated(vv, tol)
    if not info['binding']:
        return vv.copy(), info

    projs = []
    for _, n, _, a in clean:
        def _p(y: np.ndarray, n=n, a=a) -> np.ndarray:
            s = float(np.dot(n, y)) + a
            return y - s * n if s < 0.0 else y
        projs.append(_p)
    if max_norm is not None:
        r = max(0.0, float(max_norm))

        def _ball(y: np.ndarray) -> np.ndarray:
            yn = float(np.linalg.norm(y))
            return y * (r / yn) if yn > r else y
        projs.append(_ball)

    x = vv.copy()
    incr = [np.zeros(3) for _ in projs]
    for _ in range(max(1, int(iters))):
        x_prev = x
        for j, P in enumerate(projs):
            y = x + incr[j]
            x = P(y)
            incr[j] = y - x
        if float(np.linalg.norm(x - x_prev)) < 1e-12:
            break
    # Polish residual infeasibility from finite iterations with a tiny uniform shrink.
    x = x * uniform_safe_scale(x, clean, max_norm)

    ok = not violated(x, tol) and float(np.linalg.norm(x)) <= float(np.linalg.norm(vv)) + tol
    if ok:
        for _, n, _, _ in clean:
            if max(0.0, _approach(x, n)) > max(0.0, _approach(vv, n)) + tol:
                ok = False
                break
    if ok:
        info['method'] = 'projected'
        return x, info
    info['method'] = 'uniform_fallback'
    return vv * k_uni, info


def evaluate_semantic_caution(
    det_payload: dict | None,
    now_mono: float,
    det_stamp_mono: float,
    *,
    max_age_s: float = 0.60,
    hand_scale: float = 0.35,
    min_conf: float = 0.40,
    enabled: bool = True,
    clearance: HandClearanceConfig | None = None,
    tcp_xyz: Sequence[float] | None = None,
    hand_to_tcp_frame: Any = None,
    move_dir: Sequence[float] | None = None,
    cmd_speed_frac: float = 1.0,
    extra_barriers: Sequence[Barrier] = (),
) -> dict:
    """Advisory shared-autonomy speed cap when ROCm YOLOE-26s-seg detects a human hand in workspace.

    With the default `clearance` (mode 'flat') the result is identical to the legacy flat cap.
    Mode 'ramp' scales by 3D TCP-to-hand clearance; mode 'cbf' additionally brakes only the
    approaching velocity component (see `cbf_project_velocity`). Extra result keys in those modes:
      clearance_m, hold, mode, and for cbf with `move_dir`: velocity (projected vector, same units
      as move_dir * cmd_speed_frac), velocity_scale (|v'|/|v|), cbf_method, binding.
    In 'cbf' mode `speed_scale` is the *uniform* factor that keeps the un-redirected command safe,
    so callers that can only scale `move_dir` stay correct; callers that can steer should use
    `velocity`.

    Fail-safe invariants:
      - Never accelerates (`speed_scale` in [0, 1.0]; 0.0 only in ramp/cbf hold).
      - Decays automatically to 1.0 after `max_age_s` if perception stops publishing.
      - If a hand is detected but cannot be located in the TCP frame, falls back to the flat cap.
      - Advisory speed cap only; never overrides MotionGate or envelope hard stops.
    """
    idle = {'active': False, 'speed_scale': 1.0, 'reason': '', 'hand_xyz_m': None, 'confidence': 0.0}
    if not enabled or not isinstance(det_payload, dict):
        return idle
    if det_stamp_mono <= 0.0 or (float(now_mono) - float(det_stamp_mono)) > float(max_age_s):
        return idle
    flat: dict | None = None
    intr = det_payload.get('workspace_intrusion') or {}
    if isinstance(intr, dict) and intr.get('human_hand') and float(intr.get('confidence', 1.0)) >= min_conf:
        flat = {
            'active': True,
            'speed_scale': float(hand_scale),
            'reason': 'human_hand_caution',
            'hand_xyz_m': intr.get('xyz_m'),
            'confidence': float(intr.get('confidence', 1.0)),
        }
    if flat is None:
        for d in det_payload.get('detections') or ():
            if isinstance(d, dict) and d.get('class_name') == 'human_hand' and float(d.get('confidence', 0.0)) >= min_conf:
                flat = {
                    'active': True,
                    'speed_scale': float(hand_scale),
                    'reason': 'human_hand_caution',
                    'hand_xyz_m': d.get('xyz_m'),
                    'confidence': float(d.get('confidence', 0.0)),
                }
                break
    if flat is None:
        return idle

    c = clearance or HandClearanceConfig()
    mode = c.mode if c.mode in HAND_CLEARANCE_MODES else 'flat'
    if mode == 'flat':
        return flat
    tcp = None if tcp_xyz is None else _finite_xyz(tcp_xyz)
    pts = [] if tcp is None else hand_points_from_payload(
        det_payload, min_conf=min_conf, tcp_frame=c.tcp_frame, hand_to_tcp_frame=hand_to_tcp_frame,
    )
    if not pts:
        out = dict(flat)
        out.update(mode=mode, reason='human_hand_caution_unlocated', clearance_m=None, hold=False)
        return out

    dists = [float(np.linalg.norm(tcp - h)) - float(c.hand_radius_m) for h, _, _ in pts]
    j = int(np.argmin(dists))
    d_min = dists[j]
    iso = hand_clearance_scale(d_min, c)
    out = {
        'active': True,
        'speed_scale': _floor4(iso),
        'reason': 'human_hand_hold' if iso <= 0.0 else 'human_hand_clearance',
        'hand_xyz_m': pts[j][1],
        'confidence': float(pts[j][2]),
        'clearance_m': round(d_min, 4),
        'hold': bool(iso <= 0.0),
        'mode': mode,
    }
    if mode != 'cbf' or move_dir is None:
        return out
    u = _finite_xyz(move_dir)
    if u is None:
        return out
    v = u * max(0.0, float(cmd_speed_frac))
    if float(np.linalg.norm(v)) < 1e-12:
        out.update(speed_scale=1.0, velocity=[0.0, 0.0, 0.0], velocity_scale=1.0, cbf_method='zero_command', binding=[])
        return out
    bars, max_norm = hand_barriers(tcp, [h for h, _, _ in pts], c)
    v_out, info = cbf_project_velocity(v, list(bars) + list(extra_barriers), max_norm=max_norm)
    vn = float(np.linalg.norm(v))
    out.update(
        speed_scale=_floor4(info['uniform_scale']),
        velocity=[float(x) for x in v_out],
        velocity_scale=round(float(np.linalg.norm(v_out)) / vn, 4),
        cbf_method=info['method'],
        binding=list(info['binding']),
        # hold only when the command must stop; inside stop_m, retreat/tangential motion still moves at
        # hold_tangential_scale so the operator can back away from the hand.
        hold=bool(info['uniform_scale'] <= 0.0),
        inside_stop=bool(max_norm is not None),
    )
    out['reason'] = 'human_hand_hold' if out['hold'] else 'human_hand_cbf'
    return out

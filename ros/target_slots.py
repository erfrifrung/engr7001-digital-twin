"""Target sorting slots & ±3 mm / ±2 deg alignment verification (ROS-free)."""
from __future__ import annotations

import math
from typing import Any, Sequence

DEFAULT_SLOTS = [
    {'id': 0, 'name': 'Slot A (North)',  'xyz': [0.32,  0.12, -0.0005], 'yaw_deg': 0.0,  'size': [0.075, 0.025, 0.015]},
    {'id': 1, 'name': 'Slot B (Center)', 'xyz': [0.32,  0.00, -0.0005], 'yaw_deg': 0.0,  'size': [0.075, 0.025, 0.015]},
    {'id': 2, 'name': 'Slot C (South)',  'xyz': [0.32, -0.12, -0.0005], 'yaw_deg': 90.0, 'size': [0.075, 0.025, 0.015]},
]


def yaw_diff_180_deg(a_deg: float, b_deg: float) -> float:
    return abs(((a_deg - b_deg + 90.0) % 180.0) - 90.0)


def check_slot_alignment(
    tcp_xyz: Sequence[float] | None,
    tcp_yaw_deg: float = 0.0,
    slots: Sequence[dict[str, Any]] = DEFAULT_SLOTS,
    *,
    pos_tol_mm: float = 3.0,
    yaw_tol_deg: float = 2.0,
) -> list[dict[str, Any]]:
    """Return per-slot alignment telemetry and `aligned: True` when within ±3 mm XY and ±2° yaw."""
    out = []
    for s in slots:
        sx, sy, sz = [float(v) for v in s['xyz']]
        syaw = float(s.get('yaw_deg', 0.0))
        if tcp_xyz is None:
            out.append({**s, 'dx_mm': None, 'dy_mm': None, 'dist_mm': None, 'dyaw_deg': None, 'aligned': False})
            continue
        dx_mm = (float(tcp_xyz[0]) - sx) * 1000.0
        dy_mm = (float(tcp_xyz[1]) - sy) * 1000.0
        dist_mm = math.hypot(dx_mm, dy_mm)
        dyaw = yaw_diff_180_deg(tcp_yaw_deg, syaw)
        aligned = (dist_mm <= pos_tol_mm) and (dyaw <= yaw_tol_deg) and (abs(float(tcp_xyz[2]) - sz) <= 0.035)
        out.append({
            **s,
            'dx_mm': round(dx_mm, 2),
            'dy_mm': round(dy_mm, 2),
            'dist_mm': round(dist_mm, 2),
            'dyaw_deg': round(dyaw, 2),
            'aligned': bool(aligned),
        })
    return out

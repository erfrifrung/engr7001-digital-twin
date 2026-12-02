"""Display-only helpers for WP3's YOLOE semantic layer in the twin GUI (pure Python, no ROS imports).

SemanticMaskCache  keeps the latest `semantic_masks` outlines from /wp3_live/gpu_detections (16-vertex polygons in each
                   WP3 camera's native pixels) and hands them to /overlay/<cam>.json rescaled to that GUI camera.
BoardGuard         pre-flight reminder: the 8x6 calibration checkerboard is still on the table while the REAL arm is
                   running outside calibration. Advisory only: it never stops, slows or arms anything.
"""
from __future__ import annotations

import math
from typing import Any, Mapping

MASK_MAX_AGE_S = 1.5          # outlines older than this are not drawn (perception stalled or camera gone)
BOARD_MIN_CONF = 0.60         # geometry_footprint_v1 reports a board footprint at exactly 0.60
BOARD_CONFIRM_S = 1.0         # must keep seeing it this long before warning (one noisy frame is not a board)
BOARD_CLEAR_S = 3.0           # forget it after this long without evidence (also covers perception going quiet)
BOARD_CLASS = 'checkerboard'
BOARD_MESSAGE = 'Calibration board detected on table — remove before stacking'
WP3_ROLES = ('wrist', 'tripod', 'third')


def _num(v: Any, default: float = 0.0) -> float:
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    return f if math.isfinite(f) else default


def camera_matches_role(cid: str, role: str) -> bool:
    """GUI camera ids come from topic names (`tripod`, `third`, `wrist`, `tripod2`, ...); WP3 uses fixed roles."""
    c, r = str(cid or '').lower(), str(role or '').lower()
    if not c or not r:
        return False
    if c == r:
        return True
    others = [x for x in WP3_ROLES if x != r]
    return r in c and not any(o in c for o in others)


def clean_mask_rows(payload: Mapping[str, Any] | None) -> list[dict[str, Any]]:
    """Validated outline rows from a gpu_detections payload. Malformed rows are dropped, never raised on."""
    out: list[dict[str, Any]] = []
    rows = payload.get('semantic_masks') if isinstance(payload, Mapping) else None
    if not isinstance(rows, list):
        return out
    for r in rows[:64]:
        if not isinstance(r, Mapping):
            continue
        pts = r.get('contour')
        wh = r.get('image_wh')
        if not isinstance(pts, list) or len(pts) < 3 or not isinstance(wh, (list, tuple)) or len(wh) != 2:
            continue
        w, h = _num(wh[0]), _num(wh[1])
        if w <= 0 or h <= 0:
            continue
        poly = []
        for p in pts[:64]:
            if isinstance(p, (list, tuple)) and len(p) == 2:
                poly.append([_num(p[0]), _num(p[1])])
        if len(poly) < 3:
            continue
        out.append({
            'camera_role': str(r.get('camera_role') or ''),
            'class_name': str(r.get('class_name') or 'unknown_obstacle')[:40],
            'confidence': round(_num(r.get('confidence')), 3),
            'image_wh': [w, h],
            'contour': poly,
        })
    return out


class SemanticMaskCache:
    """Latest YOLOE outlines, served per GUI camera in that camera's camera_info pixel size."""

    def __init__(self, max_age_s: float = MASK_MAX_AGE_S):
        self.max_age_s = float(max_age_s)
        self.rows: list[dict[str, Any]] = []
        self.stamp = 0.0

    def update(self, payload: Mapping[str, Any] | None, now: float) -> None:
        self.rows = clean_mask_rows(payload)
        self.stamp = float(now)

    def for_camera(self, cid: str, out_w: float, out_h: float, now: float) -> list[dict[str, Any]]:
        if not self.rows or now - self.stamp > self.max_age_s:
            return []
        res = []
        for r in self.rows:
            if not camera_matches_role(cid, r['camera_role']):
                continue
            sx = (float(out_w) / r['image_wh'][0]) if out_w else 1.0
            sy = (float(out_h) / r['image_wh'][1]) if out_h else 1.0
            res.append({
                'cls': r['class_name'],
                'conf': r['confidence'],
                'pts': [[round(x * sx, 1), round(y * sy, 1)] for x, y in r['contour']],
            })
        return res


def board_evidence(payload: Mapping[str, Any] | None, min_conf: float = BOARD_MIN_CONF) -> dict[str, Any] | None:
    """Strongest sign of a checkerboard in one gpu_detections payload (3D footprint or YOLOE mask), else None."""
    if not isinstance(payload, Mapping):
        return None
    best: dict[str, Any] | None = None

    def consider(conf: float, source: str, role: str) -> None:
        nonlocal best
        if conf >= min_conf and (best is None or conf > best['confidence']):
            best = {'confidence': round(conf, 3), 'source': source, 'camera_role': role}

    for d in payload.get('detections') or ():
        if not isinstance(d, Mapping):
            continue
        if d.get('class_name') == BOARD_CLASS:
            consider(_num(d.get('confidence')), str(d.get('method') or 'geometry'), str(d.get('camera_role') or ''))
        elif d.get('semantic_class') == BOARD_CLASS:
            consider(_num(d.get('semantic_conf')), 'yoloe_fused', str(d.get('camera_role') or ''))
    for r in clean_mask_rows(payload):
        if r['class_name'] == BOARD_CLASS:
            consider(r['confidence'], 'yoloe_mask', r['camera_role'])
    return best


class BoardGuard:
    """Debounced 'checkerboard still on the table' reminder for real-arm runs (advisory, display only)."""

    def __init__(self, *, min_conf: float = BOARD_MIN_CONF, confirm_s: float = BOARD_CONFIRM_S,
                 clear_s: float = BOARD_CLEAR_S):
        self.min_conf = float(min_conf)
        self.confirm_s = float(confirm_s)
        self.clear_s = float(clear_s)
        self.first_seen: float | None = None
        self.last_seen: float | None = None
        self.last: dict[str, Any] | None = None

    def update(self, payload: Mapping[str, Any] | None, now: float) -> None:
        ev = board_evidence(payload, self.min_conf)
        if ev is None:
            if self.last_seen is not None and now - self.last_seen > self.clear_s:
                self.first_seen = self.last_seen = self.last = None
            return
        if self.last_seen is None or now - self.last_seen > self.clear_s:
            self.first_seen = now
        self.last_seen = now
        self.last = ev

    def present(self, now: float) -> bool:
        if self.first_seen is None or self.last_seen is None:
            return False
        if now - self.last_seen > self.clear_s:
            return False
        return self.last_seen - self.first_seen >= self.confirm_s

    def status(self, now: float, *, real: bool, armed: bool, calibrating: bool) -> dict[str, Any]:
        on_table = self.present(now)
        if not on_table:
            level, msg = 'off', ''
        elif calibrating:
            level, msg = 'off', 'Calibration board in view (expected while calibrating)'
        elif real:
            level, msg = 'warn', BOARD_MESSAGE
        else:
            level, msg = 'info', BOARD_MESSAGE
        ev = self.last if on_table else None
        return {
            'board_on_table': on_table,
            'level': level,
            'message': msg,
            'real': bool(real),
            'armed': bool(armed),
            'calibrating': bool(calibrating),
            'confidence': ev['confidence'] if ev else None,
            'source': ev['source'] if ev else None,
            'camera_role': ev['camera_role'] if ev else None,
            'seen_for_s': round(self.last_seen - self.first_seen, 1) if ev and self.first_seen is not None else 0.0,
        }

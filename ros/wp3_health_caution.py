"""Degraded-perception speed caution from WP3's /wp3_live/health (ROS-free).

When WP3 says its view of the table is degraded (a camera stale or frozen, only one view left, lost calibration,
camera moved, or the health topic itself stops after it was running), the twin's knowledge of where blocks and
hands are is older or thinner than usual. This module turns that into an advisory speed cap (default 0.40x),
combined by min() with the envelope and the YOLOE hand caution in etee_hold.py.

Fail-safe invariants (same contract as envelope_protection.evaluate_semantic_caution):
  - Never accelerates: speed_scale is in (0, 1.0].
  - Advisory only: never overrides MotionGate, the envelope hard stops or the F/T stop.
  - No health message EVER received (sim / mock / WP3 not launched) -> idle, so non-perception runs are unchanged.
  - Health that stops arriving after it was seen -> degraded (perception went away mid-run).
  - Unknown status strings count as degraded.
  - A short hold (default 1.0 s) after recovery stops the speed flickering on a one-tick blip.
"""
from __future__ import annotations

from typing import Any

DEGRADED_SCALE = 0.40
MAX_AGE_S = 1.0
HOLD_S = 1.0
OK_STATUSES = ('ok', 'roi_empty')                 # roi_empty = nothing on the table, the cameras are fine
OK_FALLBACK = ('dual_view',)                       # wrist + side both qualified (policies._select_primary_and_side)


def _idle(reason: str = '') -> dict[str, Any]:
    return {'active': False, 'speed_scale': 1.0, 'reason': reason, 'reasons': [], 'age_s': None}


def evaluate_health_caution(
    health: dict | None,
    now_mono: float,
    health_stamp_mono: float,
    *,
    enabled: bool = True,
    degraded_scale: float = DEGRADED_SCALE,
    max_age_s: float = MAX_AGE_S,
) -> dict[str, Any]:
    """Return {'active', 'speed_scale', 'reason', 'reasons', 'age_s'} for one /wp3_live/health payload."""
    if not enabled:
        return _idle('disabled')
    if health is None or health_stamp_mono <= 0.0:
        return _idle('no_health_topic')
    scale = max(0.05, min(1.0, float(degraded_scale)))
    age = max(0.0, float(now_mono) - float(health_stamp_mono))
    reasons: list[str] = []
    if age > float(max_age_s):
        reasons.append('wp3_health_stale')
    if not isinstance(health, dict):
        reasons.append('wp3_health_invalid')
    else:
        status = str(health.get('status', ''))
        if status not in OK_STATUSES:
            reasons.append(f'status:{status or "missing"}')
        mode = health.get('fallback_mode')
        if mode not in OK_FALLBACK:
            reasons.append(f'fallback:{mode}')
        cams = health.get('camera_health')
        if isinstance(cams, dict):
            for role in sorted(cams):
                ch = cams[role]
                st = str(ch.get('status', 'missing')) if isinstance(ch, dict) else 'invalid'
                if st != 'ok':
                    reasons.append(f'camera:{role}:{st}')
    if not reasons:
        out = _idle('')
        out['age_s'] = round(age, 3)
        return out
    return {
        'active': True,
        'speed_scale': round(scale, 3),
        'reason': 'wp3_degraded',
        'reasons': reasons,
        'age_s': round(age, 3),
    }


class HealthCaution:
    """Keeps the latest /wp3_live/health and applies a short hold after recovery."""

    def __init__(self, *, enabled: bool = True, degraded_scale: float = DEGRADED_SCALE,
                 max_age_s: float = MAX_AGE_S, hold_s: float = HOLD_S) -> None:
        self.enabled = bool(enabled)
        self.degraded_scale = float(degraded_scale)
        self.max_age_s = float(max_age_s)
        self.hold_s = float(hold_s)
        self.health: dict | None = None
        self.stamp = 0.0
        self._last_active_t: float | None = None
        self._last_active: dict[str, Any] | None = None

    def on_health(self, payload: Any, now_mono: float) -> None:
        self.health = payload if isinstance(payload, dict) else {'status': 'invalid'}
        self.stamp = float(now_mono)

    def evaluate(self, now_mono: float) -> dict[str, Any]:
        res = evaluate_health_caution(self.health, now_mono, self.stamp, enabled=self.enabled,
                                      degraded_scale=self.degraded_scale, max_age_s=self.max_age_s)
        if res['active']:
            self._last_active_t, self._last_active = float(now_mono), res
            return res
        if (self.enabled and self._last_active is not None and self._last_active_t is not None
                and float(now_mono) - self._last_active_t < self.hold_s):
            held = dict(self._last_active)
            held['reason'] = 'wp3_degraded_hold'
            held['age_s'] = res['age_s']
            return held
        return res

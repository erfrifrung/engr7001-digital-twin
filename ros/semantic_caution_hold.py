"""Hold-time hysteresis for the advisory YOLOE human-hand speed cap.

Why: `evaluate_semantic_caution` (envelope_protection.py) is memoryless. Each control tick it looks only at the
latest `/wp3_live/gpu_detections` payload, so a hand detection that is present in one frame and gone in the next
(e.g. a single-frame `human_hand` at confidence ~0.47, just above `min_conf=0.40`) toggles the cap
0.35x -> 1.0x -> 0.35x. On 2 Dec this showed up as speed-cap flicker on the real arm.

What this adds: the cap still engages on the *first* qualifying detection (no added latency on the safe side),
but it is released only after no qualifying detection has been seen for `hold_s` seconds (default 1.5 s),
measured from the stamp of the last positive detection. Repeatedly evaluating the same stale payload therefore
cannot extend the hold, and if perception stops publishing the cap still decays to 1.0 after `hold_s`.

Invariants kept from `evaluate_semantic_caution`:
  - never accelerates (`speed_scale` in (0, 1.0]);
  - `enabled=False` returns idle immediately and clears the hold;
  - advisory only: callers still take min() with envelope / MotionGate scales.
`hold_s <= 0` reproduces the old memoryless behaviour exactly.
"""
from __future__ import annotations

import math
from typing import Any

from envelope_protection import evaluate_semantic_caution

DEFAULT_HOLD_S = 1.5


class SemanticCautionHold:
    """Stateful wrapper around `evaluate_semantic_caution` with release-side hold-time hysteresis."""

    def __init__(self, hold_s: float = DEFAULT_HOLD_S, **caution_kwargs: Any) -> None:
        hold = float(hold_s)
        if not math.isfinite(hold) or hold < 0.0:
            raise ValueError(f'hold_s must be a finite value >= 0, got {hold_s!r}')
        self.hold_s = hold
        self.caution_kwargs = dict(caution_kwargs)
        self._last_pos_stamp: float | None = None
        self._last_active: dict | None = None
        self.raw_transitions = 0   # how many times the memoryless cap would have toggled (flicker counter)
        self._raw_prev = False

    def reset(self) -> None:
        self._last_pos_stamp = None
        self._last_active = None
        self._raw_prev = False

    def update(self, det_payload: dict | None, now_mono: float, det_stamp_mono: float, *, enabled: bool = True) -> dict:
        """Return the caution dict for this tick (same keys as `evaluate_semantic_caution` plus hold fields)."""
        raw = evaluate_semantic_caution(det_payload, now_mono, det_stamp_mono, enabled=enabled, **self.caution_kwargs)
        if bool(raw['active']) != self._raw_prev:
            self.raw_transitions += 1
            self._raw_prev = bool(raw['active'])
        if not enabled:
            self.reset()
            return {**raw, 'held': False, 'hold_remaining_s': 0.0}
        if raw['active']:
            stamp = float(det_stamp_mono)
            if self._last_pos_stamp is None or stamp >= self._last_pos_stamp:
                self._last_pos_stamp = stamp
                self._last_active = dict(raw)
            return {**raw, 'held': False, 'hold_remaining_s': round(self.hold_s, 3)}
        if self.hold_s > 0.0 and self._last_pos_stamp is not None and self._last_active is not None:
            remaining = self.hold_s - (float(now_mono) - self._last_pos_stamp)
            if remaining > 0.0:
                held = dict(self._last_active)
                held['speed_scale'] = min(1.0, max(1e-3, float(held['speed_scale'])))
                held['reason'] = 'human_hand_caution_hold'
                held['held'] = True
                held['hold_remaining_s'] = round(remaining, 3)
                return held
            self._last_pos_stamp = None
            self._last_active = None
        return {**raw, 'held': False, 'hold_remaining_s': 0.0}

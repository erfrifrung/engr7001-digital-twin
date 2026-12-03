#!/usr/bin/env python3
"""ROS-free tests for the YOLOE hand speed-cap hold-time hysteresis (semantic_caution_hold.py)."""
from __future__ import annotations

from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from semantic_caution_hold import DEFAULT_HOLD_S, SemanticCautionHold  # noqa: E402

HAND_047 = {'detections': [{'class_name': 'human_hand', 'confidence': 0.47, 'xyz_m': [0.1, 0.0, 0.1]}]}
NO_HAND = {'detections': [{'class_name': 'jenga_block', 'confidence': 0.9}]}


def _replay(hold: SemanticCautionHold, frames, tick_s=0.02, det_period_s=0.1, t_end=3.0):
    """Drive the control loop at 50 Hz with a detector publishing every 100 ms; return [(t, scale)]."""
    out = []
    t = 0.0
    last_payload, last_stamp = None, 0.0
    k = 0
    while t <= t_end + 1e-9:
        if t + 1e-9 >= k * det_period_s:
            last_payload = frames(k)
            last_stamp = t
            k += 1
        out.append((round(t, 3), hold.update(last_payload, t, last_stamp)['speed_scale']))
        t += tick_s
    return out


def test_default_hold_is_1p5_s():
    assert DEFAULT_HOLD_S == 1.5
    assert SemanticCautionHold().hold_s == 1.5


def test_single_frame_047_flicker_is_held_not_toggled():
    """2 Dec case: one 0.47-confidence hand frame between empty frames."""
    frames = lambda k: HAND_047 if k == 5 else NO_HAND  # noqa: E731  (detection at t = 0.5 s only)
    memoryless = SemanticCautionHold(hold_s=0.0)
    held = SemanticCautionHold(hold_s=1.5)
    trace_old = _replay(memoryless, frames)
    trace_new = _replay(held, frames)
    # Old behaviour: cap on during the 0.1 s the payload is latest, then straight back to 1.0
    on_old = [t for t, s in trace_old if s < 1.0]
    assert on_old and min(on_old) == pytest.approx(0.5) and max(on_old) < 0.6
    # New behaviour: engages at the same instant (no added latency) and holds 1.5 s from the detection stamp
    on_new = [t for t, s in trace_new if s < 1.0]
    assert min(on_new) == pytest.approx(0.5)
    assert max(on_new) == pytest.approx(1.98, abs=0.021)
    assert all(s == pytest.approx(0.35) for t, s in trace_new if 0.5 <= t < 2.0)
    assert all(s == 1.0 for t, s in trace_new if t >= 2.0)


def test_alternating_detections_give_one_continuous_cap():
    frames = lambda k: HAND_047 if k % 2 == 0 and k < 20 else NO_HAND  # noqa: E731  hand every other frame for 2 s
    old = SemanticCautionHold(hold_s=0.0)
    new = SemanticCautionHold(hold_s=1.5)
    tr_old = _replay(old, frames, t_end=4.0)
    tr_new = _replay(new, frames, t_end=4.0)
    assert old.raw_transitions >= 10          # memoryless cap toggles on/off every 100 ms
    # with hold: one continuous 0.35 segment, no release in between
    scales = [s for t, s in tr_new if t < 3.28]  # last hand frame k=18 at t=1.8 s, hold ends 3.3 s
    first_on = next(i for i, s in enumerate(scales) if s < 1.0)
    assert all(s < 1.0 for s in scales[first_on:])
    assert tr_new[-1][1] == 1.0


def test_never_accelerates_and_disable_clears_hold():
    h = SemanticCautionHold(hold_s=1.5)
    on = h.update(HAND_047, 1.0, 1.0)
    assert on['active'] and 0.0 < on['speed_scale'] <= 1.0 and on['held'] is False
    held = h.update(NO_HAND, 1.5, 1.5)
    assert held['active'] and held['held'] and held['reason'] == 'human_hand_caution_hold'
    assert held['hold_remaining_s'] == pytest.approx(1.0)
    off = h.update(NO_HAND, 1.6, 1.6, enabled=False)
    assert off['active'] is False and off['speed_scale'] == 1.0
    # after disable, re-enabling does not resurrect the old hold
    assert h.update(NO_HAND, 1.7, 1.7)['active'] is False


def test_perception_dropout_still_decays():
    """If /wp3_live/gpu_detections stops, the same old payload must not extend the hold forever."""
    h = SemanticCautionHold(hold_s=1.5)
    assert h.update(HAND_047, 10.0, 10.0)['active']
    assert h.update(HAND_047, 10.5, 10.0)['active']          # still fresh (< 0.6 s max_age)
    assert h.update(HAND_047, 11.4, 10.0)['held']            # stale payload: held, not re-armed
    assert h.update(HAND_047, 11.51, 10.0)['active'] is False


def test_out_of_order_stamp_does_not_shorten_hold():
    h = SemanticCautionHold(hold_s=1.5)
    h.update(HAND_047, 5.0, 5.0)
    h.update(HAND_047, 5.05, 4.9)   # older stamp arriving late
    assert h.update(NO_HAND, 6.45, 6.45)['active']           # still within 1.5 s of the 5.0 stamp


@pytest.mark.parametrize('bad', [-0.1, float('nan'), float('inf')])
def test_rejects_bad_hold(bad):
    with pytest.raises(ValueError):
        SemanticCautionHold(hold_s=bad)


def test_etee_hold_is_wired_to_hysteresis():
    src = (HERE / 'etee_hold.py').read_text(encoding='utf-8')
    assert src.count('self.hand_caution.update(') == 2
    assert 'evaluate_semantic_caution(self._last_gpu_dets' not in src
    assert "'--hand-caution-hold-s'" in src

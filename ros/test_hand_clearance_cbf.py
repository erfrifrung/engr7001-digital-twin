#!/usr/bin/env python3
"""Tests for the hand clearance ramp and directional CBF velocity projection in envelope_protection.

ROS-free: envelope_protection imports only numpy, so this suite runs with plain pytest anywhere.
"""
from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import envelope_protection as ep  # noqa: E402

TOL = 1e-7


def _payload(*hands, frame='world', conf=0.9, intrusion=True):
    dets = [{'class_name': 'human_hand', 'confidence': conf, 'xyz_m': list(h)} for h in hands]
    p = {'frame_id': frame, 'detections': dets}
    if intrusion and hands:
        p['workspace_intrusion'] = {'human_hand': True, 'xyz_m': list(hands[0]), 'confidence': conf}
    return p


def _rand_unit(rng):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v)


# ---------------------------------------------------------------- legacy flat mode is unchanged

def test_flat_default_identical_to_legacy():
    payload = {
        'workspace_intrusion': {'human_hand': True, 'xyz_m': [0.08, -0.04, 0.09], 'confidence': 0.91},
        'detections': [{'class_name': 'human_hand', 'confidence': 0.91, 'xyz_m': [0.08, -0.04, 0.09]}],
    }
    legacy = {
        'active': True, 'speed_scale': 0.35, 'reason': 'human_hand_caution',
        'hand_xyz_m': [0.08, -0.04, 0.09], 'confidence': 0.91,
    }
    assert ep.evaluate_semantic_caution(payload, 10.2, 10.0) == legacy
    # Extra kwargs are ignored in flat mode, even when a TCP is supplied far from the hand.
    assert ep.evaluate_semantic_caution(payload, 10.2, 10.0, tcp_xyz=[5, 5, 5], move_dir=[1, 0, 0]) == legacy
    assert ep.evaluate_semantic_caution(payload, 10.8, 10.0)['speed_scale'] == 1.0
    assert ep.evaluate_semantic_caution(payload, 10.1, 10.0, enabled=False)['active'] is False


def test_unknown_mode_falls_back_to_flat():
    cfg = ep.HandClearanceConfig(mode='bogus')
    r = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=[1, 0, 0])
    assert r['speed_scale'] == 0.35


def test_envelope_refactor_preserves_evaluate_envelope():
    cfg = ep.EnvelopeConfig()
    ev_in = ep.evaluate_envelope([0.30, 0.0, 0.005], [0.0, 0.0, -1.0], cfg)
    ev_out = ep.evaluate_envelope([0.30, 0.0, 0.005], [0.0, 0.0, 1.0], cfg)
    assert 0.15 <= ev_in['speed_scale'] < 0.7 and ev_in['nearest'] == 'table_floor'
    assert ev_out['speed_scale'] == 1.0
    names = [b[2] for b in ep.envelope_barriers([0.3, 0.0, 0.1], cfg)]
    assert names[:6] == ['table_floor', 'ceiling', 'rear_limit', 'fence_far', 'fence_right', 'fence_left']


# ---------------------------------------------------------------- ramp shape

def test_ramp_breakpoints():
    c = ep.HandClearanceConfig()
    assert ep.hand_clearance_scale(0.50, c) == 1.0
    assert ep.hand_clearance_scale(0.35, c) == 1.0
    assert ep.hand_clearance_scale(0.12, c) == pytest.approx(0.15)
    assert ep.hand_clearance_scale(0.10, c) == 0.0
    assert ep.hand_clearance_scale(0.05, c) == 0.0
    assert ep.hand_clearance_scale(0.11, c) == pytest.approx(0.075)
    assert ep.hand_clearance_scale(float('nan'), c) == 0.0
    assert ep.hand_clearance_scale(float('-inf'), c) == 0.0
    assert ep.hand_clearance_scale(float('inf'), c) == 1.0


def test_ramp_monotone_continuous_and_bounded():
    c = ep.HandClearanceConfig()
    ds = np.linspace(0.0, 0.6, 6001)
    s = np.array([ep.hand_clearance_scale(d, c) for d in ds])
    assert np.all((s >= 0.0) & (s <= 1.0))
    assert np.all(np.diff(s) >= -1e-12), 'ramp must be monotone non-decreasing in clearance'
    assert np.max(np.abs(np.diff(s))) < 0.01, 'no step discontinuities'


def test_ramp_degenerate_config_safe():
    c = ep.HandClearanceConfig(far_m=0.1, near_m=0.2, stop_m=0.3, near_scale=2.0)
    for d in np.linspace(0, 0.5, 51):
        assert 0.0 <= ep.hand_clearance_scale(d, c) <= 1.0


# ---------------------------------------------------------------- ramp mode in evaluate_semantic_caution

def test_ramp_mode_uses_3d_distance():
    cfg = ep.HandClearanceConfig(mode='ramp')
    hand = (0.4, 0.0, 0.1)
    far = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=[0.4, 0.40, 0.1])
    assert far['active'] and far['speed_scale'] == 1.0 and far['clearance_m'] == pytest.approx(0.40)
    mid = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=[0.4, 0.0, 0.3])
    assert 0.15 < mid['speed_scale'] < 1.0
    hold = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=[0.4, 0.05, 0.1])
    assert hold['speed_scale'] == 0.0 and hold['hold'] and hold['reason'] == 'human_hand_hold'


def test_ramp_uses_nearest_of_multiple_hands():
    cfg = ep.HandClearanceConfig(mode='ramp')
    p = _payload((1.0, 0, 0), (0.0, 0.0, 0.2), intrusion=False)
    r = ep.evaluate_semantic_caution(p, 1.0, 0.9, clearance=cfg, tcp_xyz=[0, 0, 0])
    assert r['clearance_m'] == pytest.approx(0.2)
    assert r['hand_xyz_m'] == [0.0, 0.0, 0.2]


def test_ramp_applies_table_to_world_transform():
    cfg = ep.HandClearanceConfig(mode='ramp')
    T = np.eye(4)
    T[:3, 3] = [0.30, 0.0, 0.0]
    p = _payload((0.0, 0.0, 0.0), frame='jenga_table')
    r = ep.evaluate_semantic_caution(p, 1.0, 0.9, clearance=cfg, tcp_xyz=[0.30, 0.0, 0.5], hand_to_tcp_frame=T)
    assert r['clearance_m'] == pytest.approx(0.5) and r['speed_scale'] == 1.0
    R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)
    r2 = ep.evaluate_semantic_caution(
        _payload((0.1, 0.0, 0.0), frame='jenga_table'), 1.0, 0.9, clearance=cfg,
        tcp_xyz=[0.0, 0.1, 0.0], hand_to_tcp_frame=(R, np.zeros(3)))
    assert r2['clearance_m'] == pytest.approx(0.0, abs=1e-9) and r2['hold']


@pytest.mark.parametrize('kwargs,payload', [
    ({}, _payload((0, 0, 0), frame='jenga_table')),            # wrong frame, no transform
    ({'tcp_xyz': None}, _payload((0, 0, 0))),                  # no TCP
    ({'tcp_xyz': [0, 0, float('nan')]}, _payload((0, 0, 0))),  # bad TCP
    ({}, {'workspace_intrusion': {'human_hand': True, 'confidence': 0.9}}),  # no xyz
    ({}, _payload((0, float('nan'), 0))),                      # non-finite hand
])
def test_unlocated_hand_fails_safe_to_flat(kwargs, payload):
    cfg = ep.HandClearanceConfig(mode='cbf')
    kw = {'tcp_xyz': [1.0, 1.0, 1.0], 'move_dir': [1, 0, 0]}
    kw.update(kwargs)
    r = ep.evaluate_semantic_caution(payload, 1.0, 0.9, clearance=cfg, **kw)
    assert r['active'] and r['speed_scale'] == 0.35 and r['reason'] == 'human_hand_caution_unlocated'


def test_stale_and_low_conf_are_idle_in_new_modes():
    for mode in ('ramp', 'cbf'):
        cfg = ep.HandClearanceConfig(mode=mode)
        assert not ep.evaluate_semantic_caution(_payload((0, 0, 0)), 5.0, 1.0, clearance=cfg, tcp_xyz=[0, 0, 0.01])['active']
        assert not ep.evaluate_semantic_caution(_payload((0, 0, 0), conf=0.1), 1.0, 0.9, clearance=cfg, tcp_xyz=[0, 0, 0.01])['active']


# ---------------------------------------------------------------- CBF projection behaviour

def test_cbf_tangential_motion_keeps_full_speed():
    cfg = ep.HandClearanceConfig(mode='cbf')
    hand = (0.0, 0.0, 0.0)
    tcp = [0.0, 0.15, 0.0]  # 15 cm away: ramp alone would brake to ~0.2x
    r = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[1, 0, 0])
    assert r['speed_scale'] == 1.0 and r['velocity_scale'] == pytest.approx(1.0)
    assert r['velocity'] == pytest.approx([1.0, 0.0, 0.0])
    away = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[0, 1, 0])
    assert away['speed_scale'] == 1.0


def test_cbf_direct_approach_brakes_to_ramp():
    cfg = ep.HandClearanceConfig(mode='cbf')
    tcp = [0.0, 0.15, 0.0]
    r = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[0, -1, 0])
    expect = ep.hand_clearance_scale(0.15, cfg)
    assert r['speed_scale'] == pytest.approx(expect, abs=1e-4)
    assert r['velocity'] == pytest.approx([0.0, -expect, 0.0], abs=1e-6)


def test_cbf_oblique_keeps_tangential_trims_approach():
    cfg = ep.HandClearanceConfig(mode='cbf')
    tcp = [0.0, 0.15, 0.0]
    v = np.array([1.0, -1.0, 0.0]) / math.sqrt(2)
    r = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=v)
    a = ep.hand_clearance_scale(0.15, cfg)
    assert r['velocity'][0] == pytest.approx(v[0])           # tangential untouched
    assert -r['velocity'][1] == pytest.approx(a, abs=1e-6)  # approach trimmed exactly to allowed
    # Scalar-only callers get a uniform factor that is also safe.
    assert r['speed_scale'] * (-v[1]) <= a + 1e-4


def test_cbf_hold_inside_stop_distance():
    cfg = ep.HandClearanceConfig(mode='cbf')
    tcp = [0.0, 0.08, 0.0]
    r = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[0, -1, 0])
    assert r['hold'] and r['speed_scale'] == 0.0 and np.allclose(r['velocity'], 0.0)
    t = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[1, 0, 0])
    assert t['velocity_scale'] == pytest.approx(cfg.hold_tangential_scale)
    assert not t['hold'] and t['inside_stop'] and t['speed_scale'] == pytest.approx(cfg.hold_tangential_scale)
    back = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[0, 1, 0])
    assert not back['hold'] and back['speed_scale'] > 0.0, 'operator must be able to retreat from a hand'
    on = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=[0, 0, 0], move_dir=[1, 0, 0])
    assert np.allclose(on['velocity'], 0.0) and on['speed_scale'] == 0.0


def test_cbf_without_move_dir_returns_isotropic_ramp():
    cfg = ep.HandClearanceConfig(mode='cbf')
    r = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=[0, 0.2, 0])
    assert r['speed_scale'] == pytest.approx(ep.hand_clearance_scale(0.2, cfg), abs=1e-4)
    assert 'velocity' not in r


def test_cbf_opposite_hands_squeeze_falls_back_safely():
    # Hands on both sides of the TCP along x; motion along x approaches one of them.
    tcp = np.zeros(3)
    hands = [np.array([0.15, 0, 0]), np.array([-0.15, 0, 0])]
    bars, mx = ep.hand_barriers(tcp, hands, ep.HandClearanceConfig())
    v = np.array([1.0, 0.3, 0.0])
    out, info = ep.cbf_project_velocity(v, bars, max_norm=mx)
    a = ep.hand_clearance_scale(0.15)
    assert -np.dot(bars[0][1], out) <= a + TOL
    assert out[1] == pytest.approx(0.3)  # y is tangential to both hands
    assert info['method'] in ('projected', 'uniform_fallback')


def test_cbf_with_envelope_barriers():
    ecfg = ep.EnvelopeConfig()
    tcp = [0.30, 0.0, 0.0]  # ~5.5 mm above the table floor limit
    env = ep.envelope_cbf_barriers(ep.envelope_barriers(tcp, ecfg), ecfg)
    cfg = ep.HandClearanceConfig(mode='cbf')
    p = _payload((0.30, 2.0, 0.0))  # far hand on the y axis (motion is tangential to it), so only the floor binds
    r = ep.evaluate_semantic_caution(p, 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=[1, 0, -1], extra_barriers=env)
    assert r['velocity'][0] == pytest.approx(1.0)
    assert -r['velocity'][2] < 1.0 and 'table_floor' in r['binding']


def test_cbf_rejects_bad_inputs():
    out, info = ep.cbf_project_velocity([float('nan'), 0, 0], [])
    assert np.allclose(out, 0) and info['method'] == 'non_finite_input'
    out, info = ep.cbf_project_velocity([1, 0, 0], [(0.1, np.zeros(3), 'x', 0.5)])
    assert np.allclose(out, 0) and info['method'] == 'invalid_barrier'
    out, info = ep.cbf_project_velocity([1, 0, 0], [(0.1, np.array([1.0, 0, 0]), 'x', float('nan'))])
    assert np.allclose(out, 0)


def test_cbf_zero_command():
    cfg = ep.HandClearanceConfig(mode='cbf')
    r = ep.evaluate_semantic_caution(_payload((0, 0, 0)), 1.0, 0.9, clearance=cfg, tcp_xyz=[0, 0.05, 0], move_dir=[0, 0, 0])
    assert r['velocity'] == [0.0, 0.0, 0.0]


# ---------------------------------------------------------------- property tests (seeded, no hypothesis)

def _check_invariants(v, out, bars, mx):
    vn = float(np.linalg.norm(v))
    assert np.all(np.isfinite(out))
    assert float(np.linalg.norm(out)) <= vn + 1e-7, 'projection must never increase speed'
    if mx is not None:
        assert float(np.linalg.norm(out)) <= mx + 1e-7
    for _, n, name, a in bars:
        ap_out = float(-np.dot(n, out))
        ap_in = float(-np.dot(n, v))
        assert ap_out <= a + 1e-7, f'{name}: approach {ap_out} > allowed {a}'
        assert max(0.0, ap_out) <= max(0.0, ap_in) + 1e-7, f'{name}: approach speed increased'


def test_property_never_increases_approach_speed_random_hands():
    rng = np.random.default_rng(7001)
    cfg = ep.HandClearanceConfig()
    for _ in range(3000):
        tcp = rng.uniform([0.1, -0.3, 0.0], [0.65, 0.3, 0.4])
        hands = [tcp + _rand_unit(rng) * rng.uniform(0.0, 0.5) for _ in range(rng.integers(1, 5))]
        v = _rand_unit(rng) * rng.uniform(0.0, 1.5)
        bars, mx = ep.hand_barriers(tcp, hands, cfg)
        out, _ = ep.cbf_project_velocity(v, bars, max_norm=mx)
        _check_invariants(v, out, bars, mx)
        # Uniform scalar is also safe and in [0, 1].
        k = ep.uniform_safe_scale(v, bars, mx)
        assert 0.0 <= k <= 1.0
        _check_invariants(v, v * k, bars, mx)


def test_property_with_envelope_and_hands():
    rng = np.random.default_rng(42)
    ecfg = ep.EnvelopeConfig()
    cfg = ep.HandClearanceConfig()
    boxes = [('tower', (0.08, 0.08, 0.12), (0.45, 0.0, 0.06))]
    for _ in range(1500):
        tcp = rng.uniform([0.12, -0.245, -0.005], [0.65, 0.245, 0.40])
        hands = [tcp + _rand_unit(rng) * rng.uniform(0.05, 0.4) for _ in range(rng.integers(0, 3))]
        v = _rand_unit(rng) * rng.uniform(0.0, 1.0)
        hb, mx = ep.hand_barriers(tcp, hands, cfg)
        eb = ep.envelope_cbf_barriers(ep.envelope_barriers(tcp, ecfg, dynamic_obstacles=boxes), ecfg)
        bars = hb + eb
        out, _ = ep.cbf_project_velocity(v, bars, max_norm=mx)
        _check_invariants(v, out, bars, mx)


def test_property_semantic_caution_scale_bounded_and_never_above_ramp_for_approach():
    rng = np.random.default_rng(3)
    cfg = ep.HandClearanceConfig(mode='cbf')
    for _ in range(1000):
        hand = rng.uniform(-0.3, 0.3, 3)
        tcp = hand + _rand_unit(rng) * rng.uniform(0.0, 0.5)
        d = _rand_unit(rng)
        frac = rng.uniform(0.05, 1.0)
        r = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=tcp, move_dir=d, cmd_speed_frac=frac)
        assert 0.0 <= r['speed_scale'] <= 1.0
        n = (tcp - hand) / max(np.linalg.norm(tcp - hand), 1e-12)
        allowed = ep.hand_clearance_scale(float(np.linalg.norm(tcp - hand)), cfg)
        # Scalar path: the scaled original command respects the ramp along the approach axis.
        assert r['speed_scale'] * frac * max(0.0, -np.dot(n, d)) <= allowed + 1e-4
        # Vector path: approach component respects the ramp and the speed never grows.
        vel = np.asarray(r['velocity'])
        assert max(0.0, -np.dot(n, vel)) <= allowed + 1e-6
        assert np.linalg.norm(vel) <= frac + 1e-7


def test_property_ramp_mode_never_faster_closer():
    rng = np.random.default_rng(11)
    cfg = ep.HandClearanceConfig(mode='ramp')
    hand = np.array([0.4, 0.0, 0.1])
    for _ in range(500):
        u = _rand_unit(rng)
        d1, d2 = sorted(rng.uniform(0.0, 0.6, 2))
        s1 = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=hand + u * d1)['speed_scale']
        s2 = ep.evaluate_semantic_caution(_payload(hand), 1.0, 0.9, clearance=cfg, tcp_xyz=hand + u * d2)['speed_scale']
        assert s1 <= s2 + 1e-4


# ---------------------------------------------------------------- audit E5: never full speed inside an obstacle

def test_envelope_never_full_speed_inside_an_obstacle():
    cfg = ep.EnvelopeConfig()
    block = [('b', (0.075, 0.025, 0.015), (0.35, 0.0, 0.0))]
    seen_inside = 0
    for depth_mm in range(0, 41):
        p = (0.35, 0.0, 0.0075 + cfg.shell_margin_m - depth_mm / 1000)
        r = ep.evaluate_envelope(p, (0, 0, -1), cfg, dynamic_obstacles=block)
        if r['min_clearance_mm'] < 0:
            seen_inside += 1
            assert r['speed_scale'] <= cfg.min_scale + 1e-9, (depth_mm, r)
    assert seen_inside > 20


def test_envelope_inside_still_allows_backing_out_along_push_normal():
    cfg = ep.EnvelopeConfig()
    block = [('b', (0.075, 0.025, 0.015), (0.35, 0.0, 0.0))]
    p = (0.35, 0.0, 0.0)  # centre: shallowest face is the top (half 0.0075 + 0.015 margin)
    out_dir = ep.envelope_barriers(p, cfg, dynamic_obstacles=block)[-1][1]
    assert ep.evaluate_envelope(p, out_dir, cfg, dynamic_obstacles=block)['speed_scale'] == 1.0
    assert np.allclose(out_dir, (0, 0, 1))
    for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, -1)):
        assert ep.evaluate_envelope(p, d, cfg, dynamic_obstacles=block)['speed_scale'] <= cfg.min_scale + 1e-9


def test_cbf_inside_obstacle_caps_non_exit_components():
    cfg = ep.EnvelopeConfig()
    block = [('b', (0.075, 0.025, 0.015), (0.35, 0.0, 0.0))]
    p = (0.35, 0.0, -0.005)
    bars = ep.envelope_cbf_barriers(ep.envelope_barriers(p, cfg, dynamic_obstacles=block), cfg)
    n_exit = [b for b in bars if b[2] == 'b'][0][1]
    out, _ = ep.cbf_project_velocity([0.0, 0.0, -1.0] if abs(n_exit[2]) < 0.5 else [1.0, 0.0, 0.0], bars)
    assert np.linalg.norm(out) <= cfg.min_scale + 1e-7
    exit_v, _ = ep.cbf_project_velocity(n_exit, bars)
    assert np.allclose(exit_v, n_exit)


def test_inside_block_below_centre_exit_is_up_not_down():
    cfg = ep.EnvelopeConfig()
    block = [('b', (0.075, 0.025, 0.015), (0.35, 0.0, 0.0))]
    p = (0.35, 0.0, -0.01)
    d, n, name = ep.envelope_barriers(p, cfg, dynamic_obstacles=block)[-1]
    assert name == 'b' and np.allclose(n, (0, 0, 1)) and d == pytest.approx(-(0.0225 + 0.01))
    assert ep.evaluate_envelope(p, (0, 0, -1), cfg, dynamic_obstacles=block)['speed_scale'] <= cfg.min_scale
    assert ep.evaluate_envelope(p, (0, 0, 1), cfg, dynamic_obstacles=block)['speed_scale'] == 1.0

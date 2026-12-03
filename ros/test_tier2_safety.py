#!/usr/bin/env python3
"""Tier 2 tests: tilted-wrist F/T gravity compensation, degraded /wp3_live/health caution, Twin -> WP3 held-object
feedback. Pure Python + NumPy; ROS 2 is NOT needed: etee_hold.py is imported against stub ROS modules so the
real node methods (on_ft_wrench, try_tare_ft, combined_caution_scale, try_grasp, release) are exercised.

  cd ros && python3 -m pytest -q test_tier2_safety.py
"""
from __future__ import annotations

import importlib
import json
import math
from pathlib import Path
import sys
import types

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import ft_gravity_comp as fgc
import held_object_feedback as hof
import wp3_health_caution as whc
from xarm_kin import fk_tcp


def rot(axis, deg):
    a = math.radians(deg)
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


DOWN = np.diag([1.0, -1.0, -1.0])            # tool z pointing straight down (flange frame in world)
TOOL = fgc.ToolGravityModel(mass_kg=0.92, com_s=[0.004, -0.012, 0.065])


# ---------------------------------------------------------------- gravity compensation (pure)
def test_gravity_wrench_straight_down_is_along_sensor_z():
    w = TOOL.gravity_wrench(DOWN)
    # Gravity -z_world == +z_sensor when the tool points down
    assert np.allclose(w[:3], [0.0, 0.0, 0.92 * 9.80665], atol=1e-9)
    assert np.allclose(w[3:], np.cross(TOOL.com_s, w[:3]))


@pytest.mark.parametrize('tilt', [0.0, 10.0, 25.0, 40.0, 50.0])
def test_uncompensated_shift_matches_closed_form_and_comp_removes_it(tilt):
    R = rot([1, 0, 0], tilt) @ DOWN
    shift = fgc.predicted_gravity_shift_n(TOOL, DOWN, R)
    assert shift == pytest.approx(2 * 0.92 * 9.80665 * math.sin(math.radians(tilt) / 2), abs=1e-9)
    bias = np.array([1.3, -0.7, 4.2, 0.02, -0.01, 0.005])
    raw_tare = TOOL.gravity_wrench(DOWN) + bias
    raw_now = TOOL.gravity_wrench(R) + bias
    comp = fgc.FTGravityCompensator(TOOL, enabled=True)
    comp.on_tare(DOWN)
    out, info = comp.compensate(raw_now - raw_tare, R)
    assert np.allclose(out, 0.0, atol=1e-9)
    assert info['active'] is True
    assert info['tilt_from_tare_deg'] == pytest.approx(tilt, abs=1e-6)
    assert info['delta_force_n'] == pytest.approx(shift, abs=1e-3)


def test_compensation_preserves_a_real_contact_force():
    R = rot([0, 1, 0], 35.0) @ DOWN
    contact_s = np.array([0.0, 2.5, -6.0, 0.0, 0.0, 0.0])        # a real push, in the sensor frame
    comp = fgc.FTGravityCompensator(TOOL, enabled=True)
    comp.on_tare(DOWN)
    tared = TOOL.gravity_wrench(R) - TOOL.gravity_wrench(DOWN) + contact_s
    out, _ = comp.compensate(tared, R)
    assert np.allclose(out, contact_s, atol=1e-9)


def test_identity_at_tare_pose_and_passthrough_when_off_or_unconfigured():
    w = np.array([0.4, -0.2, 0.9, 0.01, 0.0, -0.02])
    on = fgc.FTGravityCompensator(TOOL, enabled=True)
    on.on_tare(DOWN)
    assert np.allclose(on.compensate(w, DOWN)[0], w)                      # no tilt -> unchanged
    off = fgc.FTGravityCompensator(TOOL, enabled=False)
    off.on_tare(DOWN)
    out, info = off.compensate(w, rot([1, 0, 0], 40) @ DOWN)
    assert np.allclose(out, w) and info['reason'] == 'disabled' and not info['active']
    nomass = fgc.FTGravityCompensator(fgc.ToolGravityModel(mass_kg=0.0), enabled=True)
    nomass.on_tare(DOWN)
    assert nomass.compensate(w, DOWN)[1]['reason'] == 'no_tool_mass'
    notare = fgc.FTGravityCompensator(TOOL, enabled=True)
    assert notare.compensate(w, DOWN)[1]['reason'] == 'no_tare_pose'
    assert on.compensate(w, None)[1]['reason'] == 'no_arm_pose'
    assert on.compensate(w, np.full((3, 3), np.nan))[1]['reason'] == 'no_arm_pose'
    for bad in (-1.0, float('nan'), 25.0):
        assert not fgc.ToolGravityModel(mass_kg=bad).valid


def test_fk_poses_through_the_tilt_limit():
    """Real xArm6 FK: a 50 deg wrist pitch from home reads ~7.6 N uncompensated, ~0 compensated."""
    q0 = np.array([0.0, -0.5, -0.8, 0.0, 1.3, 0.0])
    _, R0 = fk_tcp(q0, 0.0)
    q1 = q0.copy()
    q1[4] += math.radians(50.0)
    _, R1 = fk_tcp(q1, 0.0)
    shift = fgc.predicted_gravity_shift_n(TOOL, R0, R1)
    assert shift == pytest.approx(2 * 0.92 * 9.80665 * math.sin(math.radians(25)), rel=1e-6)
    assert shift > 1.5                                   # would read as 'contact' without compensation
    comp = fgc.FTGravityCompensator(TOOL, enabled=True)
    comp.on_tare(R0)
    out, _ = comp.compensate(TOOL.gravity_wrench(R1) - TOOL.gravity_wrench(R0), R1)
    assert np.linalg.norm(out[:3]) < 1e-9


def test_fit_tool_gravity_recovers_mass_com_and_bias_with_noise():
    rng = np.random.default_rng(7001)
    bias = np.array([1.1, -0.4, 3.3, 0.03, -0.02, 0.01])
    Rs = [DOWN] + [rot(ax, a) @ DOWN for ax, a in
                   (([1, 0, 0], 40), ([0, 1, 0], 40), ([1, 0, 0], -40), ([0, 1, 0], -40), ([1, 1, 0], 30),
                    ([0, 0, 1], 90), ([1, -1, 0], 45))]
    W = [TOOL.gravity_wrench(R) + bias + np.concatenate((rng.normal(0, 0.05, 3), rng.normal(0, 0.002, 3)))
         for R in Rs]
    fit = fgc.fit_tool_gravity(Rs, W)
    assert fit['ok'], fit['reason']
    assert fit['mass_kg'] == pytest.approx(0.92, abs=0.02)
    assert np.allclose(fit['com_s'], TOOL.com_s, atol=0.004)
    assert np.allclose(fit['force_bias'], bias[:3], atol=0.08)
    assert fit['rms_force_n'] < 0.1


def test_fit_tool_gravity_refuses_bad_inputs():
    W = [TOOL.gravity_wrench(DOWN)] * 6
    assert fgc.fit_tool_gravity([DOWN] * 6, W)['reason'].startswith('poses_too_similar')
    assert fgc.fit_tool_gravity([DOWN] * 2, W[:2])['reason'].startswith('too_few_poses')
    assert fgc.fit_tool_gravity([DOWN] * 3, W[:2])['reason'] == 'length_mismatch'
    Rs = [DOWN, rot([1, 0, 0], 40) @ DOWN, rot([0, 1, 0], 40) @ DOWN, rot([1, 0, 0], -40) @ DOWN]
    neg = fgc.ToolGravityModel(mass_kg=0.5)
    flipped = [-neg.gravity_wrench(R) for R in Rs]           # sign-flipped sensor -> negative mass
    assert fgc.fit_tool_gravity(Rs, flipped)['reason'].startswith('implausible_mass')
    nan = [w.copy() for w in flipped]
    nan[0][0] = np.nan
    assert fgc.fit_tool_gravity(Rs, nan)['reason'] == 'non_finite_sample'


# ---------------------------------------------------------------- WP3 health caution (pure)
GOOD = {'status': 'ok', 'fallback_mode': 'dual_view',
        'camera_health': {'wrist': {'status': 'ok'}, 'side': {'status': 'ok'}, 'third': {'status': 'ok'}}}


def _h(**kw):
    h = json.loads(json.dumps(GOOD))
    for k, v in kw.items():
        if k.startswith('cam_'):
            h['camera_health'][k[4:]]['status'] = v
        else:
            h[k] = v
    return h


def test_health_good_and_never_seen_are_idle():
    assert whc.evaluate_health_caution(GOOD, 10.1, 10.0)['speed_scale'] == 1.0
    assert whc.evaluate_health_caution(_h(status='roi_empty'), 10.1, 10.0)['active'] is False
    never = whc.evaluate_health_caution(None, 10.0, 0.0)
    assert never['active'] is False and never['reason'] == 'no_health_topic'


@pytest.mark.parametrize('payload,reason', [
    (_h(cam_side='stale'), 'camera:side:stale'),
    (_h(cam_wrist='frozen'), 'camera:wrist:frozen'),
    (_h(cam_third='missing_table_tf'), 'camera:third:missing_table_tf'),
    (_h(fallback_mode='wrist_only'), 'fallback:wrist_only'),
    (_h(fallback_mode='side_only'), 'fallback:side_only'),
    (_h(status='no_valid_stream', fallback_mode='no_valid_stream'), 'status:no_valid_stream'),
    (_h(status='uncalibrated'), 'status:uncalibrated'),
    (_h(status='camera_moved'), 'status:camera_moved'),
    (_h(status='some_new_status'), 'status:some_new_status'),         # unknown -> fail-safe degraded
])
def test_health_degraded_caps_at_040(payload, reason):
    c = whc.evaluate_health_caution(payload, 10.1, 10.0)
    assert c['active'] is True and c['speed_scale'] == 0.40 and reason in c['reasons']


def test_health_stale_topic_is_degraded_and_scale_is_clamped():
    c = whc.evaluate_health_caution(GOOD, 11.5, 10.0)
    assert c['active'] and 'wp3_health_stale' in c['reasons']
    assert whc.evaluate_health_caution(_h(cam_side='stale'), 10.1, 10.0, degraded_scale=3.0)['speed_scale'] == 1.0
    assert whc.evaluate_health_caution(_h(cam_side='stale'), 10.1, 10.0, degraded_scale=0.0)['speed_scale'] == 0.05
    assert whc.evaluate_health_caution(_h(cam_side='stale'), 10.1, 10.0, enabled=False)['active'] is False


def test_health_caution_hold_after_recovery_and_never_accelerates():
    hc = whc.HealthCaution(hold_s=1.0)
    assert hc.evaluate(5.0)['active'] is False                       # nothing received yet
    hc.on_health(_h(cam_side='frozen'), 10.0)
    assert hc.evaluate(10.05)['speed_scale'] == 0.40
    hc.on_health(GOOD, 10.10)
    held = hc.evaluate(10.5)
    assert held['active'] and held['reason'] == 'wp3_degraded_hold'
    hc.on_health(GOOD, 11.05)
    assert hc.evaluate(11.1)['active'] is False
    hc.on_health('not json dict', 12.0)
    assert hc.evaluate(12.0)['active'] is True                        # malformed counts as degraded
    for t in np.linspace(0, 20, 81):
        assert 0.0 < hc.evaluate(float(t))['speed_scale'] <= 1.0


# ---------------------------------------------------------------- held-object feedback (pure)
def test_wp3_track_id_mapping():
    assert hof.wp3_track_id('wp3_blocks_7') == 7
    for oid in ('jenga_block', 'depth_obj_3', 'wp3_blocks_x', None, ''):
        assert hof.wp3_track_id(oid) is None


def test_feedback_grasp_heartbeat_release_and_parse():
    fb = hof.HeldObjectFeedback(heartbeat_s=1.0)
    g = fb.grasped('wp3_blocks_3', 100.0, tip_xyz=(0.35, 0.0, 0.03), dims_m=(0.025, 0.075, 0.015))
    assert g['schema'] == hof.SCHEMA and g['event'] == 'grasped' and g['held'] and g['wp3_track_id'] == 3
    assert g['keepout']['centre'] == [0.35, 0.0, 0.03]
    assert g['keepout']['half_extents'][0] == pytest.approx(0.0375 + 0.015)
    assert fb.tick(100.5) is None                                     # within heartbeat
    hb = fb.tick(101.1, tip_xyz=(0.36, 0.0, 0.10))
    assert hb['event'] == 'heartbeat' and hb['seq'] == g['seq'] + 1 and hb['keepout']['centre'][2] == 0.1
    r = fb.released(102.0, release_xyz=(0.30, 0.10, 0.0075), release_yaw_deg=12.0)
    assert r['held'] is False and r['released_wp3_track_id'] == 3 and r['release_xyz'] == [0.3, 0.1, 0.0075]
    assert r['keepout'] is None and r['id'] is None
    p = hof.parse_held_object(hb, hb['stamp_wall'] + 0.5)
    assert p['held'] and p['wp3_track_id'] == 3
    assert hof.parse_held_object(hb, hb['stamp_wall'] + 10.0)['reason'] == 'stale'
    assert hof.parse_held_object(r, r['stamp_wall'])['reason'] == 'not_held'
    assert hof.parse_held_object({'schema': 'x'}, 0.0)['reason'] == 'bad_schema'
    assert hof.parse_held_object(dict(hb, stamp_wall='?'), 0.0)['reason'] == 'bad_stamp'
    json.dumps(g), json.dumps(r)                                      # serialisable


# ---------------------------------------------------------------- etee_hold.py wiring (stub ROS)
class _AnyMeta(type):
    def __getattr__(cls, name):
        if name.startswith('__'):
            raise AttributeError(name)
        sub = _AnyMeta(name, (_Anything,), {})
        setattr(cls, name, sub)
        return sub


class _Anything(metaclass=_AnyMeta):
    """Stand-in for any ROS message/class: stores kwargs, absorbs attribute writes and calls."""

    def __init__(self, *a, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        v = _Anything()
        object.__setattr__(self, name, v)
        return v

    def __call__(self, *a, **kw):
        return _Anything()


class _StubModule(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        cls = _AnyMeta(name, (_Anything,), {})
        setattr(self, name, cls)
        return cls


_ROS_PKGS = ('rclpy', 'builtin_interfaces', 'control_msgs', 'geometry_msgs', 'moveit_msgs', 'sensor_msgs',
             'shape_msgs', 'std_msgs', 'trajectory_msgs', 'tf2_ros', 'visualization_msgs')


@pytest.fixture(scope='module')
def eh(request):
    saved = {k: v for k, v in sys.modules.items() if k.split('.')[0] in _ROS_PKGS
             or k in ('etee_hold', 'pick_place_sim', 'build_scene', 'go_home', 'motion_gate')}
    try:
        importlib.import_module('rclpy')
        pytest.skip('real ROS 2 installed: the stub-based wiring test only runs without it')
    except ImportError:
        pass
    for name in ('rclpy', 'rclpy.node', 'rclpy.action', 'rclpy.qos', 'rclpy.time', 'builtin_interfaces.msg',
                 'control_msgs.action', 'geometry_msgs.msg', 'moveit_msgs.msg', 'moveit_msgs.srv',
                 'moveit_msgs.action', 'sensor_msgs.msg', 'shape_msgs.msg', 'std_msgs.msg',
                 'trajectory_msgs.msg', 'tf2_ros', 'visualization_msgs.msg'):
        for part in range(1, name.count('.') + 2):
            sub = '.'.join(name.split('.')[:part])
            if sub not in sys.modules:
                sys.modules[sub] = _StubModule(sub)
    for k in ('etee_hold', 'pick_place_sim', 'build_scene', 'go_home', 'motion_gate'):
        sys.modules.pop(k, None)
    mod = importlib.import_module('etee_hold')
    yield mod
    for k in list(sys.modules):
        if k.split('.')[0] in _ROS_PKGS or k in ('etee_hold', 'pick_place_sim', 'build_scene', 'go_home', 'motion_gate'):
            sys.modules.pop(k, None)
    sys.modules.update(saved)


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(json.loads(m.data))


def _node(eh, *, gravity=False, q=(0.0, -0.5, -0.8, 0.0, 1.3, 0.0)):
    from envelope_protection import FTSpikeFilter, TouchOffLease
    n = eh.EteeHold.__new__(eh.EteeHold)
    n.ft_filter = FTSpikeFilter(auto_tare_samples=0)
    n.ft_grav = fgc.FTGravityCompensator(TOOL, enabled=gravity)
    n.touch_off = TouchOffLease()
    n.force_limit_n = 12.0
    n.last_ft, n.last_ft_pub, n.last_ft_t = None, 0.0, 0.0
    n.ft_boot_attempted = True
    n.ft_untared_reason = ''
    n.ft_pub, n.held_pub, n.events, n.twin_events_pub = _Pub(), _Pub(), _Pub(), _Pub()
    n.gated = None
    n._q = np.array(q, float)
    n.q_now = lambda: n._q
    n.tcp_off = lambda: 0.238
    n.moving = lambda: False
    n.stop = lambda: setattr(n, 'stopped', True)
    n.last_reason = ''
    n.stopped = False
    n.hand_cfg, n.hand_mode, n.T_world_table = None, 'flat', None
    return n


def _wrench_msg(w6, frame='uf_ft_sensor_link'):
    m = types.SimpleNamespace()
    m.header = types.SimpleNamespace(frame_id=frame)
    m.wrench = types.SimpleNamespace(force=types.SimpleNamespace(x=w6[0], y=w6[1], z=w6[2]),
                                     torque=types.SimpleNamespace(x=w6[3], y=w6[4], z=w6[5]))
    return m


def _feed(n, eh, w6, k=3):
    for _ in range(k):
        n.on_ft_wrench(_wrench_msg(w6))
    return n.last_ft


@pytest.mark.parametrize('gravity', [False, True])
def test_on_ft_wrench_tilt_reads_contact_only_without_compensation(eh, gravity):
    n = _node(eh, gravity=gravity)
    bias = np.array([0.8, -0.3, 2.0, 0.01, 0.0, 0.0])
    _, R0 = fk_tcp(n._q, 0.0)
    raw0 = TOOL.gravity_wrench(R0) + bias
    _feed(n, eh, raw0)
    n.ft_filter.tare_now(raw0)
    n.ft_grav.on_tare(R0)                           # what try_tare_ft does on success
    assert _feed(n, eh, raw0)['contact_state'] == 'free'
    n._q = n._q + np.array([0, 0, 0, 0, math.radians(40), 0])       # tilt the wrist 40 deg
    _, R1 = fk_tcp(n._q, 0.0)
    ft = _feed(n, eh, TOOL.gravity_wrench(R1) + bias)
    if gravity:
        assert ft['contact_state'] == 'free' and ft['force_norm_n'] < 1e-3
        assert ft['gravity_comp']['active'] and ft['gravity_comp']['tilt_from_tare_deg'] == pytest.approx(40, abs=0.01)
    else:
        assert ft['contact_state'] == 'contact' and ft['force_norm_n'] > 6.0      # the false contact this fixes
        assert ft['gravity_comp']['reason'] == 'disabled'
    assert n.ft_pub.msgs, 'nothing published on /twin/ft_wrench'


def test_on_ft_wrench_untared_and_world_frame_stay_raw(eh):
    n = _node(eh, gravity=True)
    w = [0.5, 0.0, 9.0, 0.0, 0.0, 0.0]
    assert _feed(n, eh, w)['gravity_comp']['reason'] == 'untared'
    n.ft_filter.tare_now(np.zeros(6))
    n.ft_grav.on_tare(np.eye(3))
    for _ in range(3):
        n.on_ft_wrench(_wrench_msg(w, frame='world'))
    assert n.last_ft['gravity_comp']['reason'] == 'world_frame_input'
    assert n.last_ft['fz'] == pytest.approx(9.0)


def test_combined_caution_takes_min_of_hand_and_health(eh):
    n = _node(eh)
    n.hand_slowdown_on = True
    n._last_gpu_dets, n._last_gpu_dets_t = None, 0.0
    n.health_caution = whc.HealthCaution()
    n.last_env = {'speed_scale': 1.0}
    assert n.combined_caution_scale(10.0) == 1.0                       # no WP3 at all: unchanged
    n.health_caution.on_health(_h(cam_side='stale'), 10.0)
    assert n.combined_caution_scale(10.1) == 0.40
    assert n.last_env['health_caution'] is True and 'camera:side:stale' in n.last_env['health_caution_reasons']
    n._last_gpu_dets = {'workspace_intrusion': {'human_hand': True, 'confidence': 0.9}}
    n._last_gpu_dets_t = 10.1
    assert n.combined_caution_scale(10.2) == 0.35                      # hand (0.35) is stricter than health
    n.health_caution.enabled = False
    n._last_gpu_dets = None
    assert n.combined_caution_scale(10.3) == 1.0


def test_try_grasp_and_release_publish_held_object(eh, monkeypatch):
    n = _node(eh)
    n.held_fb = hof.HeldObjectFeedback()
    n.held, n.cache = None, {}
    box = ('wp3_blocks_5', (0.025, 0.075, 0.015), (0.35, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    n.tcp_now = lambda: np.array([0.35, 0.0, 0.0])
    n.world_boxes = lambda: [box]
    n.get_scene = None
    monkeypatch.setattr(eh.bs, 'set_acm_entries', lambda acm, allowed: acm)
    n.call = lambda *a, **k: _Anything()
    n.apply = lambda scene: True
    n.try_grasp()
    assert n.held == 'wp3_blocks_5'
    g = n.held_pub.msgs[-1]
    assert g['event'] == 'grasped' and g['wp3_track_id'] == 5 and g['dims_m'] == [0.025, 0.075, 0.015]
    n.release()
    r = n.held_pub.msgs[-1]
    assert n.held is None and r['event'] == 'released' and r['released_wp3_track_id'] == 5
    assert r['release_xyz'] is not None


def test_cli_flags_default_off():
    src = (HERE / 'etee_hold.py').read_text()
    assert "'--ft-gravity-comp', action='store_true'" in src
    assert "'--no-health-caution', action='store_true'" in src
    assert "'--health-caution-scale', type=float, default=0.40" in src
    sh = (HERE.parent / 'twin.sh').read_text()
    for flag in ('--ft-gravity-comp', '--tool-mass-kg', '--tool-com-m', '--no-health-caution'):
        assert flag in sh


# ---------------------------------------------------------------- hand clearance wiring (needs PR #1)
def _hand_node(eh, mode):
    import envelope_protection as ep
    n = _node(eh)
    n.hand_slowdown_on = True
    n.health_caution = whc.HealthCaution()
    n.last_env = {'speed_scale': 1.0}
    n.hand_mode = mode
    n.hand_cfg = None if mode == 'flat' else ep.HandClearanceConfig(mode=mode, tcp_frame='world')
    n.T_world_table = None
    return n


def test_table_calibration_parses_world_from_table(eh):
    n = _hand_node(eh, 'flat')
    msg = types.SimpleNamespace(data=json.dumps({'translation': [0.1, -0.2, 0.0], 'rotation_xyzw': [0, 0, 0, 1]}))
    n.on_table_calibration(msg)
    R, t = n.T_world_table
    assert np.allclose(R, np.eye(3)) and np.allclose(t, [0.1, -0.2, 0.0])
    n.on_table_calibration(types.SimpleNamespace(data='{"translation": [1]}'))     # malformed: keep previous
    assert np.allclose(n.T_world_table[1], [0.1, -0.2, 0.0])


@pytest.mark.parametrize('mode', ['ramp', 'cbf'])
def test_hand_clearance_modes_use_tcp_and_table_transform(eh, mode):
    import envelope_protection as ep
    if not hasattr(ep, 'HandClearanceConfig'):
        pytest.skip('envelope_protection hand-clearance update (PR #1) not merged yet')
    n = _hand_node(eh, mode)
    n.T_world_table = (np.eye(3), np.array([0.40, 0.0, 0.0]))       # jenga_table origin at world x=0.40
    tcp = np.array([0.30, 0.0, 0.10])
    n._last_gpu_dets_t = 10.0
    # hand at table (-0.01, 0, 0.10) -> world (0.39, 0, 0.10): 9 cm from the TCP -> hold
    n._last_gpu_dets = {'frame_id': 'jenga_table',
                        'workspace_intrusion': {'human_hand': True, 'confidence': 0.9, 'xyz_m': [-0.01, 0.0, 0.10]}}
    s = n.combined_caution_scale(10.1, tcp=tcp, move_dir=np.array([1.0, 0, 0]), frac=1.0)
    assert s == 0.0 and n.last_hand_c['hold'] is True and n.last_env['hand_hold'] is True
    # hand 25 cm away: between near (0.15x) and full speed
    n._last_gpu_dets['workspace_intrusion']['xyz_m'] = [0.15, 0.0, 0.10]
    s = n.combined_caution_scale(10.1, tcp=tcp, move_dir=np.array([1.0, 0, 0]), frac=1.0)
    assert 0.15 < s < 1.0 and n.last_env['hand_clearance_m'] == pytest.approx(0.25, abs=1e-4)
    if mode == 'cbf':                                                # moving AWAY from the hand: full speed
        assert n.combined_caution_scale(10.1, tcp=tcp, move_dir=np.array([-1.0, 0, 0]), frac=1.0) == 1.0
    # no table transform -> cannot locate the hand -> flat 0.35x fallback
    n.T_world_table = None
    assert n.combined_caution_scale(10.1, tcp=tcp, move_dir=np.array([1.0, 0, 0]), frac=1.0) == 0.35


def test_flat_mode_is_legacy_behaviour(eh):
    n = _hand_node(eh, 'flat')
    n._last_gpu_dets = {'workspace_intrusion': {'human_hand': True, 'confidence': 0.9, 'xyz_m': [0.0, 0.0, 0.1]}}
    n._last_gpu_dets_t = 10.0
    assert n.combined_caution_scale(10.1, tcp=np.zeros(3), move_dir=np.array([1.0, 0, 0])) == 0.35
    src = (HERE / 'etee_hold.py').read_text()
    assert "env_frac = max(0.10, frac * comb_scale)          # legacy flat mode: unchanged" in src
    assert "choices=('flat', 'ramp', 'cbf'), default='flat'" in src

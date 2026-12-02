#!/usr/bin/env python3
"""Offline tests: single motion authority, calibration acceptance/epochs/rollback, predictive ghost, demo recorder.

  python3 -m pytest -q test_v6_gate_calib.py        (or python3 test_v6_gate_calib.py)
"""
from __future__ import annotations

import ast
import json
import math
from pathlib import Path
import sys
import tempfile
import time

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
for p in (str(HERE), str(ROOT / 'gui')):
    if p not in sys.path:
        sys.path.insert(0, p)

import build_scene as bs
import calib_store as cs
import motion_gate as mg
import self_calib_core as sc


# ------------------------------------------------------------------------------------------------ motion gate
def _ctx(**kw):
    base = dict(now_wall=time.time(), operator_active=False, cmd_vel_active=False, moving=False, dry_run=False,
                js_fresh=True, q_now=list(bs.HOME_Q), preview=None)
    base.update(kw)
    return mg.GateContext(**base)


def _req(kind='go_home', source='gui', approval='YES', **kw):
    return mg.make_request(kind, source, approval=approval, **kw)


def test_reviewed_goals_are_inside_the_workspace():
    assert mg.MotionGate().check_goal(list(bs.HOME_Q)) == (True, 'ok')
    for i, q in enumerate(mg.CALIB_POSES_RAD):
        ok, why = mg.MotionGate().check_goal(list(q))
        assert ok, f'calib pose {i}: {why}'
    assert tuple(map(tuple, sc.CALIB_POSES_RAD)) == tuple(map(tuple, mg.CALIB_POSES_RAD))
    assert mg.MotionGate().check_goal([0.0] * 6)[1] == 'all_zero_pose_forbidden'
    assert mg.MotionGate().check_goal([0, 2.5, -1, 0, 1, 0])[1] == 'joint2_outside_limits'
    from xarm_kin import fk_tcp
    low = list(bs.HOME_Q)
    for _ in range(100):                     # lean the shoulder forward until the fingertips are in the table
        if fk_tcp(np.asarray(low), bs.FINGERTIP_CLOSED)[0][2] < bs.Z_FLOOR:
            break
        low[1] += 0.02
    assert mg.MotionGate().check_goal(low)[1].startswith('goal_tip_')       # too low or outside the fence
    tip_low = list(bs.HOME_Q)
    tip_low[2] += 0.6                                                         # elbow down: tips below the table
    p = fk_tcp(np.asarray(tip_low), bs.FINGERTIP_CLOSED)[0]
    if p[2] < bs.Z_FLOOR + 0.03:
        assert not mg.MotionGate().check_goal(tip_low)[0]


def test_gate_accepts_only_fresh_approved_idle_requests():
    g = mg.MotionGate(mg.GateConfig(real=False))
    assert g.evaluate(_req(), _ctx()).ok
    cases = [
        (_req(approval=''), _ctx(), 'operator_approval_missing'),
        (dict(_req(), stamp_wall=time.time() - 5), _ctx(), 'stale_request'),
        (dict(_req(), stamp_wall=time.time() + 5), _ctx(), 'request_from_future'),
        (_req(), _ctx(operator_active=True), 'operator_input_active'),
        (_req(), _ctx(cmd_vel_active=True), 'operator_input_active'),
        (_req(), _ctx(moving=True), 'busy_arm_moving'),
        (_req(), _ctx(js_fresh=False), 'joint_states_stale'),
        (_req(), _ctx(dry_run=True), 'dry_run'),
        (_req(kind='joint_goal'), _ctx(), 'unknown_kind'),
        (_req(source='someone'), _ctx(), 'unknown_source'),
        (_req(source='policy'), _ctx(), 'policy_intent_is_advisory_only'),
    ]
    for req, ctx, want in cases:
        dec = g.evaluate(req, ctx)
        assert not dec.ok and dec.reason.startswith(want), (want, dec)
    r = _req()
    dec1 = g.evaluate(r, _ctx())
    assert dec1.ok
    cached = mg.make_result(r['request_id'], 'completed', '', kind='go_home')
    g.record_result(r['request_id'], cached)
    # identical payload with refreshed stamp_wall -> duplicate_replay with cached result, never duplicate_request_id
    r_replay = dict(r, stamp_wall=time.time() + 0.05)
    dec_rep = g.evaluate(r_replay, _ctx())
    assert not dec_rep.ok and dec_rep.duplicate_replay and dec_rep.reason == 'duplicate_replay'
    assert dec_rep.cached_result == cached
    # same request_id with mutated payload -> request_id_payload_conflict
    r_conflict = dict(r, kind='execute_preview', preview_id='evil')
    dec_conf = g.evaluate(r_conflict, _ctx())
    assert not dec_conf.ok and not dec_conf.duplicate_replay and dec_conf.reason == 'request_id_payload_conflict'
    real = mg.MotionGate(mg.GateConfig(real=True))
    assert real.evaluate(_req(source='launcher'), _ctx()).reason == 'launcher_may_only_home_the_simulated_arm'
    assert real.evaluate(_req(source='operator_cli'), _ctx()).ok


def test_gate_client_idempotent_with_slow_planner_delay():
    import gate_client as gc_mod
    from std_msgs.msg import String

    class _FakePub:
        def __init__(self, sink):
            self._sink = sink
        def get_subscription_count(self):
            return 1
        def publish(self, msg):
            self._sink.append(msg)

    class _FakeNode:
        def __init__(self):
            self.sent = []
        def create_publisher(self, _t, _topic, _q):
            return _FakePub(self.sent)
        def create_subscription(self, _t, _topic, _cb, _q):
            return None
        def count_publishers(self, _topic):
            return 1

    node = _FakeNode()
    cli = gc_mod.GateClient(node)
    t0 = [None]
    stages = {'received': False, 'checked_16': False, 'completed': False}

    def _spin(dt):
        time.sleep(min(dt, 0.02))
        if not node.sent:
            return
        if t0[0] is None:
            t0[0] = time.monotonic()
        elapsed = time.monotonic() - t0[0]
        rid = json.loads(node.sent[0].data)['request_id']
        if not stages['received'] and elapsed >= 0.05:
            stages['received'] = True
            cli._on_result(String(data=json.dumps(mg.make_result(rid, 'received', '', kind='go_home'))))
        if not stages['checked_16'] and elapsed >= 1.6:
            stages['checked_16'] = True
            assert len(node.sent) == 1, 'received ack must suppress 1.5s retransmission'
        if not stages['completed'] and elapsed >= 2.1:
            stages['completed'] = True
            # also verify stray legacy duplicate_request_id rejection is ignored defensively
            cli._on_result(String(data=json.dumps(mg.make_result(rid, 'rejected', 'duplicate_request_id'))))
            cli._on_result(String(data=json.dumps(mg.make_result(rid, 'completed', '', kind='go_home'))))

    res = cli.request('go_home', 'operator_cli', approval='YES', timeout_s=6.0, spin=_spin)
    assert res['status'] == 'completed'
    assert stages['checked_16'] and stages['completed']
    assert len(node.sent) == 1


def test_gate_calibration_poses_need_enable_review_and_source():
    off = mg.MotionGate(mg.GateConfig(allow_active_calibration=False))
    on = mg.MotionGate(mg.GateConfig(allow_active_calibration=True))
    good = dict(pose_set_id=mg.CALIB_POSE_SET_ID, pose_index=2)
    assert off.evaluate(_req('calib_pose', 'calibration', **good), _ctx()).reason == 'active_calibration_not_enabled'
    assert on.evaluate(_req('calib_pose', 'gui', **good), _ctx()).reason == 'calib_pose_source_must_be_calibration'
    assert on.evaluate(_req('calib_pose', 'calibration', pose_set_id='calib7-forged', pose_index=2), _ctx()).reason == 'unreviewed_pose_set'
    assert on.evaluate(_req('calib_pose', 'calibration', pose_set_id=mg.CALIB_POSE_SET_ID, pose_index=9), _ctx()).reason == 'bad_pose_index'
    dec = on.evaluate(_req('calib_pose', 'calibration', **good), _ctx())
    assert dec.ok and dec.goal_q == list(mg.CALIB_POSES_RAD[2])


def test_gate_preview_execution_is_single_fresh_and_position_bound():
    g = mg.MotionGate()
    q0 = list(bs.HOME_Q)
    pv = {'id': 'abc123', 'created_wall': time.time(), 'q_start': q0, 'q_goal': list(mg.CALIB_POSES_RAD[0])}
    assert g.evaluate(_req('execute_preview', preview_id='abc123'), _ctx(preview=pv)).ok
    assert g.evaluate(_req('execute_preview', preview_id='zzz'), _ctx(preview=pv)).reason == 'preview_unknown_or_replaced'
    old = dict(pv, created_wall=time.time() - 30)
    assert g.evaluate(_req('execute_preview', preview_id='abc123'), _ctx(preview=old)).reason == 'preview_stale'
    moved = list(q0)
    moved[0] += 0.1
    assert g.evaluate(_req('execute_preview', preview_id='abc123'), _ctx(preview=pv, q_now=moved)).reason == 'arm_moved_since_preview'
    bad = dict(pv, q_goal=[0.0] * 6)
    assert g.evaluate(_req('execute_preview', preview_id='abc123'), _ctx(preview=bad)).reason == 'all_zero_pose_forbidden'


def test_trajectory_waypoints_are_checked():
    pts = [list(bs.HOME_Q), list(mg.CALIB_POSES_RAD[0])]
    assert mg.check_trajectory_points(pts) == (True, 'ok')
    assert mg.check_trajectory_points(pts + [[0.0] * 6])[1].startswith('waypoint2_all_zero')
    # escape from the unpatched all-zero sim start (inside the table): allowed only while the tips rise
    zero = np.zeros(6)
    path = [list(zero + (np.asarray(bs.HOME_Q) - zero) * a) for a in np.linspace(0, 1, 25)]
    assert mg.check_trajectory_points(path) == (True, 'ok')
    assert not mg.check_trajectory_points(path[::-1])[0]                    # going INTO the table is refused
    dip = path[:12] + [path[3]] + path[12:]
    assert not mg.check_trajectory_points(dip)[0]                           # dipping back after clearing is refused


# ------------------------------------------------------------------------------------------------ static audit
ACTUATION = ('FollowJointTrajectory', 'GripperCommand', 'MoveGroup', 'ExecuteTrajectory', 'motion_enable', 'set_mode',
             'set_state', 'plan_and_execute', 'send_trajectory')
# Files allowed to contain actuation code, and why. Everything else in the twin (and all of WP3) must not.
ALLOWED = {
    'etee_hold.py': 'the motion authority',
    'pick_place_sim.py': 'MoveIt helper base class of the authority; its standalone demo is authority-guarded',
    'teach_keyboard.py': 'standalone touch-off jogger, authority-guarded',
    'sync_eval.py': 'standalone latency test (step mode authority-guarded)',
    'check_real_arm.py': 'standalone --fix motor enable, authority-guarded',
    'test_v6_gate_calib.py': 'this audit',
}


def _names_in(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding='utf-8'))
    out = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            out.add(node.id)
        elif isinstance(node, ast.Attribute):
            out.add(node.attr)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            out.update(w for w in ACTUATION if w in node.value)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            out.update(a.name.split('.')[-1] for a in node.names)
    return out


def test_single_motion_authority_static_audit():
    offenders = {}
    for f in sorted(list(HERE.glob('*.py')) + list((ROOT / 'gui').glob('*.py'))):
        if f.name in ALLOWED or f.name.startswith('test_'):
            continue
        hit = sorted(_names_in(f) & set(ACTUATION))
        if hit:
            offenders[f.name] = hit
    assert not offenders, f'actuation outside the motion authority: {offenders}'
    for f in ('pick_place_sim.py', 'teach_keyboard.py', 'sync_eval.py'):
        assert 'refuse_if_twin_authority' in (HERE / f).read_text(encoding='utf-8'), f
    assert '/twin/motion_authority' in (HERE / 'check_real_arm.py').read_text(encoding='utf-8')
    # the GUI server rebuilds browser motion requests and only publishes allow-listed twin topics
    src = (ROOT / 'gui' / 'twin_gui_server.py').read_text(encoding='utf-8')
    pubs = set(__import__('re').findall(r"'(/[a-z_/]+)': self\.create_publisher", src))
    assert pubs == {'/twin/cmd_vel', '/twin/gripper_cmd', '/twin/calib_cmd', '/twin/envelope_cmd', '/twin/ft_tare',
                    '/twin/ghost_cmd', '/twin/target_slots', '/twin/motion_request', '/twin/record_cmd'}, pubs
    assert "'source': 'gui'" in src
    # intent preview is display-only: no ROS, no publisher in the module
    ip = (HERE / 'intent_preview.py').read_text(encoding='utf-8')
    assert 'rclpy' not in ip and 'create_publisher' not in ip


# ------------------------------------------------------------------------------------------------ calibration
FIX = json.loads((HERE / 'fixtures' / 'third_cam_lab_20261126.json').read_text(encoding='utf-8'))
T_WC_LAB = np.asarray(FIX['T_world_table_nominal']) @ np.asarray(FIX['T_table_cam3'])   # real camera geometry


def test_calibration_poses_see_the_tag_from_the_real_third_camera():
    """Every pose of the gate's pose set must put the gripper tag in the lab third camera's view, facing it."""
    K = np.asarray(FIX['K_color_1280x720_nominal'])
    for i, q in enumerate(mg.CALIB_POSES_RAD):
        T_ct = np.linalg.inv(T_WC_LAB) @ sc.fk_flange_exact(q) @ sc.CAD_T_FLANGE_TAG
        p = T_ct[:3, 3]
        u, v = K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]
        face = math.degrees(math.acos(-np.dot(T_ct[:3, 2], p / np.linalg.norm(p))))
        assert p[2] > 0.2 and 0 < u < 1280 and 0 < v < 720 and face <= 56.0, (i, u, v, face)
    assert mg.CALIB_POSE_SET_STATUS == 'sim_validated_not_physically_reviewed'


def _synthetic_samples(rng, n_noise_mm=0.3, n_noise_deg=0.05, outlier=True):
    T_wc = T_WC_LAB.copy()
    T_ft = sc.CAD_T_FLANGE_TAG @ sc.se3_exp([0.0012, -0.0008, 0.0006, 0.008, -0.005, 0.010])
    samples = []
    for q in mg.CALIB_POSES_RAD:
        T_wf = sc.fk_flange_exact(q)
        T_ct = np.linalg.inv(T_wc) @ T_wf @ T_ft
        noise = sc.se3_exp(np.concatenate([rng.normal(0, n_noise_mm * 1e-3, 3), np.radians(rng.normal(0, n_noise_deg, 3))]))
        samples.append(sc.HandEyeSample(q=np.asarray(q), T_world_flange=T_wf, T_cam_tag=T_ct @ noise, camera_role='third'))
    if outlier:
        s0 = samples[0]
        samples.append(sc.HandEyeSample(q=s0.q, T_world_flange=s0.T_world_flange,
                                        T_cam_tag=s0.T_cam_tag @ sc.se3_exp([0.035, -0.02, 0.015, 0.15, -0.1, 0.08])))
    return samples, T_wc, T_ft


def test_synthetic_truth_calibration_meets_targets_and_activates_with_epochs():
    rng = np.random.default_rng(7)
    samples, T_wc_true, _ = _synthetic_samples(rng)
    res = sc.solve_with_validation(samples)
    assert 'failed' not in res and len(mg.CALIB_POSES_RAD) in res['outlier_indices']
    et, er = sc.se3_error(res['T_world_cam'], T_wc_true)
    assert et * 1000 < 1.0 and er < 0.5, (et * 1000, er)
    assert res['rms_mm'] < 1.5 and res['heldout_rms_mm'] < 2.5 and res['rot_spread_deg'] >= 15.0

    T_wt_true = np.eye(4)
    T_wt_true[:3, :3] = Rotation.from_euler('z', 1.8, degrees=True).as_matrix()
    T_wt_true[:3, 3] = [0.302, -0.005, bs.Z_FLOOR]
    board = {'diagnostics': {'third': {'board_from_optical': (np.linalg.inv(T_wt_true) @ T_wc_true).tolist()}}}
    fit = sc.chain_world_to_table(res['T_world_cam'], board, z_floor_expected_m=bs.Z_FLOOR)
    et2, er2 = sc.se3_error(fit['T_world_table'], T_wt_true)
    assert et2 * 1000 < 1.0 and er2 < 0.5 and abs(fit['z_floor_residual_mm']) < 1.0

    import fiducial_self_calib as fsc
    cand = fsc.build_candidate(fit, res, samples_total=len(samples), tag={'dictionary': 'DICT_4X4_50', 'id': 0},
                               board_thickness_m=0.0)
    with tempfile.TemporaryDirectory() as d:
        cs.write_candidate(cand, d)
        assert cs.consumer_accepts(cs.load(Path(d) / cs.CANDIDATE))[0] is False         # candidates never consumed
        ok, msg, ep = cs.activate(d)
        assert ok and ep == 1, msg
        act = cs.load(Path(d) / cs.ACTIVE)
        assert act['validated'] is True and act['calibration_epoch'] == 1 and cs.consumer_accepts(act)[0]
        # a second good calibration -> epoch 2, epoch 1 archived; rollback -> epoch 3 restoring epoch 1's transform
        cand2 = dict(cand, translation=[cand['translation'][0] + 0.001] + cand['translation'][1:])
        ok, _, ep = cs.activate(d, cand2)
        assert ok and ep == 2 and (Path(d) / cs.HISTORY / 'epoch_0001.yaml').is_file()
        ok, msg, ep = cs.rollback(d)
        act = cs.load(Path(d) / cs.ACTIVE)
        assert ok and ep == 3 and act['restored_epoch'] == 1 and act['translation'] == cand['translation'], msg
        # a failing candidate is refused and the active file is untouched
        bad = json.loads(json.dumps(cand))
        bad['quality']['heldout_rms_mm'] = 9.0
        ok, msg, ep = cs.activate(d, bad)
        assert not ok and 'held-out' in msg and cs.active_epoch(d) == 3
        assert not cs.activate(d, dict(cand, method='manual'))[0]


def test_tag_mounted_upside_down_is_detected_and_solved():
    """The printed tag stuck on 180 deg rotated: the 4-hypothesis search must pick 180 and still meet the target."""
    rng = np.random.default_rng(11)
    samples, T_wc_true, T_ft = _synthetic_samples(rng, outlier=False)
    flip = np.eye(4)
    flip[:2, :2] = [[-1, 0], [0, -1]]                     # 180 deg about the tag normal
    turned = [sc.HandEyeSample(q=s.q, T_world_flange=s.T_world_flange, T_cam_tag=s.T_cam_tag @ flip) for s in samples]
    res = sc.solve_with_validation(turned)
    et, er = sc.se3_error(res['T_world_cam'], T_wc_true)
    assert res['tag_mount_deg'] == 180 and et * 1000 < 1.0 and er < 0.5, (res['tag_mount_deg'], et * 1000, er)


def test_calibration_rejects_poorly_conditioned_and_sparse_sets():
    rng = np.random.default_rng(3)
    samples, _, _ = _synthetic_samples(rng, outlier=False)
    # same orientation at every pose (pure translation): rotation spread ~0 -> must not validate
    flat = [sc.HandEyeSample(q=s.q, T_world_flange=np.array(samples[0].T_world_flange) @ sc.se3_exp([0.02 * k, 0, 0, 0, 0, 0]),
                             T_cam_tag=s.T_cam_tag) for k, s in enumerate(samples)]
    div = sc.pose_diversity(flat)
    assert div['rot_spread_deg'] < 1.0 and div['axis_sv_min'] == 0.0
    with tempfile.TemporaryDirectory() as d:
        cand = {'parent': 'world', 'child': 'jenga_table', 'method': 'fiducial_hand_eye',
                'translation': [0.3, 0, -0.008], 'rotation_xyzw': [0, 0, 0, 1],
                'quality': {'samples_inlier': 7, 'fit_rms_mm': 0.5, 'fit_rms_deg': 0.1, 'heldout_rms_mm': 0.8,
                            'rot_spread_deg': div['rot_spread_deg'], 'z_floor_residual_mm': 0.2}}
        ok, msg, _ = cs.activate(d, cand)
        assert not ok and 'poorly conditioned' in msg
        cand['quality'].update(rot_spread_deg=30.0, samples_inlier=3)
        assert not cs.activate(d, cand)[0]
    # more than half outliers -> solve reports failure instead of keeping outliers
    bad = samples[:4] + [sc.HandEyeSample(q=s.q, T_world_flange=s.T_world_flange,
                                          T_cam_tag=s.T_cam_tag @ sc.se3_exp(rng.normal(0, 0.03, 6))) for s in samples[4:]] * 2
    res = sc.solve_hand_eye_se3(bad)
    assert 'failed' in res or res['rms_mm'] > 1.5


def test_encoder_pairing_rejects_motion_and_stale_frames():
    g = sc.EncoderStabilityGate()
    for k in range(30):
        g.push(10.0 + k * 0.01, np.asarray(bs.HOME_Q) + (0.004 * k if k > 20 else 0.0))
    assert not g.query_stable_q(10.28)[0]                           # moving at capture time
    g2 = sc.EncoderStabilityGate()
    for k in range(30):
        g2.push(10.0 + k * 0.01, bs.HOME_Q)
    assert g2.query_stable_q(10.2)[0]
    assert g2.query_stable_q(10.6)[2].startswith('encoder_stale')   # frame newer than any encoder sample


# ------------------------------------------------------------------------------------------------ ghost + recorder
def test_predictive_ghost_projects_without_crossing_limits():
    import intent_preview as ipv
    q = list(bs.HOME_Q)
    out = ipv.project_intent(q_now=q, tcp_now=[0.3, 0.0, 0.05], direction=[0, 0, -1], speed_m_s=0.05,
                             clip=lambda p, u: max(0.0, p[2] - 0.0), horizon_s=1.5)
    assert out['kind'] == 'tip_line' and abs(out['tip_path'][-1][2] - 0.0) < 1e-6   # clipped at the limit, not 1.5*v
    plan_q = [q, list(mg.CALIB_POSES_RAD[0])]
    out = ipv.project_intent(q_now=q, tcp_now=[0.3, 0, 0.2], direction=None, speed_m_s=0.0,
                             plan_q=plan_q, plan_t=[0.0, 3.0], elapsed_s=0.5, horizon_s=1.5)
    assert out['kind'] == 'trajectory' and len(out['arm_q']) == 16 and abs(out['t'][-1] - 1.5) < 1e-6
    mid = np.asarray(out['arm_q'][-1])
    want = np.asarray(q) + (np.asarray(mg.CALIB_POSES_RAD[0]) - np.asarray(q)) * (2.0 / 3.0)
    assert np.max(np.abs(mid - want)) < 1e-4


def test_demo_recorder_roundtrip_and_interrupted_episode():
    import demo_recorder as dr
    with tempfile.TemporaryDirectory() as d:
        ep = dr.EpisodeWriter(d, task='unit', calibration_epoch=4, image_hz=15.0)
        t0 = 1_000_000_000
        for k in range(20):
            ep.record('joint_states', t0 + k * 10_000_000, {'name': ['joint1'], 'position': [0.1 * k], 'velocity': [0.0]})
            ep.record('operator_intent', t0 + k * 10_000_000, {'source': 'etee_joy', 'axes': [0, 1, 0, 0], 'buttons': [0, 0, 0, 0]})
        for k in range(10):
            ep.record_image('wrist', t0 + k * 66_700_000, b'\xff\xd8fakejpeg\xff\xd9', 1280, 720)
        ep.record_image('wrist', t0 + 9 * 66_700_000 + 1_000_000, b'x', 1, 1)    # too soon: decimated
        path = ep.close(calibration_epoch=4)
        rep = dr.read_episode(path)
        assert rep['ok'], rep['problems']
        assert rep['streams']['joint_states']['rows'] == 20 and rep['images']['wrist']['frames'] == 10
        assert rep['meta']['calibration_epoch_start'] == 4 and rep['meta']['complete'] is True
        assert rep['streams']['ft_wrench']['rows'] == 0                       # missing stream reported as empty
        # interrupted episode + torn last line are reported, not hidden
        ep2 = dr.EpisodeWriter(d, task='crash')
        ep2.record('gripper', t0, {'drive_joint': 0.1, 'open': True})
        p2 = ep2.close(clean=False)
        with open(p2 / 'streams' / 'gripper.jsonl', 'a', encoding='utf-8') as f:
            f.write('{"t_ns": 12, "drive_')
        rep2 = dr.read_episode(p2)
        assert not rep2['ok'] and any('complete=false' in p for p in rep2['problems'])
        assert rep2['streams']['gripper']['torn_lines'] == 1


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
    print('ALL GATE/CALIBRATION TESTS PASSED')

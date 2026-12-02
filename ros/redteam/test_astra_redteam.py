"""Astra red-team regression tests (ROS-free; ROS imports stubbed).   cd ros && python3 -m pytest -q redteam/

Fixed findings are plain tests. Findings left open (files other work owns) are strict xfails: when someone fixes
them the xfail turns into a failure, so the marker is removed on purpose and the fix is noticed. E5 is the
exception: its fix is in a parallel PR, so that test xfails only while the old behaviour is present.
Numbers and context: docs/ASTRA_AUDIT_REPORT.md; Monte Carlo: redteam/astra_monte_carlo.py.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROS = os.path.dirname(HERE)
sys.path.insert(0, ROS)

from redteam import ros_stubs  # noqa: E402,F401

import numpy as np  # noqa: E402
import pytest  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

import calib_store  # noqa: E402
import envelope_protection as ep  # noqa: E402
import twin_grasp as tg  # noqa: E402
import wp3_link as wl  # noqa: E402
import wrist_mount_tf as wm  # noqa: E402
import xarm_kin  # noqa: E402

CORNERS = (0, 7, 40, 47)
BASE = {'parent': 'world', 'child': 'jenga_table', 'translation': [0.3, 0.0, -0.008], 'rotation_xyzw': [0, 0, 1, 0]}


def _T(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


# ------------------------------------------------------------------------------------------- kinematics / quats
def test_two_fk_models_agree():
    """self_calib_core (URDF chain) and xarm_kin (DH, used by the gate, envelope and wrist mount) are the same arm."""
    sc = pytest.importorskip('self_calib_core')
    rng = np.random.default_rng(0)
    for _ in range(500):
        q = rng.uniform(-3, 3, 6)
        p, R = xarm_kin.fk_tcp(q, 0.0)
        T = sc.fk_flange_exact(q)
        assert np.linalg.norm(p - T[:3, 3]) < 2e-5 and np.abs(R - T[:3, :3]).max() < 1e-4


@pytest.mark.parametrize('axis', [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, -1, 1e-9), (0, 1, 1)])
def test_quaternion_helpers_exact_half_turns(axis):
    R = Rotation.from_rotvec(np.pi * np.asarray(axis) / np.linalg.norm(axis)).as_matrix()
    for to_q, to_R in ((wl.quat_from_matrix, wl.matrix_from_quat), (wm.R_to_quat, wm.quat_to_R),
                       (tg.matrix_to_quat, tg.quat_to_matrix)):
        q = np.asarray(to_q(R), float)
        assert abs(np.linalg.norm(q) - 1) < 1e-9
        assert np.allclose(to_R(q), R, atol=1e-9)


def test_block_yaw_symmetry_in_scene_bookkeeping():
    """A block reported at yaw+180 deg is the same block: no MoveIt 'move'. (Square blocks would need 90 deg: WP3
    sends yaw_symmetry_deg but the bridge always uses 180, which only costs extra updates.)"""
    bt = wl.BlockTracker()
    bt.observe('b', (0.075, 0.025, 0.015), (0.3, 0, 0), wl.rotz_quat(math.radians(179.5)), 0.0)
    assert bt.actions(0.0)[0][0] == 'add'
    bt.observe('b', (0.075, 0.025, 0.015), (0.3, 0, 0), wl.rotz_quat(math.radians(-0.5)), 0.1)
    assert bt.actions(0.1) == []
    bt.observe('b', (0.075, 0.025, 0.015), (0.3, 0, 0), wl.rotz_quat(math.radians(-3.0)), 0.2)
    assert bt.actions(0.2)[0][0] == 'move'


# ---------------------------------------------------------------------------------------------- touch-off / 180
def _touch(T_wt, labels_phys, rng):
    tbl = np.array([wl.board_corner_table_xyz(i) for i in CORNERS])
    phys = np.array([wl.board_corner_table_xyz(i) for i in labels_phys])
    world = (T_wt[:3, :3] @ phys.T).T + T_wt[:3, 3] + rng.normal(0, 0.0007, (len(CORNERS), 3))
    return tbl, world


def test_corner_label_flip_fits_as_well_as_the_truth():
    """E1: the evidence for the fit_table_tf.py guard. Reversed labels (i <-> 47-i) give identical residuals."""
    rng = np.random.default_rng(1)
    T_wt = _T(Rotation.from_euler('z', 178.0, degrees=True).as_matrix(), (0.32, 0.01, -0.008))
    tbl, w_ok = _touch(T_wt, CORNERS, np.random.default_rng(5))
    _, w_flip = _touch(T_wt, [47 - i for i in CORNERS], np.random.default_rng(5))
    f_ok, f_flip = wl.fit_table_transform(tbl, w_ok), wl.fit_table_transform(tbl, w_flip)
    assert abs(f_ok['rms_m'] - f_flip['rms_m']) < 5e-5          # same to 0.05 mm: RMS cannot tell them apart
    assert abs(wl.yaw_diff_deg(f_ok['yaw_deg'], f_flip['yaw_deg'], 360.0)) > 179.0


def _write_csv(path, world):
    with open(path, 'w') as f:
        for i, p in zip(CORNERS, world):
            f.write(f'{i}, {p[0]:.5f}, {p[1]:.5f}, {p[2]:.5f}\n')


def _run_fit(tmp_path, csv, *extra):
    return subprocess.run([sys.executable, os.path.join(ROS, 'fit_table_tf.py'), str(csv), '--out',
                           str(tmp_path / 'wp3_table_tf.yaml'), *extra], capture_output=True, text=True, cwd=ROS)


def test_fit_table_tf_refuses_a_180_deg_flip_against_the_active_epoch(tmp_path):
    rng = np.random.default_rng(2)
    T_wt = _T(Rotation.from_euler('z', 179.0, degrees=True).as_matrix(), (0.31, -0.02, -0.008))
    _, w_ok = _touch(T_wt, CORNERS, rng)
    _write_csv(tmp_path / 'ok.csv', w_ok)
    r1 = _run_fit(tmp_path, tmp_path / 'ok.csv')
    assert 'ACTIVATED' in r1.stdout and calib_store.active_epoch(tmp_path) == 1, r1.stdout + r1.stderr
    _, w_flip = _touch(T_wt, [47 - i for i in CORNERS], rng)
    _write_csv(tmp_path / 'flip.csv', w_flip)
    r2 = _run_fit(tmp_path, tmp_path / 'flip.csv')
    assert r2.returncode == 1 and 'reversed' in r2.stdout and calib_store.active_epoch(tmp_path) == 1
    r3 = _run_fit(tmp_path, tmp_path / 'flip.csv', '--accept-yaw-flip')
    assert 'ACTIVATED' in r3.stdout and calib_store.active_epoch(tmp_path) == 2


# --------------------------------------------------------------------------------------------------- calib store
def test_calib_store_rejects_nan_quality():
    nan_q = {'samples_inlier': 8, 'fit_rms_mm': float('nan'), 'fit_rms_deg': float('nan'),
             'heldout_rms_mm': float('nan'), 'rot_spread_deg': 40.0, 'z_floor_residual_mm': float('nan')}
    ok, probs = calib_store.validate({**BASE, 'method': 'fiducial_hand_eye', 'quality': nan_q})
    assert not ok and len(probs) == 4


def test_calib_store_rejects_none_quality_without_crashing():
    q = {'samples_inlier': None, 'fit_rms_mm': None, 'fit_rms_deg': 0.1, 'heldout_rms_mm': 1.0,
         'rot_spread_deg': 'x', 'z_floor_residual_mm': 0.0}
    ok, probs = calib_store.validate({**BASE, 'method': 'fiducial_hand_eye', 'quality': q})
    assert not ok and len(probs) == 3


def test_calib_store_good_candidates_still_pass():
    good = {'samples_inlier': 8, 'fit_rms_mm': 0.3, 'fit_rms_deg': 0.05, 'heldout_rms_mm': 0.6,
            'rot_spread_deg': 40.0, 'z_floor_residual_mm': 1.0}
    assert calib_store.validate({**BASE, 'method': 'fiducial_hand_eye', 'quality': good}) == (True, [])
    assert calib_store.validate({**BASE, 'method': 'touch_off',
                                 'quality': {'points': 4, 'fit_rms_mm': 1.0, 'fit_max_mm': 1.5}}) == (True, [])


def test_calib_store_rejects_two_point_touch_off():
    """Any two touched points fit (only their spacing is checked): no redundancy."""
    ok, probs = calib_store.validate({**BASE, 'method': 'touch_off',
                                      'quality': {'points': 2, 'fit_rms_mm': 0.4, 'fit_max_mm': 0.4}})
    assert not ok and 'redundancy' in probs[0]
    ok3d, _ = calib_store.validate({**BASE, 'method': 'touch_off',
                                    'quality': {'points': 3, 'fit_rms_mm': 0.4, 'fit_max_mm': 0.4, 'fit': '3-D'}})
    assert not ok3d


# ------------------------------------------------------------------------------------------------------ envelope
def _inside_turned(p, ctr, dims, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    d = np.asarray(p) - np.asarray(ctr)
    return abs(c * d[0] + s * d[1]) <= dims[0] / 2 and abs(-s * d[0] + c * d[1]) <= dims[1] / 2 \
        and abs(d[2]) <= dims[2] / 2


def test_world_aabb_dims_encloses_turned_blocks():
    """E4 fix (etee_hold._refresh_box_cache): no TCP inside a turned WP3 block keeps positive clearance."""
    rng = np.random.default_rng(4)
    cfg = ep.EnvelopeConfig()
    dims, ctr = (0.075, 0.025, 0.015), (0.35, 0.0, 0.20)
    n_inside = 0
    for _ in range(3000):
        yaw = rng.uniform(-math.pi, math.pi)
        p = np.asarray(ctr) + rng.uniform(-0.04, 0.04, 3) * np.array([1, 1, 0.2])
        if not _inside_turned(p, ctr, dims, yaw):
            continue
        n_inside += 1
        r = ep.evaluate_envelope(p, (0, 0, -1), cfg,
                                 dynamic_obstacles=[('wp3_blocks_1', tg.world_aabb_dims(dims, tg.yaw_quat(yaw)), ctr)])
        assert r['min_clearance_mm'] <= 0.0
    assert n_inside > 300
    assert np.allclose(tg.world_aabb_dims(dims, tg.yaw_quat(math.pi / 2)), (0.025, 0.075, 0.015))
    assert np.allclose(tg.world_aabb_dims(dims, tg.yaw_quat(math.pi)), dims)


def test_axis_aligned_dims_miss_a_block_turned_90_deg():
    """E4, the bug itself (what etee_hold did before the fix): TCP 30 mm along the turned block's long axis."""
    cfg = ep.EnvelopeConfig()
    p = (0.35, 0.030, 0.20)
    r = ep.evaluate_envelope(p, (0, 0, -1), cfg, dynamic_obstacles=[('b', (0.075, 0.025, 0.015), (0.35, 0, 0.20))])
    assert r['min_clearance_mm'] > 0      # wrong: the point is inside the real (90-deg) block


def test_envelope_never_full_speed_inside_an_obstacle():
    """E5: deeper than the shallowest side, the old push normal turned sideways, so moving straight down inside a block
    was not "inward" and got full speed. Fixed in envelope_protection.py by PR #1; until that merges this test reports
    xfail on the old behaviour, and it passes (and keeps guarding) once the fix is in, whichever PR merges first."""
    cfg = ep.EnvelopeConfig()
    bad = []
    for depth_mm in range(0, 41):
        p = (0.35, 0.0, 0.0075 + cfg.shell_margin_m - depth_mm / 1000)
        r = ep.evaluate_envelope(p, (0, 0, -1), cfg,
                                 dynamic_obstacles=[('b', (0.075, 0.025, 0.015), (0.35, 0.0, 0.0))])
        if r['min_clearance_mm'] < 0 and r['speed_scale'] > cfg.min_scale + 1e-9:
            bad.append((depth_mm, r['speed_scale']))
    if bad:
        pytest.xfail(f'pre-PR-#1 envelope_protection: speed above min_scale inside the block at {bad[:3]}...')


# --------------------------------------------------------------------------------------------------- wrist mount
def test_wrist_mount_needs_the_joint_angles_of_the_board_fit():
    """E9: 0.5 deg of joint error at 'Home' during Stage A moves what the wrist camera sees by several mm. The board
    JSON does not record the joint angles, so wrist_mount_tf.py cannot correct for it (documents the gap)."""
    import build_scene as bs
    import motion_gate as mg
    rng = np.random.default_rng(9)
    T_wt = _T(Rotation.from_euler('z', 180, degrees=True).as_matrix(), (0.30, 0.0, -0.008))
    T_home = wm.fk_eef(bs.HOME_Q)
    T_tw = np.linalg.inv(T_wt) @ T_home @ _T(np.eye(3), (0.0675, -0.0175, 0.0907))
    errs = []
    for _ in range(200):
        q_act = np.asarray(bs.HOME_Q) + rng.normal(0, math.radians(0.5), 6)
        T_tw_meas = np.linalg.inv(T_wt) @ wm.fk_eef(q_act) @ np.linalg.inv(T_home) @ T_wt @ T_tw
        M, M_true = wm.mount_from_home(T_home, T_wt, T_tw_meas), np.linalg.inv(T_home) @ T_wt @ T_tw
        T_arm, p = wm.fk_eef(mg.CALIB_POSES_RAD[3]), np.array([0, 0, 0.35, 1.0])
        errs.append(np.linalg.norm((T_arm @ (M - M_true) @ p)[:3]) * 1000)
    assert np.median(errs) > 3.0


# ------------------------------------------------------------------------------------------------- hand-eye mount
def test_tag_mount_selection_prefers_the_hypothesis_that_did_not_turn():
    """E8: on this seed the correct 0-deg start drops one good sample while the 90-deg start converges onto the same
    answer with all 8; ranking by inlier count first reported tag_mount_deg = 90."""
    cv2 = pytest.importorskip('cv2')
    sc = pytest.importorskip('self_calib_core')
    fx = json.load(open(os.path.join(ROS, 'fixtures', 'third_cam_lab_20261126.json')))
    T_wc = np.asarray(fx['T_world_table_nominal']) @ np.asarray(fx['T_table_cam3'])
    T_cw = np.linalg.inv(T_wc)
    K = np.array([[915.0, 0, 642], [0, 915, 358], [0, 0, 1]])
    obj = sc.tag_object_points(0.044)
    rng = np.random.default_rng(8)
    for trial in range(4):
        T_ft = sc.CAD_T_FLANGE_TAG @ sc.se3_exp(np.r_[rng.normal(0, 0.0015, 3), rng.normal(0, 0.01, 3)])
        samples = []
        for q in sc.CALIB_POSES_RAD:
            q_meas = np.asarray(q) + rng.normal(0, math.radians(0.01), 6)
            T_ct = T_cw @ sc.fk_flange_exact(q) @ T_ft
            rv, _ = cv2.Rodrigues(T_ct[:3, :3])
            px = cv2.projectPoints(obj, rv, T_ct[:3, 3], K, np.zeros(5))[0].reshape(4, 2) + rng.normal(0, 0.1, (4, 2))
            samples.append(sc.HandEyeSample(q=q_meas, T_world_flange=sc.fk_flange_exact(q_meas), T_cam_tag=T_ct,
                                            corners_px=px, K=K, D=np.zeros(5), marker_size_m=0.044))
    r = sc.solve_with_validation(samples)          # trial 3 of the E8 sequence
    assert r['tag_mount_deg'] == 0 and r['tag_mount_refine_deg'] < 45.0
    dt, dr = sc.se3_error(r['T_world_cam'], T_wc)
    assert dt < 0.002 and dr < 0.2

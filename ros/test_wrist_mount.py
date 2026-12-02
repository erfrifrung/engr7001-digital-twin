"""Offline tests for wrist_mount_tf.py (no ROS graph needed): python3 -m pytest -q test_wrist_mount.py"""
import json
import math

import numpy as np
import pytest

import wrist_mount_tf as wm


def _rand_T(rng, max_t=0.5):
    q = rng.normal(size=4)
    q /= np.linalg.norm(q)
    return wm.to_T(rng.uniform(-max_t, max_t, 3), q)


def test_quat_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        T = _rand_T(rng)
        R2 = wm.quat_to_R(wm.R_to_quat(T[:3, :3]))
        assert np.allclose(R2, T[:3, :3], atol=1e-9)


def test_mount_reproduces_board_pose_at_home():
    """At HOME_Q the wrist camera on the arm must sit exactly where the board fit measured it."""
    rng = np.random.default_rng(1)
    T_home = wm.fk_eef(wm.HOME_Q)
    T_world_table = wm.to_T([0.30, 0.0, -0.008], [0, 0, 1, 0])
    T_table_wrist = _rand_T(rng, 0.2)
    M = wm.mount_from_home(T_home, T_world_table, T_table_wrist)
    assert np.allclose(T_home @ M, T_world_table @ T_table_wrist, atol=1e-12)


def test_wrist_follows_arm_rigidly():
    """Away from Home the camera moves with link_eef: same offset in the end-link frame, different world pose."""
    T_home = wm.fk_eef(wm.HOME_Q)
    T_world_table = wm.to_T([0.30, 0.0, -0.008], [0, 0, 1, 0])
    T_table_wrist = wm.to_T([0.04, -0.04, 0.48], [1, 0, 0, 0])
    M = wm.mount_from_home(T_home, T_world_table, T_table_wrist)
    q_moved = list(wm.HOME_Q)
    q_moved[1] += math.radians(13)           # the J2 offset seen on the lab arm (2 Dec)
    T_eef = wm.fk_eef(q_moved)
    cam_world = T_eef @ M
    assert np.allclose(np.linalg.inv(T_eef) @ cam_world, M)
    fixed_world = T_world_table @ T_table_wrist
    assert np.linalg.norm(cam_world[:3, 3] - fixed_world[:3, 3]) > 0.02   # the old fixed pose would be centimetres off


def test_fk_matches_dh_home_is_folded_above_table():
    T = wm.fk_eef(wm.HOME_Q)
    assert T[2, 3] > 0.3 and abs(np.linalg.det(T[:3, :3]) - 1.0) < 1e-9


def test_check_mount_limits():
    ok, _ = wm.check_mount(wm.to_T([0.085, -0.012, 0.080], [0, 0, 0, 1]))
    assert ok
    ok, why = wm.check_mount(wm.to_T([0.5, 0.0, 0.0], [0, 0, 0, 1]))
    assert not ok and 'cm from' in why
    bad = np.eye(4)
    bad[0, 3] = np.nan
    assert not wm.check_mount(bad)[0]


def test_transform_delta():
    A = wm.to_T([0, 0, 0], [0, 0, 0, 1])
    B = wm.to_T([0.002, 0, 0], [0, 0, math.sin(math.radians(0.25)), math.cos(math.radians(0.25))])
    dmm, ddeg = wm.transform_delta(A, B)
    assert abs(dmm - 2.0) < 1e-9 and abs(ddeg - 0.5) < 1e-6


def _fit(tmp_path, **over):
    d = {'parent': 'jenga_table', 'passed_stationary_smoke_gate': True,
         'transforms': {'wrist_link': np.eye(4).tolist(), 'tripod_link': np.eye(4).tolist()}}
    d.update(over)
    p = tmp_path / 'current_board_tf.json'
    p.write_text(json.dumps(d))
    return p


def test_load_fit_accepts_and_rejects(tmp_path):
    assert set(wm.load_fit(_fit(tmp_path))) == {'wrist_link', 'tripod_link'}
    for over in ({'passed_stationary_smoke_gate': False}, {'parent': 'world'}, {'transforms': {}},
                 {'transforms': {'wrist_link': [[1, 0], [0, 1]]}}):
        with pytest.raises(ValueError):
            wm.load_fit(_fit(tmp_path, **over))


def test_lab_fit_gives_plausible_mount():
    """With the lab's newest board fit (if present) and the manual table frame, the mount is near the CAD value
    (~115 mm from link_eef) and passes check_mount."""
    import glob
    import os
    fits = sorted(glob.glob(os.path.expanduser('~/wp3_board_*/current_board_tf.json')), key=os.path.getmtime)
    if not fits:
        pytest.skip('no ~/wp3_board_*/current_board_tf.json on this machine')
    links = wm.load_fit(fits[-1])
    if 'wrist_link' not in links:
        pytest.skip('fit has no wrist_link')
    M = wm.mount_from_home(wm.fk_eef(wm.HOME_Q), wm.to_T([0.30, 0.0, -0.008], [0, 0, 1, 0]), links['wrist_link'])
    ok, why = wm.check_mount(M)
    assert ok, why
    assert 0.05 < np.linalg.norm(M[:3, 3]) < 0.20

#!/usr/bin/env python3
"""Astra red-team Monte Carlo for the digital twin (ROS-free; ROS imports are stubbed).

Each experiment attacks one claim the twin's safety or calibration depends on and prints the measured numbers.
docs/ASTRA_AUDIT_REPORT.md quotes this output. Deterministic (fixed seeds).

    cd ros && python3 redteam/astra_monte_carlo.py            # all experiments, ~1-3 min
    cd ros && python3 redteam/astra_monte_carlo.py --quick    # fewer trials
    cd ros && python3 redteam/astra_monte_carlo.py --only E4 E8 --json out.json

Experiments:
  E1  touch-off table fit: a 180 deg corner-label flip is invisible to RMS / max residual
  E2  touch-off table fit: accuracy vs fingertip noise and number of corners (planar vs 3-D)
  E3  quaternion helpers at and near 180 deg (wp3_link, wrist_mount_tf, twin_grasp agree)
  E4  envelope: WP3 blocks are reduced to axis-aligned boxes (yaw dropped) before evaluate_envelope
  E5  envelope: inside an obstacle the speed scale is still >= min_scale (slow-down, never a stop)
  E6  lowest_tool_z vs a denser tool model (finger width / gripper body) over random tilts
  E7  motion gate: waypoints are checked, the motion between waypoints is not
  E8  hand-eye solve: Monte Carlo accuracy at the reviewed 8 poses, corner noise sweep
  E9  wrist mount: sensitivity to the arm not being exactly at HOME_Q during the board fit
  E10 wrist mount: a world->jenga_table error is cancelled at Home but not away from it
  E11 calib_store: NaN quality fields and a 2-point touch-off
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from redteam import ros_stubs  # noqa: E402,F401  (must precede build_scene / motion_gate)

import numpy as np  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

import build_scene as bs  # noqa: E402
import calib_store  # noqa: E402
import envelope_protection as ep  # noqa: E402
import motion_gate as mg  # noqa: E402
import twin_grasp as tg  # noqa: E402
import wp3_link as wl  # noqa: E402
import wrist_mount_tf as wm  # noqa: E402
import xarm_kin  # noqa: E402

RESULTS: dict[str, dict] = {}
CORNERS = (0, 7, 40, 47)


def _T(R=None, t=(0, 0, 0)):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def _rz(deg):
    return Rotation.from_euler('z', deg, degrees=True).as_matrix()


def pct(a, ps=(50, 95, 99)):
    a = np.asarray(a, float)
    return {f'p{p}': round(float(np.percentile(a, p)), 3) for p in ps}


def report(key, title, **vals):
    RESULTS[key] = {'title': title, **vals}
    print(f'\n[{key}] {title}')
    for k, v in vals.items():
        print(f'    {k}: {v}')


# ----------------------------------------------------------------------------------------------------------- E1
def e1_corner_flip(n):
    """World pose of jenga_table ~180 deg yawed (as on the lab rig). The operator touches the four labelled corners,
    but the overlay's labels are the 180-deg-rotated ones (corner order reversed: i <-> 47 - i)."""
    rng = np.random.default_rng(1)
    flip_detected, rms_true, rms_flip, yaw_err = 0, [], [], []
    for _ in range(n):
        yaw = 180.0 + rng.uniform(-5, 5)
        T_wt = _T(_rz(yaw), (rng.uniform(0.25, 0.4), rng.uniform(-0.05, 0.05), -0.008))
        tbl = np.array([wl.board_corner_table_xyz(i) for i in CORNERS])
        noise = rng.normal(0, 0.0007, (4, 3))
        world_true = (T_wt[:3, :3] @ tbl.T).T + T_wt[:3, 3] + noise
        # flipped labels: the point the operator calls "corner i" is physically corner 47 - i
        tbl_phys = np.array([wl.board_corner_table_xyz(47 - i) for i in CORNERS])
        world_flip = (T_wt[:3, :3] @ tbl_phys.T).T + T_wt[:3, 3] + noise
        f_true = wl.fit_table_transform(tbl, world_true, planar=True)
        f_flip = wl.fit_table_transform(tbl, world_flip, planar=True)
        rms_true.append(f_true['rms_m'] * 1000)
        rms_flip.append(f_flip['rms_m'] * 1000)
        yaw_err.append(abs(wl.yaw_diff_deg(f_flip['yaw_deg'], yaw, 360.0)))
        accepted = f_flip['rms_m'] < 0.003 and f_flip['max_m'] < 0.005
        flip_detected += 0 if accepted else 1
    report('E1', 'touch-off: 180-deg corner-label flip', trials=n,
           rms_mm_correct=pct(rms_true), rms_mm_flipped=pct(rms_flip),
           yaw_error_deg_flipped=pct(yaw_err), flips_rejected_by_fit_table_tf=f'{flip_detected}/{n}',
           verdict='a reversed corner order gives an identical RMS and a table frame turned 180 deg, so the RMS / '
                   'max gate passes it. fit_table_tf.py now refuses a fit > 90 deg from the active epoch '
                   '(--accept-yaw-flip overrides); a FIRST touch-off still has nothing to compare with')


# ----------------------------------------------------------------------------------------------------------- E2
def e2_touchoff_accuracy(n):
    rng = np.random.default_rng(2)
    out = {}
    for sigma_mm in (0.5, 1.0, 2.0):
        for corners, planar in ((CORNERS, True), (CORNERS, False), ((0, 47), True), (tuple(range(0, 48, 3)), True)):
            errs_mm, errs_deg, errs_far = [], [], []
            for _ in range(n):
                yaw = rng.uniform(-180, 180)
                tilt = Rotation.from_euler('xy', rng.normal(0, 0.15, 2), degrees=True).as_matrix()
                T_wt = _T(tilt @ _rz(yaw), (rng.uniform(0.25, 0.4), rng.uniform(-0.1, 0.1), -0.008))
                tbl = np.array([wl.board_corner_table_xyz(i) for i in corners])
                world = (T_wt[:3, :3] @ tbl.T).T + T_wt[:3, 3] + rng.normal(0, sigma_mm / 1000, (len(corners), 3))
                f = wl.fit_table_transform(tbl, world, planar=planar)
                T_fit = _T(f['R'], f['t'])
                errs_mm.append(np.linalg.norm(T_fit[:3, 3] - T_wt[:3, 3]) * 1000)
                errs_deg.append(math.degrees(Rotation.from_matrix(T_fit[:3, :3].T @ T_wt[:3, :3]).magnitude()))
                p = np.array([0.15, 0.15, 0.0, 1.0])        # a block at the edge of the 0.3 m workspace
                errs_far.append(np.linalg.norm((T_fit @ p - T_wt @ p)[:3]) * 1000)
            out[f'sigma={sigma_mm}mm n={len(corners)} {"planar" if planar else "3d"}'] = {
                'origin_mm': pct(errs_mm, (50, 95)), 'rot_deg': pct(errs_deg, (50, 95)),
                'point_150mm_off_centre_mm': pct(errs_far, (50, 95))}
    report('E2', 'touch-off accuracy (fingertip noise x corner set)', trials_each=n, table=out)


# ----------------------------------------------------------------------------------------------------------- E3
def e3_quaternions(n):
    rng = np.random.default_rng(3)
    worst = {'wp3_link': 0.0, 'wrist_mount_tf': 0.0, 'twin_grasp': 0.0}
    special = [Rotation.from_rotvec(np.pi * np.array(a) / np.linalg.norm(a)).as_matrix()
               for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, -1, 1e-9), (0, 1, 1))]
    mats = special + [Rotation.from_rotvec(rng.normal(size=3) * (np.pi - 10 ** rng.uniform(-9, -1)) /
                                           1.0).as_matrix() for _ in range(n)]
    for R in mats:
        for name, to_q, to_R in (('wp3_link', wl.quat_from_matrix, wl.matrix_from_quat),
                                 ('wrist_mount_tf', wm.R_to_quat, wm.quat_to_R),
                                 ('twin_grasp', tg.matrix_to_quat, tg.quat_to_matrix)):
            q = np.asarray(to_q(R), float)
            worst[name] = max(worst[name], float(np.abs(np.asarray(to_R(q / np.linalg.norm(q))) - R).max()),
                              abs(float(np.linalg.norm(q)) - 1.0))
    yaw_ok = all(abs(wl.yaw_diff_deg(wl.yaw_of_quat(wl.rotz_quat(math.radians(a))), a, 360.0)) < 1e-9
                 for a in np.linspace(-359, 359, 1437))
    report('E3', 'quaternion round trips incl. exact 180-deg rotations', matrices=len(mats),
           worst_abs_error=worst, yaw_of_quat_roundtrip_ok=yaw_ok)


# ----------------------------------------------------------------------------------------------------------- E4
def _rot_box_contains(p, ctr, dims, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    d = np.asarray(p) - np.asarray(ctr)
    lx, ly = c * d[0] + s * d[1], -s * d[0] + c * d[1]
    return abs(lx) <= dims[0] / 2 and abs(ly) <= dims[1] / 2 and abs(d[2]) <= dims[2] / 2


def e4_envelope_yaw(n):
    """etee_hold._refresh_box_cache keeps (id, dims, xyz) and drops the quaternion. A 75 x 25 mm WP3 block turned
    90 deg is then checked as if it lay along x. Count TCP points that are physically INSIDE the turned block
    itself but get positive clearance (outside the 15 mm shell too), i.e. no slow-down at all."""
    rng = np.random.default_rng(4)
    cfg = ep.EnvelopeConfig()
    dims = (0.075, 0.025, 0.015)
    ctr = (0.35, 0.0, 0.20)          # lifted clear of table/ceiling so only the block counts
    missed, inside_total, miss_by_yaw = 0, 0, {}
    for yaw_deg in (0, 30, 45, 60, 90, 180):
        yaw = math.radians(yaw_deg)
        m = 0
        tot = 0
        for _ in range(n):
            p = np.asarray(ctr) + rng.uniform(-0.04, 0.04, 3) * np.array([1, 1, 0.2])
            if not _rot_box_contains(p, ctr, dims, yaw):
                continue
            tot += 1
            r = ep.evaluate_envelope(p, (0, 0, -1), cfg, dynamic_obstacles=[('wp3_blocks_1', dims, ctr)])
            if r['min_clearance_mm'] > 0:
                m += 1
        miss_by_yaw[yaw_deg] = f'{m}/{tot}'
        missed += m
        inside_total += tot
    # with the fix: world AABB of the rotated box (conservative) -> no misses
    fixed_m = 0
    for _ in range(n):
        yaw = rng.uniform(0, math.pi)
        p = np.asarray(ctr) + rng.uniform(-0.04, 0.04, 3) * np.array([1, 1, 0.2])
        if not _rot_box_contains(p, ctr, dims, yaw):
            continue
        aabb = tg.world_aabb_dims(dims, tg.yaw_quat(yaw))
        r = ep.evaluate_envelope(p, (0, 0, -1), cfg, dynamic_obstacles=[('wp3_blocks_1', aabb, ctr)])
        if r['min_clearance_mm'] > 0:
            fixed_m += 1
    report('E4', 'envelope ignores block yaw (axis-aligned boxes)', trials_per_yaw=n,
           tcp_inside_turned_block_but_no_slowdown_by_yaw=miss_by_yaw,
           with_world_aabb_fix_misses=fixed_m,
           verdict='0 and 180 deg are exact; at 90 deg about a quarter of the TCP points that are physically inside the block '
                   '(over its ends) get no slow-down at all. The world-AABB fix (twin_grasp.world_aabb_dims) misses none')


# ----------------------------------------------------------------------------------------------------------- E5
def e5_penetration(n):
    cfg = ep.EnvelopeConfig()
    scales = []
    for depth_mm in np.linspace(0, 40, n):
        p = (0.35, 0.0, 0.0075 + cfg.shell_margin_m - depth_mm / 1000)
        r = ep.evaluate_envelope(p, (0, 0, -1), cfg, dynamic_obstacles=[('wp3_blocks_1', (0.075, 0.025, 0.015),
                                                                          (0.35, 0.0, 0.0))])
        scales.append((round(float(depth_mm), 1), r['min_clearance_mm'], r['speed_scale']))
    full_speed_inside = [s for s in scales if s[1] < 0 and s[2] >= 0.99]
    floor = ep.evaluate_envelope((0.35, 0, 0.0), (0, 0, -1), cfg, lowest_z=cfg.table_z_min - 0.01)
    report('E5', 'speed scale moving further INTO an obstacle / below the floor',
           samples_depth_mm_clearance_mm_scale=scales[:: 5],
           full_speed_while_inside=full_speed_inside,
           below_floor_10mm=floor, verdict='never 0: the envelope only slows to min_scale (0.15); the hard limit '
                                           'for the floor is max_length() in etee_hold, for blocks only MoveIt. '
                                           'Deeper than the shallowest side, the push normal flips sideways and a '
                                           'straight-down move is no longer "inward": full speed inside a block')


# ----------------------------------------------------------------------------------------------------------- E6
GRIPPER_FINGER_HALF_WIDTH_X = 0.0105     # xArm gripper finger pad half-width along link_eef x (~21 mm pads)
GRIPPER_BODY_HALF = (0.043, 0.030)       # gripper body (x, y) half-extent below the F/T, link_eef frame
GRIPPER_BODY_Z = (0.066, 0.150)          # z range of the body in link_eef


def dense_tool_points(tcp_off, hg):
    pts = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            pts.append((sx * GRIPPER_FINGER_HALF_WIDTH_X, sy * hg, tcp_off))
            for z in GRIPPER_BODY_Z:
                pts.append((sx * GRIPPER_BODY_HALF[0], sy * GRIPPER_BODY_HALF[1], z))
    return np.vstack((np.array(pts), ep.D435I_CORNERS_EEF))


def e6_lowest_tool(n):
    rng = np.random.default_rng(6)
    under, worst = [], 0.0
    for _ in range(n):
        R = Rotation.from_euler('xyz', [rng.uniform(-60, 60), rng.uniform(-60, 60), rng.uniform(-180, 180)],
                                degrees=True).as_matrix() @ np.diag([1, -1, -1])     # tool pointing down +/- 60 deg
        p = np.array([0.35, 0.0, 0.30])
        hg = rng.uniform(0, ep.OPEN_HALF_GAP_M)
        off = bs.FINGERTIP_OPEN
        z_model = ep.lowest_tool_z(p, R, off, hg)
        z_dense = p[2] + float((R[2, :] @ dense_tool_points(off, hg).T).min())
        under.append((z_model - z_dense) * 1000)
    under = np.asarray(under)
    report('E6', 'lowest_tool_z vs tool model with finger width and gripper body (tilt <= 60 deg)', trials=n,
           underestimate_mm=pct(under, (50, 95, 99)), max_mm=round(float(under.max()), 2),
           note=f'finger half-width {GRIPPER_FINGER_HALF_WIDTH_X * 1000:.1f} mm and body box are ESTIMATES; '
                'measure the gripper before relying on the numbers')


# ----------------------------------------------------------------------------------------------------------- E7
def e7_between_waypoints(n):
    rng = np.random.default_rng(7)
    found, tried, worst_dip = 0, 0, 0.0
    home = np.asarray(bs.HOME_Q)
    while tried < n:
        qa = home + rng.normal(0, 0.45, 6)
        qb = home + rng.normal(0, 0.45, 6)
        if not (mg.check_tip_inside_workspace(qa, 0.010)[0] and mg.check_tip_inside_workspace(qb, 0.010)[0]):
            continue
        tried += 1
        ok, _ = mg.check_trajectory_points([qa, qb], 0.010)
        if not ok:
            continue
        lows = []
        for s in np.linspace(0, 1, 41):
            q = (1 - s) * qa + s * qb
            pf, R = xarm_kin.fk_tcp(q, 0.0)
            lows.append(ep.lowest_tool_z(pf, R, mg._tcp_off_for_half_gap(0.0), 0.0))
        dip = (bs.Z_FLOOR + 0.010) - min(lows)
        if dip > 0:
            found += 1
            worst_dip = max(worst_dip, dip)
    report('E7', 'two-waypoint joint-space segments that pass check_trajectory_points but dip below the margin',
           segments=n, dipping_segments=found, worst_dip_mm=round(worst_dip * 1000, 1),
           note='no finding: within +-0.45 rad of Home the tool does not dip between two clear waypoints at this '
                'margin. Exposure remains for widely spaced waypoints far from Home (not sampled here)')


# ----------------------------------------------------------------------------------------------------------- E8
def e8_hand_eye(n, sigmas_px=(0.1, 0.3, 0.6, 1.0)):
    import cv2
    import self_calib_core as sc
    fx = json.load(open(os.path.join(os.path.dirname(HERE), 'fixtures', 'third_cam_lab_20261126.json')))
    T_wc = np.asarray(fx['T_world_table_nominal']) @ np.asarray(fx['T_table_cam3'])
    T_cw = np.linalg.inv(T_wc)
    K = np.array([[915.0, 0, 642], [0, 915, 358], [0, 0, 1]])
    obj = sc.tag_object_points(0.044)
    rng = np.random.default_rng(8)
    table = {}
    for sigma in sigmas_px:
        e_mm, e_deg, e_tbl, mount_ok, accept = [], [], [], 0, 0
        for _ in range(n):
            T_ft = sc.CAD_T_FLANGE_TAG @ sc.se3_exp(np.r_[rng.normal(0, 0.0015, 3), rng.normal(0, 0.01, 3)])
            samples = []
            for q in sc.CALIB_POSES_RAD:
                q_meas = np.asarray(q) + rng.normal(0, math.radians(0.01), 6)
                T_ct = T_cw @ sc.fk_flange_exact(q) @ T_ft
                rv, _ = cv2.Rodrigues(T_ct[:3, :3])
                px = cv2.projectPoints(obj, rv, T_ct[:3, 3], K, np.zeros(5))[0].reshape(4, 2)
                px = px + rng.normal(0, sigma, px.shape)
                samples.append(sc.HandEyeSample(q=q_meas, T_world_flange=sc.fk_flange_exact(q_meas),
                                                T_cam_tag=T_ct, corners_px=px, K=K, D=np.zeros(5),
                                                marker_size_m=0.044))
            r = sc.solve_with_validation(samples)
            dt, dr = sc.se3_error(r['T_world_cam'], T_wc)
            e_mm.append(dt * 1000)
            e_deg.append(dr)
            mount_ok += int(r.get('tag_mount_deg') == 0)
            # error a 1.5 mm/0.1 deg camera error causes at a block 0.6 m from the camera ~ what matters downstream
            p_cam = np.array([0, 0, 0.6, 1.0])
            e_tbl.append(np.linalg.norm((r['T_world_cam'] @ p_cam - T_wc @ p_cam)[:3]) * 1000)
            q_ = {'samples_inlier': len(r['inlier_indices']), 'fit_rms_mm': r['rms_mm'], 'fit_rms_deg': r['rms_deg'],
                  'heldout_rms_mm': r['heldout_rms_mm'], 'rot_spread_deg': r['rot_spread_deg'],
                  'z_floor_residual_mm': 0.0}
            ok, _ = calib_store.validate({'parent': 'world', 'child': 'jenga_table', 'translation': [0, 0, 0],
                                          'rotation_xyzw': [0, 0, 0, 1], 'method': 'fiducial_hand_eye', 'quality': q_})
            accept += int(ok)
        table[f'{sigma}px'] = {'T_world_cam_mm': pct(e_mm, (50, 95)), 'T_world_cam_deg': pct(e_deg, (50, 95)),
                               'point_0.6m_ahead_mm': pct(e_tbl, (50, 95)),
                               'tag_mount_0deg_chosen': f'{mount_ok}/{n}', 'calib_store_accepts': f'{accept}/{n}'}
    report('E8', 'hand-eye Monte Carlo (8 reviewed poses, lab third-camera geometry, encoder noise 0.01 deg)',
           trials_per_sigma=n, table=table)


# ----------------------------------------------------------------------------------------------------------- E9
def e9_wrist_home(n):
    rng = np.random.default_rng(9)
    T_wt = _T(_rz(180.0), (0.30, 0.0, -0.008))
    T_home = wm.fk_eef(bs.HOME_Q)
    T_tw = np.linalg.inv(T_wt) @ T_home @ _T(Rotation.from_euler('y', -20, degrees=True).as_matrix(),
                                              (0.0675, -0.0175, 0.0907))
    out = {}
    for sig_deg in (0.05, 0.2, 0.5, 1.0):
        errs = []
        for _ in range(n):
            q_actual = np.asarray(bs.HOME_Q) + rng.normal(0, math.radians(sig_deg), 6)
            T_tw_meas = np.linalg.inv(T_wt) @ wm.fk_eef(q_actual) @ np.linalg.inv(T_home) @ T_wt @ T_tw
            M = wm.mount_from_home(T_home, T_wt, T_tw_meas)
            M_true = np.linalg.inv(T_home) @ T_wt @ T_tw
            # error of a point 0.35 m in front of the wrist camera, arm at calib pose 3 (away from Home)
            T_arm = wm.fk_eef(mg.CALIB_POSES_RAD[3])
            p = np.array([0, 0, 0.35, 1.0])
            errs.append(np.linalg.norm((T_arm @ M @ p - T_arm @ M_true @ p)[:3]) * 1000)
        out[f'joint_sigma={sig_deg}deg'] = pct(errs, (50, 95))
    report('E9', 'wrist mount: arm not exactly at HOME_Q when Stage A ran (error of a seen point 0.35 m ahead)',
           trials=n, table=out, note='wrist_mount_tf.py assumes the fit was taken at build_scene.HOME_Q; the '
                                     'board JSON does not record the joint angles it was taken at')


# ----------------------------------------------------------------------------------------------------------- E10
def e10_wrist_table_error(n):
    rng = np.random.default_rng(10)
    T_wt_true = _T(_rz(180.0), (0.30, 0.0, -0.008))
    T_home = wm.fk_eef(bs.HOME_Q)
    T_tw = np.linalg.inv(T_wt_true) @ T_home @ _T(np.eye(3), (0.0675, -0.0175, 0.0907))
    errs_home, errs_away = [], []
    for _ in range(n):
        dT = _T(Rotation.from_rotvec(rng.normal(0, math.radians(0.3), 3)).as_matrix(), rng.normal(0, 0.002, 3))
        T_wt_est = T_wt_true @ dT
        M = wm.mount_from_home(T_home, T_wt_est, T_tw)
        p_tbl = np.array([0.05, -0.03, 0.0075, 1.0])            # a block top on the table
        for q, sink in ((bs.HOME_Q, errs_home), (mg.CALIB_POSES_RAD[4], errs_away)):
            T_arm = wm.fk_eef(q)
            # the wrist camera sees the block; twin places it via world <- eef <- wrist (mount)
            p_link = np.linalg.inv(T_arm @ np.linalg.inv(T_home) @ T_wt_true @ T_tw) @ (T_wt_true @ p_tbl)
            p_world_est = T_arm @ M @ p_link
            # tripod / third place the same block via world <- jenga_table (the same estimate)
            p_world_fixed = T_wt_est @ p_tbl
            sink.append(np.linalg.norm((p_world_est - p_world_fixed)[:3]) * 1000)
    report('E10', 'wrist vs fixed cameras disagreement on one block (table calib error 2 mm / 0.3 deg sigma)',
           trials=n, at_home_mm=pct(errs_home, (50, 95)), away_from_home_mm=pct(errs_away, (50, 95)),
           verdict='at Home the two views agree by construction; away from Home a table-calibration error makes '
                   'the wrist view and the fixed views disagree (duplicate/ghost obstacles in MoveIt)')


# ----------------------------------------------------------------------------------------------------------- E11
def e11_calib_store():
    base = {'parent': 'world', 'child': 'jenga_table', 'translation': [0.3, 0.0, -0.008],
            'rotation_xyzw': [0, 0, 1, 0]}
    nan_q = {'samples_inlier': 8, 'fit_rms_mm': float('nan'), 'fit_rms_deg': float('nan'),
             'heldout_rms_mm': float('nan'), 'rot_spread_deg': 40.0, 'z_floor_residual_mm': float('nan')}
    ok_nan, why_nan = calib_store.validate({**base, 'method': 'fiducial_hand_eye', 'quality': nan_q})
    two = wl.fit_table_transform([wl.board_corner_table_xyz(0), wl.board_corner_table_xyz(47)],
                                 [(0.37, 0.05, -0.008), (0.23, -0.05, -0.008)], planar=True)
    ok_two, why_two = calib_store.validate({**base, 'method': 'touch_off',
                                            'quality': {'points': 2, 'fit_rms_mm': two['rms_m'] * 1000,
                                                        'fit_max_mm': two['max_m'] * 1000}})
    ok_none, why_none = True, ''
    try:
        ok_none, why_none = calib_store.validate({**base, 'method': 'fiducial_hand_eye',
                                                  'quality': {**nan_q, 'fit_rms_mm': None}})
    except Exception as exc:                       # noqa: BLE001
        ok_none, why_none = 'raised', repr(exc)
    report('E11', 'calibration store acceptance edge cases', nan_quality_accepted=ok_nan, nan_reasons=why_nan,
           two_point_touch_off_accepted=ok_two, two_point_reasons=why_two,
           none_quality_field=(ok_none, why_none))


EXPERIMENTS = {
    'E1': lambda q: e1_corner_flip(200 if q else 2000),
    'E2': lambda q: e2_touchoff_accuracy(100 if q else 1000),
    'E3': lambda q: e3_quaternions(500 if q else 5000),
    'E4': lambda q: e4_envelope_yaw(1000 if q else 5000),
    'E5': lambda q: e5_penetration(41),
    'E6': lambda q: e6_lowest_tool(1000 if q else 10000),
    'E7': lambda q: e7_between_waypoints(300 if q else 2000),
    'E8': lambda q: e8_hand_eye(5 if q else 15),
    'E9': lambda q: e9_wrist_home(500 if q else 2000),
    'E10': lambda q: e10_wrist_table_error(500 if q else 2000),
    'E11': lambda q: e11_calib_store(),
}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--only', nargs='+', choices=sorted(EXPERIMENTS))
    ap.add_argument('--json', help='write all results to this JSON file')
    a = ap.parse_args()
    t0 = time.time()
    for k in (a.only or EXPERIMENTS):
        t1 = time.time()
        EXPERIMENTS[k](a.quick)
        print(f'    ({time.time() - t1:.1f} s)')
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(RESULTS, f, indent=1, default=str)
    print(f'\ntotal {time.time() - t0:.1f} s, ros stubs active: {ros_stubs.ACTIVE}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

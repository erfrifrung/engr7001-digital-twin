#!/usr/bin/env python3
"""Offline & real-snapshot verification for Digital Twin v6 two-stage Self-Calibration.

Tests:
  1. Stage A checkerboard registration on real lab 1280x720 snapshots (wrist/tripod/third.jpg)
     from WP3_V3.1_amd_diag_20261126 with MDF board thickness compensation (Δz_board = 6.0 mm).
  2. Stage B AutoFiducialDetector sweeping both cv2.aruco DICT_4X4_50 and DICT_APRILTAG_16h5
     rendered realistically on the UFactory V1 gripper front housing + aligned depth plane.
  3. EncoderStabilityGate zero-velocity rejection vs stationary interpolated capture.
  4. Joint SE(3) hand-eye optimization across 7 collision-free poses + 1 injected 35 mm outlier
     -> recovers T_world_cam3 and chained world -> jenga_table within < 1.0 mm and < 0.5 deg.
  5. Multi-pose wrist hand-eye solver (T_flange_wrist_link) -> < 1.0 mm and < 0.5 deg.
  6. Online live drift residual monitor check.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import self_calib_core as sc

V3_CANDIDATES = [
    *([Path(os.environ['WP3_DIR'])] if os.environ.get('WP3_DIR') else []),
    HERE.parent / 'wp3_perception' / 'versions' / 'v3',
    HERE.parents[1] / 'engr7001-perception' / 'versions' / 'v3',
    Path.home() / 'engr7001-perception' / 'versions' / 'v3',
]
DIAG_CANDIDATES = [
    *([Path(os.environ['WP3_LAB_DIAG_DIR'])] if os.environ.get('WP3_LAB_DIAG_DIR') else []),
]


def _find_first(paths):
    for p in paths:
        if p.exists():
            return p
    return None


def _render_marker_view(
    dict_name: str,
    marker_id: int,
    marker_size_m: float,
    T_cam_tag: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    *,
    w: int = 1280,
    h: int = 720,
    noise_px: float = 0.15,
    rng: np.random.Generator | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Render a crisp perspective view of an ArUco/AprilTag marker on white gripper housing + aligned depth."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    tex = np.full((320, 320), 245, dtype=np.uint8)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker_px = cv2.aruco.generateImageMarker(aruco_dict, marker_id, 240)
    else:
        marker_px = cv2.aruco.drawMarker(aruco_dict, marker_id, 240)
    tex[40:280, 40:280] = marker_px
    tex_bgr = cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR)

    # Full white housing card around the marker is slightly larger than marker_size_m
    border_scale = 320.0 / 240.0
    hs = 0.5 * marker_size_m * border_scale
    # texture (0,0) top-left -> tag (-x, +y): the ArUco / SOLVEPNP_IPPE_SQUARE object-point convention (y up)
    obj_card = np.array([[-hs, hs, 0.0], [hs, hs, 0.0], [hs, -hs, 0.0], [-hs, -hs, 0.0]], dtype=np.float64)
    rvec, _ = cv2.Rodrigues(T_cam_tag[:3, :3])
    tvec = T_cam_tag[:3, 3]
    uv_card, _ = cv2.projectPoints(obj_card, rvec, tvec, K, D)
    uv_dst = uv_card.reshape(4, 2).astype(np.float32)
    uv_src = np.array([[0, 0], [320, 0], [320, 320], [0, 320]], dtype=np.float32)

    img = np.full((h, w, 3), 175, dtype=np.uint8)
    H = cv2.getPerspectiveTransform(uv_src, uv_dst)
    warped = cv2.warpPerspective(tex_bgr, H, (w, h), borderValue=(175, 175, 175), flags=cv2.INTER_LINEAR)
    mask_poly = np.rint(uv_dst).astype(np.int32)
    mask = np.zeros((h, w), dtype=np.uint8)
    cv2.fillConvexPoly(mask, mask_poly, 255)
    img[mask > 0] = warped[mask > 0]

    # Exact aligned depth over the marker plane: intersect rays (x, y, 1) with plane n·X = n·p0
    n_cam = T_cam_tag[:3, 2]
    p0_cam = T_cam_tag[:3, 3]
    d_plane = float(np.dot(n_cam, p0_cam))
    ys, xs = np.nonzero(mask > 0)
    rays_x = (xs.astype(np.float64) - K[0, 2]) / K[0, 0]
    rays_y = (ys.astype(np.float64) - K[1, 2]) / K[1, 1]
    denom = n_cam[0] * rays_x + n_cam[1] * rays_y + n_cam[2]
    z_m = np.where(np.abs(denom) > 1e-6, d_plane / np.maximum(denom, 1e-6), 0.0)
    depth_u16 = np.zeros((h, w), dtype=np.uint16)
    depth_u16[ys, xs] = np.clip(np.rint(z_m * 1000.0), 100, 4000).astype(np.uint16)

    if rng is not None and noise_px > 0:
        # Subtle Gaussian sensor noise
        n_arr = rng.normal(0.0, 2.0, img.shape)
        img = np.clip(img.astype(np.float32) + n_arr, 0, 255).astype(np.uint8)
    return img, depth_u16


def test_stage_a_real_lab_snapshots():
    v3_dir = _find_first(V3_CANDIDATES)
    diag_dir = _find_first(DIAG_CANDIDATES)
    if v3_dir is None or diag_dir is None:
        print('SKIP Stage A real snapshots (paths absent)')
        return
    if str(v3_dir) not in sys.path:
        sys.path.insert(0, str(v3_dir))
    from scripts.register_board import fit_board_camera_single_frame

    tf_json = json.loads((diag_dir / 'board_check_live' / 'current_board_tf.json').read_text(encoding='utf-8'))
    detected_roles = []
    for role in ('wrist', 'tripod', 'third'):
        img_path = diag_dir / 'snapshots_initial' / f'{role}.jpg'
        if not img_path.is_file():
            continue
        bgr = cv2.imread(str(img_path))
        diag = tf_json['diagnostics'][role]
        # Reconstruct approximate D435i 1280x720 intrinsics from current_board_tf or default RealSense K
        K = np.array([[912.0, 0.0, 640.0], [0.0, 912.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        D = np.zeros(5, dtype=np.float64)
        T_seed = np.asarray(diag['board_from_optical'], dtype=np.float64)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCornersSB(gray, (8, 6), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            detected_roles.append(role)
            assert corners.shape == (48, 1, 2)
        # Also verify thickness compensation shifts jenga_table Z identically in fit_board_camera_single_frame
        if ok:
            depth_syn = np.full(bgr.shape[:2], 650, dtype=np.uint16)
            res0 = fit_board_camera_single_frame(bgr, depth_syn, K, D, pitch_m=0.020, seed_board_from_optical=T_seed, board_thickness_m=0.0)
            res6 = fit_board_camera_single_frame(bgr, depth_syn, K, D, pitch_m=0.020, seed_board_from_optical=T_seed, board_thickness_m=0.006)
            dz_mm = (res6[1][2, 3] - res0[1][2, 3]) * 1000.0
            assert abs(dz_mm - 6.0) < 0.8, f'{role}: expected ~6.0 mm thickness offset, got {dz_mm:.2f}'
    assert len(detected_roles) >= 2, f'Expected >=2 real lab snapshots with 8x6 board, got {detected_roles}'
    print(f'PASS Stage A real lab snapshots detected 8x6 checkerboard on {detected_roles} with 6.0 mm MDF compensation')


def test_stage_b_fiducial_sweep_and_bundle_calibration():
    rng = np.random.default_rng(123)
    w, h = 1280, 720
    K = np.array([[915.0, 0.0, 642.0], [0.0, 915.0, 358.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros(5, dtype=np.float64)
    marker_size_m = 0.044

    # Ground-truth camera pose = the REAL lab third camera (in front of the table at ~(+0.821, -0.077, +0.607),
    # looking back toward the robot base), from the 26 Nov Stage A board TF (fixtures/third_cam_lab_20261126.json).
    fx = json.loads((HERE / 'fixtures' / 'third_cam_lab_20261126.json').read_text(encoding='utf-8'))
    T_world_cam3_true = np.asarray(fx['T_world_table_nominal']) @ np.asarray(fx['T_table_cam3'])
    T_cam3_world_true = np.linalg.inv(T_world_cam3_true)

    # Small realistic mounting perturbation from CAD_T_FLANGE_TAG (1.5 mm, 0.8 deg)
    T_flange_tag_true = sc.CAD_T_FLANGE_TAG @ sc.se3_exp([0.0012, -0.0008, 0.0006, 0.008, -0.005, 0.010])

    # Ground-truth table pose in world (300 mm in +X, -8 mm baseplate Z, 1.8 deg yaw)
    R_wt = Rotation.from_euler('z', 1.8, degrees=True).as_matrix()
    T_world_table_true = np.eye(4, dtype=np.float64)
    T_world_table_true[:3, :3] = R_wt
    T_world_table_true[:3, 3] = np.array([0.302, -0.005, -0.008])
    T_table_cam3_true = np.linalg.inv(T_world_table_true) @ T_world_cam3_true
    board_tf_data = {
        'diagnostics': {
            'third': {'board_from_optical': T_table_cam3_true.tolist()}
        }
    }

    # Test auto-sweep detection on BOTH ArUco DICT_4X4_50 and AprilTag 16h5
    for dict_name, tag_id in (('DICT_4X4_50', 7), ('DICT_APRILTAG_16h5', 3)):
        det = sc.AutoFiducialDetector(marker_size_m=marker_size_m, preferred_dict='AUTO', lock_frames=2)
        T_wf0 = sc.fk_flange_exact(sc.CALIB_POSES_RAD[0])
        T_ct0 = T_cam3_world_true @ T_wf0 @ T_flange_tag_true
        img0, depth0 = _render_marker_view(dict_name, tag_id, marker_size_m, T_ct0, K, D, rng=rng)
        res0 = det.detect(img0, K, D, depth0)
        assert res0 is not None and not res0.rejected_reason, f'Detection failed for {dict_name}: {res0}'
        assert res0.dictionary == dict_name and res0.marker_id == tag_id

    # Full 7-pose Stage B capture + encoder stability gate + 1 injected outlier (sample index 7)
    det_main = sc.AutoFiducialDetector(marker_size_m=marker_size_m, preferred_dict='AUTO', lock_frames=2)
    gate = sc.EncoderStabilityGate()
    samples = []
    t_now = 100.0

    # Verify EncoderStabilityGate rejects moving robot
    for k in range(5):
        gate.push(t_now + k * 0.01, np.array(sc.CALIB_POSES_RAD[0]) + k * 0.005)
    ok_move, _, reason_move = gate.query_stable_q(t_now + 0.04)
    assert not ok_move, f'Moving robot should fail stability gate, got {reason_move}'

    t_base = 200.0
    for idx, q_pose in enumerate(sc.CALIB_POSES_RAD):
        # Push 100 Hz stationary samples for 0.35 s
        for k in range(35):
            gate.push(t_base + k * 0.01, np.asarray(q_pose) + rng.normal(0.0, 2e-5, 6))
        t_cam = t_base + 0.30
        ok, q_sync, reason = gate.query_stable_q(t_cam)
        assert ok, f'Pose {idx} failed stability gate: {reason}'
        T_wf = sc.fk_flange_exact(q_sync)
        T_ct_true = T_cam3_world_true @ sc.fk_flange_exact(q_pose) @ T_flange_tag_true
        img, depth = _render_marker_view('DICT_4X4_50', 0, marker_size_m, T_ct_true, K, D, rng=rng)
        d = det_main.detect(img, K, D, depth)
        assert d is not None and not d.rejected_reason, f'Pose {idx} detection failed: {d}'
        samples.append(sc.HandEyeSample(q=q_sync, T_world_flange=T_wf, T_cam_tag=d.T_cam_tag, camera_role='third', weight=1.0,
                                        corners_px=d.corners_px, K=K, D=D, marker_size_m=marker_size_m))
        t_base += 1.0

    # Inject 1 outlier (35 mm translational glitch + 12 deg rot error)
    T_outlier = samples[0].T_cam_tag @ sc.se3_exp([0.035, -0.020, 0.015, 0.15, -0.10, 0.08])
    samples.append(sc.HandEyeSample(q=samples[0].q, T_world_flange=samples[0].T_world_flange, T_cam_tag=T_outlier, camera_role='third', weight=1.0,
                                    corners_px=samples[0].corners_px + np.array([25.0, -18.0]), K=K, D=D,
                                    marker_size_m=marker_size_m))   # e.g. a mis-paired frame

    fit = sc.solve_hand_eye_se3(samples, sc.CAD_T_FLANGE_TAG, refine_flange_tag=True)
    n_poses = len(sc.CALIB_POSES_RAD)
    assert n_poses in fit['outlier_indices'], f'Outlier not rejected: {fit["outlier_indices"]}'
    err_cam_t_m, err_cam_r_deg = sc.se3_error(fit['T_world_cam'], T_world_cam3_true)
    assert err_cam_t_m * 1000.0 < 1.0, f'T_world_cam3 trans err {err_cam_t_m*1000:.3f} mm >= 1.0 mm'
    assert err_cam_r_deg < 0.5, f'T_world_cam3 rot err {err_cam_r_deg:.3f} deg >= 0.5 deg'

    chained = sc.chain_world_to_table(fit['T_world_cam'], board_tf_data, role='third', z_floor_expected_m=-0.008)
    err_tbl_m, err_tbl_deg = sc.se3_error(chained['T_world_table'], T_world_table_true)
    assert err_tbl_m * 1000.0 < 1.0, f'T_world_table err {err_tbl_m*1000:.3f} mm >= 1.0 mm'
    assert err_tbl_deg < 0.5, f'T_world_table rot err {err_tbl_deg:.3f} deg >= 0.5 deg'
    assert abs(chained['z_floor_residual_mm']) < 1.0

    # Live drift monitor check
    drift_mm, _ = sc.compute_live_drift_residual(
        fit['T_world_cam'], fit['T_flange_tag'], sc.CALIB_POSES_RAD[2], samples[2].T_cam_tag,
        corners_px=samples[2].corners_px, K=K, D=D, marker_size_m=marker_size_m,
    )
    assert drift_mm < 1.0, drift_mm
    # a 4 mm camera bump is reported as drift (and never silently re-solved)
    bumped = fit['T_world_cam'] @ sc.se3_exp([0.004, 0, 0, 0, 0, 0])
    assert sc.compute_live_drift_residual(bumped, fit['T_flange_tag'], sc.CALIB_POSES_RAD[2], samples[2].T_cam_tag,
                                          corners_px=samples[2].corners_px, K=K, D=D, marker_size_m=marker_size_m)[0] > 2.0

    # Wrist hand-eye solver check
    T_flange_wrist_true = np.eye(4, dtype=np.float64)
    T_flange_wrist_true[:3, :3] = Rotation.from_euler('xyz', [math.pi, -math.pi / 2.0, 0.02]).as_matrix()
    T_flange_wrist_true[:3, 3] = np.array([0.068, -0.0175, 0.056])
    T_tw_obs = []
    T_wt_inv = np.linalg.inv(T_world_table_true)
    for qp in sc.CALIB_POSES_RAD[:5]:
        noise = sc.se3_exp([rng.normal(0, 0.0002), rng.normal(0, 0.0002), rng.normal(0, 0.0002), 0, 0, 0])
        T_tw_obs.append(T_wt_inv @ sc.fk_flange_exact(qp) @ T_flange_wrist_true @ noise)
    wrist_fit = sc.solve_wrist_hand_eye(sc.CALIB_POSES_RAD[:5], T_tw_obs, chained['T_world_table'])
    ew_m, ew_deg = sc.se3_error(wrist_fit['T_flange_wrist_link'], T_flange_wrist_true)
    assert ew_m * 1000.0 < 1.0 and ew_deg < 0.5, f'Wrist HE err {ew_m*1000:.3f} mm, {ew_deg:.3f} deg'

    print(
        f'PASS Stage B bundle self-calib: cam3 err={err_cam_t_m*1000:.3f} mm / {err_cam_r_deg:.3f} deg, '
        f'table err={err_tbl_m*1000:.3f} mm / {err_tbl_deg:.3f} deg, '
        f'wrist HE err={ew_m*1000:.3f} mm / {ew_deg:.3f} deg'
    )


if __name__ == '__main__':
    test_stage_a_real_lab_snapshots()
    test_stage_b_fiducial_sweep_and_bundle_calibration()
    print('ALL SELF-CALIBRATION TESTS PASSED')

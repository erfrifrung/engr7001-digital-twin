#!/usr/bin/env python3
"""ROS-free SE(3) math & fiducial+encoder self-calibration engine for xArm6 Digital Twin v6.

Stage B of Self-Calibration:
  * Auto-detects the square 4x4 fiducial marker mounted flat on the front white housing of the
    UFactory V1 gripper by sweeping cv2.aruco dictionaries (DICT_4X4_*, DICT_5X5_*, DICT_APRILTAG_*)
    and locking onto the physical tag.
  * Refines 2D corners to sub-pixel precision, estimates 6-DoF T_cam_tag via SOLVEPNP_IPPE_SQUARE,
    disambiguates mirror branches using RealSense aligned-depth plane normal & depth consistency,
    and rejects motion-blurred frames.
  * Synchronizes arm joint encoders via EncoderStabilityGate (zero-velocity check).
  * Jointly solves T_world_cam3 (and refines T_flange_tag with CAD-grounded regularization) via
    outlier-rejected Huber SE(3) Lie-algebra bundle optimization, supporting optional tripod multi-view.
  * Chains with Stage A (current_board_tf.json, including Δz_board) to produce world -> jenga_table
    (wp3_table_tf.yaml), and solves T_flange_wrist_link from multi-pose wrist checkerboard captures.
  * Provides online drift monitoring (live residual in mm and deg).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Sequence

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# xarm6_default_kinematics.yaml: (x, y, z, roll) per joint frame; each joint rotates about local +z.
XARM6_KIN = (
    (0.0, 0.0, 0.267, 0.0),
    (0.0, 0.0, 0.0, -math.pi / 2.0),
    (0.0535, -0.2845, 0.0, 0.0),
    (0.0775, 0.3425, 0.0, -math.pi / 2.0),
    (0.0, 0.0, 0.0, math.pi / 2.0),
    (0.076, 0.097, 0.0, -math.pi / 2.0),
)

# Nominal CAD mount of front gripper fiducial in link_eef (flange) frame:
#   +X_eef = outward normal of front white housing (+0.0206 m in gripper_base_link)
#   +Z_eef = along tool toward fingertips; net F/T+bracket offset = 0.066 m, tag centre at z = 0.055 m in gripper_base
#   Tag frame: +X_tag right (when facing front of gripper -> +Y_eef), +Y_tag up (-Z_eef), +Z_tag outward (+X_eef)
def _build_cad_flange_tag() -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.array([
        [0.0,  0.0, 1.0],
        [1.0,  0.0, 0.0],
        [0.0,  1.0, 0.0],
    ], dtype=np.float64)
    T[:3, 3] = np.array([0.0206, 0.0, 0.066 + 0.055], dtype=np.float64)
    return T


CAD_T_FLANGE_TAG = _build_cad_flange_tag()

# Reviewed active-calibration pose table lives in motion_gate (the gate only executes these exact poses).
CALIB_POSES_RAD = (      # must equal motion_gate.CALIB_POSES_RAD (checked at start-up and in tests)
    (-0.027, -0.599, -0.684,  0.055, 1.421, -0.089),
    (-0.066, -0.366, -0.934,  0.557, 0.902,  0.514),
    (-0.149, -0.233, -1.091, -0.518, 1.026,  0.628),
    ( 0.419, -0.227, -0.988, -0.509, 0.979,  0.498),
    ( 0.526, -0.454, -0.552, -0.634, 1.536,  0.593),
    ( 0.013, -0.224, -1.111, -0.735, 1.122, -0.237),
    ( 0.149, -0.399, -0.806,  0.669, 0.835, -0.585),
    (-0.475, -0.668, -0.361,  0.670, 0.773, -0.533),
)

SWEEP_DICTIONARIES = (
    'DICT_4X4_50',
    'DICT_4X4_100',
    'DICT_4X4_250',
    'DICT_4X4_1000',
    'DICT_APRILTAG_16h5',
    'DICT_APRILTAG_36h11',
    'DICT_5X5_100',
    'DICT_5X5_250',
    'DICT_5X5_1000',
    'DICT_ARUCO_ORIGINAL',
)


def _rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rot_z4(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 1] = c, -s
    m[1, 0], m[1, 1] = s, c
    return m


def fk_all_links(q: Sequence[float]) -> list[np.ndarray]:
    """Return 4x4 poses of joint1..joint6 (index 5 = link6/link_eef flange) in world/link_base frame."""
    if len(q) < 6:
        raise ValueError(f'Need 6 joint angles, got {len(q)}')
    m = np.eye(4, dtype=np.float64)
    frames: list[np.ndarray] = []
    for (x, y, z, roll), qi in zip(XARM6_KIN, q[:6]):
        t = np.eye(4, dtype=np.float64)
        t[:3, :3] = _rot_x(roll)
        t[:3, 3] = (x, y, z)
        m = m @ t @ _rot_z4(float(qi))
        frames.append(m.copy())
    return frames


def fk_flange_exact(q: Sequence[float]) -> np.ndarray:
    """Exact 4x4 SE(3) pose of link6 / link_eef flange in world frame."""
    return fk_all_links(q)[5]


def se3_exp(xi: np.ndarray) -> np.ndarray:
    """Exponential map se(3) -> SE(3), xi = [tx, ty, tz, rx, ry, rz] (rotation first via Rodrigues, trans decoupled)."""
    xi = np.asarray(xi, dtype=np.float64).ravel()
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rotation.from_rotvec(xi[3:6]).as_matrix()
    T[:3, 3] = xi[:3]
    return T


def se3_log(T: np.ndarray) -> np.ndarray:
    """6-vector [tx, ty, tz, rx, ry, rz] representation of SE(3) delta."""
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    rv = Rotation.from_matrix(T[:3, :3]).as_rotvec()
    return np.concatenate([T[:3, 3], rv])


def se3_error(T_a: np.ndarray, T_b: np.ndarray) -> tuple[float, float]:
    """(translation_m, rotation_deg) difference between two 4x4 transforms."""
    dt = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]))
    R = T_a[:3, :3].T @ T_b[:3, :3]
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    return dt, float(math.degrees(math.acos(c)))


def project_se3(T: np.ndarray) -> np.ndarray:
    """Project an approximate 4x4 matrix onto exact SE(3)."""
    U, _, Vt = np.linalg.svd(T[:3, :3])
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1.0
        R = U @ Vt
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R
    out[:3, 3] = T[:3, 3]
    return out


def _fit_plane_svd(pts: np.ndarray) -> tuple[np.ndarray, float] | None:
    if len(pts) < 12:
        return None
    mu = np.median(pts, axis=0)
    # Trim obvious depth edge outliers (> 15 mm from local median distance)
    dists = np.linalg.norm(pts - mu, axis=1)
    inliers = pts[dists < max(0.015, float(np.percentile(dists, 75)) * 1.5)]
    if len(inliers) < 8:
        inliers = pts
    c = inliers.mean(axis=0)
    _, _, vt = np.linalg.svd(inliers - c, full_matrices=False)
    n = vt[-1]
    if n[2] > 0:
        n = -n  # outward normal toward camera (-Z in optical frame)
    n = n / (np.linalg.norm(n) + 1e-12)
    return n, -float(np.dot(n, c))


@dataclass
class FiducialDetection:
    dictionary: str
    marker_id: int
    corners_px: np.ndarray          # (4, 2)
    T_cam_tag: np.ndarray           # (4, 4) optical -> tag
    reproj_rms_px: float
    second_reproj_rms_px: float | None
    blur_score: float
    depth_points_n: int
    depth_normal_err_deg: float | None = None
    depth_z_err_mm: float | None = None
    area_px2: float = 0.0
    rejected_reason: str = ''


class AutoFiducialDetector:
    """Sweeps cv2.aruco 4x4/5x5/AprilTag dictionaries, locks onto the gripper marker, and solves 6-DoF IPPE+Depth."""

    def __init__(
        self,
        marker_size_m: float = 0.044,
        *,
        preferred_dict: str = 'AUTO',
        target_id: int | None = None,
        lock_frames: int = 3,
        min_sharpness: float = 40.0,
        max_reproj_px: float = 1.8,
        min_area_px2: float = 180.0,
        depth_scale_m: float = 0.001,
    ) -> None:
        if marker_size_m <= 0:
            raise ValueError('marker_size_m must be positive')
        self.marker_size_m = float(marker_size_m)
        self.preferred_dict = preferred_dict
        self.target_id = target_id
        self.lock_frames = int(lock_frames)
        self.min_sharpness = float(min_sharpness)
        self.max_reproj_px = float(max_reproj_px)
        self.min_area_px2 = float(min_area_px2)
        self.depth_scale_m = float(depth_scale_m)

        params = (
            cv2.aruco.DetectorParameters_create()
            if hasattr(cv2.aruco, 'DetectorParameters_create')
            else cv2.aruco.DetectorParameters()
        )
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 30
        params.cornerRefinementMinAccuracy = 0.01
        self._params = params
        self._use_aruco_detector = hasattr(cv2.aruco, 'ArucoDetector')

        self._detectors: dict[str, Any] = {}
        names = SWEEP_DICTIONARIES if preferred_dict == 'AUTO' else (preferred_dict,)
        for name in names:
            if hasattr(cv2.aruco, name):
                d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
                self._detectors[name] = cv2.aruco.ArucoDetector(d, params) if self._use_aruco_detector else d

        self.locked_dict: str | None = None if preferred_dict == 'AUTO' else preferred_dict
        self.locked_id: int | None = target_id
        self._votes: dict[tuple[str, int], int] = {}

    def reset_lock(self) -> None:
        if self.preferred_dict == 'AUTO':
            self.locked_dict = None
        self.locked_id = self.target_id
        self._votes.clear()

    def detect(
        self,
        bgr_or_rgb: np.ndarray,
        K: np.ndarray,
        D: np.ndarray,
        depth_raw: np.ndarray | None = None,
        *,
        is_rgb: bool = False,
    ) -> FiducialDetection | None:
        gray = cv2.cvtColor(bgr_or_rgb, cv2.COLOR_RGB2GRAY if is_rgb else cv2.COLOR_BGR2GRAY)
        K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        D = np.asarray(D, dtype=np.float64).ravel()

        det_items = (
            [(self.locked_dict, self._detectors[self.locked_dict])]
            if self.locked_dict and self.locked_dict in self._detectors
            else list(self._detectors.items())
        )

        candidates: list[tuple[str, int, np.ndarray, float]] = []
        # Fast 0.5x downscale sweep while unlocked (10 dicts at 1280x720 is ~10x heavier than 640x360),
        # then refine corners on full-res gray via cornerSubPix below.
        use_half = (self.locked_dict is None and gray.shape[1] >= 960)
        gray_det = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA) if use_half else gray
        scale_det = 2.0 if use_half else 1.0
        min_area_det = self.min_area_px2 / (scale_det * scale_det)

        for dict_name, det in det_items:
            if self._use_aruco_detector:
                corners, ids, _ = det.detectMarkers(gray_det)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray_det, det, parameters=self._params)
            if ids is None:
                continue
            for c, mid in zip(corners, ids.flatten()):
                mid_i = int(mid)
                if self.locked_id is not None and mid_i != self.locked_id:
                    continue
                pts = np.asarray(c, dtype=np.float64).reshape(4, 2) * scale_det
                area = float(cv2.contourArea(pts.astype(np.float32)))
                if area < self.min_area_px2 or area / (scale_det * scale_det) < min_area_det:
                    continue
                candidates.append((dict_name, mid_i, pts, area))

        if not candidates and use_half and self.preferred_dict != 'AUTO':
            for dict_name, det in det_items:
                corners, ids, _ = det.detectMarkers(gray) if self._use_aruco_detector else cv2.aruco.detectMarkers(gray, det, parameters=self._params)
                if ids is None:
                    continue
                for c, mid in zip(corners, ids.flatten()):
                    mid_i = int(mid)
                    if self.locked_id is not None and mid_i != self.locked_id:
                        continue
                    pts = np.asarray(c, dtype=np.float64).reshape(4, 2)
                    area = float(cv2.contourArea(pts.astype(np.float32)))
                    if area >= self.min_area_px2:
                        candidates.append((dict_name, mid_i, pts, area))

        if not candidates:
            return None

        # Prefer locked or largest clean candidate
        candidates.sort(key=lambda x: x[3], reverse=True)
        dict_name, mid_i, pts, area = candidates[0]

        # Sub-pixel corner refinement on grayscale image
        pts_f32 = pts.astype(np.float32).reshape(-1, 1, 2)
        win = max(3, min(7, int(round(math.sqrt(area) * 0.08))))
        cv2.cornerSubPix(
            gray,
            pts_f32,
            (win, win),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.005),
        )
        pts = pts_f32.reshape(4, 2).astype(np.float64)

        # Sharpness / motion blur check in tag ROI
        x0, y0 = np.maximum(0, np.floor(pts.min(axis=0)).astype(int) - 4)
        x1, y1 = np.minimum([gray.shape[1], gray.shape[0]], np.ceil(pts.max(axis=0)).astype(int) + 4)
        roi = gray[y0:y1, x0:x1]
        blur_score = float(cv2.Laplacian(roi, cv2.CV_64F).var()) if roi.size >= 16 else 0.0
        if blur_score < self.min_sharpness:
            return FiducialDetection(
                dictionary=dict_name, marker_id=mid_i, corners_px=pts, T_cam_tag=np.eye(4),
                reproj_rms_px=99.0, second_reproj_rms_px=None, blur_score=blur_score,
                depth_points_n=0, area_px2=area, rejected_reason=f'motion_blur({blur_score:.1f})',
            )

        s = self.marker_size_m / 2.0
        obj_pts = np.array([[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]], dtype=np.float64)
        ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj_pts, pts, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or not rvecs:
            return None

        # Fit aligned-depth plane inside tag quad if depth is provided
        depth_plane = None
        depth_pts = np.zeros((0, 3), dtype=np.float64)
        if depth_raw is not None and depth_raw.shape[:2] == gray.shape[:2]:
            mask = np.zeros(gray.shape[:2], dtype=np.uint8)
            center = pts.mean(axis=0)
            eroded = center + 0.80 * (pts - center)
            cv2.fillConvexPoly(mask, np.rint(eroded).astype(np.int32), 1)
            vv, uu = np.nonzero(mask)
            if len(uu) >= 12:
                d_vals = depth_raw[vv, uu].astype(np.float64)
                if np.issubdtype(depth_raw.dtype, np.integer):
                    d_vals *= self.depth_scale_m
                valid = np.isfinite(d_vals) & (d_vals > 0.12) & (d_vals < 2.0)
                if np.count_nonzero(valid) >= 12:
                    uv = np.column_stack((uu[valid], vv[valid])).astype(np.float64).reshape(-1, 1, 2)
                    rays_xy = cv2.undistortPoints(uv, K, D).reshape(-1, 2)
                    rays = np.column_stack((rays_xy, np.ones(len(rays_xy))))
                    depth_pts = rays * d_vals[valid, None]
                    depth_plane = _fit_plane_svd(depth_pts)

        branches = []
        for rv, tv in zip(rvecs, tvecs):
            tv_f = np.asarray(tv, dtype=np.float64).ravel()
            if tv_f[2] <= 0.05:
                continue
            R_mat, _ = cv2.Rodrigues(rv)
            # Tag +Z points out of the white gripper face toward the camera -> must have negative optical Z
            if R_mat[2, 2] > 0.15:
                continue
            proj, _ = cv2.projectPoints(obj_pts, rv, tv, K, D)
            rms = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - pts) ** 2, axis=1))))
            d_ang = None
            d_z_mm = None
            score = rms
            if depth_plane is not None:
                n_dep, _ = depth_plane
                # Compare tag +Z normal against depth-plane outward normal
                cos_a = float(np.clip(np.dot(R_mat[:, 2], n_dep), -1.0, 1.0))
                d_ang = float(math.degrees(math.acos(cos_a)))
                d_z_mm = float((tv_f[2] - np.median(depth_pts[:, 2])) * 1000.0)
                score = rms + 0.04 * d_ang
            branches.append((score, rms, R_mat, tv_f, d_ang, d_z_mm))

        if not branches:
            return None
        branches.sort(key=lambda b: b[0])
        _, rms, R_best, t_best, d_ang, d_z_mm = branches[0]
        second_rms = branches[1][1] if len(branches) > 1 else None

        if rms > self.max_reproj_px:
            return FiducialDetection(
                dictionary=dict_name, marker_id=mid_i, corners_px=pts, T_cam_tag=np.eye(4),
                reproj_rms_px=rms, second_reproj_rms_px=second_rms, blur_score=blur_score,
                depth_points_n=len(depth_pts), depth_normal_err_deg=d_ang, depth_z_err_mm=d_z_mm,
                area_px2=area, rejected_reason=f'reproj_rms({rms:.2f}px)',
            )

        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = R_best
        T[:3, 3] = t_best

        # Lock dictionary + ID once consistently observed
        key = (dict_name, mid_i)
        self._votes[key] = self._votes.get(key, 0) + 1
        if self._votes[key] >= self.lock_frames:
            self.locked_dict = dict_name
            self.locked_id = mid_i

        return FiducialDetection(
            dictionary=dict_name,
            marker_id=mid_i,
            corners_px=pts,
            T_cam_tag=T,
            reproj_rms_px=rms,
            second_reproj_rms_px=second_rms,
            blur_score=blur_score,
            depth_points_n=len(depth_pts),
            depth_normal_err_deg=d_ang,
            depth_z_err_mm=d_z_mm,
            area_px2=area,
            rejected_reason='',
        )


@dataclass
class EncoderStabilityGate:
    """Ring buffer of (stamp_s, q6) joint states enforcing zero-velocity capture."""

    max_samples: int = 300
    _buf: list[tuple[float, np.ndarray]] = field(default_factory=list)

    def push(self, stamp_s: float, q: Sequence[float]) -> None:
        if len(q) < 6:
            return
        arr = np.asarray(q[:6], dtype=np.float64)
        if not np.all(np.isfinite(arr)):
            return
        if self._buf and stamp_s <= self._buf[-1][0]:
            return
        self._buf.append((float(stamp_s), arr))
        if len(self._buf) > self.max_samples:
            del self._buf[: len(self._buf) - self.max_samples]

    def latest(self) -> tuple[float, np.ndarray] | None:
        return self._buf[-1] if self._buf else None

    def query_stable_q(
        self,
        frame_stamp_s: float,
        *,
        window_s: float = 0.25,
        max_vel_rad_s: float = 0.010,
        max_ptp_rad: float = 0.002,
        max_skew_s: float = 0.030,
    ) -> tuple[bool, np.ndarray | None, str]:
        if len(self._buf) < 2:
            return False, None, 'insufficient_encoder_samples'
        t_last = self._buf[-1][0]
        if abs(frame_stamp_s - t_last) > max_skew_s and frame_stamp_s > t_last:
            return False, None, f'encoder_stale({(frame_stamp_s - t_last)*1000:.0f}ms)'

        # Find bracket around frame_stamp_s
        times = np.array([b[0] for b in self._buf], dtype=np.float64)
        idx = int(np.searchsorted(times, frame_stamp_s))
        if idx == 0:
            if times[0] - frame_stamp_s > max_skew_s:
                return False, None, 'frame_predates_encoders'
            q_interp = self._buf[0][1].copy()
        elif idx >= len(self._buf):
            if frame_stamp_s - times[-1] > max_skew_s:
                return False, None, 'frame_newer_than_encoders'
            q_interp = self._buf[-1][1].copy()
        else:
            t0, q0 = self._buf[idx - 1]
            t1, q1 = self._buf[idx]
            a = (frame_stamp_s - t0) / max(t1 - t0, 1e-9)
            q_interp = (1.0 - a) * q0 + a * q1

        # Window stability check ending at frame_stamp_s
        win = [q for t, q in self._buf if (frame_stamp_s - window_s) <= t <= (frame_stamp_s + max_skew_s)]
        win_t = [t for t, _ in self._buf if (frame_stamp_s - window_s) <= t <= (frame_stamp_s + max_skew_s)]
        if len(win) < 2:
            return False, q_interp, 'window_too_sparse'
        q_mat = np.stack(win, axis=0)
        ptp = float(np.max(np.ptp(q_mat, axis=0)))
        dt_span = max(win_t[-1] - win_t[0], 1e-3)
        vel = float(np.max(np.abs(q_mat[-1] - q_mat[0])) / dt_span)
        if ptp > max_ptp_rad or vel > max_vel_rad_s:
            return False, q_interp, f'arm_moving(ptp={ptp:.4f}rad,vel={vel:.3f}rad/s)'
        return True, q_interp, 'stable'


@dataclass
class HandEyeSample:
    q: np.ndarray                 # (6,) rad
    T_world_flange: np.ndarray    # (4, 4)
    T_cam_tag: np.ndarray         # (4, 4) optical -> tag
    camera_role: str = 'third'
    weight: float = 1.0
    stamp_s: float = 0.0
    reproj_rms_px: float = 0.0
    # v6: when present, the solver minimises corner REPROJECTION error (pixels) instead of a 6-DoF pose residual,
    # so the weak along-the-view-axis depth of a small tag is weighted correctly.
    corners_px: np.ndarray | None = None   # (4, 2) detected, sub-pixel, ArUco order
    K: np.ndarray | None = None
    D: np.ndarray | None = None
    marker_size_m: float = 0.0


def tag_object_points(marker_size_m: float) -> np.ndarray:
    """ArUco / SOLVEPNP_IPPE_SQUARE corner order: top-left, top-right, bottom-right, bottom-left, +y up."""
    s = marker_size_m / 2.0
    return np.array([[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]], dtype=np.float64)


def tag_mount_hypotheses(T_flange_tag_cad: np.ndarray) -> list[tuple[int, np.ndarray]]:
    """The printed tag may be stuck on at 0/90/180/270 deg about its own normal; each is a CAD hypothesis."""
    return [(deg, np.asarray(T_flange_tag_cad, float) @ _rot_z4(math.radians(deg))) for deg in (0, 90, 180, 270)]


def solve_hand_eye_se3(
    samples: Sequence[HandEyeSample],
    T_flange_tag_init: np.ndarray = CAD_T_FLANGE_TAG,
    *,
    refine_flange_tag: bool = True,
    prior_sigma_t_m: float = 0.012,
    prior_sigma_rot_rad: float = 0.06,
    outlier_thresh_mm: float = 3.5,
    outlier_thresh_deg: float = 2.0,
    meas_sigma_t_m: float = 0.0005,
    meas_sigma_rot_rad: float = math.radians(0.1),
    reproj_sigma_px: float = 0.3,
) -> dict[str, Any]:
    """Jointly solve T_world_cam (6-DoF) and refine T_flange_tag (6-DoF) with outlier rejection.

    Equation for each sample i:
        T_world_flange(q_i) @ T_flange_tag  ==  T_world_cam @ T_cam_tag_i
    Minimizes SE(3) residual log( (T_world_cam @ T_cam_tag_i)^{-1} @ T_world_flange_i @ T_flange_tag ).
    """
    if len(samples) < 4:
        raise ValueError(f'Need at least 4 samples for SE(3) hand-eye calibration, got {len(samples)}')

    T_ft_0 = np.asarray(T_flange_tag_init, dtype=np.float64).reshape(4, 4)
    # Initial guess for T_world_cam from sample-wise direct estimates averaged on SE(3)
    T_wc_cands = [s.T_world_flange @ T_ft_0 @ np.linalg.inv(s.T_cam_tag) for s in samples]
    t_init = np.median(np.array([T[:3, 3] for T in T_wc_cands]), axis=0)
    R_mean = Rotation.from_matrix(np.array([T[:3, :3] for T in T_wc_cands])).mean().as_matrix()
    T_wc_0 = np.eye(4, dtype=np.float64)
    T_wc_0[:3, :3] = R_mean
    T_wc_0[:3, 3] = t_init

    def _run_opt(active: Sequence[HandEyeSample], T_wc_base: np.ndarray, T_ft_base: np.ndarray,
                 loss: str, f_scale: float) -> tuple[np.ndarray, np.ndarray, list[tuple[float, float]]]:
        def residuals(x: np.ndarray) -> np.ndarray:
            T_wc = T_wc_base @ se3_exp(x[:6])
            T_ft = T_ft_base @ se3_exp(x[6:12]) if refine_flange_tag else T_ft_base
            res_list = []
            T_cw = np.linalg.inv(T_wc)
            for s in active:
                if s.corners_px is not None and s.K is not None and s.marker_size_m > 0:
                    # predicted tag pose in the camera from kinematics -> reproject the 4 corners (sigma 0.3 px)
                    T_ct = T_cw @ s.T_world_flange @ T_ft
                    rv, _ = cv2.Rodrigues(T_ct[:3, :3])
                    proj, _ = cv2.projectPoints(tag_object_points(s.marker_size_m), rv, T_ct[:3, 3], s.K,
                                                np.zeros(5) if s.D is None else s.D)
                    res_list.append((proj.reshape(4, 2) - np.asarray(s.corners_px, float)).ravel() / reproj_sigma_px)
                    continue
                T_pred = T_wc @ s.T_cam_tag
                T_kin = s.T_world_flange @ T_ft
                delta = np.linalg.inv(T_pred) @ T_kin
                e = se3_log(delta)
                # Whitened by the detection uncertainty (0.5 mm, 0.1 deg): residuals are in sigmas.
                w = math.sqrt(max(0.1, float(s.weight)))
                res_list.append(w * np.concatenate([e[:3] / meas_sigma_t_m, e[3:6] / meas_sigma_rot_rad]))
            if refine_flange_tag:
                # WEAK prior toward the CAD tag mount (12 mm, 3.4 deg): it only resolves directions the poses do not
                # excite. v6 fix: the v5 prior was ~40x stronger than the data and biased T_world_cam by ~5 mm.
                e_prior = se3_log(np.linalg.inv(T_ft_0) @ T_ft)
                res_list.append(np.concatenate([e_prior[:3] / prior_sigma_t_m, e_prior[3:6] / prior_sigma_rot_rad]))
            return np.concatenate(res_list)

        x0 = np.zeros(12 if refine_flange_tag else 6, dtype=np.float64)
        sol = least_squares(residuals, x0, loss=loss, f_scale=f_scale, max_nfev=600, x_scale='jac')
        T_wc_fit = project_se3(T_wc_base @ se3_exp(sol.x[:6]))
        T_ft_fit = project_se3(T_ft_base @ se3_exp(sol.x[6:12])) if refine_flange_tag else T_ft_base.copy()
        errs = []
        T_cw_fit = np.linalg.inv(T_wc_fit)
        for s in samples:
            if s.corners_px is not None and s.K is not None and s.marker_size_m > 0:
                # corner samples: reprojection RMS (px) and its LATERAL size at the tag (mm = px * z / f). The PnP
                # depth/rotation of a small tag is not a measurement we trust, so no deg residual is reported.
                T_ct = T_cw_fit @ s.T_world_flange @ T_ft_fit
                rv, _ = cv2.Rodrigues(T_ct[:3, :3])
                proj, _ = cv2.projectPoints(tag_object_points(s.marker_size_m), rv, T_ct[:3, 3], s.K,
                                            np.zeros(5) if s.D is None else s.D)
                px = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - np.asarray(s.corners_px, float)) ** 2, axis=1))))
                errs.append((px * float(T_ct[2, 3]) / float(s.K[0, 0]) * 1000.0, float('nan'), px))
            else:
                dt_m, dr_deg = se3_error(s.T_world_flange @ T_ft_fit, T_wc_fit @ s.T_cam_tag)
                errs.append((dt_m * 1000.0, dr_deg, float('nan')))
        return T_wc_fit, T_ft_fit, errs

    # Pass 1: robust Huber fit across all samples
    T_wc_1, T_ft_1, errs_1 = _run_opt(samples, T_wc_0, T_ft_0, loss='huber', f_scale=3.0)   # 3 sigma

    # Outlier rejection (adaptive MAD + hard physical cap)
    trans_mm = np.array([e[0] for e in errs_1])
    rot_deg = np.array([e[1] for e in errs_1])
    med_t = float(np.median(trans_mm))
    mad_t = 1.4826 * float(np.median(np.abs(trans_mm - med_t)))
    cap_t = max(outlier_thresh_mm, med_t + 3.5 * mad_t)

    inlier_idx = [i for i, (dt, dr, _px) in enumerate(errs_1)
                  if dt <= cap_t and (not math.isfinite(dr) or dr <= outlier_thresh_deg)]
    outlier_idx = [i for i in range(len(samples)) if i not in inlier_idx]
    if len(inlier_idx) < 4:
        # v6: never silently keep outliers. Report the failure; the caller must not activate this result.
        return {
            'T_world_cam': T_wc_1, 'T_flange_tag': T_ft_1, 'inlier_indices': inlier_idx,
            'outlier_indices': outlier_idx, 'per_sample_err_mm_deg_px': errs_1,
            'rms_mm': float('inf'), 'max_mm': float('inf'), 'rms_deg': float('inf'), 'max_deg': float('inf'),
            'failed': f'only {len(inlier_idx)} inliers of {len(samples)}',
        }

    # Pass 2: clean L2 refinement on inliers
    inliers = [samples[i] for i in inlier_idx]
    T_wc_final, T_ft_final, errs_final = _run_opt(inliers, T_wc_1, T_ft_1, loss='linear', f_scale=1.0)

    in_t = np.array([errs_final[i][0] for i in inlier_idx], dtype=np.float64)
    in_r = np.array([errs_final[i][1] for i in inlier_idx if math.isfinite(errs_final[i][1])], dtype=np.float64)
    in_px = np.array([errs_final[i][2] for i in inlier_idx if math.isfinite(errs_final[i][2])], dtype=np.float64)
    return {
        'T_world_cam': T_wc_final,
        'T_flange_tag': T_ft_final,
        'inlier_indices': inlier_idx,
        'outlier_indices': outlier_idx,
        'per_sample_err_mm_deg_px': errs_final,
        'rms_mm': float(np.sqrt(np.mean(in_t ** 2))),
        'max_mm': float(np.max(in_t)),
        'rms_deg': float(np.sqrt(np.mean(in_r ** 2))) if len(in_r) else 0.0,
        'max_deg': float(np.max(in_r)) if len(in_r) else 0.0,
        'rms_px': float(np.sqrt(np.mean(in_px ** 2))) if len(in_px) else None,
        'residual_model': 'corner_reprojection' if len(in_px) else 'se3_pose',
    }


def sample_error(s: HandEyeSample, T_wc: np.ndarray, T_ft: np.ndarray) -> tuple[float, float, float]:
    """(mm, deg, px) of one sample against a solution: corner samples -> (lateral mm, nan, reprojection px);
    pose samples -> (SE(3) mm, deg, nan)."""
    if s.corners_px is not None and s.K is not None and s.marker_size_m > 0:
        T_ct = np.linalg.inv(T_wc) @ s.T_world_flange @ T_ft
        rv, _ = cv2.Rodrigues(T_ct[:3, :3])
        proj, _ = cv2.projectPoints(tag_object_points(s.marker_size_m), rv, T_ct[:3, 3], s.K,
                                    np.zeros(5) if s.D is None else s.D)
        px = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - np.asarray(s.corners_px, float)) ** 2, axis=1))))
        return px * float(T_ct[2, 3]) / float(s.K[0, 0]) * 1000.0, float('nan'), px
    dt_m, dr = se3_error(s.T_world_flange @ T_ft, T_wc @ s.T_cam_tag)
    return dt_m * 1000.0, dr, float('nan')


def pose_diversity(samples: Sequence[HandEyeSample]) -> dict[str, float]:
    """Observability of a hand-eye sample set: largest pairwise flange rotation (deg), translation spread (mm) and
    the smallest singular value of the stacked rotation-axis matrix (near 0 = rotations about one axis only)."""
    Rs = [s.T_world_flange[:3, :3] for s in samples]
    ps = np.array([s.T_world_flange[:3, 3] for s in samples])
    max_rot = 0.0
    axes = []
    for i in range(len(Rs)):
        for j in range(i + 1, len(Rs)):
            rv = Rotation.from_matrix(Rs[i].T @ Rs[j]).as_rotvec()
            ang = float(np.linalg.norm(rv))
            max_rot = max(max_rot, math.degrees(ang))
            if ang > 1e-3:
                axes.append(rv / ang)
    sv_min = float(np.linalg.svd(np.array(axes), compute_uv=False)[-1]) if len(axes) >= 3 else 0.0
    spread = float(np.max(np.linalg.norm(ps - ps.mean(axis=0), axis=1)) * 1000.0) if len(ps) else 0.0
    return {'rot_spread_deg': max_rot, 'trans_spread_mm': spread, 'axis_sv_min': sv_min}


def solve_with_validation(
    samples: Sequence[HandEyeSample],
    T_flange_tag_init: np.ndarray = CAD_T_FLANGE_TAG,
    *,
    refine_flange_tag: bool = True,
) -> dict[str, Any]:
    """Robust solve + leave-one-out held-out residuals + observability metrics (no acceptance decision here;
    calib_store.validate() applies the thresholds)."""
    # Tag mounting orientation: test the 4 in-plane hypotheses, keep the one the data supports (lowest robust RMS)
    best = None
    for deg, T_init in tag_mount_hypotheses(T_flange_tag_init):
        r = solve_hand_eye_se3(samples, T_init, refine_flange_tag=refine_flange_tag)
        # the refined mount may converge to the truth from a wrong start; the right hypothesis is the one it barely
        # had to move from (rms ties are broken by the rotation the refinement needed)
        moved_deg = se3_error(T_init, r['T_flange_tag'])[1] if 'failed' not in r else 1e9
        fit = r['rms_mm'] if math.isfinite(r['rms_mm']) else 1e9
        # A hypothesis whose refinement turned > 45 deg away from its own start converged onto a NEIGHBOURING
        # hypothesis: it is not the mount the data supports, even when it kept one more inlier (audit E8: with the
        # correct start dropping one good sample, the 90-deg start won on inlier count and tag_mount_deg was wrong).
        # Then a plausible fit (<= 1.5 mm, the calib_store limit) before inlier count: a wrong start can keep every
        # sample 'inlier' at metres of RMS because the MAD cap scales with its own residuals.
        key = (moved_deg > 45.0, fit > 1.5, -len(r.get('inlier_indices', [])), round(fit, 1), moved_deg)
        if best is None or key < best[0]:
            best = (key, deg, T_init, r)
    (_, _, _, _, moved), mount_deg, T_flange_tag_init, res = best
    res['tag_mount_deg'] = mount_deg
    res['tag_mount_refine_deg'] = moved
    inl = list(res.get('inlier_indices', []))
    held = []
    if 'failed' not in res and len(inl) >= 5:
        for k in inl:
            sub = [samples[i] for i in inl if i != k]
            r = solve_hand_eye_se3(sub, T_flange_tag_init, refine_flange_tag=refine_flange_tag)
            if 'failed' in r:
                continue
            held.append(sample_error(samples[k], r['T_world_cam'], r['T_flange_tag']))
    res['heldout_err_mm_deg_px'] = held
    res['heldout_rms_mm'] = float(np.sqrt(np.mean([h[0] ** 2 for h in held]))) if held else float('inf')
    res['heldout_max_mm'] = float(max(h[0] for h in held)) if held else float('inf')
    hr = [h[1] for h in held if math.isfinite(h[1])]
    res['heldout_rms_deg'] = float(np.sqrt(np.mean(np.square(hr)))) if hr else None
    res.update(pose_diversity([samples[i] for i in inl] if inl else samples))
    return res


def chain_world_to_table(
    T_world_cam3_opt: np.ndarray,
    board_tf_data: dict[str, Any],
    *,
    role: str = 'third',
    z_floor_expected_m: float = -0.008,
) -> dict[str, Any]:
    """Chain T_world_cam3_opt with Stage A T_jenga_table_from_cam3_opt -> T_world_jenga_table."""
    diag = board_tf_data.get('diagnostics', {}).get(role, {})
    T_table_opt = diag.get('board_from_optical')
    if T_table_opt is None:
        raise KeyError(f'board_tf_data missing diagnostics[{role!r}].board_from_optical')
    T_table_opt = np.asarray(T_table_opt, dtype=np.float64).reshape(4, 4)

    # T_world_table = T_world_cam3 @ T_cam3_table = T_world_cam3 @ inv(T_table_cam3)
    T_wt = project_se3(np.asarray(T_world_cam3_opt, dtype=np.float64) @ np.linalg.inv(T_table_opt))
    q = Rotation.from_matrix(T_wt[:3, :3]).as_quat()  # x, y, z, w
    if q[3] < 0:
        q = -q
    yaw_deg = float(math.degrees(math.atan2(T_wt[1, 0], T_wt[0, 0])))
    z_res_mm = float((T_wt[2, 3] - z_floor_expected_m) * 1000.0)
    return {
        'T_world_table': T_wt,
        'parent': 'world',
        'child': 'jenga_table',
        'translation': [float(v) for v in T_wt[:3, 3]],
        'rotation_xyzw': [float(v) for v in q],
        'yaw_deg': yaw_deg,
        'z_floor_residual_mm': z_res_mm,
    }


def solve_wrist_hand_eye(
    poses_q: Sequence[Sequence[float]],
    T_table_wrist_links: Sequence[np.ndarray],
    T_world_table: np.ndarray,
) -> dict[str, Any]:
    """Calibrate T_flange_wrist_link across multi-pose wrist checkerboard captures + encoders."""
    if len(poses_q) != len(T_table_wrist_links) or not poses_q:
        raise ValueError('poses_q and T_table_wrist_links must be non-empty and equal length')
    T_wt = np.asarray(T_world_table, dtype=np.float64).reshape(4, 4)
    cands = []
    for q, T_tw in zip(poses_q, T_table_wrist_links):
        T_wf = fk_flange_exact(q)
        cands.append(project_se3(np.linalg.inv(T_wf) @ T_wt @ np.asarray(T_tw, dtype=np.float64)))

    if len(cands) == 1:
        return {'T_flange_wrist_link': cands[0], 'rms_mm': 0.0, 'rms_deg': 0.0, 'inliers': 1}

    # Geometric median init + outlier rejection (> 2.5 mm or > 1.0 deg)
    ts = np.array([T[:3, 3] for T in cands])
    t_med = np.median(ts, axis=0)
    R_mean = Rotation.from_matrix(np.array([T[:3, :3] for T in cands])).mean().as_matrix()
    T_ref = np.eye(4, dtype=np.float64)
    T_ref[:3, :3], T_ref[:3, 3] = R_mean, t_med

    inliers = []
    for T in cands:
        dt, dr = se3_error(T, T_ref)
        if dt * 1000.0 <= 3.0 and dr <= 1.2:
            inliers.append(T)
    if not inliers:
        inliers = cands

    t_fin = np.mean([T[:3, 3] for T in inliers], axis=0)
    R_fin = Rotation.from_matrix(np.array([T[:3, :3] for T in inliers])).mean().as_matrix()
    T_fin = np.eye(4, dtype=np.float64)
    T_fin[:3, :3], T_fin[:3, 3] = R_fin, t_fin

    errs = [se3_error(T, T_fin) for T in inliers]
    return {
        'T_flange_wrist_link': T_fin,
        'rms_mm': float(np.sqrt(np.mean([(e[0] * 1000.0) ** 2 for e in errs]))),
        'rms_deg': float(np.sqrt(np.mean([e[1] ** 2 for e in errs]))),
        'inliers': len(inliers),
        'total': len(cands),
    }


def compute_live_drift_residual(
    T_world_cam: np.ndarray,
    T_flange_tag: np.ndarray,
    q_now: Sequence[float],
    T_cam_tag_obs: np.ndarray,
    *,
    corners_px: np.ndarray | None = None,
    K: np.ndarray | None = None,
    D: np.ndarray | None = None,
    marker_size_m: float = 0.0,
) -> tuple[float, float]:
    """Encoder+hand-eye predicted tag vs live observation. With corners: (lateral mm at the tag, nan) from the
    reprojection error, which is what the camera actually measures; otherwise (SE(3) mm, deg) against PnP."""
    if corners_px is not None and K is not None and marker_size_m > 0:
        s = HandEyeSample(q=np.asarray(q_now, float), T_world_flange=fk_flange_exact(q_now), T_cam_tag=np.eye(4),
                          corners_px=np.asarray(corners_px, float), K=np.asarray(K, float), D=D, marker_size_m=marker_size_m)
        mm, _, _px = sample_error(s, np.asarray(T_world_cam, float), np.asarray(T_flange_tag, float))
        return mm, float('nan')
    T_pred_world_tag = fk_flange_exact(q_now) @ np.asarray(T_flange_tag, dtype=np.float64)
    T_obs_world_tag = np.asarray(T_world_cam, dtype=np.float64) @ np.asarray(T_cam_tag_obs, dtype=np.float64)
    dt_m, dr_deg = se3_error(T_pred_world_tag, T_obs_world_tag)
    return dt_m * 1000.0, dr_deg

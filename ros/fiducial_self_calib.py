#!/usr/bin/env python3
"""3-camera + gripper-fiducial + encoder self-calibration node (Stage B), v6.

  python3 fiducial_self_calib.py                         passive (default): capture stable jogged poses, solve, report
  python3 fiducial_self_calib.py --auto-calibrate --yes  active: request the 8 gate poses (motion_gate.CALIB_POSES_RAD)

Equation for every paired sample i (T_A_B maps frame B into A):
    T_world_flange(q_i) * T_flange_tag  =  T_world_cam3 * T_cam3_tag_i
solved jointly for T_world_cam3 and a CAD-regularised T_flange_tag (self_calib_core.solve_with_validation), then
chained with Stage A (current_board_tf.json, board_from_optical for `third`):
    T_world_table = T_world_cam3 * inv(T_table_cam3)

Motion: this node has NO MoveIt / controller client. Active calibration publishes `calib_pose` requests on
/twin/motion_request (motion_gate.CALIB_POSE_SET_ID, pose_index) and waits for /twin/motion_result; etee_hold.py
executes only if it was started with --allow-active-calibration, the request is fresh and approved, the arm is idle
and the operator is not pushing. Any rejection aborts the sequence; the arm is then asked to go home.

Output: every solve writes wp3_table_tf.candidate.yaml. It becomes the ACTIVE wp3_table_tf.yaml (new calibration
epoch, previous one archived for rollback) only when calib_store.validate() passes: >= 5 inliers, fit RMS <= 1.5 mm
/ 0.5 deg, leave-one-out held-out RMS <= 2.5 mm, rotation spread >= 15 deg, |z floor residual| <= 4 mm.
Drift monitoring publishes discrepancies on /twin/calibration_status and NEVER rewrites the active file.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_BOARD_TF = os.environ.get('WP3_BOARD_TF', str(HERE / 'current_board_tf.json'))


def build_candidate(fit: dict, res: dict, *, samples_total: int, tag: dict, board_thickness_m: float) -> dict:
    """Candidate calibration dict (calib_store schema) from a table chain + validated solve."""
    return {
        'parent': 'world', 'child': 'jenga_table', 'method': 'fiducial_hand_eye',
        'translation': [round(float(v), 6) for v in fit['translation']],
        'rotation_xyzw': [round(float(v), 8) for v in fit['rotation_xyzw']],
        'yaw_deg': round(float(fit['yaw_deg']), 4),
        'board_thickness_m': float(board_thickness_m),
        'T_world_cam3': [[round(float(v), 7) for v in row] for row in np.asarray(res['T_world_cam'])],
        'T_flange_tag': [[round(float(v), 7) for v in row] for row in np.asarray(res['T_flange_tag'])],
        'tag': tag,
        'quality': {
            'samples_total': int(samples_total),
            'samples_inlier': len(res.get('inlier_indices', [])),
            'outlier_indices': [int(i) for i in res.get('outlier_indices', [])],
            'fit_rms_mm': round(float(res['rms_mm']), 3), 'fit_max_mm': round(float(res['max_mm']), 3),
            'fit_rms_deg': round(float(res['rms_deg']), 3),
            'fit_rms_px': None if res.get('rms_px') is None else round(float(res['rms_px']), 3),
            'residual_model': res.get('residual_model', 'se3_pose'),
            'tag_mount_deg': res.get('tag_mount_deg', 0),
            'heldout_rms_mm': round(float(res.get('heldout_rms_mm', float('inf'))), 3),
            'heldout_max_mm': round(float(res.get('heldout_max_mm', float('inf'))), 3),
            'rot_spread_deg': round(float(res.get('rot_spread_deg', 0.0)), 2),
            'trans_spread_mm': round(float(res.get('trans_spread_mm', 0.0)), 1),
            'axis_sv_min': round(float(res.get('axis_sv_min', 0.0)), 3),
            'z_floor_residual_mm': round(float(fit['z_floor_residual_mm']), 2),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tag-size-mm', type=float, default=44.0, help='printed black-square edge length (mm); MEASURE it')
    ap.add_argument('--dict', default='AUTO', help='cv2.aruco dictionary name, or AUTO (discovery sweep)')
    ap.add_argument('--tag-id', type=int, default=None, help='marker ID to accept (default: lock the first stable one)')
    ap.add_argument('--min-sharpness', type=float, default=40.0)
    ap.add_argument('--board-tf', default=DEFAULT_BOARD_TF, help='Stage A current_board_tf.json')
    ap.add_argument('--board-thickness-mm', type=float, default=0.0,
                    help='SIGNED measured backing-board thickness: board surface height above the bare table (mm)')
    ap.add_argument('--out', '--out-yaml', dest='out_yaml', default=str(HERE / 'wp3_table_tf.yaml'),
                    help='ACTIVE yaml path; the candidate is written next to it')
    ap.add_argument('--passive', action='store_true', default=True)
    ap.add_argument('--no-passive', dest='passive', action='store_false')
    ap.add_argument('--auto-solve-samples', type=int, default=6)
    ap.add_argument('--auto-calibrate', action='store_true', help='request the gate pose set through the twin gate')
    ap.add_argument('--use-tripod', action='store_true', help='also subscribe to /perception/tripod (off by default)')
    ap.add_argument('--yes', action='store_true', help='operator already confirmed active calibration (twin.sh prompt)')
    ap.add_argument('--no-activate', action='store_true', help='write the candidate only, never activate')
    args = ap.parse_args()

    import calib_store
    import motion_gate as mg
    from self_calib_core import CALIB_POSES_RAD

    if tuple(map(tuple, CALIB_POSES_RAD)) != tuple(map(tuple, mg.CALIB_POSES_RAD)):
        print('REFUSED: self_calib_core and motion_gate pose tables differ (unreviewed poses).')
        return 2
    if args.auto_calibrate and not args.yes:
        if input(f'Active calibration moves the arm through {len(mg.CALIB_POSES_RAD)} poses ({mg.CALIB_POSE_SET_ID}, '
                 f'{mg.CALIB_POSE_SET_STATUS}) via the twin gate. Type YES: ').strip() != 'YES':
            print('Cancelled.')
            return 1

    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from std_msgs.msg import String

    import build_scene as bs
    from gate_client import GateClient
    from self_calib_core import (
        CAD_T_FLANGE_TAG, AutoFiducialDetector, EncoderStabilityGate, HandEyeSample, chain_world_to_table,
        compute_live_drift_residual, fk_flange_exact, solve_with_validation,
    )

    class FiducialSelfCalibNode(Node):
        def __init__(self) -> None:
            super().__init__('fiducial_self_calib')
            self.bridge = CvBridge()
            self.detector = AutoFiducialDetector(marker_size_m=args.tag_size_mm * 0.001, preferred_dict=args.dict,
                                                 target_id=args.tag_id, min_sharpness=args.min_sharpness)
            self.encoders = EncoderStabilityGate()
            self.samples: list = []
            self.rejects: dict[str, int] = {}
            self.T_world_cam3 = None
            self.T_flange_tag = CAD_T_FLANGE_TAG.copy()
            self.last_solve = None
            self.last_table_fit = None
            self.last_activation = ''
            self.last_drift = None
            self.last_det = None
            self.active_epoch = calib_store.active_epoch(Path(args.out_yaml).parent)
            self.auto_running = False
            self.auto_log: list[str] = []
            self._latest_rgb, self._latest_dep, self._cinfo = {}, {}, {}
            self._last_det_ts: dict[str, float] = {}
            self._last_sweep_wall = 0.0
            self._has_fast_js = False
            self.create_subscription(JointState, '/xarm/joint_states', self._on_fast_js, 50)
            self.create_subscription(JointState, '/joint_states', self._on_js, 20)
            roles = ('third', 'tripod') if args.use_tripod else ('third',)
            for role in roles:
                ns = f'/perception/{role}'
                self.create_subscription(Image, f'{ns}/color/image_raw', lambda m, r=role: self._on_img(r, 'rgb', m), qos_profile_sensor_data)
                self.create_subscription(Image, f'{ns}/aligned_depth_to_color/image_raw', lambda m, r=role: self._on_img(r, 'dep', m), qos_profile_sensor_data)
                self.create_subscription(CameraInfo, f'{ns}/color/camera_info', lambda m, r=role: self._on_cinfo(r, m), qos_profile_sensor_data)
            self.create_subscription(String, '/twin/calib_cmd', self._on_cmd, 10)
            self.status_pub = self.create_publisher(String, '/twin/calibration_status', 10)
            self.gate = GateClient(self)
            self.create_timer(0.15, self._passive_tick)
            self.create_timer(0.5, self._publish_status)
            self.get_logger().info(f'fiducial_self_calib ready (tag {args.tag_size_mm:.1f} mm, dict={args.dict}, '
                                   f'passive={args.passive}, pose set {mg.CALIB_POSE_SET_ID})')

        # ---- inputs
        def _on_fast_js(self, msg):
            self._has_fast_js = True
            self._push_js(msg)

        def _on_js(self, msg):
            if not self._has_fast_js:
                self._push_js(msg)

        def _push_js(self, msg):
            pos = dict(zip(msg.name, msg.position))
            names = [f'joint{i}' for i in range(1, 7)]
            if all(n in pos for n in names):
                t_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if t_s > 0.0:                                   # unstamped states cannot be paired with images
                    self.encoders.push(t_s, [pos[n] for n in names])

        def _on_cinfo(self, role, msg):
            K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
            D = np.asarray(msg.d, dtype=np.float64).ravel()
            self._cinfo[role] = (K, D, msg.header.frame_id or f'{role}_color_optical_frame')

        def _on_img(self, role, kind, msg):
            t_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t_s <= 0.0:
                return
            # Store raw ROS Image message and decode lazily inside _detect_latest (avoids 15 Hz cv_bridge work when idle)
            (self._latest_rgb if kind == 'rgb' else self._latest_dep)[role] = (t_s, msg)

        def _reject(self, why):
            key = why.split('(')[0]
            self.rejects[key] = self.rejects.get(key, 0) + 1
            return False, why

        def _detect_latest(self, role='third'):
            if role not in self._latest_rgb or role not in self._cinfo:
                return None, None
            t_s, rgb_msg = self._latest_rgb[role]
            if self._last_det_ts.get(role) == t_s and self.last_det is not None:
                return t_s, self.last_det
            now_w = time.monotonic()
            if self.detector.locked_dict is None and (now_w - self._last_sweep_wall) < 1.0:
                return t_s, None
            if self.detector.locked_dict is None:
                self._last_sweep_wall = now_w
            bgr = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            dep = None
            dep_entry = self._latest_dep.get(role)
            if dep_entry is not None and abs(dep_entry[0] - t_s) <= 0.034:
                dep = self.bridge.imgmsg_to_cv2(dep_entry[1], desired_encoding='passthrough')
            K, D, _ = self._cinfo[role]
            det = self.detector.detect(bgr, K, D, dep, is_rgb=False)
            self._last_det_ts[role] = t_s
            return t_s, det

        def _is_novel_pose(self, q):
            T_new = fk_flange_exact(q)
            for s in self.samples:
                dt = float(np.linalg.norm(T_new[:3, 3] - s.T_world_flange[:3, 3]))
                R = T_new[:3, :3].T @ s.T_world_flange[:3, :3]
                dr = math.degrees(math.acos(float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))))
                if dt < 0.018 and dr < 5.0:
                    return False
            return True

        def capture_sample(self, force=False):
            t_s, det = self._detect_latest('third')
            if det is None:
                return self._reject('no_tag_visible_in_third')
            self.last_det = det
            if det.rejected_reason:
                return self._reject(det.rejected_reason)
            ok, q, reason = self.encoders.query_stable_q(t_s)
            if not ok or q is None:
                return self._reject(reason)
            if not force and not self._is_novel_pose(q):
                return False, 'pose_too_close_to_existing_sample'
            K, D, _ = self._cinfo['third']
            self.samples.append(HandEyeSample(q=q, T_world_flange=fk_flange_exact(q), T_cam_tag=det.T_cam_tag,
                                              camera_role='third', weight=1.0 / max(0.3, det.reproj_rms_px),
                                              stamp_s=t_s, reproj_rms_px=det.reproj_rms_px,
                                              corners_px=np.asarray(det.corners_px, float), K=K, D=D,
                                              marker_size_m=args.tag_size_mm * 0.001))
            self.get_logger().info(f'sample #{len(self.samples)} ({det.dictionary} id={det.marker_id}, '
                                   f'reproj={det.reproj_rms_px:.2f}px, blur={det.blur_score:.0f})')
            return True, f'captured_{len(self.samples)}'

        def solve(self, activate=True):
            if len(self.samples) < 5:
                return False, f'need_5_samples_have_{len(self.samples)}'
            res = solve_with_validation(self.samples, CAD_T_FLANGE_TAG, refine_flange_tag=True)
            self.last_solve = res
            if 'failed' in res:
                return False, res['failed']
            self.T_world_cam3, self.T_flange_tag = res['T_world_cam'], res['T_flange_tag']
            if not os.path.isfile(args.board_tf):
                return True, f'solved T_world_cam3 only (rms {res["rms_mm"]:.2f} mm); no Stage A board file'
            board = json.loads(Path(args.board_tf).read_text(encoding='utf-8'))
            # Datum: register_board.py (V4) writes board_thickness_m when it already moved jenga_table z=0 down to
            # the bare table; then the expected table height is Z_FLOOR. Older Stage A files keep z=0 on the board
            # surface, so the measured (signed) board thickness is added here.
            z_board = 0.0 if 'board_thickness_m' in board else args.board_thickness_mm * 0.001
            fit = chain_world_to_table(self.T_world_cam3, board, role='third', z_floor_expected_m=bs.Z_FLOOR + z_board)
            self.last_table_fit = fit
            det = self.last_det
            cand = build_candidate(fit, res, samples_total=len(self.samples), board_thickness_m=args.board_thickness_mm * 0.001,
                                   tag={'dictionary': self.detector.locked_dict, 'id': self.detector.locked_id,
                                        'edge_mm': args.tag_size_mm, 'last_reproj_px': None if det is None else round(det.reproj_rms_px, 3)})
            base = Path(args.out_yaml).parent
            calib_store.write_candidate(cand, base)
            if not activate or args.no_activate:
                self.last_activation = 'candidate only'
                return True, 'candidate written'
            ok, msg, ep = calib_store.activate(base)
            self.last_activation = msg
            if ok:
                self.active_epoch = ep
            self.get_logger().info(f'calibration candidate: {"ACTIVATED" if ok else "NOT activated"}: {msg}')
            return ok, msg

        def _passive_tick(self):
            t_s, det = self._detect_latest('third')
            if det is not None:
                self.last_det = det
            if self.T_world_cam3 is not None and det is not None and not det.rejected_reason:
                ok, q, _ = self.encoders.query_stable_q(t_s)
                if ok and q is not None and 'third' in self._cinfo:   # only at a paired, stable instant
                    K, D, _ = self._cinfo['third']
                    self.last_drift = compute_live_drift_residual(
                        self.T_world_cam3, self.T_flange_tag, q, det.T_cam_tag, corners_px=det.corners_px,
                        K=K, D=D, marker_size_m=args.tag_size_mm * 0.001)
            if args.passive and not self.auto_running and det is not None and not det.rejected_reason:
                ok, _ = self.capture_sample(force=False)
                if ok and len(self.samples) >= args.auto_solve_samples and self.T_world_cam3 is None:
                    self.solve(activate=True)

        def _on_cmd(self, msg):
            try:
                d = json.loads(msg.data)
            except Exception:
                return
            cmd = str(d.get('cmd', '')).lower()
            if cmd == 'capture':
                self.capture_sample(force=True)
            elif cmd == 'solve':
                self.solve(activate=bool(d.get('activate', True)))
            elif cmd == 'reset':
                self.samples.clear()
                self.T_world_cam3 = self.last_solve = self.last_drift = None
                self.detector.reset_lock()
            elif cmd == 'auto_calibrate':
                # the GUI's YES is operator confirmation in software; the gate still decides every pose
                if str(d.get('yes_token', '')).strip() == 'YES' and not self.auto_running:
                    threading.Thread(target=self.run_auto_calibrate, args=('YES',), daemon=True).start()

        def _gate(self, kind, **extra):
            return self.gate.request(kind, 'calibration', approval=self._approval, timeout_s=120.0, **extra)

        def run_auto_calibrate(self, approval='YES'):
            self.auto_running, self._approval, self.auto_log = True, approval, []
            try:
                t_end = time.monotonic() + 90.0
                while not self.gate.authority_present() and time.monotonic() < t_end:
                    time.sleep(0.5)
                if not self.gate.authority_present():
                    self.auto_log.append('no motion authority (etee_hold.py) running: nothing moved')
                    return
                self.samples.clear()
                for idx in range(len(mg.CALIB_POSES_RAD)):
                    r = self._gate('calib_pose', pose_set_id=mg.CALIB_POSE_SET_ID, pose_index=idx)
                    self.auto_log.append(f'pose {idx}: {r.get("status")} {r.get("reason", "")}')
                    self.get_logger().info(self.auto_log[-1])
                    if r.get('status') not in ('completed', 'succeeded'):
                        self.get_logger().error('active calibration aborted (gate did not complete the pose)')
                        break
                    t_end = time.monotonic() + 3.0
                    while time.monotonic() < t_end:               # settle, then pair a stable frame + encoders
                        time.sleep(0.2)
                        ok, why = self.capture_sample(force=True)
                        if ok:
                            break
                    self.auto_log.append(f'capture {idx}: {"ok" if ok else why}')
                r = self.gate.request('go_home', 'calibration', approval=approval, timeout_s=120.0)
                self.auto_log.append(f'home: {r.get("status")} {r.get("reason", "")}')
                if len(self.samples) >= 5:
                    ok, msg = self.solve(activate=True)
                    self.auto_log.append(f'solve: {msg}')
            finally:
                self.auto_running = False

        def _publish_status(self):
            det, s = self.last_det, self.last_solve or {}
            payload = {
                'schema': 'twin_calibration_status_v1',
                'samples': len(self.samples), 'rejects': self.rejects, 'auto_running': self.auto_running,
                'auto_log': self.auto_log[-10:], 'active_epoch': self.active_epoch,
                'solved': self.T_world_cam3 is not None, 'activation': self.last_activation,
                'locked_dict': self.detector.locked_dict, 'locked_id': self.detector.locked_id,
                'last_reproj_px': round(det.reproj_rms_px, 3) if det else None,
                'last_rejected': det.rejected_reason if det else None,
                'fit_rms_mm': None if not s or 'failed' in s else round(s['rms_mm'], 3),
                'fit_rms_deg': None if not s or 'failed' in s else round(s['rms_deg'], 3),
                'heldout_rms_mm': None if not s or 'failed' in s else round(s.get('heldout_rms_mm', float('nan')), 3),
                'rot_spread_deg': None if not s else round(s.get('rot_spread_deg', 0.0), 1),
                'outliers': s.get('outlier_indices', []) if s else [],
                'z_floor_residual_mm': round(self.last_table_fit['z_floor_residual_mm'], 2) if self.last_table_fit else None,
                'drift_mm': round(self.last_drift[0], 2) if self.last_drift else None,
                'drift_deg': round(self.last_drift[1], 2) if self.last_drift else None,
                'drift_note': 'report only; the active transform is never rewritten by drift monitoring',
                'T_world_cam3': self.T_world_cam3.tolist() if self.T_world_cam3 is not None else None,
            }
            clean = {k: (None if isinstance(v, float) and not math.isfinite(v) else v) for k, v in payload.items()}
            self.status_pub.publish(String(data=json.dumps(clean, default=str)))

    rclpy.init()
    node = FiducialSelfCalibNode()
    if args.auto_calibrate:
        threading.Thread(target=node.run_auto_calibrate, args=('YES',), daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Camera positions for the twin, with the WRIST camera hung on the arm (v8.3 port of the v5 node).

Replaces WP3's publish_board_tf.py in twin.sh --live. WP3's Stage A (register_board.py) measures every camera
against the checkerboard with the arm at Home and stores jenga_table -> <cam>_link in current_board_tf.json.
publish_board_tf.py publishes all three as FIXED points on the board. That is right for the tripod and third
cameras, but the wrist camera rides on the arm: once the arm leaves Home, everything the wrist camera sees lands in
the wrong place (and goes into MoveIt's collision scene).

This node:
  1. publishes tripod_link and third_link exactly like publish_board_tf.py (jenga_table -> <cam>_link, /tf_static);
  2. reads world -> jenga_table from TF (whatever wp3_table_tf.py broadcasts: validated epoch or --manual-table);
  3. computes where the wrist camera sits on the arm, from forward kinematics at the Home pose the board fit was
     taken at:   link_eef -> wrist_link = FK(HOME_Q)^-1 * (world -> jenga_table) * (jenga_table -> wrist_link)
     and publishes wrist_link under link_eef. WP3 V4 looks the wrist up at each image stamp when /joint_states is
     live, so the wrist camera then follows the arm in every pose. Unlike v5, the arm does NOT need to be at Home:
     xarm_kin's DH model matches the URDF's link_base -> link_eef (checked on the lab arm, < 0.1 mm / 0.01 deg).
  4. if world -> jenga_table changes (new validated calibration epoch), recomputes the mount and re-publishes it.

The wrist camera is never put on the board (unless --fixed-wrist): until the table frame is known it simply has no
position, and WP3 skips the wrist view meanwhile. A mount that would put the camera more than MAX_MOUNT from
link_eef is refused (wrong calibration files?) and the wrist stays unpublished.

  python3 wrist_mount_tf.py <wp3_board_dir>/current_board_tf.json [--fixed-wrist] [--follow ~/twin_calibration/last_camera_cal.txt]
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

import xarm_kin

try:
    from build_scene import HOME_Q
except Exception:                                                  # noqa: BLE001
    HOME_Q = [-0.0086, -0.9809, -0.9284, 0.0141, 1.9111, -0.0140]

EEF = 'link_eef'
WORLD = 'world'
TABLE = 'jenga_table'
RECORD = os.path.expanduser('~/twin_calibration/wrist_mount_v8.json')
MAX_MOUNT = 0.30         # m: a camera further than this from the end link is not believed
TABLE_CHANGE_MM = 1.0    # world -> jenga_table moved more than this (or TABLE_CHANGE_DEG) -> recompute the mount
TABLE_CHANGE_DEG = 0.1


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = 0.5 / math.sqrt(t + 1.0)
        return ((R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if i == 0:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if i == 1:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def to_T(t, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(q)
    T[:3, 3] = t
    return T


def load_fit(path):
    """Same checks as WP3's publish_board_tf.py: a passed fit with finite 4 x 4 jenga_table -> <cam>_link transforms."""
    with open(path, encoding='utf-8') as f:
        fit = json.load(f)
    return fit_transforms(fit, path)


def fit_transforms(fit, path):
    if not isinstance(fit, dict) or fit.get('passed_stationary_smoke_gate') is not True or fit.get('parent') != TABLE:
        raise ValueError(f'{path}: not a passed board fit with parent {TABLE}')
    transforms = fit.get('transforms')
    if not isinstance(transforms, dict) or not transforms:
        raise ValueError(f'{path}: no camera transforms')
    out = {}
    for link, m in transforms.items():
        T = np.asarray(m, dtype=float)
        if T.shape != (4, 4) or not np.all(np.isfinite(T)):
            raise ValueError(f'{link}: expected a finite 4 x 4 transform')
        out[link] = T
    return out


def fk_eef(q):
    """world -> link_eef for joint angles q (world == link_base on this cell)."""
    p, R = xarm_kin.fk_tcp(q, 0.0)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T



def cal_pose(path):
    """Read Step A recorded arm joint angles from current_board_tf.json, falling back to HOME_Q."""
    try:
        with open(path, encoding='utf-8') as f:
            d = json.load(f)
        jp = d.get('joint_positions')
        if isinstance(jp, (list, tuple)) and len(jp) >= 6:
            return np.array([float(v) for v in jp[:6]], dtype=float), True
    except Exception:
        pass
    return np.array(HOME_Q, dtype=float), False


def mount_from_home(T_world_eef_home, T_world_table, T_table_wrist):
    """link_eef -> wrist_link from the end link at Home and the board calibration (pure maths, tested offline)."""
    return np.linalg.inv(T_world_eef_home) @ T_world_table @ T_table_wrist


def transform_delta(A, B):
    """(translation mm, rotation deg) between two 4 x 4 transforms."""
    dt = float(np.linalg.norm(A[:3, 3] - B[:3, 3])) * 1000.0
    c = (np.trace(A[:3, :3].T @ B[:3, :3]) - 1.0) / 2.0
    return dt, math.degrees(math.acos(max(-1.0, min(1.0, c))))


def check_mount(M):
    """(ok, reason): refuse mounts that cannot be a camera on this wrist."""
    d = float(np.linalg.norm(M[:3, 3]))
    if not np.all(np.isfinite(M)):
        return False, 'non-finite mount'
    if d > MAX_MOUNT:
        return False, f'wrist camera would be {d * 100:.0f} cm from {EEF} (> {MAX_MOUNT * 100:.0f} cm): calibration files do not match this arm?'
    return True, ''


def followed_fit(follow_file):
    """current_board_tf.json of the Step A folder named in follow_file (last_camera_cal.txt), or None."""
    try:
        d = open(follow_file, encoding='utf-8').read().strip()
    except OSError:
        return None
    p = os.path.join(d, 'current_board_tf.json') if d else ''
    return p if p and os.path.isfile(p) else None


def _mtime(path):
    try:
        return os.path.getmtime(path)
    except OSError:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('fit', help='current_board_tf.json from the camera calibration (WP3 Stage A)')
    ap.add_argument('--wrist-link', default='wrist_link')
    ap.add_argument('--fixed-wrist', action='store_true', help='keep the wrist camera fixed on the board (old way)')
    ap.add_argument('--follow', default=None, metavar='LAST_CAL_TXT',
                    help='reload the camera fit when this file (~/twin_calibration/last_camera_cal.txt) names a new '
                         'Step A folder, e.g. after the GUI Recalibrate button')
    args = ap.parse_args()
    try:
        links = load_fit(args.fit)
    except (OSError, ValueError, TypeError) as e:
        sys.exit(f'wrist_mount_tf: {e}')

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

    def edge(parent, child, T, stamp):
        m = TransformStamped()
        m.header.frame_id, m.child_frame_id, m.header.stamp = parent, child, stamp
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, T[:3, 3])
        (m.transform.rotation.x, m.transform.rotation.y,
         m.transform.rotation.z, m.transform.rotation.w) = map(float, R_to_quat(T[:3, :3]))
        return m

    rclpy.init()
    node = rclpy.create_node('twin_camera_positions')
    log = node.get_logger()
    br = StaticTransformBroadcaster(node)
    tf = Buffer()
    TransformListener(tf, node)
    on_arm = args.wrist_link in links and not args.fixed_wrist

    def publish(mount):
        now = node.get_clock().now().to_msg()
        edges = [edge(TABLE, link, T, now) for link, T in links.items() if link != args.wrist_link or not on_arm]
        if on_arm and mount is not None:
            edges.append(edge(EEF, args.wrist_link, mount, now))
        br.sendTransform(edges)

    publish(None)
    log.info(f'camera positions from {args.fit}: ' + ', '.join(
        f'{l} ({"on the arm, once the table frame is known" if (l == args.wrist_link and on_arm) else TABLE})'
        for l in links))
    T_home = fk_eef(cal_pose(board_tf)[0])
    T_world_table, mount, waited_logged, next_check = None, None, False, 0.0
    fit_path = os.path.abspath(args.fit)
    follow_mtime = _mtime(args.follow) if args.follow else None
    if args.follow:
        log.info(f'following {args.follow}: a new camera calibration is picked up without a restart')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() < next_check:
                continue
            next_check = time.monotonic() + 1.0
            if args.follow and _mtime(args.follow) != follow_mtime:
                follow_mtime = _mtime(args.follow)
                new = followed_fit(args.follow)
                if new and os.path.abspath(new) != fit_path:
                    try:
                        new_links = load_fit(new)
                    except (OSError, ValueError, TypeError) as e:
                        log.error(f'new camera calibration {new} rejected ({e}); keeping {fit_path}')
                    else:
                        links, fit_path = new_links, os.path.abspath(new)
                        on_arm = args.wrist_link in links and not args.fixed_wrist
                        T_world_table = None                     # forces the wrist mount to be recomputed below
                        log.warning(f'camera calibration changed: now {fit_path}')
                        if not on_arm:
                            publish(None)
            if not on_arm:
                continue
            try:
                t = tf.lookup_transform(WORLD, TABLE, Time())
            except Exception:                                      # noqa: BLE001
                if not waited_logged:
                    log.info(f'wrist camera: waiting for {WORLD} -> {TABLE} (wp3_table_tf.py)')
                    waited_logged = True
                continue
            tr, ro = t.transform.translation, t.transform.rotation
            T_new = to_T((tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w))
            if T_world_table is not None:
                dmm, ddeg = transform_delta(T_world_table, T_new)
                if dmm <= TABLE_CHANGE_MM and ddeg <= TABLE_CHANGE_DEG:
                    continue
                log.warning(f'{WORLD} -> {TABLE} changed {dmm:.1f} mm / {ddeg:.2f} deg: recomputing the wrist mount')
            T_world_table = T_new
            m = mount_from_home(T_home, T_world_table, links[args.wrist_link])
            ok, why = check_mount(m)
            if not ok:
                log.error(f'{why} Wrist camera left unpublished (tripod/third unaffected).')
                continue
            mount = m
            publish(mount)
            os.makedirs(os.path.dirname(RECORD), exist_ok=True)
            with open(RECORD, 'w', encoding='utf-8') as f:
                json.dump({'fit': fit_path, 'home_q': list(HOME_Q),
                           'world_to_jenga_table': T_world_table.tolist(),
                           'link_eef_to_wrist_link': mount.tolist(), 'stamp_wall': time.time()}, f, indent=1)
            log.info(f'wrist camera: on the arm, {np.linalg.norm(mount[:3, 3]) * 100:.1f} cm from {EEF} '
                     f'(t = {np.round(mount[:3, 3] * 1000, 1).tolist()} mm); it now follows the arm. Record: {RECORD}')
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Offline checks for the WP3 <-> twin seam (v9, merged). No ROS needed:  python3 test_integration.py"""
import json
import os
import subprocess
import sys
import tempfile
import time

import numpy as np

try:                                   # on a PC without ROS, stand-ins for the modules build_scene.py imports
    import rclpy                       # noqa: F401
except ImportError:
    import types
    for name in ('rclpy', 'rclpy.node', 'geometry_msgs', 'geometry_msgs.msg', 'moveit_msgs', 'moveit_msgs.msg',
                 'moveit_msgs.srv', 'shape_msgs', 'shape_msgs.msg', 'std_msgs', 'std_msgs.msg'):
        sys.modules[name] = types.ModuleType(name)

    class _Any:                        # any message/service class: constructible, attributes settable
        def __init__(self, *a, **k):
            self.__dict__.update(k)

    for mod, names in (('rclpy.node', ['Node']), ('geometry_msgs.msg', ['Pose']),
                       ('moveit_msgs.msg', ['AllowedCollisionEntry', 'CollisionObject', 'ObjectColor', 'PlanningScene',
                                            'PlanningSceneComponents', 'AllowedCollisionMatrix']),
                       ('moveit_msgs.srv', ['ApplyPlanningScene', 'GetPlanningScene']),
                       ('shape_msgs.msg', ['SolidPrimitive']), ('std_msgs.msg', ['ColorRGBA'])):
        for n in names:
            setattr(sys.modules[mod], n, _Any)

import depth_objects as do
import wrist_mount_tf as wm

ok = True


def check(name, cond):
    global ok
    print(('PASS ' if cond else 'FAIL ') + name)
    ok &= bool(cond)


def T(R, p):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, p
    return M


def Rz(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


HOME = np.array(wm.HOME_Q)
# 1. the wrist camera rides on the arm: the 2 Dec move (J2 +13 deg) no longer shifts what it sees
T_wt = T(Rz(7), [0.40, -0.02, -0.008])
T_ew_true = T(Rz(91), [0.0675, -0.0175, 0.0907])
T_tw = np.linalg.inv(T_wt) @ wm.fk_eef(HOME) @ T_ew_true
T_ew = wm.mount_from_home(wm.fk_eef(HOME), T_wt, T_tw)
check('wrist mount recovered from a Home calibration', np.allclose(T_ew, T_ew_true, atol=1e-9))
q2 = HOME + np.radians([0, 13, 0, 0, 0, 0])
truth = (wm.fk_eef(q2) @ T_ew_true)[:3, 3]
frozen = (T_wt @ T_tw)[:3, 3]
riding = (wm.fk_eef(q2) @ T_ew)[:3, 3]
check(f'fixed-to-board wrist camera would be {np.linalg.norm(frozen - truth) * 1000:.0f} mm off after J2 +13 deg (the lab bug)',
      np.linalg.norm(frozen - truth) > 0.05)
check('wrist camera on the arm is exact after J2 +13 deg', np.linalg.norm(riding - truth) < 1e-9)

# 2. Step A arm pose recorded in the fit is used (v9): removes the "assumed Home" error
q_rec = HOME + np.radians([0, 0.5, -0.3, 0, 0.4, 0])
T_tw_rec = np.linalg.inv(T_wt) @ wm.fk_eef(q_rec) @ T_ew_true
with tempfile.TemporaryDirectory() as d:
    with_q, without_q = os.path.join(d, 'a.json'), os.path.join(d, 'b.json')
    json.dump({'joint_positions': list(q_rec)}, open(with_q, 'w'))
    json.dump({}, open(without_q, 'w'))
    qa, ra = wm.cal_pose(with_q)
    qb, rb = wm.cal_pose(without_q)
check('cal_pose reads recorded joints, falls back to Home', ra and not rb and np.allclose(qa, q_rec) and np.allclose(qb, HOME))
err_assumed = np.linalg.norm(wm.mount_from_home(wm.fk_eef(HOME), T_wt, T_tw_rec)[:3, 3] - T_ew_true[:3, 3])
err_recorded = np.linalg.norm(wm.mount_from_home(wm.fk_eef(qa), T_wt, T_tw_rec)[:3, 3] - T_ew_true[:3, 3])
check(f'recorded Step A joints remove the "assumed Home" error ({err_assumed * 1000:.1f} mm -> {err_recorded * 1000:.3f} mm)',
      err_recorded < 1e-9 < err_assumed)

# 3. calibration file: newest FILE wins, not newest folder
with tempfile.TemporaryDirectory() as home:
    old_dir, new_dir = os.path.join(home, 'wp3_board_20261127_1000'), os.path.join(home, 'wp3_board_20261201_1600')
    os.makedirs(old_dir)
    os.makedirs(new_dir)
    for d, t in ((new_dir, time.time() - 3600), (old_dir, time.time())):
        f = os.path.join(d, 'current_board_tf.json')
        json.dump({'parent': 'jenga_table', 'transforms': {}}, open(f, 'w'))
        os.utime(f, (t, t))
    os.utime(new_dir, (time.time() + 100, time.time() + 100))
    got = subprocess.run(['bash', '-c', 'ls -t ~/wp3_board_*/current_board_tf.json | head -1'],
                         env={**os.environ, 'HOME': home}, capture_output=True, text=True).stdout.strip()
    check('calibration chosen by file time, not folder time', got.startswith(old_dir))

# 4. depth objects: board + 2 blocks + hand from 3 simulated cameras
import sim_depth_scene as sim                                         # noqa: E402
objs, _ = sim.run(['tripod', 'third', 'wrist'])
kinds = sorted(o['kind'] for o in objs)
check(f'depth objects: board, two blocks on it, one hand ({kinds})', kinds == ['base', 'single', 'top', 'top'])

# 5. the tracker keeps names
tr = do.Tracker()
det = [dict(kind='single', cx=0.4, cy=0.0, lx=0.075, ly=0.025, yaw=0.1, bottom=0.0, top=0.015, cells=40)]
shown = {}
for k in range(5):
    d = [dict(det[0], cx=0.4 + 0.001 * np.sin(k), yaw=0.1 + 0.02 * np.cos(k))]
    shown, _ = tr.update(d, k * 0.25)
check('tracker keeps one stable name for a jittering object', list(shown) == ['obj_1'])

print('all integration checks passed' if ok else 'SOME CHECKS FAILED')
sys.exit(0 if ok else 1)

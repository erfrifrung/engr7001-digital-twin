"""Offline tests for the Tier 1 depth_objects fixes (no ROS graph needed): python3 -m pytest -q test_depth_tier1.py

Covers: the swallowed NameError in the gpu_detections callback, the TF timeout type for the stamped wrist lookup,
wrist-on-the-arm detection from the TF tree, the 12 mm height-gated hybrid mask, and the ground-gated gripper-leak
filter. On a machine without ROS 2 the ROS message packages are stubbed so the pure functions can be imported.
"""
import importlib.abc
import importlib.machinery
import importlib.util
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

_ROS_PKGS = ('rclpy', 'geometry_msgs', 'moveit_msgs', 'shape_msgs', 'std_msgs', 'sensor_msgs',
             'builtin_interfaces', 'tf2_ros', 'visualization_msgs', 'trajectory_msgs', 'control_msgs')


class _Anything:
    def __init__(self, *a, **k):
        pass

    def __call__(self, *a, **k):
        return _Anything()

    def __getattr__(self, name):
        return _Anything()


class _StubFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in _ROS_PKGS:
            return importlib.machinery.ModuleSpec(name, self, is_package=True)
        return None

    def create_module(self, spec):
        m = types.ModuleType(spec.name)
        m.__path__ = []
        m.__getattr__ = lambda attr: _Anything
        return m

    def exec_module(self, module):
        pass


if importlib.util.find_spec('rclpy') is None:
    sys.meta_path.insert(0, _StubFinder())

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import depth_objects as do  # noqa: E402

cv2 = pytest.importorskip('cv2')


# ---------------------------------------------------------------- 1. swallowed NameError in _on_gpu_dets
def test_gpu_dets_callback_has_no_undefined_tg_and_does_not_swallow_silently():
    src = (HERE / 'depth_objects.py').read_text()
    assert 'tg.' not in src, 'the callback used an undefined module `tg` (NameError hidden by except: pass)'
    cb = src[src.index('def _on_gpu_dets'):src.index('def refresh_wrist_tf_mode')]
    assert 'except Exception:\n                pass' not in cb
    assert 'get_logger().warning' in cb


def test_gripper_points_world_transforms_confident_grippers_only():
    yaw = math.pi                                   # jenga_table is rotated 180 deg about z in the lab
    R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    t = (0.30, 0.0, -0.008)
    payload = {'frame_id': 'jenga_table', 'detections': [
        {'class_name': 'robot_gripper', 'confidence': 0.91, 'xyz_m': [0.05, -0.02, 0.12]},
        {'class_name': 'robot_gripper', 'confidence': 0.40, 'xyz_m': [0.0, 0.0, 0.10]},   # below 0.70
        {'class_name': 'human_hand', 'confidence': 0.99, 'xyz_m': [0.1, 0.1, 0.1]},
        {'class_name': 'robot_gripper', 'confidence': 0.95},                                 # no xyz
        'garbage',
    ]}
    pts = do.gripper_points_world(payload, R, t)
    assert len(pts) == 1
    assert np.allclose(pts[0], (0.25, 0.02, 0.112), atol=1e-9)


# ---------------------------------------------------------------- 2. TF timeout type for the stamped wrist lookup
def test_tf_timeout_uses_rclpy_duration(monkeypatch):
    class FakeDuration:
        def __init__(self, *, seconds=0, nanoseconds=0):
            self.seconds = seconds

    fake = types.ModuleType('rclpy.duration')
    fake.Duration = FakeDuration
    monkeypatch.setitem(sys.modules, 'rclpy.duration', fake)
    d = do.tf_timeout(0.05)
    assert isinstance(d, FakeDuration) and d.seconds == pytest.approx(0.05)
    src = (HERE / 'depth_objects.py').read_text()
    assert 'from builtin_interfaces' not in src, 'builtin_interfaces Duration(seconds=...) raises before the lookup'


YAML_ON_ARM = """link_eef:
  parent: 'link6'
  broadcaster: 'default_authority'
  rate: 10000.000
wrist_link:
  parent: 'link_eef'
  broadcaster: 'default_authority'
  rate: 10000.000
tripod_link:
  parent: 'jenga_table'
  broadcaster: 'default_authority'
"""


def test_wrist_tf_is_dynamic_from_tf_tree():
    assert do.wrist_tf_is_dynamic(YAML_ON_ARM)
    assert not do.wrist_tf_is_dynamic(YAML_ON_ARM.replace("parent: 'link_eef'", "parent: 'jenga_table'"))  # --fixed-wrist
    assert not do.wrist_tf_is_dynamic(YAML_ON_ARM.replace('wrist_link', 'other_link'))
    assert not do.wrist_tf_is_dynamic('')
    assert not do.wrist_tf_is_dynamic(None)
    assert do.wrist_tf_is_dynamic('wrist_link:\n  parent: link_eef\n')


def test_dynamic_wrist_tf_lifts_the_home_gate():
    q_away = np.asarray(do.bs.HOME_Q, float) + 0.3
    assert do.wrist_depth_allowed(q_away, np.zeros(6), 0.01, do.bs.HOME_Q, False) == (False, 'arm_away_from_home')
    assert do.wrist_depth_allowed(q_away, np.zeros(6), 0.01, do.bs.HOME_Q, True)[0]


# ---------------------------------------------------------------- 3. 12 mm height-gated hybrid mask
REGION = (0.0, 0.40, -0.20, 0.20)
Z_TABLE = -0.008
BLOCK = (0.20, 0.0, 0.075, 0.025, 0.0, Z_TABLE + 0.015)  # flat Jenga block, top 15 mm above the table


def _cell(x, y):
    return int((x - REGION[0]) / do.CELL), int((y - REGION[2]) / do.CELL)


def _hm():
    nx = int(round((REGION[1] - REGION[0]) / do.CELL))
    ny = int(round((REGION[3] - REGION[2]) / do.CELL))
    return np.zeros((nx, ny), np.float32)


def test_default_pad_is_12mm():
    assert do.HYBRID_PAD_M == pytest.approx(0.012)
    assert do.HYBRID_PAD_Z_M == pytest.approx(0.012)


def test_hybrid_mask_keeps_a_hand_next_to_the_block():
    hm = _hm()
    near = _cell(0.20, 0.0125 + 0.030)              # 30 mm beside the block's long edge
    hm[near] = 0.05
    out = do.suppress_wp3_footprints(hm, REGION, [BLOCK], z_table=Z_TABLE)
    assert out[near] == pytest.approx(0.05), '12 mm pad must not hide a hand 30 mm from the block'
    old = do.suppress_wp3_footprints(hm, REGION, [BLOCK], pad_m=0.060, pad_z_m=10.0, z_table=Z_TABLE)
    assert np.isnan(old[near]), 'sanity: the old 60 mm pad hid it'


def test_hybrid_mask_is_height_gated():
    hm = _hm()
    on_blk, above_blk, edge = _cell(0.20, 0.0), _cell(0.21, 0.0), _cell(0.20, 0.0125 + 0.008)
    hm[on_blk] = 0.015                               # the block's own top surface
    hm[above_blk] = 0.090                            # a hand reaching over the block
    hm[edge] = 0.014                                 # depth bloom just outside the footprint (inside 12 mm pad)
    out = do.suppress_wp3_footprints(hm, REGION, [BLOCK], z_table=Z_TABLE)
    assert np.isnan(out[on_blk]) and np.isnan(out[edge])
    assert out[above_blk] == pytest.approx(0.090)
    legacy = do.suppress_wp3_footprints(hm, REGION, [BLOCK[:5]], z_table=Z_TABLE)   # no top known: full column
    assert np.isnan(legacy[above_blk])


def test_hybrid_mask_then_find_objects_sees_the_hand_not_the_block():
    hm = _hm()
    bx0, by0 = _cell(0.20 - 0.0375, -0.0125)
    bx1, by1 = _cell(0.20 + 0.0375, 0.0125)
    hm[bx0:bx1 + 1, by0:by1 + 1] = 0.015                          # the corroborated wp3 block
    hx0, hy0 = _cell(0.19, -0.005)
    hm[hx0:hx0 + 10, hy0:hy0 + 12] = 0.080                         # hand 8 cm up, over the block
    out = do.suppress_wp3_footprints(hm, REGION, [BLOCK], z_table=Z_TABLE)
    objs = do.find_objects(out, REGION)
    assert len(objs) == 1
    assert objs[0]['top'] == pytest.approx(0.080, abs=0.005)
    assert math.hypot(objs[0]['cx'] - 0.2125, objs[0]['cy'] - 0.0250) < 0.03


# ---------------------------------------------------------------- 4. ground-gated gripper-leak filter
def test_gripper_leak_drops_a_blob_at_gripper_height():
    g = [(0.20, 0.00, Z_TABLE + 0.120)]
    assert do.is_semantic_gripper_leak(0.21, 0.01, g, top_world=Z_TABLE + 0.110, z_table=Z_TABLE)


def test_gripper_leak_keeps_a_grounded_block_under_the_gripper():
    g = [(0.20, 0.00, Z_TABLE + 0.120)]
    assert not do.is_semantic_gripper_leak(0.20, 0.00, g, top_world=Z_TABLE + 0.015, z_table=Z_TABLE)
    # even when the gripper has come down to grasp height
    g_low = [(0.20, 0.00, Z_TABLE + 0.030)]
    assert not do.is_semantic_gripper_leak(0.20, 0.00, g_low, top_world=Z_TABLE + 0.015, z_table=Z_TABLE)


def test_gripper_leak_keeps_a_tall_object_well_below_the_gripper():
    g = [(0.20, 0.00, Z_TABLE + 0.200)]
    assert not do.is_semantic_gripper_leak(0.20, 0.00, g, top_world=Z_TABLE + 0.080, z_table=Z_TABLE)


def test_gripper_leak_radius_and_legacy_xy_mode():
    assert not do.is_semantic_gripper_leak(0.30, 0.0, [(0.20, 0.0, 0.1)], top_world=0.1, z_table=Z_TABLE)
    assert do.is_semantic_gripper_leak(0.20, 0.0, [(0.21, 0.0)])                 # no heights: old xy rule
    assert not do.is_semantic_gripper_leak(0.20, 0.0, [])

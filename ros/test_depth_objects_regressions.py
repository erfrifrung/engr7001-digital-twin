"""Regression tests for two silent failures in depth_objects.py (RC 4 Dec, Section 1).

(a) _on_gpu_dets used `tg.quat_to_matrix` with no `twin_grasp as tg` import; `except Exception: pass`
    hid the NameError, so the semantic gripper-leak filter never filled.
(b) the stamped wrist TF lookup passed builtin_interfaces.msg.Duration(seconds=0.05) to
    tf2_ros.Buffer.lookup_transform; that constructor rejects `seconds=`, the error was swallowed
    and every wrist frame was dropped.

Both tests build the real DepthObjects node (main() is run until its first spin, then stopped),
give it a real tf2_ros.Buffer and call the real callback / lookup with a fake message.
Run (ROS 2 Jazzy sourced):  cd ros && python3 -m pytest -q test_depth_objects_regressions.py
"""
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('tf2_ros')
pytest.importorskip('cv2')

from builtin_interfaces.msg import Time as TimeMsg  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from tf2_ros import Buffer  # noqa: E402

import build_scene as bs  # noqa: E402
import depth_objects  # noqa: E402


class _Captured(Exception):
    def __init__(self, node):
        super().__init__('captured')
        self.node = node


@pytest.fixture
def node(monkeypatch):
    os.environ.setdefault('ROS_DOMAIN_ID', '88')
    monkeypatch.setattr(sys, 'argv', ['depth_objects.py'])

    def _stop(n, timeout_sec=None):
        raise _Captured(n)

    monkeypatch.setattr(rclpy, 'spin_once', _stop)
    with pytest.raises(_Captured) as ex:
        depth_objects.main()
    n = ex.value.node
    n.tf = Buffer()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _tf(parent, child, xyz, stamp_sec=0):
    t = TransformStamped()
    t.header.frame_id = parent
    t.header.stamp = TimeMsg(sec=stamp_sec, nanosec=0)
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    t.transform.rotation.w = 1.0
    return t


class _Msg:
    def __init__(self, data):
        self.data = data


def test_gpu_dets_fill_gripper_leak_filter(node):
    node.tf.set_transform_static(_tf(bs.FRAME, 'jenga_table', (0.40, -0.10, 0.02)), 'test')
    payload = {'frame_id': 'jenga_table', 'detections': [
        {'class_name': 'robot_gripper', 'confidence': 0.9, 'xyz_m': [0.05, 0.02, 0.10]},
        {'class_name': 'jenga_block', 'confidence': 0.9, 'xyz_m': [0.0, 0.0, 0.0]},
    ]}
    node._on_gpu_dets(_Msg(json.dumps(payload)))
    # PR #4 keeps the gripper height too (x, y, z); the old code never got this far
    assert len(node._gripper_leak_xy) == 1
    assert tuple(node._gripper_leak_xy[0][:2]) == pytest.approx((0.45, -0.08))


def test_stamped_wrist_lookup_returns_transform(node):
    node.tf.set_transform(_tf(bs.FRAME, 'wrist_color_optical_frame', (0.3, 0.0, 0.5), stamp_sec=100), 'test')
    t, used = node.lookup('wrist_color_optical_frame', TimeMsg(sec=100, nanosec=0), use_stamp=True)
    assert used == 'wrist_color_optical_frame'
    assert t is not None and t.transform.translation.z == pytest.approx(0.5)


def test_failures_are_counted_not_silent(node):
    node._on_gpu_dets(_Msg('{not json'))
    t, _ = node.lookup('wrist_color_optical_frame', TimeMsg(sec=5, nanosec=0), use_stamp=True)
    assert t is None
    assert node.silent_failures == {'gpu_dets': 1, 'wrist_tf': 1}

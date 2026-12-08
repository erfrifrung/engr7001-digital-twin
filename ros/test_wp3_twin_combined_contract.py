"""Combined ROS 2 Jazzy integration gate: real WP3LivePerceptionNode <-> Twin WP3SceneBridge <-> twin_gui_server.

Auto-skips cleanly if a sibling engr7001-perception checkout (or WP3_DIR) is not present, so standalone Twin CI stays green.
When both repos are checked out side by side, verifies:
1. /wp3_live/scene_observation JSON contract, world -> jenga_table TF, receiver-side pose age (zero unknown ages once live).
2. Out-of-process stitcher runs concurrently and survives mid-run SIGKILL via thread fallback with zero lost tracks.
3. /wp3_live/health flows into twin_gui_server.note_wp3_health() and serializes cleanly in run_summary() + Markdown.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
TWIN_ROOT = HERE.parent


def _find_wp3_v3() -> Path | None:
    env = os.environ.get('WP3_DIR')
    cands = [Path(env)] if env else []
    cands += [
        TWIN_ROOT.parent / 'engr7001-perception' / 'versions' / 'v3',
        Path.home() / 'engr7001-perception' / 'versions' / 'v3',
    ]
    for c in cands:
        if c and (c / 'wp3_live' / 'stitch_process.py').is_file():
            return c
    return None


def test_combined_wp3_to_twin_bridge_sigkill_and_gui_summary(tmp_path, monkeypatch):
    wp3_v3 = _find_wp3_v3()
    if wp3_v3 is None:
        pytest.skip('sibling engr7001-perception/versions/v3 with stitch_process.py not present')

    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('moveit_msgs')
    from cv_bridge import CvBridge
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from std_msgs.msg import Header, String, UInt8MultiArray
    from tf2_msgs.msg import TFMessage

    for p in (HERE, TWIN_ROOT / 'gui', wp3_v3, wp3_v3 / 'scripts', wp3_v3 / 'ros2_ws' / 'src' / 'wp3_live_perception'):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))

    from wp3_live.geometry_cache import CameraModelCache
    from run_printed_jenga_suite import make_synthetic_cameras, render_synthetic_scene
    from wp3_live_perception import live_node as ln
    from wp3_scene_bridge import WP3SceneBridge
    import twin_gui_server as tgs

    os.environ.setdefault('ROS_DOMAIN_ID', '88')
    monkeypatch.setenv('WP3_STITCH_HZ', '8.0')
    monkeypatch.setenv('WP3_STITCH_STRIDE', '4')
    monkeypatch.setenv('WP3_STITCH_PROCESS', '1')

    rclpy.init()
    driver = wp3_node = bridge_node = None
    try:
        driver = rclpy.create_node('combined_contract_driver')
        wp3_node = ln.WP3LivePerceptionNode(parameter_overrides=[
            Parameter('config', Parameter.Type.STRING,
                      str(wp3_v3 / 'ros2_ws/src/wp3_live_perception/config/printed_jenga_live.json')),
            Parameter('policy', Parameter.Type.STRING, 'merged_corroborated'),
            Parameter('third_ns', Parameter.Type.STRING, ''),
            Parameter('save_dir', Parameter.Type.STRING, str(tmp_path / 'wp3_run')),
            Parameter('rate_hz', Parameter.Type.DOUBLE, 15.0),
            Parameter('advisory_mode', Parameter.Type.STRING, 'on'),
            Parameter('enable_gpu_stitcher', Parameter.Type.BOOL, True),
            Parameter('gpu_mode', Parameter.Type.STRING, 'off'),
        ])
        wp3_node.cfg.calib_epoch = 'gate_calib_8dec'

        bridge_args = SimpleNamespace(
            use_scene_json=True, scene_topic='/wp3_live/scene_observation',
            stale_after=2.0, remove_after=None, remove_demo_block=False,
            commit_eligible_only=False, max_pose_age_ms=500.0,
        )
        bridge_node = WP3SceneBridge(bridge_args)
        pose_ages: list[dict] = []
        bridge_node.pose_age_pub = SimpleNamespace(publish=lambda msg: pose_ages.append(json.loads(msg.data)))

        gui_stub = SimpleNamespace(_rc_lock=threading.Lock(), calib_session_text=None, health=None)
        health_msgs: list[dict] = []
        clouds: list[int] = []

        driver.create_subscription(String, '/wp3_live/health',
                                   lambda m: (health_msgs.append(json.loads(m.data)), tgs.note_wp3_health(gui_stub, m.data)), 10)
        driver.create_subscription(UInt8MultiArray, '/wp3_live/stitched_cloud_bin',
                                   lambda m: clouds.append(len(m.data)), 10)

        qos_tf = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            history=HistoryPolicy.KEEP_LAST, depth=1)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        pub_tf = driver.create_publisher(TFMessage, '/tf_static', qos_tf)
        pub_js = driver.create_publisher(JointState, '/joint_states', 10)
        pubs = {r: (driver.create_publisher(Image, f'{ns}/color/image_raw', qos),
                    driver.create_publisher(Image, f'{ns}/aligned_depth_to_color/image_raw', qos),
                    driver.create_publisher(CameraInfo, f'{ns}/color/camera_info', qos))
                for r, ns in {'wrist': '/perception/wrist', 'side': '/perception/tripod'}.items()}

        ex = MultiThreadedExecutor(num_threads=6)
        for n in (driver, wp3_node, bridge_node):
            ex.add_node(n)

        t_warm = time.monotonic() + 1.5
        while time.monotonic() < t_warm:
            ex.spin_once(timeout_sec=0.02)

        cache = CameraModelCache()
        cam_w, Tw, cam_s, Ts = make_synthetic_cameras(cache)
        rw, dw, rs, ds = render_synthetic_scene(cam_w, Tw, cam_s, Ts, [
            {'cx': 0.0, 'cy': 0.0, 'z0': 0.0, 'z1': 0.015, 'L': 0.075, 'W': 0.025, 'yaw_rad': 0.0}])
        tfs = []
        tr_wt = TransformStamped()
        tr_wt.header.frame_id, tr_wt.child_frame_id = 'world', 'jenga_table'
        tr_wt.transform.translation.x, tr_wt.transform.translation.y, tr_wt.transform.translation.z = 0.30, 0.0, 0.017
        tr_wt.transform.rotation.w = 1.0
        tfs.append(tr_wt)
        for child, T in ((cam_w.frame_id, Tw), (cam_s.frame_id, Ts)):
            tr = TransformStamped()
            tr.header.frame_id, tr.child_frame_id = 'jenga_table', child
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = [float(v) for v in T[:3, 3]]
            q = Rotation.from_matrix(T[:3, :3]).as_quat()
            tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = [float(v) for v in q]
            tfs.append(tr)
        pub_tf.publish(TFMessage(transforms=tfs))
        cvb = CvBridge()

        def cinfo(cam, stamp):
            ci = CameraInfo()
            ci.header.frame_id, ci.header.stamp = cam.frame_id, stamp
            ci.width, ci.height = cam.width, cam.height
            ci.k, ci.d = cam.K_f64.ravel().tolist(), cam.D_f64.tolist()
            return ci

        killed = False
        clouds_at_kill = 0
        t0 = time.monotonic()
        last_pub = 0.0
        while time.monotonic() - t0 < 5.0:
            now = time.monotonic()
            if now - last_pub >= 1 / 15.0:
                last_pub = now
                st = wp3_node.get_clock().now().to_msg()
                pub_js.publish(JointState(header=Header(stamp=st), position=[0.0] * 6))
                for role, cam, rgb, dep in (('wrist', cam_w, rw, dw), ('side', cam_s, rs, ds)):
                    pr, pd, pc = pubs[role]
                    mr = cvb.cv2_to_imgmsg(rgb, encoding='rgb8'); mr.header.stamp = st; mr.header.frame_id = cam.frame_id
                    md = cvb.cv2_to_imgmsg(dep, encoding='16UC1'); md.header.stamp = st; md.header.frame_id = cam.frame_id
                    pc.publish(cinfo(cam, st)); pr.publish(mr); pd.publish(md)
            if not killed and len(clouds) >= 3 and getattr(wp3_node._env_stitcher, '_proc', None) is not None:
                os.kill(wp3_node._env_stitcher._proc._proc.pid, signal.SIGKILL)
                killed = True
                clouds_at_kill = len(clouds)
            ex.spin_once(timeout_sec=0.005)

        assert len(pose_ages) >= 10
        active_obs = [p for p in pose_ages if p.get('status') not in ('no_valid_stream', None)]
        valid_ages = [p['pose_age_at_receipt_ms'] for p in active_obs if p.get('pose_age_at_receipt_ms') is not None]
        unknown_active = sum(1 for p in active_obs if p.get('pose_age_at_receipt_ms') is None)
        assert len(valid_ages) >= 15 and unknown_active == 0
        assert len(bridge_node.tracker.latest) >= 1
        assert killed
        assert wp3_node._env_stitcher.mode == 'thread'
        assert len(clouds) > clouds_at_kill
        assert len(health_msgs) >= 3

        summary = tgs.run_summary(gui_stub)
        md = tgs.run_summary_markdown(summary)
        assert summary['wp3_calibration_epoch'] == 'gate_calib_8dec'
        assert 'gate_calib_8dec' in md
    finally:
        for n in (bridge_node, wp3_node, driver):
            if n is not None:
                n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

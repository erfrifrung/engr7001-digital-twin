"""Test the actual geometry and clock functions used by the ROS bridge."""
import pytest

from wp3_link import pose_age_ms, track_box


def test_age_uses_capture_stamp():
    payload = {"observation_stamp_ns": 1_000_000_000, "publish_stamp_ns": 1_100_000_000}
    assert pose_age_ms(payload, 1_150_000_000) == 150.0


@pytest.mark.parametrize("observation, publication, arrival", [
    (None, 100, 200),
    (100, None, 200),
    (200, 100, 300),
    (100, 300, 200),
    (100, 200, 100_000_000_000),
])
def test_mixed_or_missing_clocks_have_no_age(observation, publication, arrival):
    assert pose_age_ms({"observation_stamp_ns": observation, "publish_stamp_ns": publication}, arrival) is None


@pytest.mark.parametrize("geometry", [
    {"z_top_table_rel_m": 0.030},
    {"height_mm": 15.0, "height_source": "configured_prior", "z_top_table_rel_m": 0.030},
])
def test_top_block_keeps_its_centre_and_thickness(geometry):
    track = {"dims_mm": [75.0, 25.0], "pose_table_m": [0.1, 0.0, 0.0225], **geometry}
    dims, centre, measured = track_box(track, (140.0, 140.0))
    assert dims == pytest.approx((0.075, 0.025, 0.015))
    assert centre == (0.1, 0.0, 0.0225)
    assert measured


def test_configured_footprint_uses_collision_fallback():
    track = {"dims_mm": [75.0, 25.0], "dims_source": "configured_prior",
             "pose_table_m": [0.1, 0.0, 0.0225], "z_top_table_rel_m": 0.030}
    dims, _, measured = track_box(track, (140.0, 140.0))
    assert dims == pytest.approx((0.140, 0.140, 0.015))
    assert not measured


def test_real_jazzy_bridge_emits_receipt_age_and_preserves_obstacle():
    import json
    from types import SimpleNamespace

    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("moveit_msgs")
    from std_msgs.msg import String
    from wp3_scene_bridge import WP3SceneBridge

    args = SimpleNamespace(
        use_scene_json=True, scene_topic="/wp3_live/scene_observation",
        stale_after=2.0, remove_after=None, remove_demo_block=False,
        commit_eligible_only=False, max_pose_age_ms=0.0,
    )
    rclpy.init()
    bridge = None
    try:
        bridge = WP3SceneBridge(args)
        received = []
        bridge.pose_age_pub = SimpleNamespace(publish=lambda msg: received.append(json.loads(msg.data)))
        now = bridge.get_clock().now().nanoseconds
        track = {
            "track_id": 1, "state": "MEASURED", "dims_mm": [75.0, 25.0],
            "pose_table_m": [0.10, 0.0, 0.0225], "z_top_table_rel_m": 0.030,
        }
        payload = {
            "observation_stamp_ns": now - 100_000_000, "publish_stamp_ns": now,
            "status": "ok", "frame_id": bridge.frame, "tracks": [track],
        }
        bridge.on_scene_json(String(data=json.dumps(payload)))
        assert received[-1]["pose_age_at_receipt_ms"] >= 100.0
        assert next(iter(bridge.tracker.latest.values()))[1][2] == pytest.approx(0.0225)
        args.max_pose_age_ms = 150.0
        payload["observation_stamp_ns"] = now - 400_000_000
        payload["tracks"] = []
        bridge.on_scene_json(String(data=json.dumps(payload)))
        assert received[-1]["pose_age_at_receipt_ms"] >= 400.0
        assert len(bridge.tracker.latest) == 1
    finally:
        if bridge is not None:
            bridge.destroy_node()
        rclpy.try_shutdown()


def test_square_cube_90deg_symmetry_does_not_churn_bridge():
    """F13 fixed: a 90-deg yaw flip on a square cube (yaw_symmetry_deg=90) produces zero spurious MoveIt moves."""
    import math
    from wp3_link import BlockTracker, rotz_quat

    bt = BlockTracker()
    dims = (0.045, 0.045, 0.038)
    xyz = (0.30, 0.0, 0.019)
    bt.observe("wp3_blocks_1", dims, xyz, rotz_quat(0.0), now=1.0, yaw_symmetry_deg=90.0)
    assert [a[0] for a in bt.actions(1.0)] == ["add"]
    # 90 deg rotation on square prop -> identical footprint, zero move emitted
    bt.observe("wp3_blocks_1", dims, xyz, rotz_quat(math.pi / 2), now=1.2, yaw_symmetry_deg=90.0)
    assert bt.actions(1.2) == []
    # 20 deg rotation -> real move emitted
    bt.observe("wp3_blocks_1", dims, xyz, rotz_quat(math.radians(20.0)), now=1.4, yaw_symmetry_deg=90.0)
    assert [a[0] for a in bt.actions(1.4)] == ["move"]

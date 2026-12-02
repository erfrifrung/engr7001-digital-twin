#!/usr/bin/env python3
"""Offline verification of Digital Twin v6 features (pytest or `python3 test_v6_features.py`):
  - joint_state_relay mimic expansion, auto mode, stamp-preserving relay decisions
  - physical wrist stack constants + URDF augmentation
  - envelope protection, F/T median spike filter, input spike filter
  - target slots (+-3 mm, +-2 deg, 180-deg symmetry) and zero phantom GPU obstacles in the scene bridge
  - ws_stdlib RFC 6455 loopback, frame-size bound, Origin guard, WP3C (v1 + v2) world transform
  - zero external URLs in the GUI and vendored modules
"""
from __future__ import annotations

import json
from pathlib import Path
import re
import socket
import struct
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
GUI_DIR = HERE.parent / 'gui'
for p in (str(HERE), str(GUI_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import build_scene as bs
import envelope_protection as ep
import joint_state_relay as jsr
import target_slots as ts
from ws_stdlib import WSClientHub, encode_frame, read_frame, websocket_accept_key


def test_joint_state_relay_and_conflict_free_mode():
    names, pos, vel, eff = jsr.expand_mimic_joints(
        ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'drive_joint'],
        [0.0, -0.9, -0.9, 0.0, 1.8, 0.0, 0.42],
    )
    assert len(names) == 12
    assert 'left_finger_joint' in names and 'right_inner_knuckle_joint' in names
    assert abs(pos[names.index('right_finger_joint')] - 0.42) < 1e-9
    assert jsr.should_relay_mode('auto', 1, ['/joint_state_publisher'], '/joint_state_relay') == 'relay'
    assert jsr.should_relay_mode('auto', 0, ['/joint_state_broadcaster'], '/joint_state_relay') == 'standby'
    assert jsr.should_relay_mode('relay', 0, ['/joint_state_broadcaster'], '/joint_state_relay') == 'relay'
    assert jsr.should_relay_mode('standby', 2, [], '/joint_state_relay') == 'standby'
    # stamps are preserved: an out-of-order source message is dropped, never re-stamped
    period = int(1e9 / 100.0)
    assert jsr.relay_decision(1_000, 2_000, 0, 50_000_000, period) == 'publish'
    assert jsr.relay_decision(2_000, 2_000, 0, 50_000_000, period) == 'drop_out_of_order'
    assert jsr.relay_decision(2_000, 1_500, 0, 50_000_000, period) == 'drop_out_of_order'
    assert jsr.relay_decision(2_000, 3_000, 50_000_000, 52_000_000, period) == 'drop_rate'   # 2 ms after last
    # 145.7 Hz source -> every message is >= 6.9 ms apart: at a 100 Hz cap about 2 of 3 pass (>= 60 Hz target)
    last_pub, last_st, n_pub = 0, 0, 0
    for k in range(1, 1458):
        t = int(k * 1e9 / 145.7)
        if jsr.relay_decision(last_st, t, last_pub, t, period) == 'publish':
            last_pub, last_st, n_pub = t, t, n_pub + 1
    assert 60 <= n_pub / 10.0 <= 101, n_pub


def test_physical_wrist_stack_and_scene_boxes():
    assert bs.EXTENSION_LEN == 0.066
    assert abs(bs.FINGERTIP_CLOSED - 0.238) < 1e-6
    assert abs(bs.FINGERTIP_OPEN - 0.224) < 1e-6
    assert abs(bs.Z_FLOOR - (-0.008)) < 1e-6
    assert bs.ESTOP_BOX == (0.110, 0.085, 0.095)
    assert bs.is_dangerous_all_zero_pose([0.0] * 6) is True
    assert bs.is_dangerous_all_zero_pose(bs.HOME_Q) is False
    ids = [b[0] for b in bs.scene_boxes()]
    for oid in ('table', 'base_plate', 'power_box', 'estop_box', 'fence_left', 'fence_right', 'fence_far', 'safety_floor'):
        assert oid in ids
    import twin_gui_server as tgs
    bare_urdf = ('<robot name="xarm6"><link name="link_eef"/><joint name="gripper_fix" type="fixed">'
                 '<parent link="link_eef"/><child link="xarm_gripper_base_link"/><origin xyz="0 0 0" rpy="0 0 0"/>'
                 '</joint><link name="xarm_gripper_base_link"/></robot>')
    aug = tgs.augment_urdf_wrist_stack_if_missing(bare_urdf)
    for link in ('uf_ft_sensor_link', 'd435i_bracket', 'wrist_link', 'gripper_fiducial_link'):
        assert link in aug, f'Missing injected link {link}'
    assert '0 0 0.066' in aug


def test_envelope_and_spike_filters():
    f = ep.FTSpikeFilter()
    f.push([0.1, 0.1, 0.2, 0, 0, 0])
    f.push([0.1, 0.1, 0.2, 0, 0, 0])
    med, spike = f.push([0.1, 0.1, 10.0, 0, 0, 0])            # one 10 N glitch
    assert abs(med[2] - 0.2) < 1e-9 and spike is True
    med, _ = f.push([0.1, 0.1, 10.0, 0, 0, 0])                 # sustained -> passes through
    assert med[2] > 9.0

    isf = ep.InputSpikeFilter()
    assert np.allclose(isf.filter(np.array([1.0, 0, 0]))[0], [1, 0, 0])
    d, rej = isf.filter(np.array([-1.0, 0, 0]))                # one reversed packet: held
    assert rej and np.allclose(d, [1, 0, 0])
    d, rej = isf.filter(np.array([-1.0, 0, 0]))                # confirmed reversal: follows
    assert not rej and np.allclose(d, [-1, 0, 0])
    assert isf.filter(None)[0] is None                          # release is instant

    cfg = ep.EnvelopeConfig(enabled=True, slow_zone_m=0.045, min_scale=0.15)
    ev_in = ep.evaluate_envelope([0.30, 0.0, 0.005], [0.0, 0.0, -1.0], cfg)
    ev_out = ep.evaluate_envelope([0.30, 0.0, 0.005], [0.0, 0.0, 1.0], cfg)
    assert 0.15 <= ev_in['speed_scale'] < 0.7 and ev_in['nearest'] == 'table_floor'
    assert ev_out['speed_scale'] == 1.0
    off = ep.evaluate_envelope([0.30, 0.0, 0.005], [0.0, 0.0, -1.0], ep.EnvelopeConfig(enabled=False))
    assert off['speed_scale'] == 1.0


def test_target_slots_and_zero_phantom_gpu_obstacles():
    assert ts.check_slot_alignment([0.3215, 0.1190, 0.002], 178.5)[0]['aligned'] is True
    assert ts.check_slot_alignment([0.3260, 0.1200, 0.002], 0.0)[0]['aligned'] is False   # 6 mm off
    assert ts.check_slot_alignment([0.3200, 0.1200, 0.002], 3.0)[0]['aligned'] is False    # 3 deg off

    import wp3_scene_bridge as wsb
    from wp3_link import BlockTracker, scene_id

    class _FakeMsg:
        def __init__(self, payload):
            self.data = json.dumps(payload)

    class _DummyBridge:
        args = type('A', (), {'scene_topic': '/wp3_live/scene_observation', 'commit_eligible_only': False})()
        tracker = BlockTracker()
        last_warn = {}
        _calib_epoch = 'e1'
        frame = 'world'
        def warn(self, *_a, **_k): pass
        def get_logger(self): return type('L', (), {'info': lambda *_a: None})()
        def to_world(self, _fid, p): return (p.position.x, p.position.y, p.position.z), (0.0, 0.0, 0.0, 1.0)

    dummy = _DummyBridge()
    wsb.WP3SceneBridge.on_scene_json(dummy, _FakeMsg({
        'status': 'ok', 'calibration_epoch': 'e1', 'frame_id': 'jenga_table',
        'tracks': [
            {'track_id': 1, 'state': 'MEASURED', 'evidence_source': 'gpu_only', 'tier': 'gpu_detected', 'pose_table_m': [0.0, 0.0, 0.01]},
            {'track_id': 2, 'state': 'MEASURED', 'evidence_source': 'geometry', 'pose_table_m': [0.05, 0.0, 0.0075],
             'dims_mm': [75, 25], 'z_top_table_rel_m': 0.015},
        ],
    }))
    keys = set(dummy.tracker.latest)
    assert scene_id('wp3_blocks', 1) not in keys, 'gpu_only track must never enter MoveIt'
    assert scene_id('wp3_blocks', 2) in keys
    # table calibration epoch change clears poses computed under the old table frame
    dummy._table_epoch = 1
    wsb.WP3SceneBridge.on_table_calibration(dummy, _FakeMsg({'calibration_epoch': 2}))
    assert not dummy.tracker.latest


def _ws_pair():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(('127.0.0.1', 0))
    srv.listen(2)
    return srv, srv.getsockname()[1]


def test_ws_stdlib_origin_guard_and_wp3c_world_transform():
    import twin_gui_server as tgs
    assert tgs.origin_allowed('http://localhost:8000', '127.0.0.1')
    assert tgs.origin_allowed('http://127.0.0.1:8000', '10.0.0.5')
    assert not tgs.origin_allowed('https://evil.example', '127.0.0.1')     # cross-site page in the operator's browser
    assert not tgs.origin_allowed(None, '192.168.1.50')                    # script without Origin from the network
    assert tgs.origin_allowed(None, '127.0.0.1')

    hub = WSClientHub()
    srv, port = _ws_pair()

    def _accept():
        c, _ = srv.accept()
        req = c.recv(4096).decode('utf-8')
        key = re.search(r'Sec-WebSocket-Key:\s*([^\r\n]+)', req, re.I).group(1)
        c.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                   f'Sec-WebSocket-Accept: {websocket_accept_key(key)}\r\n\r\n').encode())
        hub.serve_client_loop(c)

    threading.Thread(target=_accept, daemon=True).start()
    cli = socket.create_connection(('127.0.0.1', port), timeout=3.0)
    cli.sendall(b'GET /ws/pointcloud HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                b'Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n')
    assert b'101 Switching Protocols' in cli.recv(1024)
    for _ in range(50):
        if hub.count():
            break
        time.sleep(0.02)

    rec = struct.pack('<HHHBBBbbB', 0, 0, 0, 200, 150, 100, 0, 0, 127)
    raw = struct.pack(tgs.WP3C_HDR_FMT, b'WP3C', 1, 0, 0, 1, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0) + rec
    T_wt = np.eye(4, dtype=np.float32)
    T_wt[0, 3] = 0.30
    hub.broadcast_binary(tgs.transform_wp3c_to_world(raw, T_wt))
    op, data = read_frame(cli, max_len=10_000_000)
    assert op == 0x02
    magic, _, _, flags, n, x0, *_ = struct.unpack(tgs.WP3C_HDR_FMT, data[:tgs.WP3C_HDR_SIZE])
    assert magic == b'WP3C' and (flags & 0x01) == 1 and n == 1 and abs(x0 - 0.30) < 1e-4

    # v2 header (60 B) also transformed; seq / stamp / epoch preserved
    v2 = struct.pack(tgs.WP3C_V2_HDR_FMT, b'WP3C', 2, 0, 0, 1, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0, 9, 123456789, 5, 0, 7, 0) + rec
    out = tgs.transform_wp3c_to_world(v2, T_wt)
    f = struct.unpack(tgs.WP3C_V2_HDR_FMT, out[:tgs.WP3C_V2_HDR_SIZE])
    assert f[1] == 2 and (f[3] & 1) and abs(f[5] - 0.30) < 1e-4 and f[12] == 9 and f[13] == 123456789 and f[14] == 5
    cli.close()
    srv.close()

    # oversize incoming frame is refused instead of allocated
    a, b = socket.socketpair()
    a.sendall(struct.pack('!BBQ', 0x81, 0x80 | 127, 1 << 40))
    assert read_frame(b) is None
    a.close()
    b.close()
    assert encode_frame(b'x' * 70000)[:2] == bytes([0x82, 127])


def test_offline_gui_assets():
    files = (list(GUI_DIR.glob('*.html')) + list(GUI_DIR.glob('*.css')) + list(GUI_DIR.glob('*.js'))
             + [GUI_DIR / 'vendor' / 'fonts' / 'inter.css'] + list((GUI_DIR / 'vendor').rglob('*.js')))
    # real loads only: ES import/from specifiers, dynamic import(), src/href attributes, CSS url()/@import
    url = re.compile(r'''(?:\bfrom\s*['"]|\bimport\s*\(?\s*['"]|\bsrc\s*=\s*['"]|\bhref\s*=\s*['"]|url\(\s*['"]?|@import\s+['"])(?:https?:)?//''')
    for f in files:
        txt = f.read_text(encoding='utf-8', errors='ignore')
        assert not url.search(txt), f'External URL load in offline GUI file {f}'
    for js in ('app.js', 'scene3d.js', 'etee3d.js'):
        assert (GUI_DIR / js).is_file()


def test_ft_software_tare_and_recorder_async_jpeg():
    import tempfile
    import demo_recorder as dr

    # 1. FTSpikeFilter auto-tare and manual tare_now
    ft = ep.FTSpikeFilter(auto_tare_samples=5)
    for _ in range(5):
        med, spk = ft.push([1.2, -0.8, 3.5, 0.01, -0.02, 0.0], stationary=True)
        assert not spk
    assert ft.tared is True
    med0, _ = ft.push([1.2, -0.8, 3.5, 0.01, -0.02, 0.0], stationary=True)
    assert np.linalg.norm(med0[:3]) < 1e-6
    # A genuine +4.0 N contact force reads +4.0 N after tare
    med1, _ = ft.push([1.2, -0.8, 7.5, 0.01, -0.02, 0.0], stationary=False)
    med1, _ = ft.push([1.2, -0.8, 7.5, 0.01, -0.02, 0.0], stationary=False)
    assert abs(med1[2] - 4.0) < 1e-6

    # 2. demo_recorder background JPEG worker via record_raw_image
    with tempfile.TemporaryDirectory() as d:
        w = dr.EpisodeWriter(d, task='async_jpg_test', calibration_epoch=2, image_hz=15.0)
        img = np.full((240, 320, 3), 140, dtype=np.uint8)
        assert w.record_raw_image('third', 1_000_000_000, img.tobytes(), 320, 240, encoding='rgb8') is True
        # Second frame < 0.8 * (1/15 s) later is decimated synchronously
        assert w.record_raw_image('third', 1_010_000_000, img.tobytes(), 320, 240, encoding='rgb8') is False
        ep_dir = w.close(calibration_epoch=2)
        rep = dr.read_episode(ep_dir)
        assert rep['ok'] and rep['images']['third']['frames'] == 1


def test_ft_tare_5check_guard():
    ft = ep.FTSpikeFilter(auto_tare_samples=0)
    t_base = 1000.0
    # Settled 4.5 N free-air offset over 0.4 s (20 samples)
    for k in range(20):
        t = t_base + k * 0.02
        ft.push([0.0, 0.0, 4.5, 0.01, -0.01, 0.0], stationary=True, now=t)
    t_now = t_base + 19 * 0.02
    samples, mean6, max_dev, raw_norm = ft.evaluate_tare_window(now=t_now, window_s=0.4)
    assert len(samples) == 20 and max_dev < 1e-6 and abs(raw_norm - 4.5) < 1e-6

    base_kw = dict(
        moving=False, gated_active=False, arm_moved_04s=0.0002, last_input_age_s=2.0,
        js_fresh=True, ft_age_s=0.02, raw_samples=samples, held_object=None,
        lowest_tool_z=0.12, table_top_z=-0.008, prior_tared=False, prior_offset=np.zeros(6),
        raw_force_norm=raw_norm, force_initial_tare=True,
    )
    ok, why = ep.check_ft_tare_guard(**base_kw)
    assert ok and why == 'ok'
    assert ft.tare_now(mean6) and ft.tared
    med, _ = ft.push([0.0, 0.0, 4.5, 0.01, -0.01, 0.0], stationary=True, now=t_now + 0.02)
    assert np.linalg.norm(med[:3]) < 1e-6

    # Check 1: moving / gated / arm not settled / recent operator input
    assert not ep.check_ft_tare_guard(**dict(base_kw, moving=True))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, gated_active=True))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, arm_moved_04s=0.005))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, last_input_age_s=0.2))[0]
    # Check 2: stale JS / stale FT / < 15 samples
    assert not ep.check_ft_tare_guard(**dict(base_kw, js_fresh=False))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, ft_age_s=0.4))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, raw_samples=samples[:10]))[0]
    # Check 3: holding object / too close to table / >= 3.0 N shift on re-tare
    assert not ep.check_ft_tare_guard(**dict(base_kw, held_object='jenga_block'))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, lowest_tool_z=0.01))[0]
    assert not ep.check_ft_tare_guard(**dict(base_kw, prior_tared=True, force_initial_tare=False, prior_offset=np.zeros(6)))[0]
    assert ep.check_ft_tare_guard(**dict(base_kw, prior_tared=True, force_initial_tare=False, prior_offset=mean6))[0]
    # Check 4: unsettled wrench (max_dev >= 0.6 N)
    noisy = list(samples)
    noisy[-1] = np.array([0.0, 0.0, 6.0, 0.0, 0.0, 0.0])
    assert not ep.check_ft_tare_guard(**dict(base_kw, raw_samples=noisy))[0]
    # Check 5: raw force ceiling (>= 15.0 N)
    assert not ep.check_ft_tare_guard(**dict(base_kw, raw_force_norm=16.0))[0]


def test_etee_bridge_hardening():
    import etee_bridge as eb
    assert eb.validate_bind_config('127.0.0.1', set())[0] is True
    assert eb.validate_bind_config('0.0.0.0', set())[0] is False
    assert eb.validate_bind_config('0.0.0.0', {'192.168.1.50'})[0] is True
    assert eb.peer_allowed('127.0.0.1', set()) is True
    assert eb.peer_allowed('192.168.1.50', {'192.168.1.50'}) is True
    assert eb.peer_allowed('::ffff:192.168.1.50', {'192.168.1.50'}) is True
    assert eb.peer_allowed('192.168.1.99', {'192.168.1.50'}) is False

    # Oversized > 1024 B dropped
    big = json.dumps({'lx': 0, 'ly': 0, 'rx': 0, 'ry': 0, 'pad': 'x' * 1100}).encode()
    assert len(big) > 1024 and eb.parse_etee_line(big) is None
    # Clamping axes to [-1.0, 1.0]
    pkt = eb.parse_etee_line(json.dumps({'lx': 2.5, 'ly': -3.0, 'rx': 0.5, 'ry': -1.2, 'lt': 1, 'rt': 0, 'close': 0, 'open': 1}).encode())
    assert pkt is not None and pkt['lx'] == 1.0 and pkt['ly'] == -1.0 and pkt['rx'] == 0.5 and pkt['ry'] == -1.0
    # Non-finite floats rejected
    assert eb.parse_etee_line(b'{"lx": NaN, "ly": 0, "rx": 0, "ry": 0}') is None
    assert eb.parse_etee_line(b'{"lx": 0, "ly": Infinity, "rx": 0, "ry": 0}') is None
    assert eb.parse_etee_line(b'not-json') is None



if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
    print('ALL V6 FEATURE TESTS PASSED')

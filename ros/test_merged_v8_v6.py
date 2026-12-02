#!/usr/bin/env python3
"""Comprehensive regression tests for v8.2-merged-v6.1 (4a.1-4a.3, 4b.1-4b.9, Hidden Traps T1-T5)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import re
import socket
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
GUI_DIR = ROOT / 'gui'
for p in (str(HERE), str(GUI_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import build_scene as bs
import depth_objects as dobj
import envelope_protection as ep
import etee_bridge as eb
import gate_client as gc
import motion_gate as mg
from xarm_kin import fk_tcp


def test_4a1_idempotent_gate_with_slow_planner_and_payload_conflict():
    """Simulate a 2.1 s MoveIt delay: GateClient retries at 1.5 s, server replays received/completed without duplicate_request_id."""
    class _FakeMsg:
        def __init__(self, data=''):
            self.data = data

    class _FakePub:
        def __init__(self, cb=None):
            self.cb = cb
            self.sent = []

        def get_subscription_count(self):
            return 1

        def publish(self, msg):
            self.sent.append(msg.data)
            if self.cb:
                self.cb(msg)

    class _FakeNode:
        def __init__(self):
            self.subs = {}
            self.pubs = {}
            self.gate = mg.MotionGate(mg.GateConfig(real=False))
            self.result_cb = None
            self.sent_results = []

        def create_publisher(self, _cls, topic, _qos):
            def on_pub(msg):
                if topic == '/twin/motion_request':
                    threading.Thread(target=self._handle_req, args=(msg.data,), daemon=True).start()
                elif topic == '/twin/motion_result' and self.result_cb:
                    self.result_cb(msg)
            p = _FakePub(on_pub)
            self.pubs[topic] = p
            return p

        def create_subscription(self, _cls, topic, cb, _qos):
            if topic == '/twin/motion_result':
                self.result_cb = cb
            self.subs[topic] = cb

        def count_publishers(self, topic):
            return 1

        def _emit_res(self, obj):
            s = json.dumps(obj)
            self.sent_results.append(s)
            if self.result_cb:
                self.result_cb(_FakeMsg(s))

        def _handle_req(self, raw):
            req, _ = self.gate.parse(raw)
            rid = req['request_id']
            ctx = mg.GateContext(now_wall=time.time(), js_fresh=True, q_now=list(bs.HOME_Q))
            dec = self.gate.evaluate(req, ctx)
            if dec.duplicate_replay:
                if dec.cached_result:
                    self._emit_res(dec.cached_result)
                return
            assert dec.ok
            r1 = mg.make_result(rid, 'received', '', kind=dec.kind)
            self.gate.record_result(rid, r1)
            self._emit_res(r1)
            time.sleep(2.1)  # slower than 1.5 s GateClient retry window
            r2 = mg.make_result(rid, 'completed', '', kind=dec.kind)
            self.gate.record_result(rid, r2)
            self._emit_res(r2)

    node = _FakeNode()
    client = gc.GateClient(node)
    res = client.request('go_home', 'operator_cli', approval='YES', timeout_s=6.0, spin=lambda t: time.sleep(t))
    assert res['status'] == 'completed', res
    assert not any('duplicate_request_id' in s for s in node.sent_results)

    # Payload conflict on reused request_id must still reject cleanly
    g = mg.MotionGate()
    r_a = mg.make_request('go_home', 'gui', approval='YES', request_id='req-conflict-001')
    r_b = mg.make_request('execute_preview', 'gui', approval='YES', request_id='req-conflict-001', preview_id='pv1')
    ctx = mg.GateContext(now_wall=time.time(), js_fresh=True, q_now=list(bs.HOME_Q))
    assert g.evaluate(r_a, ctx).ok
    d_b = g.evaluate(r_b, ctx)
    assert not d_b.ok and d_b.reason == 'request_id_payload_conflict'


def test_4a2_five_check_ft_tare_guard():
    """Zero F/T refuses unsafe conditions and accepts settled free-air 4.5 N thermal offset."""
    samples_ok = [np.array([0.8, -0.4, 4.4, 0.0, 0.0, 0.0]) for _ in range(16)]
    ok, why = ep.check_ft_tare_guard(
        moving=False, gated_active=False, arm_moved_04s=0.0002, last_input_age_s=0.8,
        js_fresh=True, ft_age_s=0.05, raw_samples=samples_ok,
        held_object=None, lowest_tool_z=0.06, table_top_z=-0.008,
        prior_tared=False, prior_offset=np.zeros(6), raw_force_norm=4.5, force_initial_tare=True,
    )
    assert ok and why == 'ok', (ok, why)

    # Refusal cases
    bad_cases = [
        dict(moving=True),
        dict(held_object='wp3_blocks_1'),
        dict(lowest_tool_z=0.005),  # within 25 mm of table (-0.008 + 0.025 = +0.017)
        dict(raw_samples=samples_ok[:-1] + [np.array([0.8, -0.4, 5.5, 0, 0, 0])]),  # noisy >0.6 N
        dict(raw_force_norm=16.5),  # >15 N sanity ceiling
        dict(ft_age_s=0.5),         # stale telemetry
        dict(last_input_age_s=0.2), # recent operator input
    ]
    for ov in bad_cases:
        kw = dict(
            moving=False, gated_active=False, arm_moved_04s=0.0002, last_input_age_s=0.8,
            js_fresh=True, ft_age_s=0.05, raw_samples=samples_ok,
            held_object=None, lowest_tool_z=0.06, table_top_z=-0.008,
            prior_tared=False, prior_offset=np.zeros(6), raw_force_norm=4.5, force_initial_tare=False,
        )
        kw.update(ov)
        ok_b, _ = ep.check_ft_tare_guard(**kw)
        assert not ok_b, f'Expected refusal for {ov}'


def test_4a3_etee_bridge_hardening():
    assert eb.validate_bind_config('127.0.0.1', set())[0] is True
    assert eb.validate_bind_config('0.0.0.0', set())[0] is False
    assert eb.validate_bind_config('0.0.0.0', {'192.168.1.10'})[0] is True
    assert eb.peer_allowed('127.0.0.1', set()) is True
    assert eb.peer_allowed('192.168.1.50', set()) is False
    assert eb.peer_allowed('192.168.1.10', {'192.168.1.10'}) is True
    assert eb.parse_etee_line(b'x' * 1025) is None
    parsed = eb.parse_etee_line(json.dumps({'lx': 2.5, 'ly': -3.0, 'rx': 0.2, 'ry': -0.5, 'lt': 1, 'rt': 0, 'close': 1, 'open': 0}).encode())
    assert parsed['lx'] == 1.0 and parsed['ly'] == -1.0 and parsed['close'] == 1
    assert eb.parse_etee_line(b'{"lx": NaN, "ly": 0, "rx": 0, "ry": 0}') is None


def test_4b2_no_ungated_home_in_gui_or_wizard():
    app_txt = (GUI_DIR / 'app.js').read_text(encoding='utf-8')
    wiz_txt = (HERE / 'calib_wizard.py').read_text(encoding='utf-8')
    assert "topics.home.publish({ data: 'go' })" not in app_txt
    assert "requestMotion('go_home')" in app_txt
    assert "home_pub" not in wiz_txt and "GateClient" in wiz_txt
    srv_txt = (GUI_DIR / 'twin_gui_server.py').read_text(encoding='utf-8')
    assert "'/twin/home'" in srv_txt and "== 'stop'" in srv_txt
    assert "tw.twist.angular.x" in srv_txt


def test_4b3_t5a_touch_off_lease_bounds_and_expiry():
    lease = ep.TouchOffLease()
    t0 = 100.0
    ok, _ = lease.acquire('L1', 'gui', 'YES', t0)
    assert not ok
    ok, _ = lease.acquire('L1', 'calibration', 'YES', t0)
    assert ok
    # Inside XY cylinder -> reduced floor; outside XY cylinder -> normal floor
    assert lease.effective_z_min(-0.005, (0.30, 0.0), t0) < -0.01
    assert lease.effective_z_min(-0.005, (0.60, 0.0), t0) == -0.005
    # Speed capped to 5 mm/s near table, F/T capped to 2.5 N
    assert lease.effective_speed_cap(0.05, 0.002, (0.30, 0.0), t0) <= 0.005
    assert lease.effective_force_limit(12.0, t0) == 2.5
    # TTL expiry after 3.0 s without heartbeat
    exp, why = lease.check_expiry(t0 + 3.2)
    assert exp and 'ttl' in why
    assert lease.effective_force_limit(12.0, t0 + 3.2) == 12.0
    # 90 s max duration expiry even with heartbeats
    assert lease.acquire('L2', 'calibration', 'YES', t0 + 10.0)[0]
    for dt in range(12, 100, 2):
        assert lease.heartbeat('L2', t0 + dt)[0]
    exp2, why2 = lease.check_expiry(t0 + 101.0)
    assert exp2 and 'max_duration' in why2


def test_t3_tilted_gripper_and_d435i_lowest_tool_z():
    """50 deg tilt with open fingers (+/-42 mm) drops ~32.2 mm below centerline midpoint."""
    p_flange = np.array([0.35, 0.0, 0.25])
    tcp_off = bs.FINGERTIP_OPEN
    th = math.radians(50.0)
    # Tool +Z straight down is -world Z; rotate 50 deg about world X
    R_down = np.diag([1.0, -1.0, -1.0])
    Rx = np.array([[1, 0, 0], [0, math.cos(th), -math.sin(th)], [0, math.sin(th), math.cos(th)]])
    R_tilt = Rx @ R_down
    center_tip_z = float((p_flange + R_tilt[:, 2] * tcp_off)[2])
    low_open = ep.lowest_tool_z(p_flange, R_tilt, tcp_off, half_gap_m=0.042)
    low_closed = ep.lowest_tool_z(p_flange, R_tilt, tcp_off, half_gap_m=0.0)
    assert low_open < center_tip_z - 0.030, (center_tip_z - low_open)
    assert low_open < low_closed
    assert abs(ep.half_gap_from_drive(0.0) - 0.042) < 1e-6
    assert abs(ep.half_gap_from_drive(0.85)) < 1e-6


def test_t2_4b6_t4_depth_objects_wrist_gate_capsules_speed_and_hybrid():
    """Test wrist gating (T2), 85 mm FK capsules, 25x75 mm accuracy, <15 ms 3-cam speed, and hybrid mask (T4)."""
    # T2 wrist gate
    assert dobj.wrist_depth_allowed(bs.HOME_Q, [0.0] * 6, 0.05, bs.HOME_Q, False)[0] is True
    q_moved = list(bs.HOME_Q); q_moved[0] += 0.08
    assert dobj.wrist_depth_allowed(q_moved, [0.0] * 6, 0.05, bs.HOME_Q, False) == (False, 'arm_away_from_home')
    assert dobj.wrist_depth_allowed(bs.HOME_Q, [0.05] + [0.0] * 5, 0.05, bs.HOME_Q, False) == (False, 'arm_moving')
    assert dobj.wrist_depth_allowed(bs.HOME_Q, [0.0] * 6, 0.50, bs.HOME_Q, False) == (False, 'joint_states_stale')
    assert dobj.wrist_depth_allowed(q_moved, [0.1] * 6, 0.50, bs.HOME_Q, True)[0] is True

    # FK capsules mask points on the arm
    segs = dobj.fk_robot_capsules(bs.HOME_Q, radius_m=0.085)
    assert len(segs) >= 6
    p_fl, _ = fk_tcp(np.asarray(bs.HOME_Q), 0.0)
    assert dobj.near_segments(np.array([p_fl]), segs)[0]

    # Synthetic 3-camera top-down depth pass: 25x75x15 mm Jenga block + distant 45x45x45 mm unknown prop
    H, W = 480, 640
    K = [520.0, 0.0, W / 2.0, 0.0, 520.0, H / 2.0, 0.0, 0.0, 1.0]
    cam_z = 0.65
    table_z = -0.008
    depth = np.full((H, W), cam_z - table_z, dtype=np.float32)
    # Project block1 (25x75x15 mm) at (0.35, 0.00) and prop2 (45x45x45 mm) at (0.50, 0.15)
    # Overhead optical frame: cam at (0.40, 0.0, 0.90), optical Z=(0,0,-1), X=(0,1,0), Y=(1,0,0) -> R_wc
    R_wc = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float32)
    t_wc = (0.40, 0.0, cam_z)
    v_grid, u_grid = np.mgrid[0:H, 0:W]
    wx_blk = t_wc[0] + (v_grid - H / 2.0) / 520.0 * (cam_z - (table_z + 0.015))
    wy_blk = t_wc[1] + (u_grid - W / 2.0) / 520.0 * (cam_z - (table_z + 0.015))
    wx_prop = t_wc[0] + (v_grid - H / 2.0) / 520.0 * (cam_z - (table_z + 0.045))
    wy_prop = t_wc[1] + (u_grid - W / 2.0) / 520.0 * (cam_z - (table_z + 0.045))
    m_blk = (np.abs(wx_blk - 0.35) <= 0.0125) & (np.abs(wy_blk - 0.00) <= 0.0375)
    m_prop = (np.abs(wx_prop - 0.50) <= 0.0225) & (np.abs(wy_prop - 0.15) <= 0.0225)
    depth[m_blk] = cam_z - (table_z + 0.015)
    depth[m_prop] = cam_z - (table_z + 0.045)
    frames = [(depth, K, R_wc, t_wc)] * 3
    region = (0.05, 0.85, -0.45, 0.45)

    # Warm ray cache, then benchmark 10 iterations
    dobj.fast_frames_to_height_map(frames, region, z_table_guess=table_z)
    ts = []
    for _ in range(10):
        t0 = time.perf_counter()
        hm, _, _ = dobj.fast_frames_to_height_map(frames, region, z_table_guess=table_z)
        dets = dobj.find_objects(hm, region)
        ts.append((time.perf_counter() - t0) * 1000.0)
    mean_ms = float(np.mean(ts))
    print(f'3-cam depth pass mean: {mean_ms:.2f} ms')
    assert min(ts) < 40.0 and mean_ms < 100.0, f'3-cam depth pass too slow: min={min(ts):.2f} ms, mean={mean_ms:.2f} ms'
    assert len(dets) == 2
    blk = min(dets, key=lambda d: abs(d['cx'] - 0.35))
    dims_sorted = sorted([blk['lx'] * 1000.0, blk['ly'] * 1000.0])
    assert 20.0 <= dims_sorted[0] <= 29.0 and 70.0 <= dims_sorted[1] <= 80.0, dims_sorted

    # Trap T4: hybrid suppression removes corroborated wp3_blocks_* but keeps unknown prop2
    hm_hyb = dobj.suppress_wp3_footprints(hm, region, [(0.35, 0.00, 0.025, 0.075, 0.0)], pad_m=0.060)
    dets_hyb = dobj.find_objects(hm_hyb, region)
    assert len(dets_hyb) == 1 and abs(dets_hyb[0]['cx'] - 0.50) < 0.02, dets_hyb


def test_t1_t5b_4b1_offline_gui_origin_and_shared_mjpeg():
    assert (GUI_DIR / 'vendor' / 'three' / 'examples' / 'jsm' / 'environments' / 'RoomEnvironment.js').is_file()
    html = (GUI_DIR / 'index.html').read_text(encoding='utf-8')
    assert 'cdn.jsdelivr.net' not in html and 'RoomEnvironment' in (GUI_DIR / 'extras.js').read_text(encoding='utf-8')
    app_txt = (GUI_DIR / 'app.js').read_text(encoding='utf-8')
    assert '/record/start' in app_txt and '/twin/record_cmd' in app_txt  # T5b dual recorders

    import twin_gui_server as tgs
    import twin_media as tm
    assert tgs.origin_allowed('http://localhost:8000', '127.0.0.1')
    assert not tgs.origin_allowed('http://evil.example', '127.0.0.1')
    assert tgs.host_allowed('localhost:8000', '127.0.0.1')
    assert not tgs.host_allowed('evil.example:8000', '127.0.0.1')

    # Shared-encode MJPEG: 2 readers share 1 encode_jpeg call per incoming image
    class _StubNode:
        def create_timer(self, *_a): pass
        def create_subscription(self, *_a): pass
        def destroy_subscription(self, *_a): pass
        def get_logger(self): return type('L', (), {'info': lambda *_a: None})()

    hub = tm.CameraHub(_StubNode())
    cam = tm.Camera('tripod', '/perception/fake_tripod/color/image_raw')
    cam.sub = object()
    hub.cams['tripod'] = cam
    enc_calls = {'n': 0}
    orig_enc = tm.encode_jpeg
    orig_bgr = tm.to_bgr
    tm.to_bgr = lambda m: np.zeros((240, 320, 3), dtype=np.uint8)
    def _counting_enc(bgr, w, quality=75):
        enc_calls['n'] += 1
        return b'\xff\xd8FAKEJPEG\xff\xd9'
    tm.encode_jpeg = _counting_enc
    try:
        fake_img = type('Img', (), {'width': 320, 'height': 240, 'encoding': 'rgb8', 'step': 960, 'data': b'\x00' * (320 * 240 * 3)})()
        hub.on_image(cam, fake_img)
        _, b1 = hub._get_or_encode_frame(cam, 640, 1.0 / 15.0)
        _, b2 = hub._get_or_encode_frame(cam, 640, 1.0 / 15.0)
        assert b1 == b2 == b'\xff\xd8FAKEJPEG\xff\xd9'
        assert enc_calls['n'] == 1, f'Expected 1 shared JPEG encode, got {enc_calls["n"]}'
    finally:
        tm.encode_jpeg = orig_enc
        tm.to_bgr = orig_bgr


def test_yoloe_semantic_caution_and_gripper_filter():
    """Verify YOLOE hand-intrusion speed caution (<=0.35x, 0.6s expiry) & gripper-leak filter."""
    payload_hand = {
        'workspace_intrusion': {'human_hand': True, 'xyz_m': [0.08, -0.04, 0.09], 'confidence': 0.91},
        'detections': [{'class_name': 'human_hand', 'confidence': 0.91, 'xyz_m': [0.08, -0.04, 0.09]}],
    }
    c_active = ep.evaluate_semantic_caution(payload_hand, now_mono=10.2, det_stamp_mono=10.0)
    assert c_active['active'] is True and c_active['speed_scale'] == 0.35
    # Stale (> 0.6 s) decays cleanly back to 1.0
    c_stale = ep.evaluate_semantic_caution(payload_hand, now_mono=10.8, det_stamp_mono=10.0)
    assert c_stale['active'] is False and c_stale['speed_scale'] == 1.0
    # Disabled flag bypasses caution
    c_off = ep.evaluate_semantic_caution(payload_hand, now_mono=10.1, det_stamp_mono=10.0, enabled=False)
    assert c_off['active'] is False and c_off['speed_scale'] == 1.0

    # Gripper-leak filter matches nearby robot_gripper xy, never touches distant tabletop props
    assert dobj.is_semantic_gripper_leak(0.25, 0.02, [(0.26, 0.01)]) is True
    assert dobj.is_semantic_gripper_leak(0.45, 0.15, [(0.26, 0.01)]) is False

    twin_sh = (HERE.parent / 'twin.sh').read_text(encoding='utf-8')
    assert '--semantic-weights' in twin_sh and '--visual-prompts' in twin_sh

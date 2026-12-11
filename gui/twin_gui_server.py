#!/usr/bin/env python3
"""Web + Binary Point-Cloud + MJPEG Server for the Digital Twin GUI (merged v6 + v8).

Serves on HTTP port 8000 (configurable via --port, bound to 127.0.0.1 by default):
  /                        the GUI (index.html, style.css, app.js, scene3d.js, extras.js, cameras.js, sounds.js, vendor/*)
  /robot.urdf              robot URDF from /robot_description (auto-augmented with physical wrist stack if absent)
  /pkg/<pkg>/<path>        ROS package meshes (STL/DAE)
  /scene.json              MoveIt planning scene boxes in `world` frame (with local_pos/local_quat for held blocks)
  /calib_frustums.json     live TF poses of wrist_link, tripod_link, third_link, jenga_table, gripper_fiducial_link
  /cameras.json            discovered ROS colour cameras
  /stream/<cam>.mjpg       shared-encode MJPEG stream (<= 15 Hz, <= 4 concurrent clients per camera)
  /overlay/<cam>.json      projected blocks & fingertip in camera image pixels
  /health.json             live joint-state rate/age, tracking error, response & plan times
  /record/start|stop       instant session recorder (~/twin_recordings/*.jsonl + .csv)
  /recordings.json         list recorded sessions
  /recordings/<file>       download a session recording
  ws://.../ws/pointcloud   binary WP3C v1/v2 3-camera stitched environment stream (also on --pc-port 9091)
  ws://.../ws/ros          built-in allow-listed rosbridge-v2 JSON WebSocket (default transport)
"""
from __future__ import annotations

from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import argparse
import json
import math
import mimetypes
import os
import re
import signal
import socket
import struct
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse
import uuid

import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState, Joy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float32MultiArray, String, UInt8MultiArray
from tf2_ros import Buffer, TransformListener

import twin_media
from ws_stdlib import WSClientHub, websocket_accept_key

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD = 'world'
WP3C_MAGIC = b'WP3C'
WP3C_HDR_FMT = '<4sBBHIffffffI'                 # v1, 40 B
WP3C_HDR_SIZE = struct.calcsize(WP3C_HDR_FMT)
WP3C_V2_HDR_FMT = '<4sBBHIffffffIIQiBBH'        # v2, 60 B
WP3C_V2_HDR_SIZE = struct.calcsize(WP3C_V2_HDR_FMT)
WP3C_MAX_BYTES = 4_000_000

LOOPBACK_HOSTS = ('127.0.0.1', 'localhost', '::1')
ALLOWED_ORIGIN_HOSTS: set[str] = {'localhost', '127.0.0.1', '[::1]', '::1'}
BIND_ADDR = '127.0.0.1'


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def mat_from_pq(p, q):
    x, y, z, w = q
    n = (x * x + y * y + z * z + w * w) ** 0.5 or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)
    T = np.eye(4, dtype=np.float32)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(p, dtype=np.float32)
    return T


def compose(p1, q1, p2, q2):
    r = quat_rotate(q1, p2)
    return (p1[0] + r[0], p1[1] + r[1], p1[2] + r[2]), quat_mul(q1, q2)


def pose_tuple(p):
    q = (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
    if q == (0.0, 0.0, 0.0, 0.0):
        q = (0.0, 0.0, 0.0, 1.0)
    return (p.position.x, p.position.y, p.position.z), q


def rewrite_mesh_paths(urdf: str) -> str:
    return re.sub(r'file://[^"\']*?/share/([^/"\']+)/', r'package://\1/', urdf)


def augment_urdf_wrist_stack_if_missing(urdf: str) -> str:
    """Inject physical F/T + bracket + wrist_link + front fiducial into /robot.urdf if xarm_ws was unpatched."""
    if 'uf_ft_sensor_link' in urdf or 'tool_extension' in urdf:
        return urdf
    pat = re.compile(
        r'<joint\s+name="([^"]*gripper_fix)"\s+type="fixed">\s*'
        r'<parent\s+link="([^"]+)"\s*/>\s*'
        r'<child\s+link="([^"]*xarm_gripper_base_link)"\s*/>\s*'
        r'<origin([^>]*)/\s*>\s*'
        r'</joint>',
        re.DOTALL,
    )
    m = pat.search(urdf)
    if not m:
        return urdf
    j_name, parent_link, child_link, origin_attrs = m.groups()
    prefix = child_link[:-len('xarm_gripper_base_link')]
    stack = f"""
  <link name="{prefix}uf_ft_sensor_link">
    <visual>
      <origin xyz="0 0 0.02925" rpy="0 0 0"/>
      <geometry><cylinder radius="0.0375" length="0.0735"/></geometry>
      <material name="{prefix}FTDarkMetal"><color rgba="0.34 0.36 0.40 1"/></material>
    </visual>
  </link>
  <joint name="{prefix}uf_ft_sensor_fix" type="fixed">
    <parent link="{parent_link}"/>
    <child link="{prefix}uf_ft_sensor_link"/>
    <origin{origin_attrs}/>
  </joint>
  <link name="{prefix}d435i_bracket">
    <visual>
      <origin xyz="0.03875 0 -0.002" rpy="0 0 0"/>
      <geometry><box size="0.0775 0.061 0.004"/></geometry>
      <material name="{prefix}BracketBlack"><color rgba="0.08 0.08 0.09 1"/></material>
    </visual>
  </link>
  <joint name="{prefix}d435i_bracket_fix" type="fixed">
    <parent link="{prefix}uf_ft_sensor_link"/>
    <child link="{prefix}d435i_bracket"/>
    <origin xyz="0 0 0.066" rpy="0 0 0"/>
  </joint>
  <link name="{prefix}wrist_link">
    <visual>
      <origin xyz="-0.0082 -0.0175 0" rpy="0 0 0"/>
      <geometry><box size="0.025 0.090 0.025"/></geometry>
      <material name="{prefix}RealSenseSilver"><color rgba="0.72 0.73 0.76 1"/></material>
    </visual>
  </link>
  <joint name="{prefix}wrist_mount_joint" type="fixed">
    <parent link="{prefix}d435i_bracket"/>
    <child link="{prefix}wrist_link"/>
    <origin xyz="0.0675 -0.0175 0.0207" rpy="3.14159 -1.570796 0"/>
  </joint>
  <joint name="{j_name}" type="fixed">
    <parent link="{prefix}uf_ft_sensor_link"/>
    <child link="{child_link}"/>
    <origin xyz="0 0 0.066" rpy="0 0 0"/>
  </joint>
  <link name="{prefix}gripper_fiducial_link">
    <visual>
      <origin xyz="0 0 -0.0006" rpy="0 0 0"/>
      <geometry><box size="0.044 0.044 0.0012"/></geometry>
      <material name="{prefix}FiducialWhite"><color rgba="0.96 0.96 0.96 1"/></material>
    </visual>
  </link>
  <joint name="{prefix}gripper_fiducial_fix" type="fixed">
    <parent link="{child_link}"/>
    <child link="{prefix}gripper_fiducial_link"/>
    <origin xyz="0.0206 0 0.055" rpy="1.5707963 0 1.5707963"/>
  </joint>"""
    return urdf[:m.start()] + stack + urdf[m.end():]


def transform_wp3c_to_world(payload: bytes, T_world_table: np.ndarray) -> bytes:
    """If WP3C packet is in jenga_table (flags bit0 == 0), transform XYZ & normals into world."""
    if len(payload) < WP3C_HDR_SIZE or payload[:4] != WP3C_MAGIC:
        return payload
    v2 = payload[4] >= 2
    fmt, hsz = (WP3C_V2_HDR_FMT, WP3C_V2_HDR_SIZE) if v2 else (WP3C_HDR_FMT, WP3C_HDR_SIZE)
    if len(payload) < hsz:
        return payload
    fields = struct.unpack(fmt, payload[:hsz])
    magic, ver, mode_id, flags, n, x0, y0, z0, x1, y1, z1, n_tris = fields[:12]
    tail = fields[12:]
    if (flags & 0x01) != 0 or n == 0:
        return payload

    dt = np.dtype([
        ('x', '<u2'), ('y', '<u2'), ('z', '<u2'),
        ('r', 'u1'), ('g', 'u1'), ('b', 'u1'),
        ('nx', 'i1'), ('ny', 'i1'), ('conf_nz', 'u1'),
    ])
    pt_end = hsz + n * dt.itemsize
    if len(payload) < pt_end:
        return payload
    rec = np.frombuffer(payload[hsz:pt_end], dtype=dt).copy()
    bmin = np.array([x0, y0, z0], dtype=np.float32)
    span = np.array([x1 - x0, y1 - y0, z1 - z0], dtype=np.float32)
    pts = bmin + (np.column_stack((rec['x'], rec['y'], rec['z'])).astype(np.float32) / 65535.0) * span

    R = T_world_table[:3, :3].astype(np.float32)
    t = T_world_table[:3, 3].astype(np.float32)
    pts_w = pts @ R.T + t

    nx = rec['nx'].astype(np.float32) / 127.0
    ny = rec['ny'].astype(np.float32) / 127.0
    nz_mag = np.sqrt(np.maximum(0.0, 1.0 - nx * nx - ny * ny))
    nz = np.where((rec['conf_nz'] & 0x80) != 0, -nz_mag, nz_mag)
    nrm_w = np.column_stack((nx, ny, nz)) @ R.T

    wmin = pts_w.min(axis=0)
    wmax = np.maximum(pts_w.max(axis=0), wmin + 1e-3)
    q_xyz = np.clip(np.rint((pts_w - wmin) / (wmax - wmin) * 65535.0), 0, 65535).astype('<u2')
    rec['x'], rec['y'], rec['z'] = q_xyz[:, 0], q_xyz[:, 1], q_xyz[:, 2]
    rec['nx'] = np.clip(np.rint(nrm_w[:, 0] * 127.0), -127, 127).astype(np.int8)
    rec['ny'] = np.clip(np.rint(nrm_w[:, 1] * 127.0), -127, 127).astype(np.int8)
    conf7 = rec['conf_nz'] & 0x7F
    rec['conf_nz'] = conf7 | np.where(nrm_w[:, 2] < 0.0, np.uint8(0x80), np.uint8(0))

    hdr = struct.pack(
        fmt, magic, ver, mode_id, flags | 0x01, n,
        float(wmin[0]), float(wmin[1]), float(wmin[2]),
        float(wmax[0]), float(wmax[1]), float(wmax[2]), n_tris, *tail,
    )
    return hdr + rec.tobytes() + payload[pt_end:]


def _finite_float(val: Any) -> float | None:
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


CALIB_ANSWER_WORDS = frozenset({'wrist', 'tripod', 'third', 'r', 'b'})


def rc_state(session_text: str | None) -> dict[str, Any]:
    """Backend view for the mode banner + calibration panel: run mode from twin.sh, latest calib session."""
    mode = (os.environ.get('TWIN_MODE') or '').strip().lower()
    manifest = {}
    mpath = os.environ.get('TWIN_RUN_MANIFEST', '')
    if mpath and os.path.isfile(mpath):
        try:
            manifest = json.load(open(mpath, encoding='utf-8'))
        except (OSError, ValueError):
            manifest = {}
    if not mode:
        mode = 'replay' if manifest.get('replay') else (manifest.get('mode') or 'unknown')
    try:
        session = json.loads(session_text) if session_text else None
    except ValueError:
        session = None
    return {'mode': mode.upper(), 'run_id': manifest.get('run_id'), 'manifest': bool(manifest),
            'simulation_only': mode == 'sim' and manifest.get('live') is False,
            'fake_cameras': manifest.get('fake_cameras') is True,
            'calib_session': session,
            'calib_session_note': None if session else 'calibration session unavailable (calib_launcher not running)'}


def note_wp3_health(node, data) -> None:
    """Keep the last WP3 health (camera health) and every fallback/primary/epoch change, for the run summary."""
    try:
        d = json.loads(data) if isinstance(data, str) else None
    except ValueError:
        return
    if not isinstance(d, dict):
        return
    node.rc_wp3_health = {'t_wall': time.time(), 'camera_health': d.get('camera_health'),
                          'calibration_epoch': d.get('calibration_epoch'), 'status': d.get('status')}
    key = (d.get('fallback_mode'), d.get('primary_role'), d.get('calibration_epoch'))
    tr = node.__dict__.setdefault('rc_transitions', [])
    if not tr or tr[-1]['key'] != list(key):
        tr.append({'t_wall': round(time.time(), 3), 'key': list(key), 'fallback_mode': key[0], 'primary_role': key[1],
                   'calibration_epoch': key[2]})
        del tr[:-200]


def run_summary(node) -> dict[str, Any]:
    """Compact run summary from telemetry the server already has (manifest, calib session, WP3 health, health)."""
    st = rc_state(getattr(node, 'calib_session_text', None))
    manifest = {}
    mp = os.environ.get('TWIN_RUN_MANIFEST', '')
    if mp and os.path.isfile(mp):
        try:
            manifest = json.load(open(mp, encoding='utf-8'))
        except (OSError, ValueError):
            pass
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        import subprocess
        twin_commit = subprocess.run(['git', '-C', here, 'rev-parse', '--short', 'HEAD'], capture_output=True,
                                     text=True, timeout=3).stdout.strip() or None
    except Exception:                                      # noqa: BLE001
        twin_commit = None
    sess = st.get('calib_session') or {}
    wh = getattr(node, 'rc_wp3_health', None) or {}
    return {
        'schema': 'twin_run_summary_v1', 'generated_wall': round(time.time(), 3),
        'commits': {'twin': twin_commit, 'wp3': manifest.get('wp3_commit'), 'wp3_branch': manifest.get('wp3_branch')},
        'mode': st['mode'], 'run_id': manifest.get('run_id'), 'ros_domain_id': manifest.get('ros_domain_id'),
        'perception': manifest.get('perception'), 'gpu_mode': manifest.get('gpu_mode'),
        'active_fits': sess.get('fits') or 'calibration session unavailable',
        'calibration_session': {k: sess.get(k) for k in ('state', 'run_id', 'step', 'n_steps', 'waiting_for',
                                                         'started', 'updated', 'history')} if sess else None,
        'camera_health': wh.get('camera_health') if wh else 'WP3 health not received',
        'wp3_calibration_epoch': wh.get('calibration_epoch'),
        'fallback_transitions': getattr(node, 'rc_transitions', []),
        'twin_health': node.health.snapshot() if getattr(node, 'health', None) else None,
    }


def run_summary_markdown(s: dict[str, Any]) -> str:
    fits = s['active_fits'] if isinstance(s['active_fits'], dict) else {}
    lines = [f"# Run summary {s.get('run_id') or ''}", '',
             f"- Mode: **{s['mode']}**, domain {s.get('ros_domain_id')}, perception {s.get('perception')}, gpu {s.get('gpu_mode')}",
             f"- Commits: twin `{s['commits']['twin']}`, WP3 `{s['commits']['wp3']}` ({s['commits']['wp3_branch']})"]
    for k in ('camera', 'table'):
        f = fits.get(k) or {}
        lines.append(f"- {k} fit: {f.get('name') or f.get('file') or 'none'}; ack: {f.get('ack', 'unavailable')}"
                     + (' — **MANUAL TABLE**' if f.get('manual') else ''))
    cs = s.get('calibration_session') or {}
    lines.append(f"- Calibration session: {cs.get('state')} (run {cs.get('run_id')}, step {cs.get('step')}/{cs.get('n_steps')})")
    lines.append(f"- WP3 calibration_epoch: {s.get('wp3_calibration_epoch')}")
    ch = s.get('camera_health')
    if isinstance(ch, dict):
        lines.append('- Camera health: ' + ', '.join(f"{r}={(v or {}).get('status')}" for r, v in ch.items()))
    else:
        lines.append(f'- Camera health: {ch}')
    lines.append(f"- Fallback/primary/epoch transitions: {len(s['fallback_transitions'])}")
    for t in s['fallback_transitions'][-10:]:
        lines.append(f"  - {time.strftime('%H:%M:%S', time.localtime(t['t_wall']))} fallback={t['fallback_mode']} "
                     f"primary={t['primary_role']} epoch={t['calibration_epoch']}")
    return '\n'.join(lines) + '\n'


def calib_wizard_message(val: Any) -> str | None:
    """What a browser may send to calib_wizard.py on /twin/calib: capture/next/ok, or 'answer:<words>' where every
    word is a camera role (corner-0 flips) or r / b (redo / back). Anything else is dropped."""
    s = str(val or '').strip()
    if s in ('capture', 'next', 'ok'):
        return s
    if not s.lower().startswith('answer:') or len(s) > 64:
        return None
    words = s[len('answer:'):].lower().split()
    if not words or len(words) > 3 or any(w not in CALIB_ANSWER_WORDS for w in words):
        return None
    return 'answer:' + ' '.join(words)


class SceneNode(Node):
    def __init__(self, pc_hub: WSClientHub, ros_hub: WSClientHub, *, transform_cloud_world: bool = False):
        super().__init__('twin_gui_server')
        self.pc_hub = pc_hub
        self.ros_hub = ros_hub
        self.transform_cloud_world = bool(transform_cloud_world)
        self.urdf = None
        self.scene = {'objects': [], 'stamp': 0.0, 'ok': False}
        self.frustums = {'frames': {}, 'ok': False}
        self._last_scene_sig = ''
        self._last_frustums_sig = ''
        self.lock = threading.Lock()
        self._latched: dict[str, str] = {}

        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/robot_description', self.on_description, qos_tl)
        self.cli = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pending = None
        self.create_timer(0.25, self.poll)
        self.create_timer(0.25, self.poll_frustums)
        twin_media.attach(self)

        # Binary point-cloud subscription
        qos_pc = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(UInt8MultiArray, '/wp3_live/stitched_cloud_bin', self.on_stitched_cloud, qos_pc)

        # Allowlist: the ONLY topics a browser may publish to. Motion requests are rebuilt by the server below.
        self._pubs = {
            '/twin/cmd_vel': self.create_publisher(TwistStamped, '/twin/cmd_vel', 10),
            '/twin/gripper_cmd': self.create_publisher(String, '/twin/gripper_cmd', 10),
            '/twin/calib_cmd': self.create_publisher(String, '/twin/calib_cmd', 10),
            '/twin/envelope_cmd': self.create_publisher(String, '/twin/envelope_cmd', 10),
            '/twin/ft_tare': self.create_publisher(String, '/twin/ft_tare', 10),
            '/twin/ghost_cmd': self.create_publisher(String, '/twin/ghost_cmd', 10),
            '/twin/target_slots': self.create_publisher(String, '/twin/target_slots', 10),
            '/twin/motion_request': self.create_publisher(String, '/twin/motion_request', 10),
            '/twin/record_cmd': self.create_publisher(String, '/twin/record_cmd', 10),
        }
        # Additional bounded allow-listed topics for joint jog, calib wizard step, and stop-only home cancel
        for _topic, _msg_cls in (
            ('/twin/joint_jog', Float32MultiArray),
            ('/twin/calib', String),
            ('/twin/home', String),
        ):
            self._pubs[_topic] = self.create_publisher(_msg_cls, _topic, 10)

        self._last_js_fwd = 0.0
        self.create_subscription(JointState, '/joint_states', self._fwd_js, 20)
        self.create_subscription(String, '/twin/table_calibration',
                                 lambda m: self._fwd_json('/twin/table_calibration', {'data': m.data}), qos_tl)
        # RC 4 Dec: the launcher's wizard/calibration session is the single source of truth the GUI renders
        self.calib_session_text = None

        def _on_session(m):
            self.calib_session_text = m.data
            self._fwd_json('/twin/calib_session', {'data': m.data})
        self.create_subscription(String, '/twin/calib_session', _on_session, qos_tl)
        for tname in (
            '/twin/state', '/twin/object_events', '/twin/events', '/twin/calib_prompt',
            '/twin/calibration_status', '/twin/ft_wrench', '/twin/ghost_trajectory',
            '/twin/intent_preview', '/twin/motion_result', '/twin/record_status',
            '/wp3_live/gpu_detections', '/wp3_live/object_boundaries', '/wp3_live/health',
        ):
            self.create_subscription(String, tname, lambda m, t=tname: self._fwd_json(t, {'data': m.data}), 10)
        self.create_subscription(Joy, '/etee/joy', self._fwd_joy, 10)
        self.create_subscription(Float32MultiArray, '/etee/accel',
                                 lambda m: self._fwd_json('/etee/accel', {'data': list(m.data)}), 10)
        self.create_subscription(Float32MultiArray, '/etee/orientation',
                                 lambda m: self._fwd_json('/etee/orientation', {'data': list(m.data)}), 10)

    def _fwd_js(self, msg: JointState):
        if self.ros_hub.count() == 0:
            return
        now = time.monotonic()
        if now - self._last_js_fwd < 0.030:  # ~33 Hz to WebSocket GUI
            return
        self._last_js_fwd = now
        self._fwd_json('/joint_states', {'name': list(msg.name), 'position': [round(float(p), 5) for p in msg.position]})

    def _fwd_joy(self, msg: Joy):
        if self.ros_hub.count() == 0:
            return
        self._fwd_json('/etee/joy', {'axes': [float(a) for a in msg.axes], 'buttons': [int(b) for b in msg.buttons]})

    LATCHED = ('/twin/table_calibration', '/twin/calibration_status', '/twin/record_status',
               '/twin/gui_scene', '/twin/gui_frustums', '/twin/calib_prompt', '/twin/calib_session')

    def _fwd_json(self, topic_name: str, msg_dict: dict[str, Any]):
        text = json.dumps({'op': 'publish', 'topic': topic_name, 'msg': msg_dict})
        if topic_name == '/wp3_live/health':
            note_wp3_health(self, msg_dict.get('data'))
        if topic_name in self.LATCHED:
            self._latched[topic_name] = text
        if self.ros_hub.count() == 0:
            return
        self.ros_hub.broadcast_text(text)

    def latched_texts(self) -> list[str]:
        return list(self._latched.values())

    def handle_ros_ws_cmd(self, _client, text: str):
        try:
            d = json.loads(text)
        except Exception:
            return
        if not isinstance(d, dict) or d.get('op') != 'publish':
            return
        topic = d.get('topic', '')
        msg = d.get('msg', {})
        if not isinstance(msg, dict):
            return
        pub = self._pubs.get(topic)
        if pub is None:
            return

        if topic == '/twin/motion_request':
            try:
                inner = json.loads(str(msg.get('data', '{}')))
            except Exception:
                return
            if not isinstance(inner, dict):
                return
            kind = str(inner.get('kind', ''))
            if kind not in ('go_home', 'execute_preview'):
                return
            req = {'schema': 'twin_motion_request_v1', 'request_id': uuid.uuid4().hex, 'kind': kind,
                   'source': 'gui', 'stamp_wall': time.time(), 'approval': str(inner.get('approval', ''))[:8]}
            if kind == 'execute_preview':
                req['preview_id'] = str(inner.get('preview_id', ''))[:40]
            pub.publish(String(data=json.dumps(req)))
            return

        if topic == '/twin/cmd_vel':
            hdr = msg.get('header') or {}
            frame_id = str(hdr.get('frame_id', 'world')) if isinstance(hdr, dict) else 'world'
            if frame_id not in ('world', 'level'):
                return
            tw_in = msg.get('twist') or {}
            if not isinstance(tw_in, dict):
                return
            lin = tw_in.get('linear') or {}
            ang = tw_in.get('angular') or {}
            if not isinstance(lin, dict) or not isinstance(ang, dict):
                return
            lx = _finite_float(lin.get('x', 0.0))
            ly = _finite_float(lin.get('y', 0.0))
            lz = _finite_float(lin.get('z', 0.0))
            ax = _finite_float(ang.get('x', 0.0))
            ay = _finite_float(ang.get('y', 0.0))
            az = _finite_float(ang.get('z', 0.0))
            if None in (lx, ly, lz, ax, ay, az):
                return
            if max(abs(lx), abs(ly), abs(lz)) > 0.20 or max(abs(ax), abs(ay), abs(az)) > 1.0:
                return
            tw = TwistStamped()
            tw.header.frame_id = frame_id
            tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = lx, ly, lz
            tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = ax, ay, az
            pub.publish(tw)
            return

        if topic == '/twin/gripper_cmd':
            val = str(msg.get('data', ''))
            if val in ('open', 'close'):
                pub.publish(String(data=val))
            return

        if topic == '/twin/joint_jog':
            arr = msg.get('data')
            if not isinstance(arr, list) or len(arr) != 2:
                return
            jf = _finite_float(arr[0])
            vf = _finite_float(arr[1])
            if jf is None or vf is None:
                return
            j_idx = int(round(jf))
            if not (1 <= j_idx <= 6) or abs(vf) > 1.0:
                return
            pub.publish(Float32MultiArray(data=[float(j_idx), vf]))
            return

        if topic == '/twin/calib':
            val = calib_wizard_message(msg.get('data', ''))
            if val is not None:
                pub.publish(String(data=val))
            return

        if topic == '/twin/home':
            # Only 'stop' is allowed from /twin/home; 'go' / 'home' must go through /twin/motion_request
            if str(msg.get('data', '')) == 'stop':
                pub.publish(String(data='stop'))
            return

        pub.publish(String(data=str(msg.get('data', ''))))

    def on_stitched_cloud(self, msg: UInt8MultiArray):
        if self.pc_hub.count() == 0:
            return
        raw = bytes(msg.data)
        if len(raw) > WP3C_MAX_BYTES:
            return
        has_table_tf = 'jenga_table' in self.frustums.get('frames', {})
        if self.transform_cloud_world or not has_table_tf:
            try:
                p, q = self.link_pose('jenga_table')
                T_wt = mat_from_pq(p, q)
                raw = transform_wp3c_to_world(raw, T_wt)
            except Exception:
                pass
        self.pc_hub.broadcast_binary(raw)

    def on_description(self, msg):
        urdf = augment_urdf_wrist_stack_if_missing(rewrite_mesh_paths(msg.data))
        with self.lock:
            self.urdf = urdf
        self.get_logger().info(f'robot model received ({len(urdf)} characters)')

    def poll_frustums(self):
        frames = {}
        for name in ('wrist_link', 'tripod_link', 'third_link', 'jenga_table', 'gripper_fiducial_link'):
            try:
                p, q = self.link_pose(name)
                frames[name] = {'pos': [round(float(v), 5) for v in p], 'quat': [round(float(v), 6) for v in q]}
            except Exception:
                pass
        payload = {'frames': frames, 'ok': bool(frames)}
        with self.lock:
            self.frustums = payload
        sig = json.dumps(payload, separators=(',', ':'), sort_keys=True)
        if sig != self._last_frustums_sig:
            self._last_frustums_sig = sig
            self._fwd_json('/twin/gui_frustums', payload)

    def poll(self):
        if self.pending is not None and not self.pending.done():
            return
        if self.pending is not None:
            try:
                self.store(self.pending.result().scene)
            except Exception as e:
                self.get_logger().warning(f'scene: {e}')
            self.pending = None
        if not self.cli.service_is_ready():
            return
        req = GetPlanningScene.Request()
        req.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            | PlanningSceneComponents.OBJECT_COLORS
        )
        self.pending = self.cli.call_async(req)

    def link_pose(self, frame):
        if frame in ('', WORLD):
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
        t = self.tf.lookup_transform(WORLD, frame, Time())
        tr, ro = t.transform.translation, t.transform.rotation
        return (tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w)

    def boxes(self, obj, attached_to=None):
        out = []
        try:
            base = self.link_pose(obj.header.frame_id or attached_to or WORLD)
        except Exception:
            return out
        op = pose_tuple(obj.pose)
        p0, q0 = compose(base[0], base[1], op[0], op[1])
        for prim, pp in zip(obj.primitives, obj.primitive_poses):
            if prim.type != SolidPrimitive.BOX or len(prim.dimensions) < 3:
                continue
            p2, q2 = pose_tuple(pp)
            p, q = compose(p0, q0, p2, q2)
            o = {
                'id': obj.id, 'size': list(prim.dimensions[:3]),
                'pos': list(p), 'quat': list(q), 'held': attached_to is not None,
            }
            if attached_to is not None:
                if (obj.header.frame_id or attached_to) == attached_to:
                    lp, lq = compose(op[0], op[1], p2, q2)
                else:
                    try:
                        L = self.link_pose(attached_to)
                    except Exception:
                        L = None
                    if L is not None:
                        qi = (-L[1][0], -L[1][1], -L[1][2], L[1][3])
                        d = quat_rotate(qi, (p[0] - L[0][0], p[1] - L[0][1], p[2] - L[0][2]))
                        lp, lq = d, quat_mul(qi, q)
                    else:
                        lp = lq = None
                if lp is not None:
                    o['link'], o['local_pos'], o['local_quat'] = attached_to, list(lp), list(lq)
            out.append(o)
        return out

    def store(self, scene):
        colours = {c.id: [c.color.r, c.color.g, c.color.b, c.color.a] for c in scene.object_colors}
        objs = []
        for obj in scene.world.collision_objects:
            objs += self.boxes(obj)
        for aco in scene.robot_state.attached_collision_objects:
            objs += self.boxes(aco.object, attached_to=aco.link_name)
        for o in objs:
            if o['id'] in colours:
                o['colour'] = colours[o['id']]
        payload = {'objects': objs, 'stamp': self.get_clock().now().nanoseconds * 1e-9, 'ok': True}
        with self.lock:
            self.scene = payload
        sig = json.dumps(objs, separators=(',', ':'), sort_keys=True)
        if sig != self._last_scene_sig:
            self._last_scene_sig = sig
            self._fwd_json('/twin/gui_scene', payload)


NODE: SceneNode | None = None
PC_HUB = WSClientHub()
ROS_HUB = WSClientHub()


def origin_allowed(origin: str | None, peer_ip: str) -> bool:
    """Cross-site request / WebSocket hijacking guard."""
    if not origin:
        return peer_ip in ('127.0.0.1', '::1', '::ffff:127.0.0.1')
    try:
        host = (urlparse(origin).hostname or '').lower()
    except ValueError:
        return False
    return host in ALLOWED_ORIGIN_HOSTS


def host_allowed(host_hdr: str | None, bind_addr: str) -> bool:
    """When bound to loopback, reject DNS-rebinding Host headers outside ALLOWED_ORIGIN_HOSTS."""
    if bind_addr not in LOOPBACK_HOSTS or not host_hdr:
        return True
    h = host_hdr.strip()
    if h.startswith('::1'):
        hostname = '::1'
    else:
        try:
            hostname = (urlparse(f'http://{h}').hostname or '').lower()
        except ValueError:
            return False
    return hostname in ALLOWED_ORIGIN_HOSTS


def request_allowed(origin: str | None, host_hdr: str | None, peer_ip: str, bind_addr: str = BIND_ADDR) -> bool:
    """Validate Origin (if present) and loopback Host (if present) on every HTTP route."""
    if origin is not None and not origin_allowed(origin, peer_ip):
        return False
    if not host_allowed(host_hdr, bind_addr):
        return False
    return True


def _try_upgrade_ws(handler: SimpleHTTPRequestHandler, path: str) -> bool:
    if handler.headers.get('Upgrade', '').lower() != 'websocket':
        return False
    if not origin_allowed(handler.headers.get('Origin'), handler.client_address[0]) or not host_allowed(
            handler.headers.get('Host'), BIND_ADDR):
        handler.send_error(403, 'WebSocket origin or host not allowed')
        return True
    sec_key = handler.headers.get('Sec-WebSocket-Key')
    if not sec_key:
        handler.send_error(400, 'Missing Sec-WebSocket-Key')
        return True
    accept = websocket_accept_key(sec_key)
    handler.send_response(101, 'Switching Protocols')
    handler.send_header('Upgrade', 'websocket')
    handler.send_header('Connection', 'Upgrade')
    handler.send_header('Sec-WebSocket-Accept', accept)
    handler.end_headers()
    handler.close_connection = True
    sock = handler.connection
    if path == '/ws/ros':
        ROS_HUB.serve_client_loop(sock, on_text=NODE.handle_ros_ws_cmd if NODE else None,
                                  greeting=NODE.latched_texts() if NODE else ())
    else:
        PC_HUB.serve_client_loop(sock)
    return True


def _run_dedicated_ws_port(port: int, hub: WSClientHub, on_text=None, bind: str = '127.0.0.1'):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((bind, port))
    srv.listen(16)

    def _handle(conn: socket.socket, peer: str):
        try:
            conn.settimeout(5.0)
            raw = conn.recv(4096).decode('latin1', errors='replace')
            conn.settimeout(None)
            m = re.search(r'^Sec-WebSocket-Key:\s*(.+)$', raw, re.IGNORECASE | re.MULTILINE)
            o = re.search(r'^Origin:\s*(.+)$', raw, re.IGNORECASE | re.MULTILINE)
            h = re.search(r'^Host:\s*(.+)$', raw, re.IGNORECASE | re.MULTILINE)
            origin = o.group(1).strip() if o else None
            host_hdr = h.group(1).strip() if h else None
            if not m or not origin_allowed(origin, peer) or not host_allowed(host_hdr, bind):
                conn.sendall(b'HTTP/1.1 403 Forbidden\r\nContent-Length: 9\r\n\r\nForbidden')
                conn.close()
                return
            accept = websocket_accept_key(m.group(1).strip())
            resp = (
                'HTTP/1.1 101 Switching Protocols\r\n'
                'Upgrade: websocket\r\nConnection: Upgrade\r\n'
                f'Sec-WebSocket-Accept: {accept}\r\n\r\n'
            )
            conn.sendall(resp.encode('ascii'))
            hub.serve_client_loop(conn, on_text=on_text)
        except OSError:
            try:
                conn.close()
            except OSError:
                pass

    def _accept_loop():
        while True:
            try:
                c, addr = srv.accept()
                threading.Thread(target=_handle, args=(c, addr[0]), daemon=True).start()
            except OSError:
                break

    threading.Thread(target=_accept_loop, daemon=True).start()
    return srv


class Handler(SimpleHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def __init__(self, *a, **k):
        super().__init__(*a, directory=HERE, **k)

    def end_headers(self):
        if not getattr(self, '_nocache', False):
            self.send_header('Cache-Control', 'no-store, must-revalidate')
        super().end_headers()

    def log_message(self, fmt, *args):
        pass

    def send_bytes(self, data, ctype, code=200):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self._nocache = True
        self.end_headers()
        self._nocache = False
        self.wfile.write(data)

    def send_json(self, obj, code=200):
        return self.send_bytes(json.dumps(obj).encode(), 'application/json', code)

    def _check_http_security(self) -> bool:
        if not request_allowed(
                self.headers.get('Origin'),
                self.headers.get('Host'),
                self.client_address[0],
                BIND_ADDR,
        ):
            self.send_bytes(b'Forbidden', 'text/plain', 403)
            return False
        return True

    def stream(self, cid, q):
        if cid not in NODE.cameras.cams:
            return self.send_bytes(b'no such camera', 'text/plain', 404)
        if twin_media.cv2 is None and twin_media.PILImage is None:
            return self.send_bytes(b'no JPEG encoder: sudo apt install python3-opencv', 'text/plain', 503)
        acquired = NODE.cameras.try_acquire(cid)
        if not acquired:
            return self.send_bytes(b'camera stream client limit reached', 'text/plain', 503)
        fps = float(q.get('fps', ['12'])[0])
        width = int(q.get('w', ['640'])[0])
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self._nocache = True
        self.end_headers()
        self._nocache = False
        try:
            for data in NODE.cameras.frames(cid, fps, width, preacquired=True):
                if data is None:
                    continue
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                                 str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def do_POST(self):
        if not self._check_http_security():
            return
        path = urlparse(self.path).path
        clen = int(self.headers.get('Content-Length') or 0)
        if clen > 0:
            self.rfile.read(min(clen, 65536))
        if path == '/record/start':
            return self.send_json({'recording': True, 'file': NODE.recorder.start()})
        if path == '/record/stop':
            return self.send_json({'recording': False, 'saved': NODE.recorder.stop()})
        return self.send_bytes(b'not found', 'text/plain', 404)

    def do_GET(self):
        if not self._check_http_security():
            return
        url = urlparse(self.path)
        path, q = url.path, parse_qs(url.query)
        if path in ('/ws/pointcloud', '/ws/ros') and _try_upgrade_ws(self, path):
            return
        if path == '/cameras.json':
            return self.send_json(NODE.cameras.listing())
        if path.startswith('/stream/') and path.endswith('.mjpg'):
            return self.stream(path[len('/stream/'):-len('.mjpg')], q)
        if path.startswith('/thumbnail/') and path.endswith('.jpg'):
            cid = path[len('/thumbnail/'):-len('.jpg')]
            if cid not in NODE.cameras.cams:
                return self.send_bytes(b'no such camera', 'text/plain', 404)
            frame = NODE.cameras.thumbnail(cid)
            if frame is None:
                self.send_response(204)
                self.end_headers()
                return
            return self.send_bytes(frame, 'image/jpeg')
        if path.startswith('/overlay/') and path.endswith('.json'):
            with NODE.lock:
                scene = dict(NODE.scene)
            tip = (NODE.twin_state or {}).get('fingertips_m')
            return self.send_json(NODE.cameras.overlay(path[len('/overlay/'):-len('.json')], scene, tip))
        if path == '/health.json':
            return self.send_json(NODE.health.snapshot())
        if path == '/run_summary.json':
            return self.send_json(run_summary(NODE))
        if path == '/run_summary.md':
            body = run_summary_markdown(run_summary(NODE)).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/markdown; charset=utf-8')
            self.send_header('Content-Disposition', 'attachment; filename="run_summary.md"')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == '/rc_state.json':
            # Mode comes from the backend (twin.sh exports TWIN_MODE / TWIN_RUN_MANIFEST), never guessed by the page.
            return self.send_json(rc_state(NODE.calib_session_text))
        if path == '/record/start':
            return self.send_json({'recording': True, 'file': NODE.recorder.start()})
        if path == '/record/stop':
            return self.send_json({'recording': False, 'saved': NODE.recorder.stop()})
        if path == '/recordings.json':
            return self.send_json(NODE.recorder.listing())
        if path.startswith('/recordings/'):
            name = os.path.basename(path[len('/recordings/'):])
            full = os.path.join(twin_media.REC_DIR, name)
            if not (name.endswith('.jsonl') or name.endswith('.csv')) or not os.path.isfile(full):
                return self.send_bytes(b'not found', 'text/plain', 404)
            with open(full, 'rb') as f:
                return self.send_bytes(f.read(), 'text/plain')
        if path == '/robot.urdf':
            with NODE.lock:
                urdf = NODE.urdf
            if urdf is None:
                return self.send_bytes(b'robot model not received yet', 'text/plain', 503)
            return self.send_bytes(urdf.encode(), 'application/xml')
        if path == '/scene.json':
            with NODE.lock:
                data = json.dumps(NODE.scene)
            return self.send_bytes(data.encode(), 'application/json')
        if path == '/calib_frustums.json':
            with NODE.lock:
                data = json.dumps(NODE.frustums)
            return self.send_bytes(data.encode(), 'application/json')
        if path.startswith('/pkg/'):
            parts = path[len('/pkg/'):].split('/', 1)
            if len(parts) != 2:
                return self.send_bytes(b'bad path', 'text/plain', 400)
            try:
                share = get_package_share_directory(parts[0])
            except PackageNotFoundError:
                return self.send_bytes(b'no such package', 'text/plain', 404)
            full = os.path.normpath(os.path.join(share, parts[1]))
            if not full.startswith(os.path.normpath(share) + os.sep) or not os.path.isfile(full):
                return self.send_bytes(b'not found', 'text/plain', 404)
            with open(full, 'rb') as f:
                return self.send_bytes(f.read(), mimetypes.guess_type(full)[0] or 'application/octet-stream')
        return super().do_GET()


def main():
    global NODE, BIND_ADDR
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--pc-port', type=int, default=9091, help='Dedicated binary WebSocket port for WP3C point clouds')
    ap.add_argument('--bind', default='127.0.0.1',
                    help='listen address. Default localhost only: the page can command the arm. Use an operator-'
                         'network address only on a trusted network, together with --allow-origin')
    ap.add_argument('--allow-origin', action='append', default=[],
                    help='extra browser origin host allowed to open WebSockets (repeatable), e.g. 192.168.1.215')
    ap.add_argument('--transform-cloud-world', action='store_true',
                    help='re-quantize jenga_table WP3C clouds into world on CPU (default keeps GPU matrix fast path)')
    args = ap.parse_args()
    BIND_ADDR = args.bind
    ALLOWED_ORIGIN_HOSTS.update(h.lower() for h in args.allow_origin)
    if args.bind not in LOOPBACK_HOSTS:
        print(f'WARNING: GUI bound to {args.bind}: anyone on that network who can load the page can send jog '
              f'commands. Allowed origins: {sorted(ALLOWED_ORIGIN_HOSTS)}')
    mimetypes.add_type('application/javascript', '.js')
    mimetypes.add_type('model/stl', '.stl')
    mimetypes.add_type('font/woff2', '.woff2')

    rclpy.init()
    NODE = SceneNode(PC_HUB, ROS_HUB, transform_cloud_world=args.transform_cloud_world)
    threading.Thread(target=rclpy.spin, args=(NODE,), daemon=True).start()
    pc_srv = _run_dedicated_ws_port(args.pc_port, PC_HUB, bind=args.bind) if args.pc_port > 0 else None
    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown, daemon=True).start())
    print(f'Twin GUI on http://localhost:{args.port} (binary PC WS :{args.pc_port} & /ws/pointcloud). Ctrl+C to stop.')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    if pc_srv:
        pc_srv.close()
    server.server_close()
    NODE.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

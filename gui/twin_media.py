"""Cameras, recording and health for the twin GUI server (merged v6 + v8). Imported by twin_gui_server.py.

CameraHub   finds every colour camera topic (sensor_msgs/Image) by itself, streams it to the browser as MJPEG
            (/stream/<camera>.mjpg) with shared once-per-frame JPEG encoding capped at <= 15 Hz for up to 4
            concurrent clients per camera, and projects the twin's blocks into each camera image (/overlay/<cam>.json)
            together with WP3's YOLOE mask outlines (16-vertex polygons, class-coloured in the browser).
BoardGuard  (semantic_overlay.py) reminds the operator when the calibration checkerboard is still on the table
            during a real-arm run; published to the browser as /twin/board_guard (advisory, never moves the arm).
Recorder    writes a session (joints, twin state, scene, events) to ~/twin_recordings/<time>.jsonl plus a CSV
            summary for graphs; the GUI can list and replay them.
Health      live numbers for the health panel: joint-state rate and age, trajectory tracking error at the
            fingertip (from the arm controller's own state), plus what the hold node reports.
"""
import csv
import io
import json
import os
import threading
import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from semantic_overlay import BoardGuard, SemanticMaskCache

try:
    import cv2
except ImportError:                                     # pragma: no cover
    cv2 = None
try:
    from PIL import Image as PILImage
except ImportError:                                     # pragma: no cover
    PILImage = None

GENERIC = {'color', 'image_raw', 'image', 'image_rect_raw', 'image_rect_color', 'image_color', 'camera', 'perception',
           'rgb', 'raw', 'fake'}
REC_DIR = os.path.expanduser('~/twin_recordings')
MAX_CLIENTS_PER_CAM = 4
MAX_MJPEG_FPS = 15.0
DEFAULT_JPEG_QUALITY = 75


def quat_rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def box_corners(size, pos, quat):
    hx, hy, hz = (s / 2.0 for s in size)
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                r = quat_rotate(quat, (sx * hx, sy * hy, sz * hz))
                out.append((pos[0] + r[0], pos[1] + r[1], pos[2] + r[2]))
    return out


def is_block(o):
    i = o.get('id', '')
    return o.get('held') or i.startswith('wp3') or 'block' in i or i.startswith('obj_')


def to_bgr(msg):
    """sensor_msgs/Image -> numpy BGR (or None if the encoding is not handled)."""
    h, w, enc = msg.height, msg.width, msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        img = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        return img[:, :, ::-1] if enc == 'rgb8' else img
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(h, msg.step)[:, :w * 4].reshape(h, w, 4)
        return img[:, :, 2::-1] if enc == 'rgba8' else img[:, :, :3]
    if enc in ('mono8', '8uc1'):
        g = buf.reshape(h, msg.step)[:, :w]
        return np.repeat(g[:, :, None], 3, axis=2)
    if enc in ('yuv422', 'yuyv', 'yuv422_yuy2') and cv2 is not None:
        return cv2.cvtColor(buf.reshape(h, msg.step)[:, :w * 2].reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUYV)
    return None


def encode_jpeg(bgr, width, quality=DEFAULT_JPEG_QUALITY):
    h, w = bgr.shape[:2]
    if width and w > width:
        nh = max(1, int(h * width / w))
        if cv2 is not None:
            bgr = cv2.resize(bgr, (width, nh), interpolation=cv2.INTER_AREA)
        else:
            step = max(1, int(round(w / width)))
            bgr = bgr[::step, ::step]
    if cv2 is not None:
        ok, data = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
        return data.tobytes() if ok else None
    if PILImage is not None:
        b = io.BytesIO()
        PILImage.fromarray(np.ascontiguousarray(bgr[:, :, ::-1])).save(b, 'JPEG', quality=quality)
        return b.getvalue()
    return None


class Camera:
    def __init__(self, cid, topic):
        self.id, self.topic = cid, topic
        self.info_topic = topic.rsplit('/', 1)[0] + '/camera_info'
        self.msg = None
        self.stamp = 0.0
        self.seq = 0
        self.times = []
        self.info = None
        self.cond = threading.Condition()
        self.sub = None
        self.info_sub = None
        self.last_view = 0.0
        self.active_clients = 0
        self._enc_cache = {}        # width -> (seq, jpeg_bytes, encode_ts)
        self._enc_inflight = set()  # widths currently being encoded

    def fps(self):
        t = [x for x in self.times if time.monotonic() - x < 2.0]
        return round(len(t) / 2.0, 1)


class CameraHub:
    def __init__(self, node):
        self.node = node
        self.cams = {}
        self.lock = threading.Lock()
        node.create_timer(2.0, self.discover)
        node.create_timer(3.0, self.idle_unsubscribe)

    # ---- discovery: every colour image topic becomes a camera
    def discover(self):
        try:
            topics = self.node.get_topic_names_and_types()
        except Exception:                              # noqa: BLE001
            return
        for name, types in topics:
            if 'sensor_msgs/msg/Image' not in types:
                continue
            low = name.lower()
            if 'depth' in low or 'infra' in low or 'compressed' in low or 'aligned' in low:
                continue
            if not (low.endswith('image_raw') or low.endswith('image_color') or low.endswith('image_rect_color')):
                continue
            with self.lock:
                if any(c.topic == name for c in self.cams.values()):
                    continue
                parts = [p for p in name.split('/') if p and p.lower() not in GENERIC]
                cid = (parts[0] if parts else 'camera').replace('fake_', '')
                base, n = cid, 2
                while cid in self.cams:
                    cid, n = f'{base}{n}', n + 1
                cam = Camera(cid, name)
                self.cams[cid] = cam
            cam.info_sub = self.node.create_subscription(CameraInfo, cam.info_topic,
                                                         lambda m, c=cam: setattr(c, 'info', m), 2)
            self.node.get_logger().info(f'camera found: {cid}  ({name})')

    def ensure(self, cam):
        cam.last_view = time.monotonic()
        if cam.sub is None:
            cam.sub = self.node.create_subscription(Image, cam.topic, lambda m, c=cam: self.on_image(c, m),
                                                    qos_profile_sensor_data)

    def idle_unsubscribe(self):
        """Raw camera images are big: only listen while somebody is watching (or recording)."""
        for cam in list(self.cams.values()):
            with cam.cond:
                busy = cam.active_clients > 0
            if not busy and cam.sub is not None and time.monotonic() - cam.last_view > 6.0:
                self.node.destroy_subscription(cam.sub)
                cam.sub = None

    def on_image(self, cam, msg):
        with cam.cond:
            cam.msg = msg
            cam.stamp = time.monotonic()
            cam.seq += 1
            cam.times = [t for t in cam.times if cam.stamp - t < 2.0] + [cam.stamp]
            cam.cond.notify_all()

    def try_acquire(self, cid):
        cam = self.cams.get(cid)
        if cam is None:
            return None
        with cam.cond:
            if cam.active_clients >= MAX_CLIENTS_PER_CAM:
                return False
            cam.active_clients += 1
            return True

    def release(self, cid):
        cam = self.cams.get(cid)
        if cam is None:
            return
        with cam.cond:
            cam.active_clients = max(0, cam.active_clients - 1)
            cam.cond.notify_all()

    # ---- what the GUI asks for
    def listing(self):
        out = []
        for cam in sorted(self.cams.values(), key=lambda c: ('wrist' not in c.id, c.id)):
            with cam.cond:
                clients = cam.active_clients
            out.append({'id': cam.id, 'topic': cam.topic, 'fps': cam.fps(),
                        'width': cam.msg.width if cam.msg else None, 'height': cam.msg.height if cam.msg else None,
                        'calibrated': cam.info is not None,
                        'clients': clients,
                        'live': cam.msg is not None and time.monotonic() - cam.stamp < 2.0})
        return {'cameras': out, 'encoder': 'opencv' if cv2 is not None else ('pillow' if PILImage else None)}

    def _get_or_encode_frame(self, cam, width, min_encode_period):
        """Shared once-per-frame JPEG cache protected by cam.cond; returns (seq, jpeg_bytes)."""
        with cam.cond:
            seq = cam.seq
            msg = cam.msg
            if msg is None:
                return seq, None
            while True:
                cached = cam._enc_cache.get(width)
                now = time.monotonic()
                if cached is not None and (cached[0] == seq or (now - cached[2]) < min_encode_period):
                    return seq, cached[1]
                if width not in cam._enc_inflight:
                    cam._enc_inflight.add(width)
                    msg = cam.msg
                    seq = cam.seq
                    break
                cam.cond.wait(timeout=1.0)
                if cam.msg is None:
                    return seq, None
        data = None
        try:
            bgr = to_bgr(msg)
            if bgr is not None:
                data = encode_jpeg(bgr, width, quality=DEFAULT_JPEG_QUALITY)
        finally:
            with cam.cond:
                cam._enc_inflight.discard(width)
                if data is not None:
                    cam._enc_cache[width] = (seq, data, time.monotonic())
                cam.cond.notify_all()
        return seq, data

    def frames(self, cid, fps, width, preacquired=False):
        """Generator of shared JPEG frames for one camera (<= 15 Hz, <= MAX_CLIENTS_PER_CAM readers)."""
        cam = self.cams.get(cid)
        if cam is None:
            return
        if not preacquired:
            if not self.try_acquire(cid):
                return
        width = max(160, min(1920, int(width))) if width else 640
        effective_fps = max(1.0, min(MAX_MJPEG_FPS, float(fps)))
        client_period = 1.0 / effective_fps
        encode_min_period = 1.0 / MAX_MJPEG_FPS
        last_seq = 0
        last_yield = 0.0
        try:
            while True:
                self.ensure(cam)
                with cam.cond:
                    cam.cond.wait_for(lambda: cam.msg is not None and cam.seq > last_seq, timeout=2.0)
                    cur_seq = cam.seq
                    has_msg = cam.msg is not None
                if not has_msg or cur_seq <= last_seq:
                    yield None                             # nothing new: caller may send keep-alive or skip
                    continue
                seq, data = self._get_or_encode_frame(cam, width, encode_min_period)
                last_seq = max(last_seq, seq)
                if data:
                    yield data
                    now = time.monotonic()
                    rem = client_period - (now - last_yield) if last_yield else 0.0
                    if rem > 0:
                        time.sleep(rem)
                    last_yield = time.monotonic()
        finally:
            self.release(cid)

    def overlay(self, cid, scene, tip):
        """The twin's blocks (and the fingertip) projected into this camera's image, in its pixel coordinates."""
        cam = self.cams.get(cid)
        if cam is None:
            return {'error': 'no such camera'}
        info = cam.info
        # YOLOE outlines are already in pixels: draw them even when the camera has no calibration or TF yet
        if info is not None:
            img_w, img_h = info.width, info.height
        elif cam.msg is not None:
            img_w, img_h = cam.msg.width, cam.msg.height
        else:
            img_w = img_h = 0
        cache = getattr(self.node, 'semantic_masks', None)
        masks = cache.for_camera(cid, img_w, img_h, time.monotonic()) if (cache is not None and img_w and img_h) else []
        if info is None:
            return {'error': 'no camera_info yet (camera not calibrated)', 'w': img_w, 'h': img_h, 'masks': masks}
        frame = cam.msg.header.frame_id if cam.msg is not None and cam.msg.header.frame_id else info.header.frame_id
        try:
            t = self.node.tf.lookup_transform(frame, 'world', Time())
        except Exception as e:                             # noqa: BLE001
            return {'error': f'no transform world -> {frame} (camera position unknown)', 'detail': str(e)[:120],
                    'w': img_w, 'h': img_h, 'masks': masks}
        tr, ro = t.transform.translation, t.transform.rotation
        q = (ro.x, ro.y, ro.z, ro.w)
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]

        def project(p):
            r = quat_rotate(q, p)
            x, y, z = r[0] + tr.x, r[1] + tr.y, r[2] + tr.z
            if z < 0.02:
                return None
            return [round(fx * x / z + cx, 1), round(fy * y / z + cy, 1)]

        boxes = []
        for o in scene.get('objects', []):
            if not is_block(o):
                continue
            pos = o.get('pos')
            if not pos:
                continue
            pts = [project(c) for c in box_corners(o['size'], pos, o['quat'])]
            if all(p is None for p in pts):
                continue
            boxes.append({'id': o['id'], 'held': bool(o.get('held')), 'pts': pts})
        return {'camera': cid, 'w': info.width, 'h': info.height, 'boxes': boxes,
                'tip': project(tip) if tip else None, 'masks': masks}


class Recorder:
    """Session recording: one JSON line per sample (10 Hz), plus a CSV summary for graphs."""

    def __init__(self, node):
        self.node = node
        self.file = None
        self.path = None
        self.rows = []
        self.t0 = 0.0
        self.lock = threading.Lock()
        os.makedirs(REC_DIR, exist_ok=True)
        node.create_timer(0.1, self.sample)

    def start(self):
        with self.lock:
            if self.file:
                return self.path
            name = time.strftime('session_%Y%m%d_%H%M%S')
            self.path = os.path.join(REC_DIR, name + '.jsonl')
            self.file = open(self.path, 'w', encoding='utf-8')
            self.rows, self.t0 = [], time.time()
            self.file.write(json.dumps({'type': 'header', 'started': self.t0, 'version': 1}) + '\n')
            return self.path

    def stop(self):
        with self.lock:
            if not self.file:
                return None
            self.file.close()
            self.file = None
            csv_path = self.path[:-6] + '.csv'
            with open(csv_path, 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow(['t_s', 'tip_x_mm', 'tip_y_mm', 'tip_z_mm', 'speed_mm_s', 'moving', 'source', 'holding',
                            'track_err_mm', 'js_rate_hz'])
                w.writerows(self.rows)
            return {'jsonl': self.path, 'csv': csv_path, 'seconds': round(time.time() - self.t0, 1)}

    def event(self, data):
        with self.lock:
            if self.file:
                self.file.write(json.dumps({'type': 'event', 't': round(time.time() - self.t0, 3), 'event': data}) + '\n')

    def sample(self):
        with self.lock:
            if not self.file:
                return
            n = self.node
            t = round(time.time() - self.t0, 3)
            js = n.joints
            st = n.twin_state or {}
            rec = {'type': 'sample', 't': t, 'joints': js, 'state': st}
            if int(t * 10) % 5 == 0:                       # the scene twice a second is plenty
                with n.lock:
                    rec['scene'] = n.scene.get('objects', [])
            self.file.write(json.dumps(rec) + '\n')
            tip = st.get('fingertips_m') or [None] * 3
            self.rows.append([t] + [None if v is None else round(v * 1000, 1) for v in tip] +
                             [round((st.get('speed_m_s') or 0) * 1000, 1), st.get('moving'), st.get('source'),
                              st.get('held_object'), n.health.track_err_mm, n.health.js_rate()])

    def listing(self):
        out = []
        for f in sorted(os.listdir(REC_DIR), reverse=True):
            if f.endswith('.jsonl'):
                p = os.path.join(REC_DIR, f)
                out.append({'name': f, 'kb': round(os.path.getsize(p) / 1024), 'recording': p == self.path and bool(self.file)})
        return {'recordings': out[:50], 'recording': bool(self.file), 'dir': REC_DIR}


class Health:
    """Live health numbers. Tracking error = where the controller wants the fingertip vs where it is."""

    def __init__(self, node):
        self.node = node
        self.js_times = []
        self.js_last = 0.0
        self.track_err_mm = None
        self.ctrl_sub = None
        node.create_timer(3.0, self.find_controller_state)

    def on_js(self):
        now = time.monotonic()
        self.js_last = now
        self.js_times = [t for t in self.js_times if now - t < 2.0] + [now]

    def js_rate(self):
        now = time.monotonic()
        return round(len([t for t in self.js_times if now - t < 2.0]) / 2.0, 1)

    def find_controller_state(self):
        if self.ctrl_sub is not None:
            return
        try:
            from control_msgs.msg import JointTrajectoryControllerState
        except ImportError:
            return
        for name, types in self.node.get_topic_names_and_types():
            if 'control_msgs/msg/JointTrajectoryControllerState' in types and 'gripper' not in name:
                self.ctrl_sub = self.node.create_subscription(JointTrajectoryControllerState, name, self.on_ctrl, 5)
                self.node.get_logger().info(f'tracking error from {name}')
                return

    def on_ctrl(self, msg):
        try:
            import sys
            sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros'))
            from xarm_kin import fk_tcp
        except Exception:                                  # noqa: BLE001
            return
        ref = list(msg.reference.positions) or list(msg.desired.positions)
        act = list(msg.feedback.positions) or list(msg.actual.positions)
        if len(ref) < 6 or len(act) < 6:
            return
        a, _ = fk_tcp(np.array(ref[:6]), 0.238)
        b, _ = fk_tcp(np.array(act[:6]), 0.238)
        self.track_err_mm = round(float(np.linalg.norm(np.asarray(a) - np.asarray(b))) * 1000, 2)

    def snapshot(self):
        st = self.node.twin_state or {}
        now = time.monotonic()
        return {'js_rate_hz': self.js_rate(), 'js_age_ms': round((now - self.js_last) * 1000) if self.js_last else None,
                'track_err_mm': self.track_err_mm,
                'response_ms': st.get('last_response_ms'), 'plan_ms': st.get('last_plan_ms'),
                'state_age_ms': round((now - self.node.twin_state_time) * 1000) if self.node.twin_state_time else None}


def attach(node):
    """Give the server node cameras, a recorder and health numbers."""
    node.joints = {}
    node.twin_state = None
    node.twin_state_time = 0.0
    node.health = Health(node)

    def on_js(msg):
        node.joints = {n: round(p, 5) for n, p in zip(msg.name, msg.position)}
        node.health.on_js()

    def on_state(msg):
        try:
            node.twin_state = json.loads(msg.data)
            node.twin_state_time = time.monotonic()
        except ValueError:
            pass

    node.create_subscription(JointState, '/joint_states', on_js, 10)
    node.create_subscription(String, '/twin/state', on_state, 10)
    attach_semantics(node)
    node.cameras = CameraHub(node)
    node.recorder = Recorder(node)
    node.create_subscription(String, '/twin/object_events', lambda m: node.recorder.event(m.data), 10)


def attach_semantics(node):
    """YOLOE mask outlines for the camera overlay + the calibration-board pre-flight reminder."""
    node.semantic_masks = SemanticMaskCache()
    node.board_guard = BoardGuard()
    node.motion_authority = {}
    node._board_guard_sig = None

    def on_gpu(msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        now = time.monotonic()
        node.semantic_masks.update(d, now)
        node.board_guard.update(d, now)

    def on_authority(msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            node.motion_authority = d

    def status():
        st = node.twin_state or {}
        auth = node.motion_authority or {}
        fresh_state = node.twin_state_time and time.monotonic() - node.twin_state_time < 2.0
        real = bool(getattr(node, 'launch_real', False) or auth.get('real'))
        calibrating = bool(getattr(node, 'launch_calibrating', False) or auth.get('active_calibration_enabled')
                           or (fresh_state and st.get('touch_off_active')))
        return node.board_guard.status(time.monotonic(), real=real, armed=bool(fresh_state and st.get('armed')),
                                       calibrating=calibrating)

    def tick():
        s = status()
        sig = (s['level'], s['board_on_table'], s['armed'], s['real'], s['calibrating'])
        fwd = getattr(node, '_fwd_json', None)
        if fwd is None or sig == node._board_guard_sig:
            return
        node._board_guard_sig = sig
        fwd('/twin/board_guard', {'data': json.dumps(s)})

    node.board_guard_status = status
    qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(String, '/wp3_live/gpu_detections', on_gpu, 5)
    node.create_subscription(String, '/twin/motion_authority', on_authority, qos_tl)
    node.create_timer(0.5, tick)

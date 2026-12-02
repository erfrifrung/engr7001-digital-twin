#!/usr/bin/env python3
"""Opt-in local demonstration recorder (Record Demo in the GUI). Nothing is recorded until an explicit start.

  /twin/record_cmd    {"cmd": "start", "task": "stack two blocks"} | {"cmd": "stop"}
  /twin/record_status {"recording": bool, "episode": path, "counts": {...}, "dropped": {...}}

Episode layout (schema twin_episode_v1, convertible to a LeRobot dataset later; see EPISODE_SCHEMA.md):
  ~/twin_recordings/episode_<YYYYmmdd_HHMMSS>/
    meta.json                      schema, task, start/stop wall time, calibration epoch at start/end, streams,
                                   counts, dropped samples, complete=false until a clean stop
    streams/joint_states.jsonl     {t_ns, name[], position[], velocity[]}    measured (driver or sim)
    streams/gripper.jsonl          {t_ns, drive_joint, open}                  measured
    streams/ft_wrench.jsonl        {t_ns, frame_id, force[3], torque[3]}      measured, raw (unfiltered)
    streams/operator_intent.jsonl  {t_ns, source, axes[]/buttons[] | linear[3]}  what the operator/WP5 ASKED for
    streams/accepted_command.jsonl {t_ns, kind, ...}  what the motion authority ACCEPTED / executed (twin state +
                                   gate results). Intent and accepted command are separate on purpose.
    streams/calibration.jsonl      {t_ns, calibration_epoch, method}
    images/<wrist|tripod|third>/<t_ns>.jpg + index.jsonl {t_ns, file, w, h}

Writes go through a bounded queue on a background thread; overflow is counted per stream, never blocks ROS.
"""
from __future__ import annotations

import datetime
import json
import os
from pathlib import Path
import queue
import threading
import time
from typing import Any

SCHEMA = 'twin_episode_v1'
STREAMS = ('joint_states', 'gripper', 'ft_wrench', 'operator_intent', 'accepted_command', 'calibration')
CAMERAS = ('wrist', 'tripod', 'third')


def _atomic_json(path: Path, data: dict) -> None:
    tmp = path.with_suffix(path.suffix + '.tmp')
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=1)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


class EpisodeWriter:
    """ROS-free episode writer (unit-tested)."""

    def __init__(self, root: str | os.PathLike, task: str = '', calibration_epoch: int | None = None,
                 max_queue: int = 600, image_hz: float = 15.0) -> None:
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]
        self.dir = Path(root).expanduser() / f'episode_{stamp}'
        (self.dir / 'streams').mkdir(parents=True, exist_ok=False)
        for cam in CAMERAS:
            (self.dir / 'images' / cam).mkdir(parents=True, exist_ok=True)
        self.counts = {s: 0 for s in STREAMS + tuple(f'image_{c}' for c in CAMERAS)}
        self.dropped = {k: 0 for k in self.counts}
        self.min_image_dt_ns = int(1e9 / image_hz) if image_hz > 0 else 0
        self._last_img_ns = {c: 0 for c in CAMERAS}
        self.meta = {'schema': SCHEMA, 'task': task, 'start_wall': time.time(), 'stop_wall': None,
                     'calibration_epoch_start': calibration_epoch, 'calibration_epoch_end': None,
                     'streams': list(STREAMS), 'cameras': list(CAMERAS), 'complete': False,
                     'labels': {'operator_intent': 'requested by operator/WP5 (not necessarily executed)',
                                'accepted_command': 'accepted/executed by the motion authority'}}
        _atomic_json(self.dir / 'meta.json', self.meta)
        self._files = {s: open(self.dir / 'streams' / f'{s}.jsonl', 'a', encoding='utf-8') for s in STREAMS}
        self._idx = {c: open(self.dir / 'images' / c / 'index.jsonl', 'a', encoding='utf-8') for c in CAMERAS}
        self._q: queue.Queue = queue.Queue(maxsize=max_queue)
        self._stop = threading.Event()
        self._thr = threading.Thread(target=self._loop, daemon=True, name='episode_writer')
        self._thr.start()
        self.closed = False

    def record(self, stream: str, t_ns: int, payload: dict) -> bool:
        if self.closed or stream not in STREAMS:
            return False
        try:
            self._q.put_nowait(('row', stream, int(t_ns), payload))
            return True
        except queue.Full:
            self.dropped[stream] += 1
            return False

    def should_accept_image(self, cam: str, t_ns: int) -> bool:
        if self.closed or cam not in CAMERAS:
            return False
        if self.min_image_dt_ns and t_ns - self._last_img_ns[cam] < self.min_image_dt_ns * 0.8:
            return False
        return True

    def record_image(self, cam: str, t_ns: int, jpeg_bytes: bytes, w: int, h: int) -> bool:
        key = f'image_{cam}'
        if not self.should_accept_image(cam, t_ns):
            return False                                    # decimated to image_hz, not a drop
        self._last_img_ns[cam] = t_ns
        try:
            self._q.put_nowait(('img', cam, int(t_ns), (jpeg_bytes, w, h)))
            return True
        except queue.Full:
            self.dropped[key] += 1
            return False

    def record_raw_image(self, cam: str, t_ns: int, raw_bytes: bytes, w: int, h: int,
                         encoding: str = 'bgr8', jpeg_quality: int = 85) -> bool:
        """Accept raw pixel bytes on callback thread and perform cv2.imencode in the background worker."""
        key = f'image_{cam}'
        if not self.should_accept_image(cam, t_ns):
            return False
        self._last_img_ns[cam] = t_ns
        try:
            self._q.put_nowait(('raw_img', cam, int(t_ns), (raw_bytes, int(w), int(h), str(encoding), int(jpeg_quality))))
            return True
        except queue.Full:
            self.dropped[key] += 1
            return False

    def _loop(self) -> None:
        import cv2
        import numpy as np
        while not (self._stop.is_set() and self._q.empty()):
            try:
                kind, name, t_ns, payload = self._q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                if kind == 'row':
                    self._files[name].write(json.dumps({'t_ns': t_ns, **payload}) + '\n')
                    self.counts[name] += 1
                else:
                    if kind == 'raw_img':
                        raw, w, h, enc, qual = payload
                        ch = 3 if enc in ('bgr8', 'rgb8') else (4 if enc in ('bgra8', 'rgba8') else 1)
                        arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, -1)[:, : w * ch]
                        if ch > 1:
                            arr = arr.reshape(h, w, ch)
                            if enc == 'rgb8':
                                arr = arr[:, :, ::-1]
                            elif enc == 'rgba8':
                                arr = arr[:, :, [2, 1, 0]]
                            elif enc == 'bgra8':
                                arr = arr[:, :, :3]
                        ok, buf = cv2.imencode('.jpg', arr, [cv2.IMWRITE_JPEG_QUALITY, qual])
                        if not ok:
                            self.dropped[f'image_{name}'] += 1
                            continue
                        jpg = buf.tobytes()
                    else:
                        jpg, w, h = payload
                    fn = f'{t_ns}.jpg'
                    with open(self.dir / 'images' / name / fn, 'wb') as f:
                        f.write(jpg)
                    self._idx[name].write(json.dumps({'t_ns': t_ns, 'file': fn, 'w': w, 'h': h}) + '\n')
                    self.counts[f'image_{name}'] += 1
            except (OSError, Exception):
                self.dropped[name if kind == 'row' else f'image_{name}'] += 1

    def close(self, calibration_epoch: int | None = None, clean: bool = True) -> Path:
        if self.closed:
            return self.dir
        self.closed = True
        self._stop.set()
        self._thr.join(timeout=10.0)
        for f in list(self._files.values()) + list(self._idx.values()):
            f.flush()
            os.fsync(f.fileno())
            f.close()
        self.meta.update(stop_wall=time.time(), calibration_epoch_end=calibration_epoch, counts=self.counts,
                         dropped=self.dropped, complete=bool(clean and not self._thr.is_alive()))
        _atomic_json(self.dir / 'meta.json', self.meta)
        return self.dir


def read_episode(path: str | os.PathLike) -> dict[str, Any]:
    """Read an episode back and check it: schema, completeness, per-stream row counts, monotonic stamps, missing
    images, torn last lines (interrupted write). Returns a report; never raises on damaged data."""
    p = Path(path)
    rep: dict[str, Any] = {'path': str(p), 'ok': True, 'problems': [], 'streams': {}, 'images': {}}
    try:
        meta = json.loads((p / 'meta.json').read_text(encoding='utf-8'))
    except Exception as exc:
        return {**rep, 'ok': False, 'problems': [f'meta.json unreadable: {exc}']}
    rep['meta'] = meta
    if meta.get('schema') != SCHEMA:
        rep['problems'].append(f'schema {meta.get("schema")!r}')
    if not meta.get('complete'):
        rep['problems'].append('episode not closed cleanly (complete=false)')
    for s in STREAMS:
        f = p / 'streams' / f'{s}.jsonl'
        rows, torn, nonmono, last = 0, 0, 0, -1
        if f.is_file():
            for line in f.read_text(encoding='utf-8').splitlines():
                try:
                    r = json.loads(line)
                except json.JSONDecodeError:
                    torn += 1
                    continue
                rows += 1
                if r['t_ns'] < last:
                    nonmono += 1
                last = r['t_ns']
        rep['streams'][s] = {'rows': rows, 'torn_lines': torn, 'non_monotonic': nonmono, 'present': f.is_file()}
        if torn:
            rep['problems'].append(f'{s}: {torn} torn line(s)')
    for c in CAMERAS:
        idx = p / 'images' / c / 'index.jsonl'
        n = missing = 0
        if idx.is_file():
            for line in idx.read_text(encoding='utf-8').splitlines():
                try:
                    r = json.loads(line)
                except json.JSONDecodeError:
                    rep['problems'].append(f'images/{c}: torn index line')
                    continue
                n += 1
                if not (p / 'images' / c / r['file']).is_file():
                    missing += 1
        rep['images'][c] = {'frames': n, 'missing_files': missing}
        if missing:
            rep['problems'].append(f'images/{c}: {missing} missing file(s)')
    rep['ok'] = not rep['problems']
    return rep


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default='~/twin_recordings')
    ap.add_argument('--image-hz', type=float, default=15.0)
    ap.add_argument('--jpeg-quality', type=int, default=85)
    ap.add_argument('--check', default='', help='read back an episode directory and print the report')
    args = ap.parse_args()
    if args.check:
        print(json.dumps(read_episode(args.check), indent=1))
        return 0

    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import TwistStamped, WrenchStamped
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState, Joy
    from std_msgs.msg import String

    class Recorder(Node):
        def __init__(self):
            super().__init__('demo_recorder')
            self.bridge = CvBridge()
            self.ep: EpisodeWriter | None = None
            self.calib_epoch = None
            self.status_pub = self.create_publisher(String, '/twin/record_status', 5)
            self.create_subscription(String, '/twin/record_cmd', self.on_cmd, 10)
            self._ft_src = None
            self.create_subscription(JointState, '/joint_states', self.on_js, 50)
            self.create_subscription(WrenchStamped, '/xarm/uf_ftsensor_ext_states',
                                     lambda m: self.on_ft('ext_states', m), 50)
            self.create_subscription(WrenchStamped, '/xarm/uf_ft_sensor_ext_data',
                                     lambda m: self.on_ft('ext_data', m), 50)
            self.create_subscription(Joy, '/etee/joy', lambda m: self.rec('operator_intent', self.now(), {
                'source': 'etee_joy', 'axes': [round(a, 4) for a in m.axes], 'buttons': list(m.buttons)}), 20)
            self.create_subscription(TwistStamped, '/twin/cmd_vel', lambda m: self.rec('operator_intent', self.now(), {
                'source': 'twin_cmd_vel', 'linear': [m.twist.linear.x, m.twist.linear.y, m.twist.linear.z]}), 20)
            self.create_subscription(String, '/twin/motion_request', lambda m: self.rec_json('operator_intent', 'motion_request', m), 10)
            self.create_subscription(String, '/twin/motion_result', lambda m: self.rec_json('accepted_command', 'motion_result', m), 10)
            self.create_subscription(String, '/twin/state', self.on_state, 10)
            self._last_hand_intr = False
            self.create_subscription(String, '/wp3_live/gpu_detections', self.on_gpu_dets, 5)
            qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(String, '/twin/table_calibration', self.on_calib, qos_tl)
            for cam in CAMERAS:
                self.create_subscription(Image, f'/perception/{cam}/color/image_raw',
                                         lambda m, c=cam: self.on_img(c, m), qos_profile_sensor_data)
            self.create_timer(0.5, self.publish_status)

        def now(self):
            return self.get_clock().now().nanoseconds

        @staticmethod
        def stamp(msg, fallback):
            ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            return ns if ns > 0 else fallback

        def rec(self, stream, t_ns, payload):
            if self.ep is not None:
                self.ep.record(stream, t_ns, payload)

        def rec_json(self, stream, kind, msg):
            try:
                self.rec(stream, self.now(), {'kind': kind, **json.loads(msg.data)})
            except Exception:
                pass

        def on_cmd(self, msg):
            try:
                d = json.loads(msg.data)
            except Exception:
                return
            cmd = d.get('cmd')
            if cmd == 'start' and self.ep is None:
                self.ep = EpisodeWriter(args.root, task=str(d.get('task', ''))[:200], calibration_epoch=self.calib_epoch,
                                        image_hz=args.image_hz)
                self.rec('calibration', self.now(), {'calibration_epoch': self.calib_epoch, 'method': 'at_start'})
                self.get_logger().info(f'recording -> {self.ep.dir}')
            elif cmd == 'stop' and self.ep is not None:
                path = self.ep.close(calibration_epoch=self.calib_epoch)
                self.ep = None
                rep = read_episode(path)
                self.get_logger().info(f'stopped {path}: readback ok={rep["ok"]} {rep["problems"]}')
                self.status_pub.publish(String(data=json.dumps({'recording': False, 'last_episode': str(path),
                                                                'readback': rep})))

        def on_js(self, msg):
            if self.ep is None:
                return
            t = self.stamp(msg, self.now())
            self.rec('joint_states', t, {'name': list(msg.name), 'position': [round(v, 6) for v in msg.position],
                                         'velocity': [round(v, 6) for v in msg.velocity]})
            pos = dict(zip(msg.name, msg.position))
            if 'drive_joint' in pos:
                self.rec('gripper', t, {'drive_joint': round(pos['drive_joint'], 5), 'open': pos['drive_joint'] < 0.35})

        def on_ft(self, src, msg):
            if self._ft_src is None:
                self._ft_src = src
            elif self._ft_src != src:
                return
            w = msg.wrench
            self.rec('ft_wrench', self.stamp(msg, self.now()), {'frame_id': msg.header.frame_id,
                     'force': [w.force.x, w.force.y, w.force.z], 'torque': [w.torque.x, w.torque.y, w.torque.z]})

        def on_gpu_dets(self, msg):
            if self.ep is None:
                return
            try:
                d = json.loads(msg.data)
                intr = bool((d.get('workspace_intrusion') or {}).get('human_hand', False))
                if intr != self._last_hand_intr:
                    self._last_hand_intr = intr
                    classes = sorted({str(x.get('class_name')) for x in (d.get('detections') or ()) if isinstance(x, dict)})
                    self.rec('accepted_command', self.now(), {
                        'kind': 'semantic_caution',
                        'human_hand': intr,
                        'classes': classes,
                    })
            except Exception:
                pass

        def on_state(self, msg):
            try:
                s = json.loads(msg.data)
            except Exception:
                return
            if s.get('moving'):
                self.rec('accepted_command', self.now(), {'kind': 'twin_state', 'source': s.get('source'),
                         'direction': s.get('direction'), 'speed_m_s': s.get('speed_m_s')})

        def on_calib(self, msg):
            try:
                d = json.loads(msg.data)
            except Exception:
                return
            self.calib_epoch = d.get('calibration_epoch')
            self.rec('calibration', self.now(), {'calibration_epoch': self.calib_epoch, 'method': d.get('method')})

        def on_img(self, cam, msg):
            if self.ep is None:
                return
            t_ns = self.stamp(msg, self.now())
            if not self.ep.should_accept_image(cam, t_ns):
                return
            enc = (msg.encoding or '').lower()
            if enc in ('bgr8', 'rgb8', 'bgra8', 'rgba8', 'mono8'):
                self.ep.record_raw_image(cam, t_ns, bytes(msg.data), msg.width, msg.height,
                                         encoding=enc, jpeg_quality=args.jpeg_quality)
                return
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                self.ep.record_raw_image(cam, t_ns, bgr.tobytes(), bgr.shape[1], bgr.shape[0],
                                         encoding='bgr8', jpeg_quality=args.jpeg_quality)
            except Exception:
                self.ep.dropped[f'image_{cam}'] += 1

        def publish_status(self):
            if self.ep is not None:
                self.status_pub.publish(String(data=json.dumps({'recording': True, 'episode': str(self.ep.dir),
                                                                'counts': self.ep.counts, 'dropped': self.ep.dropped})))

    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ep is not None:
            node.ep.close(calibration_epoch=node.calib_epoch, clean=False)   # interrupted: complete=false
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

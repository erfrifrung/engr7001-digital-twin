#!/usr/bin/env python3
"""Runs in WSL (ROS 2). Receives the Etee readings from etee_reader_windows.py over TCP and publishes them as
sensor_msgs/Joy on /etee/joy for etee_teleop.py.

  python3 etee_bridge.py            listens on 127.0.0.1:5005 (loopback default)

If the Windows reader stops or the connection drops, it publishes an all-zero message so the arm stops.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
import time
from typing import Any, Sequence

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Float32MultiArray
except ImportError:  # pragma: no cover - allows offline unit testing without ROS sourced
    rclpy = None
    Node = object
    Joy = None
    Float32MultiArray = None

LOOPBACK_BINDS = {'127.0.0.1', 'localhost', '::1'}
MAX_LINE_BYTES = 1024


def _normalize_ip(ip: str) -> str:
    s = ip.strip()
    if s.startswith('::ffff:'):
        return s[7:]
    return s


def parse_allow_ips(values: Sequence[str] | None) -> set[str]:
    out: set[str] = set()
    for item in values or ():
        for part in str(item).split(','):
            p = _normalize_ip(part)
            if p:
                out.add(p)
    return out


def validate_bind_config(bind: str, allow_ips: set[str]) -> tuple[bool, str]:
    """Refuse non-loopback bind addresses unless at least one peer IP is explicitly allow-listed."""
    b = str(bind).strip()
    if b in LOOPBACK_BINDS:
        return True, 'loopback'
    if allow_ips:
        return True, f'allow_ips={sorted(allow_ips)}'
    return False, f'Refusing non-loopback bind {b!r} without --allow-ip / --etee-allow-ip'


def peer_allowed(peer_ip: str, allow_ips: set[str]) -> bool:
    norm = _normalize_ip(peer_ip)
    if norm in ('127.0.0.1', '::1'):
        return True
    return norm in allow_ips or peer_ip.strip() in allow_ips


def _clean_vec(vals: Any, n: int) -> list[float] | None:
    if not isinstance(vals, list) or len(vals) < n:
        return None
    out: list[float] = []
    for v in vals[:n]:
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        fv = float(v)
        if not math.isfinite(fv):
            return None
        out.append(fv)
    return out


def parse_etee_line(raw_line: bytes, max_bytes: int = MAX_LINE_BYTES) -> dict[str, Any] | None:
    """Parse, validate, and clamp one JSON line from the Windows reader; drop >max_bytes or invalid packets."""
    if not isinstance(raw_line, (bytes, bytearray)) or len(raw_line) > max_bytes:
        return None
    try:
        text = raw_line.decode('utf-8', errors='strict').strip()
    except UnicodeDecodeError:
        return None
    if not text:
        return None
    try:
        d = json.loads(text)
    except Exception:
        return None
    if not isinstance(d, dict):
        return None
    out: dict[str, Any] = {}
    for ax in ('lx', 'ly', 'rx', 'ry'):
        v = d.get(ax)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        fv = float(v)
        if not math.isfinite(fv):
            return None
        out[ax] = max(-1.0, min(1.0, fv))
    for btn in ('lt', 'rt', 'close', 'open'):
        v = d.get(btn, 0)
        if isinstance(v, bool):
            out[btn] = 1 if v else 0
        elif isinstance(v, (int, float)) and math.isfinite(float(v)):
            out[btn] = 1 if int(v) else 0
        else:
            return None
    for vec_key, dim in (('acc', 3), ('ori', 4)):
        sub = d.get(vec_key)
        if isinstance(sub, dict):
            out[vec_key] = {
                'left': _clean_vec(sub.get('left'), dim),
                'right': _clean_vec(sub.get('right'), dim),
            }
    return out


class Bridge(Node):
    def __init__(self):
        super().__init__('etee_bridge')
        self.pub = self.create_publisher(Joy, '/etee/joy', 10)
        # v5: accelerometers for the GUI motion view: [left x, y, z, right x, y, z, left ok, right ok] in g
        self.acc_pub = self.create_publisher(Float32MultiArray, '/etee/accel', 10)
        # v5: each controller's orientation from its own motion sensor, for the GUI:
        #     [left x, y, z, w, right x, y, z, w, left ok, right ok]
        self.ori_pub = self.create_publisher(Float32MultiArray, '/etee/orientation', 10)
        self.last = None
        self.last_rx = 0.0
        self.create_timer(1.0 / 30.0, self.tick)

    def on_message(self, d):
        self.last = d
        self.last_rx = time.monotonic()

    def publish(self, lx=0.0, ly=0.0, rx=0.0, ry=0.0, lt=0, rt=0, close=0, opn=0):
        # axes: left pad x, left pad y, right pad x, right pad y   buttons: left touched, right touched, close, open
        m = Joy()
        m.header.stamp = self.get_clock().now().to_msg()
        m.axes = [float(lx), float(ly), float(rx), float(ry)]
        m.buttons = [int(lt), int(rt), int(close), int(opn)]
        self.pub.publish(m)

    def tick(self):
        if self.last is None or time.monotonic() - self.last_rx > 0.5:
            self.publish()                          # no fresh data: all zero, the arm stops
            return
        d = self.last
        self.publish(d['lx'], d['ly'], d['rx'], d['ry'], d['lt'], d['rt'], d['close'], d['open'])
        acc = d.get('acc') or {}
        left, right = acc.get('left'), acc.get('right')
        if left or right:
            m = Float32MultiArray()
            m.data = [float(v) for v in (left or [0, 0, 0])] + [float(v) for v in (right or [0, 0, 0])] + \
                     [1.0 if left else 0.0, 1.0 if right else 0.0]
            self.acc_pub.publish(m)
        ori = d.get('ori') or {}
        left, right = ori.get('left'), ori.get('right')
        if left or right:
            m = Float32MultiArray()
            m.data = [float(v) for v in (left or [0, 0, 0, 1])] + [float(v) for v in (right or [0, 0, 0, 1])] + \
                     [1.0 if left else 0.0, 1.0 if right else 0.0]
            self.ori_pub.publish(m)


def serve(node, bind: str, port: int, allow_ips: set[str]):
    ok, cfg_msg = validate_bind_config(bind, allow_ips)
    if not ok:
        raise RuntimeError(cfg_msg)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((bind, port))
    srv.listen(4)
    node.get_logger().info(f'Waiting for the Windows reader on {bind}:{port} ({cfg_msg}) ...')
    while rclpy.ok():
        conn, addr = srv.accept()
        peer_ip = addr[0]
        if not peer_allowed(peer_ip, allow_ips):
            node.get_logger().warn(f'Rejected Etee connection from non-allowlisted IP {peer_ip}')
            try:
                conn.close()
            except OSError:
                pass
            continue
        try:
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        node.get_logger().info(f'Etee reader connected from {peer_ip}')
        buf = b''
        try:
            while rclpy.ok():
                data = conn.recv(4096)
                if not data:
                    break
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    parsed = parse_etee_line(line, max_bytes=MAX_LINE_BYTES)
                    if parsed is not None:
                        node.on_message(parsed)
                if len(buf) > MAX_LINE_BYTES:
                    buf = b''
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass
        node.last = None
        node.get_logger().warn('Etee reader disconnected, arm commands stopped.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bind', default='127.0.0.1', help='listen address (default: 127.0.0.1 loopback only)')
    ap.add_argument('--port', type=int, default=5005)
    ap.add_argument('--allow-ip', '--etee-allow-ip', dest='allow_ip', action='append', default=[],
                    help='allow-listed peer IP (repeatable or comma-separated); required for non-loopback --bind')
    args = ap.parse_args()
    allow_ips = parse_allow_ips(args.allow_ip)
    ok, cfg_msg = validate_bind_config(args.bind, allow_ips)
    if not ok:
        print(f'ERROR: {cfg_msg}', file=sys.stderr)
        sys.exit(2)
    rclpy.init()
    node = Bridge()
    threading.Thread(target=serve, args=(node, args.bind, args.port, allow_ips), daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

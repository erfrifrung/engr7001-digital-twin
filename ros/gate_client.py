#!/usr/bin/env python3
"""Client side of the twin motion gate: publish ONE /twin/motion_request and wait for its /twin/motion_result.

There is no controller or planner client here: etee_hold.py (the motion authority) decides and executes.
Used by go_home.py and fiducial_self_calib.py; the GUI server publishes the same schema.
"""
from __future__ import annotations

import json
import threading
import time

from std_msgs.msg import String

import motion_gate as mg

TERMINAL = ('rejected', 'completed', 'succeeded', 'aborted', 'failed', 'preempted')
NON_TERMINAL = ('received', 'accepted')


class GateClient:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(String, '/twin/motion_request', 10)
        self._results: dict[str, list[dict]] = {}
        self._lock = threading.Lock()
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        node.create_subscription(String, '/twin/motion_result', self._on_result, QoSProfile(
            depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        node.create_subscription(String, '/twin/motion_authority', lambda m: None, 1)

    def _on_result(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        rid = d.get('request_id')
        if isinstance(rid, str):
            with self._lock:
                self._results.setdefault(rid, []).append(d)

    def authority_present(self) -> bool:
        return self.node.count_publishers('/twin/motion_authority') > 0

    def request(self, kind: str, source: str, *, approval: str, timeout_s: float = 120.0, spin=None, **extra) -> dict:
        """Send and block until a terminal status. `spin(timeout)` must process callbacks (e.g. rclpy.spin_once)."""
        req = mg.make_request(kind, source, approval=approval, **extra)
        rid = req['request_id']
        # wait for the subscriber match so the request is not lost
        t_end = time.monotonic() + 5.0
        while ((self.pub.get_subscription_count() == 0 or self.node.count_publishers('/twin/motion_result') == 0)
               and time.monotonic() < t_end):
            spin(0.1) if spin else time.sleep(0.1)
        if self.pub.get_subscription_count() == 0:
            return mg.make_result(rid, 'rejected', 'no_motion_authority_running')
        # Settle briefly after SEDP endpoint discovery so FastDDS DataWriter->DataReader match is live
        for _ in range(3):
            spin(0.05) if spin else time.sleep(0.05)
        t_start = time.monotonic()
        req['stamp_wall'] = time.time()
        payload = String(data=json.dumps(req))
        self.pub.publish(payload)
        retried = False
        t_end = t_start + timeout_s
        ack_seen = False
        while time.monotonic() < t_end:
            spin(0.05) if spin else time.sleep(0.05)
            with self._lock:
                res = list(self._results.get(rid, []))
            valid_res = []
            for r in res:
                st = r.get('status')
                if st == 'rejected' and r.get('reason') == 'duplicate_request_id':
                    continue
                valid_res.append(r)
                if st in TERMINAL:
                    return r
                if st in NON_TERMINAL:
                    ack_seen = True
            elapsed = time.monotonic() - t_start
            if not valid_res and not retried and elapsed > 1.5:
                retried = True
                self.pub.publish(payload)
            if not ack_seen and elapsed > 10.0 and not valid_res:
                return mg.make_result(rid, 'failed', 'no_answer_from_motion_authority')
        return mg.make_result(rid, 'failed', 'client_timeout')

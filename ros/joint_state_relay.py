#!/usr/bin/env python3
"""High-rate, conflict-free /xarm/joint_states -> /joint_states relay for xArm6 Digital Twin v6.

Solves the 10 Hz /joint_states bottleneck on the real robot:
  * UFactory's driver publishes /xarm/joint_states at ~145.7 Hz, whereas UFactory's
    _robot_moveit_realmove.launch.py spawns ROS 2's joint_state_publisher at its default 10 Hz rate.
  * In simulation (xarm6_moveit_fake.launch.py), joint_state_broadcaster already publishes /joint_states
    at 150 Hz and /xarm/joint_states has 0 publishers.

Modes:
  --mode auto (default): watches ROS graph every 1 s.
      - Standby when /xarm/joint_states has 0 publishers and /joint_states already has a high-rate
        publisher (e.g. joint_state_broadcaster in simulation): creates NO /joint_states publisher.
      - Relay when /xarm/joint_states has >= 1 publisher: optionally retires any local 10 Hz
        joint_state_publisher process (--retire-slow-jsp) and relays at --target-hz (default 100 Hz).
  --mode relay: immediately subscribes to --source and publishes on --target (used by
      xarm6_realmove_v6.launch.py which omits the slow joint_state_publisher).
  --mode standby: never publishes (diagnostics only).
"""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from typing import Sequence

ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')
GRIPPER_DRIVE = 'drive_joint'
GRIPPER_MIMICS = (
    'left_finger_joint',
    'left_inner_knuckle_joint',
    'right_outer_knuckle_joint',
    'right_finger_joint',
    'right_inner_knuckle_joint',
)


def expand_mimic_joints(
    names: Sequence[str],
    positions: Sequence[float],
    velocities: Sequence[float] | None = None,
    efforts: Sequence[float] | None = None,
    *,
    include_default_gripper: bool = False,
) -> tuple[list[str], list[float], list[float], list[float]]:
    """Expand UFactory V1 gripper mimic joints (multiplier=1.0 on drive_joint) without duplicates."""
    out_names = list(names)
    out_pos = [float(x) for x in positions]
    vel_in = list(velocities) if velocities and len(velocities) == len(out_names) else [0.0] * len(out_names)
    eff_in = list(efforts) if efforts and len(efforts) == len(out_names) else [0.0] * len(out_names)
    out_vel = [float(x) for x in vel_in]
    out_eff = [float(x) for x in eff_in]

    idx_map = {n: i for i, n in enumerate(out_names)}
    if GRIPPER_DRIVE not in idx_map:
        if not include_default_gripper:
            return out_names, out_pos, out_vel, out_eff
        out_names.append(GRIPPER_DRIVE)
        out_pos.append(0.0)
        out_vel.append(0.0)
        out_eff.append(0.0)
        idx_map[GRIPPER_DRIVE] = len(out_names) - 1

    di = idx_map[GRIPPER_DRIVE]
    d_pos = out_pos[di]
    d_vel = out_vel[di]
    d_eff = out_eff[di]
    for mimic in GRIPPER_MIMICS:
        if mimic not in idx_map:
            out_names.append(mimic)
            out_pos.append(d_pos)
            out_vel.append(d_vel)
            out_eff.append(d_eff)
    return out_names, out_pos, out_vel, out_eff


def _stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _ns_to_stamp(ns: int, msg_stamp) -> None:
    msg_stamp.sec = int(ns // 1_000_000_000)
    msg_stamp.nanosec = int(ns % 1_000_000_000)


def should_relay_mode(
    mode: str,
    source_pub_count: int,
    target_pub_names: Sequence[str],
    own_node_name: str,
) -> str:
    """Pure decision helper for auto/relay/standby state machine ('relay' or 'standby')."""
    if mode == 'standby':
        return 'standby'
    if mode == 'relay':
        return 'relay'
    other_pubs = [n for n in target_pub_names if n != own_node_name]
    if source_pub_count > 0:
        return 'relay'
    if other_pubs:
        return 'standby'
    return 'standby'


def relay_decision(last_stamp_ns: int, stamp_ns: int, last_pub_mono_ns: int, now_mono_ns: int,
                   min_period_ns: int) -> str:
    """Pure per-message decision: 'publish', 'drop_out_of_order' (source stamps are never rewritten), or
    'drop_rate' (decimated to the target rate)."""
    if stamp_ns > 0 and stamp_ns <= last_stamp_ns:
        return 'drop_out_of_order'
    if min_period_ns > 0 and (now_mono_ns - last_pub_mono_ns) < int(min_period_ns * 0.85):
        return 'drop_rate'
    return 'publish'


def _retire_local_slow_jsp() -> list[int]:
    """Terminate this user's local joint_state_publisher (explicit --retire-slow-jsp only) so /joint_states has one
    publisher. The v6 real launch omits it, so this is only for the legacy upstream launch."""
    killed: list[int] = []
    try:
        out = subprocess.check_output(['pgrep', '-u', str(os.getuid()), '-af', 'joint_state_publisher'],
                                      text=True, timeout=2.0)
    except Exception:
        return killed
    my_pid = os.getpid()
    for line in out.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) < 2:
            continue
        pid_str, cmd = parts
        try:
            pid = int(pid_str)
        except ValueError:
            continue
        if pid == my_pid:
            continue
        if 'joint_state_publisher' in cmd and 'joint_state_relay' not in cmd and 'gui' not in cmd:
            try:
                os.kill(pid, signal.SIGTERM)
                killed.append(pid)
            except OSError:
                pass
    return killed


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--source', default='/xarm/joint_states', help='High-rate input JointState topic')
    ap.add_argument('--target', default='/joint_states', help='Target JointState topic')
    ap.add_argument('--target-hz', type=float, default=100.0, help='Maximum output publish rate (Hz, >= 60)')
    ap.add_argument('--mode', choices=('auto', 'relay', 'standby'), default='auto')
    ap.add_argument('--retire-slow-jsp', action='store_true', default=False,
                    help='In auto mode, terminate this user\'s local 10 Hz joint_state_publisher when relaying')
    ap.add_argument('--no-retire-slow-jsp', dest='retire_slow_jsp', action='store_false')
    ap.add_argument('--include-default-gripper', action='store_true', default=True)
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    class JointStateRelayNode(Node):
        def __init__(self) -> None:
            super().__init__('xarm_joint_state_relay')
            self.mode = args.mode
            self.source_topic = args.source
            self.target_topic = args.target
            self.min_period_ns = int(1e9 / max(30.0, float(args.target_hz))) if args.target_hz > 0 else 0
            self.pub = None
            self.active = False
            self.last_pub_mono_ns = 0
            self.last_stamp_ns = 0
            self.relayed_count = 0
            self.retired_jsp = False
            self.last_src_mono_ns = 0
            self.source_gaps = 0
            self.drops: dict[str, int] = {}
            self.create_timer(5.0, lambda: self.active and self.get_logger().info(
                f'relayed {self.relayed_count}, source gaps>100ms {self.source_gaps}, drops {self.drops}'))

            qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
            )
            self.sub = self.create_subscription(JointState, self.source_topic, self.on_source, qos)
            self.create_timer(1.0, self.reconcile_graph)
            self.reconcile_graph()

        def reconcile_graph(self) -> None:
            try:
                src_pubs = self.get_publishers_info_by_topic(self.source_topic)
                tgt_pubs = self.get_publishers_info_by_topic(self.target_topic)
                src_count = len(src_pubs)
                tgt_names = [p.node_name for p in tgt_pubs]
            except Exception:
                src_count, tgt_names = (1 if self.mode == 'relay' else 0), []

            want = should_relay_mode(self.mode, src_count, tgt_names, self.get_name())
            if want == 'relay':
                if args.retire_slow_jsp and not self.retired_jsp and 'joint_state_publisher' in tgt_names:
                    killed = _retire_local_slow_jsp()
                    if killed:
                        self.retired_jsp = True
                        self.get_logger().info(f'Retired slow 10 Hz joint_state_publisher PID(s): {killed}')
                if self.pub is None:
                    self.pub = self.create_publisher(JointState, self.target_topic, 10)
                    self.active = True
                    self.get_logger().info(
                        f'Relay ACTIVE: {self.source_topic} -> {self.target_topic} '
                        f'(target <= {args.target_hz:.0f} Hz, mode={self.mode})'
                    )
            else:
                if self.pub is not None:
                    self.destroy_publisher(self.pub)
                    self.pub = None
                if self.active or self.relayed_count == 0:
                    self.active = False

        def on_source(self, msg: JointState) -> None:
            if not self.active:
                if self.mode == 'auto':
                    self.reconcile_graph()
                if not self.active or self.pub is None:
                    return
            now_mono = time.monotonic_ns()
            st_ns = _stamp_to_ns(msg.header.stamp)
            if self.last_src_mono_ns and now_mono - self.last_src_mono_ns > 100_000_000:
                self.source_gaps += 1          # consumers see the gap too: nothing is synthesised to hide it
            self.last_src_mono_ns = now_mono
            dec = relay_decision(self.last_stamp_ns, st_ns, self.last_pub_mono_ns, now_mono, self.min_period_ns)
            if dec != 'publish':
                self.drops[dec] = self.drops.get(dec, 0) + 1
                return
            self.last_pub_mono_ns = now_mono

            names, pos, vel, eff = expand_mimic_joints(
                msg.name,
                msg.position,
                msg.velocity,
                msg.effort,
                include_default_gripper=args.include_default_gripper,
            )
            out = JointState()
            out.header = msg.header                # source stamp preserved
            if st_ns <= 0:                         # unstamped source: stamp with receive time (logged once)
                st_ns = self.get_clock().now().nanoseconds
                _ns_to_stamp(st_ns, out.header.stamp)
            self.last_stamp_ns = st_ns
            out.name = names
            out.position = pos
            out.velocity = vel
            out.effort = eff
            self.pub.publish(out)
            self.relayed_count += 1

    rclpy.init()
    node = JointStateRelayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

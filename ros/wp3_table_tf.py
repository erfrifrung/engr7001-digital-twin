#!/usr/bin/env python3
"""Publish the world -> jenga_table static transform from the ACTIVE, validated wp3_table_tf.yaml.

  python3 wp3_table_tf.py                               active wp3_table_tf.yaml (hot-reloads new epochs)
  python3 wp3_table_tf.py --xyz 0.30 0.0 -0.008 --yaw 0 manual guess (twin.sh --manual-table); replaced as soon
                                                        as a validated file appears

v6: a file is broadcast only if calib_store.consumer_accepts() passes (validated: true, calibration_epoch >= 1,
finite unit quaternion, method-specific residual limits). A candidate, half-written or rejected file is ignored and
the previous transform stays. The active epoch (0 = manual) is published latched on /twin/table_calibration so the
WP3 bridge and GUI can reject data from a mixed or stale calibration.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

import calib_store


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--file', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'wp3_table_tf.yaml'))
    ap.add_argument('--watch-file', default=None, help='(legacy) same as --file')
    ap.add_argument('--xyz', type=float, nargs=3, help='MANUAL initial translation (m)')
    ap.add_argument('--yaw', type=float, default=0.0, help='MANUAL initial yaw (deg), with --xyz')
    args = ap.parse_args()
    path = args.watch_file or args.file

    rclpy.init()
    node = Node('wp3_table_tf')
    broadcaster = StaticTransformBroadcaster(node)
    qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    status_pub = node.create_publisher(String, '/twin/table_calibration', qos_tl)
    state = {'epoch': None, 'mtime': None}

    def publish(c, epoch, label):
        tf = TransformStamped()
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = c.get('parent', 'world'), c.get('child', 'jenga_table')
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, c['translation'])
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = map(float, c['rotation_xyzw'])
        broadcaster.sendTransform(tf)
        state['epoch'] = epoch
        status_pub.publish(String(data=json.dumps({
            'schema': 'twin_table_calibration_v1', 'calibration_epoch': epoch, 'method': c.get('method', 'manual'),
            'validated': epoch > 0, 'translation': list(c['translation']), 'rotation_xyzw': list(c['rotation_xyzw']),
            'quality': c.get('quality', {}), 'stamp_wall': time.time()})))
        node.get_logger().info(f'static TF ({label}, epoch {epoch}) world -> jenga_table t={list(c["translation"])}')

    def try_file(label):
        if not os.path.isfile(path):
            return False
        mtime = os.path.getmtime(path)
        if state['mtime'] is not None and mtime <= state['mtime']:
            return False
        state['mtime'] = mtime
        try:
            cfg = calib_store.load(calib_store.Path(path))
        except Exception as exc:
            node.get_logger().warn(f'{path}: unreadable ({exc}); keeping the current transform')
            return False
        ok, why = calib_store.consumer_accepts(cfg)
        if not ok:
            node.get_logger().warn(f'{path}: REFUSED ({why}); keeping the current transform')
            return False
        ep = int(cfg['calibration_epoch'])
        if state['epoch'] is not None and ep <= state['epoch'] and state['epoch'] > 0:
            node.get_logger().warn(f'{path}: epoch {ep} is not newer than {state["epoch"]}; ignored')
            return False
        publish(cfg, ep, label)
        return True

    if not try_file('active'):
        if args.xyz:
            h = math.radians(args.yaw) / 2.0
            publish({'translation': list(args.xyz), 'rotation_xyzw': [0.0, 0.0, math.sin(h), math.cos(h)],
                     'method': 'manual'}, 0, 'MANUAL until a validated calibration exists')
        else:
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(f'no validated {path}: run self-calibration (or fit_table_tf.py), or pass --xyz/--yaw for a '
                     f'labelled manual frame')
    node.create_timer(1.0, lambda: try_file('hot-reload'))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

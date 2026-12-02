#!/usr/bin/env python3
"""Simulated RGB + 16UC1 Depth cameras for testing without physical RealSense cameras (--fake-cameras).

Publishes:
  /perception/fake_{tripod,third,wrist}/color/image_raw (+ camera_info)
  /perception/fake_{tripod,third,wrist}/aligned_depth_to_color/image_raw (+ camera_info, 16UC1 mm)
"""
import argparse
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

import build_scene as bs
import twin_grasp as tg
from xarm_kin import fk_tcp

try:
    import cv2
except ImportError:
    cv2 = None

W, H, F = 640, 480, 520.0
_DEPTH_RAYS = None


def _depth_rays():
    global _DEPTH_RAYS
    if _DEPTH_RAYS is None:
        v, u = np.mgrid[0:H, 0:W]
        _DEPTH_RAYS = np.stack([(u - W / 2.0) / F, (v - H / 2.0) / F, np.ones((H, W))], axis=-1).astype(np.float32)
    return _DEPTH_RAYS


def look_at(eye, target, up=(0, 0, 1)):
    z = np.asarray(target, float) - np.asarray(eye, float)
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross(z, (1, 0, 0))
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return tuple(eye), tg.matrix_to_quat(np.column_stack([x, y, z]))


CAMS = {
    'tripod': ('world', *look_at((0.98, -0.62, 0.58), (0.40, 0.0, 0.0))),
    'third': ('world', *look_at((0.42, 0.0, 1.15), (0.42, 0.0, 0.0), up=(-1, 0, 0))),
    'wrist': ('link_eef', (0.065, 0.0, 0.03), (0.0, 0.0, 0.0, 1.0)),
}


def quat_or_identity(o):
    q = (o.x, o.y, o.z, o.w)
    return (0.0, 0.0, 0.0, 1.0) if not any(q) else q


class FakeCameras(Node):
    def __init__(self, static_wrist_tf: bool = False):
        super().__init__('fake_cameras')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.static = StaticTransformBroadcaster(self)
        tfs = []
        self.pubs = {}
        for name, (parent, t, q) in CAMS.items():
            ts = TransformStamped()
            if name == 'wrist' and static_wrist_tf:
                p_fl, R_fl = fk_tcp(np.asarray(bs.HOME_Q, dtype=float), 0.0)
                t = tuple(p_fl + R_fl @ np.asarray(t, dtype=float))
                q = tg.matrix_to_quat(R_fl @ tg.quat_to_matrix(q))
                parent = 'world'
            ts.header.frame_id = parent
            ts.child_frame_id = f'fake_{name}_color_optical_frame'
            ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = (float(v) for v in t)
            ts.transform.rotation.x, ts.transform.rotation.y, ts.transform.rotation.z, ts.transform.rotation.w = (float(v) for v in q)
            tfs.append(ts)
            cbase = f'/perception/fake_{name}/color'
            dbase = f'/perception/fake_{name}/aligned_depth_to_color'
            self.pubs[name] = (
                self.create_publisher(Image, cbase + '/image_raw', 2),
                self.create_publisher(CameraInfo, cbase + '/camera_info', 2),
                self.create_publisher(Image, dbase + '/image_raw', 2),
                self.create_publisher(CameraInfo, dbase + '/camera_info', 2),
            )
        for ts in tfs:
            ts.header.stamp = self.get_clock().now().to_msg()
        self.static.sendTransform(tfs)
        self.scene = []
        self.cli = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.pending = None
        self.create_timer(0.5, self.poll_scene)
        self.create_timer(1 / 12.0, self.render_all)
        if cv2 is None:
            self.get_logger().warning('python3-opencv missing: fake cameras show a plain test pattern')

    def poll_scene(self):
        if self.pending is not None and self.pending.done():
            try:
                sc = self.pending.result().scene
                boxes = []
                for obj in list(sc.world.collision_objects) + [a.object for a in sc.robot_state.attached_collision_objects]:
                    frame = obj.header.frame_id or 'world'
                    try:
                        t = self.tf.lookup_transform('world', frame, Time())
                        bp = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
                        bq = (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w)
                    except Exception:
                        continue
                    for prim, pp in zip(obj.primitives, obj.primitive_poses):
                        if prim.type != SolidPrimitive.BOX:
                            continue
                        op = obj.pose
                        oq, pq = quat_or_identity(op.orientation), quat_or_identity(pp.orientation)
                        R = tg.quat_to_matrix(bq) @ tg.quat_to_matrix(oq) @ tg.quat_to_matrix(pq)
                        c = bp + tg.quat_to_matrix(bq) @ (
                            np.array([op.position.x, op.position.y, op.position.z]) +
                            tg.quat_to_matrix(oq) @ np.array([pp.position.x, pp.position.y, pp.position.z]))
                        boxes.append((obj.id, np.array(prim.dimensions[:3]), c, R))
                self.scene = boxes
            except Exception as e:
                self.get_logger().warning(f'scene: {e}')
            self.pending = None
        if self.pending is None and self.cli.service_is_ready():
            req = GetPlanningScene.Request()
            req.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                          PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
            self.pending = self.cli.call_async(req)

    def render_all(self):
        for name in CAMS:
            frame = f'fake_{name}_color_optical_frame'
            try:
                t = self.tf.lookup_transform(frame, 'world', Time())
            except Exception:
                continue
            R = tg.quat_to_matrix((t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w))
            tr = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
            img, depth_mm = self.render(name, R, tr)
            now = self.get_clock().now().to_msg()
            msg = Image()
            msg.header.stamp, msg.header.frame_id = now, frame
            msg.height, msg.width, msg.encoding, msg.step = H, W, 'rgb8', W * 3
            msg.data = img[:, :, ::-1].tobytes()
            dmsg = Image()
            dmsg.header = msg.header
            dmsg.height, dmsg.width, dmsg.encoding, dmsg.step = H, W, '16UC1', W * 2
            dmsg.data = depth_mm.tobytes()
            info = CameraInfo()
            info.header = msg.header
            info.width, info.height = W, H
            info.distortion_model = 'plumb_bob'
            info.d = [0.0] * 5
            info.k = [F, 0.0, W / 2, 0.0, F, H / 2, 0.0, 0.0, 1.0]
            info.p = [F, 0.0, W / 2, 0.0, 0.0, F, H / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            p_rgb, p_info, p_dep, p_dinfo = self.pubs[name]
            p_rgb.publish(msg)
            p_info.publish(info)
            p_dep.publish(dmsg)
            p_dinfo.publish(info)

    def render(self, name, R, tr):
        img = np.zeros((H, W, 3), np.uint8)
        img[:] = (32, 28, 26)
        img[:, :, 0] = np.linspace(40, 22, H, dtype=np.uint8)[:, None]
        depth_m = np.full((H, W), 2.5, dtype=np.float32)

        R_cw = R
        cam_pos_w = -(R_cw.T @ tr)
        rays_c = _depth_rays()
        rays_w_z = rays_c @ R_cw[:, 2]
        valid_ray = np.abs(rays_w_z) > 1e-4
        t_plane = np.where(valid_ray, (bs.Z_FLOOR - cam_pos_w[2]) / np.where(valid_ray, rays_w_z, 1.0), -1.0)
        on_plane = (t_plane > 0.15) & (t_plane < 2.2)
        if np.any(on_plane):
            wx = cam_pos_w[0] + t_plane * (rays_c @ R_cw[:, 0])
            wy = cam_pos_w[1] + t_plane * (rays_c @ R_cw[:, 1])
            in_tbl = on_plane & (wx >= 0.0) & (wx <= 0.80) & (wy >= -0.45) & (wy <= 0.45)
            depth_m[in_tbl] = t_plane[in_tbl]

        if cv2 is None:
            return img, np.clip(depth_m * 1000.0, 0, 65535).astype(np.uint16)

        def proj(P):
            c = (R @ np.asarray(P, float).T).T + tr
            ok = c[:, 2] > 0.03
            uv = np.stack([F * c[:, 0] / np.maximum(c[:, 2], 1e-6) + W / 2,
                           F * c[:, 1] / np.maximum(c[:, 2], 1e-6) + H / 2], 1)
            return uv, ok, c[:, 2]

        faces = []
        for oid, size, c, Rb in self.scene:
            h = size / 2
            corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h
            P = (Rb @ corners.T).T + c
            uv, ok, depth = proj(P)
            if not ok.all():
                continue
            if oid == 'table':
                col = (58, 64, 74)
            elif oid.startswith('fence'):
                continue
            elif 'block' in oid or oid.startswith('wp3') or oid.startswith('obj_'):
                col = (62, 136, 240)
            else:
                col = (110, 110, 110)
            is_dyn = ('block' in oid or oid.startswith('wp3') or oid.startswith('obj_'))
            for idx in ([0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]):
                faces.append((float(depth[idx].mean()), uv[idx].astype(np.int32), col, is_dyn, float(depth[idx].mean())))

        for _, poly, col, is_dyn, z_face in sorted(faces, key=lambda f: -f[0]):
            cv2.fillConvexPoly(img, poly, col, lineType=cv2.LINE_AA)
            cv2.polylines(img, [poly], True, tuple(int(v * 0.6) for v in col), 1, cv2.LINE_AA)
            if is_dyn:
                cv2.fillConvexPoly(depth_m, poly, float(z_face))

        top = next((c[2] + s[2] / 2 for oid, s, c, _ in self.scene if oid == 'table'), bs.Z_FLOOR)
        for v in np.arange(0.0, 0.81, 0.05):
            for a, b in (((v, -0.4, top), (v, 0.4, top)), ((0.0, v - 0.4, top), (0.8, v - 0.4, top))):
                uv, ok, _ = proj(np.array([a, b]))
                if ok.all():
                    cv2.line(img, tuple(uv[0].astype(int)), tuple(uv[1].astype(int)), (80, 88, 98), 1, cv2.LINE_AA)
        cv2.putText(img, f'SIMULATED CAMERA: {name}', (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)
        cv2.putText(img, time.strftime('%H:%M:%S'), (W - 90, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (160, 160, 160), 1, cv2.LINE_AA)
        depth_mm = np.clip(depth_m * 1000.0, 0, 65535).astype(np.uint16)
        return img, depth_mm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--static-wrist-tf', action='store_true',
                    help='publish frozen home-pose world->wrist TF to simulate Trap T2 static board_tf')
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = FakeCameras(static_wrist_tf=args.static_wrist_tf)
    print('fake cameras: tripod, third (top), wrist (RGB + 16UC1 depth). Ctrl+C to stop.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

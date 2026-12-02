#!/usr/bin/env python3
"""Configure the physical ENGR7001 xArm6 wrist stack in xarm_ros2 URDF/SRDF and patch custom home.

Models the exact measured wrist assembly:
  1. UFactory 6-axis F/T sensor (`uf_ft_sensor_link`): Ø75 mm × 73.5 mm wrist cylinder with
     66.0 mm axial flange-to-gripper offset so `link_tcp` matches measured 238 mm (closed) / 224 mm (open).
  2. D435i bracket (`d435i_bracket`) + wrist camera (`wrist_link`, plus `wrist_camera_link` alias).
  3. Front gripper fiducial plate (`gripper_fiducial_link`): 44 × 44 × 1.2 mm square marker mounted flat
     on the front white housing face (+X = +0.0206 m in gripper base, z = 0.055 m -> z = 0.121 m from flange).
  4. SRDF `<disable_collisions>` for all adjacent wrist/gripper links + custom `home` pose check/patch.

Usage:
  python3 configure_wrist_urdf.py                     # apply URDF/SRDF + custom home patch
  python3 configure_wrist_urdf.py --from-hand-eye wrist_hand_eye.json
  python3 configure_wrist_urdf.py --undo              # restore .v6.bak backups
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys

WS_CANDIDATES = (
    os.path.expanduser('~/xarm_ws/src/xarm_ros2'),
    os.path.expanduser('~/xarm6_ws/src/xarm_ros2'),
)
MARK = 'uf_ft_sensor_link'
BAK = '.v6.bak'

# Physical dimensions (metres)
FT_DIAMETER = 0.075
FT_CYL_HEIGHT = 0.0735     # visible F/T housing cylinder height
NET_EXT_OFFSET = 0.066     # net flange -> xarm_gripper_base_link z offset (0.066 + 0.172 = 0.238 m closed)
FLANGE_OD = 0.076
EDGE_DIST = 0.042
TAB_WIDTH = 0.061
BRACKET_THICK = 0.004
D435I = (0.090, 0.025, 0.025)
GLASS_TO_DEPTH_ORIGIN = 0.0043
DEPTH_ORIGIN_OFFSET = 0.0175
FIDUCIAL_SIZE = 0.044
FIDUCIAL_THICK = 0.0012
FIDUCIAL_X_IN_GRIPPER = 0.0206
FIDUCIAL_Z_IN_GRIPPER = 0.055

NEIGHBOURS = [
    'link5', 'link6', 'link_eef', 'xarm_gripper_base_link',
    'left_outer_knuckle', 'left_inner_knuckle', 'left_finger',
    'right_outer_knuckle', 'right_inner_knuckle', 'right_finger',
]

OLD_JOINT = """      <joint name="${prefix}gripper_fix" type="fixed">
        <parent link="${attach_to}"/>
        <child link="${prefix}xarm_gripper_base_link"/>
        <origin xyz="${attach_xyz}" rpy="${attach_rpy}"/>
      </joint>"""


def find_ws(explicit: str | None = None) -> str:
    if explicit:
        return os.path.expanduser(explicit)
    for c in WS_CANDIDATES:
        if os.path.isdir(c):
            return c
    return WS_CANDIDATES[0]


def nominal_wrist_pose() -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Nominal wrist_link pose in bracket frame (origin at gripper-side face on tool axis)."""
    cam_cx = FLANGE_OD / 2.0 + EDGE_DIST - D435I[1] / 2.0
    z = D435I[2] - GLASS_TO_DEPTH_ORIGIN
    xyz = (cam_cx, -DEPTH_ORIGIN_OFFSET, z)
    rpy = (math.pi, -math.pi / 2.0, 0.0)
    return xyz, rpy


def build_wrist_stack_xml(cam_name: str, xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> str:
    r = FT_DIAMETER / 2.0
    t = BRACKET_THICK
    tab_end = FLANGE_OD / 2.0 + EDGE_DIST - D435I[1] / 2.0 + 0.010
    L, D, H = D435I
    body = (-(D / 2.0 - GLASS_TO_DEPTH_ORIGIN), -DEPTH_ORIGIN_OFFSET, 0.0)
    ft_center_z = NET_EXT_OFFSET - FT_CYL_HEIGHT / 2.0
    alias = 'wrist_camera_link' if cam_name == 'wrist' else 'wrist_link'

    return f"""      <!-- {MARK}: ENGR7001 v6 wrist stack: UFactory F/T sensor + D435i bracket + wrist cam + front fiducial -->
      <link name="${{prefix}}{MARK}">
        <inertial>
          <origin xyz="0 0 {ft_center_z:.5g}" rpy="0 0 0"/>
          <mass value="0.42"/>
          <inertia ixx="0.0003" ixy="0" ixz="0" iyy="0.0003" iyz="0" izz="0.0003"/>
        </inertial>
        <visual>
          <origin xyz="0 0 {ft_center_z:.5g}" rpy="0 0 0"/>
          <geometry><cylinder radius="{r:.5g}" length="{FT_CYL_HEIGHT:.5g}"/></geometry>
          <material name="${{prefix}}FTDarkMetal"><color rgba="0.34 0.36 0.40 1"/></material>
        </visual>
        <collision>
          <origin xyz="0 0 {NET_EXT_OFFSET / 2.0:.5g}" rpy="0 0 0"/>
          <geometry><cylinder radius="{r:.5g}" length="{NET_EXT_OFFSET:.5g}"/></geometry>
        </collision>
      </link>
      <joint name="${{prefix}}{MARK}_fix" type="fixed">
        <parent link="${{attach_to}}"/>
        <child link="${{prefix}}{MARK}"/>
        <origin xyz="${{attach_xyz}}" rpy="${{attach_rpy}}"/>
      </joint>

      <link name="${{prefix}}d435i_bracket">
        <inertial>
          <origin xyz="{tab_end / 2.0:.5g} 0 {-t / 2.0:.5g}" rpy="0 0 0"/>
          <mass value="0.035"/>
          <inertia ixx="0.00001" ixy="0" ixz="0" iyy="0.00002" iyz="0" izz="0.00003"/>
        </inertial>
        <visual>
          <origin xyz="0 0 {-t / 2.0:.5g}" rpy="0 0 0"/>
          <geometry><cylinder radius="{FLANGE_OD / 2.0:.5g}" length="{t:.5g}"/></geometry>
          <material name="${{prefix}}BracketBlack"><color rgba="0.08 0.08 0.09 1"/></material>
        </visual>
        <visual>
          <origin xyz="{tab_end / 2.0:.5g} 0 {-t / 2.0:.5g}" rpy="0 0 0"/>
          <geometry><box size="{tab_end:.5g} {TAB_WIDTH:.5g} {t:.5g}"/></geometry>
          <material name="${{prefix}}BracketBlack"/>
        </visual>
        <collision>
          <origin xyz="{tab_end / 2.0:.5g} 0 {-t / 2.0:.5g}" rpy="0 0 0"/>
          <geometry><box size="{tab_end:.5g} {TAB_WIDTH:.5g} {t:.5g}"/></geometry>
        </collision>
      </link>
      <joint name="${{prefix}}d435i_bracket_fix" type="fixed">
        <parent link="${{prefix}}{MARK}"/>
        <child link="${{prefix}}d435i_bracket"/>
        <origin xyz="0 0 {NET_EXT_OFFSET:.5g}" rpy="0 0 0"/>
      </joint>

      <link name="${{prefix}}{cam_name}_link">
        <inertial>
          <origin xyz="{body[0]:.5g} {body[1]:.5g} {body[2]:.5g}" rpy="0 0 0"/>
          <mass value="0.072"/>
          <inertia ixx="0.00005" ixy="0" ixz="0" iyy="0.00001" iyz="0" izz="0.00005"/>
        </inertial>
        <visual>
          <origin xyz="{body[0]:.5g} {body[1]:.5g} {body[2]:.5g}" rpy="0 0 0"/>
          <geometry><box size="{D:.5g} {L:.5g} {H:.5g}"/></geometry>
          <material name="${{prefix}}RealSenseSilver"><color rgba="0.72 0.73 0.76 1"/></material>
        </visual>
        <collision>
          <origin xyz="{body[0]:.5g} {body[1]:.5g} {body[2]:.5g}" rpy="0 0 0"/>
          <geometry><box size="{D:.5g} {L:.5g} {H:.5g}"/></geometry>
        </collision>
      </link>
      <joint name="${{prefix}}{cam_name}_mount_joint" type="fixed">
        <parent link="${{prefix}}d435i_bracket"/>
        <child link="${{prefix}}{cam_name}_link"/>
        <origin xyz="{xyz[0]:.6g} {xyz[1]:.6g} {xyz[2]:.6g}" rpy="{rpy[0]:.7g} {rpy[1]:.7g} {rpy[2]:.7g}"/>
      </joint>
      <link name="${{prefix}}{alias}"/>
      <joint name="${{prefix}}{alias}_alias" type="fixed">
        <parent link="${{prefix}}{cam_name}_link"/>
        <child link="${{prefix}}{alias}"/>
        <origin xyz="0 0 0" rpy="0 0 0"/>
      </joint>

      <joint name="${{prefix}}gripper_fix" type="fixed">
        <parent link="${{prefix}}{MARK}"/>
        <child link="${{prefix}}xarm_gripper_base_link"/>
        <origin xyz="0 0 {NET_EXT_OFFSET:.5g}" rpy="0 0 0"/>
      </joint>

      <link name="${{prefix}}gripper_fiducial_link">
        <visual>
          <origin xyz="0 0 {-FIDUCIAL_THICK / 2.0:.5g}" rpy="0 0 0"/>
          <geometry><box size="{FIDUCIAL_SIZE:.5g} {FIDUCIAL_SIZE:.5g} {FIDUCIAL_THICK:.5g}"/></geometry>
          <material name="${{prefix}}FiducialWhite"><color rgba="0.96 0.96 0.96 1"/></material>
        </visual>
      </link>
      <joint name="${{prefix}}gripper_fiducial_fix" type="fixed">
        <parent link="${{prefix}}xarm_gripper_base_link"/>
        <child link="${{prefix}}gripper_fiducial_link"/>
        <origin xyz="{FIDUCIAL_X_IN_GRIPPER:.5g} 0 {FIDUCIAL_Z_IN_GRIPPER:.5g}" rpy="1.5707963 0 1.5707963"/>
      </joint>"""


def backup(path: str) -> None:
    if not os.path.exists(path + BAK):
        shutil.copy2(path, path + BAK)


def edit_urdf(urdf: str, cam_name: str, xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> bool:
    s = open(urdf, encoding='utf-8').read()
    if MARK in s:
        print(f'URDF already contains {MARK}, skipping (run --undo first to update).')
        return True
    if OLD_JOINT not in s:
        print('ERROR: expected gripper_fix block not found in', urdf)
        return False
    backup(urdf)
    open(urdf, 'w', encoding='utf-8', newline='\n').write(s.replace(OLD_JOINT, build_wrist_stack_xml(cam_name, xyz, rpy)))
    print('URDF updated:', urdf)
    return True


def edit_srdf(srdf: str, cam_name: str, apply_custom_home: bool) -> bool:
    s = open(srdf, encoding='utf-8').read()
    changed = False
    if MARK not in s:
        lines = s.split('\n')
        idx = next((i for i, ln in enumerate(lines) if 'disable_collisions' in ln and 'xarm_gripper_base_link' in ln), None)
        if idx is None:
            print('ERROR: no disable_collisions line for xarm_gripper_base_link in', srdf)
            return False
        indent = re.match(r'\s*', lines[idx]).group(0)
        new_links = [MARK, 'd435i_bracket', f'{cam_name}_link',
                     'wrist_camera_link' if cam_name == 'wrist' else 'wrist_link', 'gripper_fiducial_link']
        add = []
        for i_a, a in enumerate(new_links):
            for b in new_links[i_a + 1:] + NEIGHBOURS:
                add.append(f'{indent}<disable_collisions link1="${{prefix}}{a}" link2="${{prefix}}{b}" reason="Adjacent"/>')
        backup(srdf)
        lines[idx + 1:idx + 1] = add
        s = '\n'.join(lines)
        changed = True
    if apply_custom_home and 'Custom home: folded pose' not in s:
        patch_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'patches', 'xarm_ros2-custom-home.patch')
        ws_root = os.path.dirname(os.path.dirname(os.path.dirname(srdf)))
        if os.path.exists(patch_path):
            r = subprocess.run(['git', 'apply', '--check', patch_path], cwd=ws_root, capture_output=True, text=True)
            if r.returncode == 0:
                backup(srdf)
                open(srdf, 'w', encoding='utf-8', newline='\n').write(s)
                subprocess.run(['git', 'apply', patch_path], cwd=ws_root, check=True)
                s = open(srdf, encoding='utf-8').read()
                print('Applied xarm_ros2-custom-home.patch to SRDF')
                changed = False
    if changed:
        open(srdf, 'w', encoding='utf-8', newline='\n').write(s)
        print('SRDF updated:', srdf)
    return True


def undo(urdf: str, srdf: str) -> None:
    for p in (urdf, srdf):
        if os.path.exists(p + BAK):
            shutil.copy2(p + BAK, p)
            os.remove(p + BAK)
            print('Restored', p)
        else:
            print('No backup for', p)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ws', default=None, help='Path to xarm_ros2 source directory')
    ap.add_argument('--undo', action='store_true')
    ap.add_argument('--camera-name', default='wrist', help='RealSense camera_name (default: wrist)')
    ap.add_argument('--wrist-xyz', type=float, nargs=3)
    ap.add_argument('--wrist-rpy', type=float, nargs=3)
    ap.add_argument('--from-hand-eye', default=None, help='Optional JSON from fiducial_self_calib wrist hand-eye')
    ap.add_argument('--no-custom-home', action='store_true')
    args = ap.parse_args()

    ws = find_ws(args.ws)
    urdf = os.path.join(ws, 'xarm_description/urdf/gripper/xarm_gripper.urdf.xacro')
    srdf = os.path.join(ws, 'xarm_moveit_config/srdf/_xarm6_macro.srdf.xacro')
    if args.undo:
        undo(urdf, srdf)
        return 0
    for p in (urdf, srdf):
        if not os.path.exists(p):
            print('Missing file:', p)
            return 1

    xyz, rpy = nominal_wrist_pose()
    if args.from_hand_eye and os.path.exists(args.from_hand_eye):
        he = json.loads(open(args.from_hand_eye, encoding='utf-8').read())
        if 'bracket_xyz' in he and 'bracket_rpy' in he:
            xyz = tuple(float(v) for v in he['bracket_xyz'])
            rpy = tuple(float(v) for v in he['bracket_rpy'])
    if args.wrist_xyz:
        xyz = tuple(args.wrist_xyz)
    if args.wrist_rpy:
        rpy = tuple(args.wrist_rpy)

    ok = edit_urdf(urdf, args.camera_name, xyz, rpy) and edit_srdf(srdf, args.camera_name, not args.no_custom_home)
    if ok:
        ws_top = os.path.dirname(os.path.dirname(ws))
        print(f'\nRebuild when ready:\n  cd {ws_top} && colcon build --packages-select xarm_description xarm_moveit_config && source install/setup.bash')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Hold-to-move jogging and single motion-authority node. Works with ANY input that publishes sensor_msgs/Joy
on /etee/joy (Etee trackpads via etee_reader_windows.py, or the keyboard via keyboard_reader_windows.py, both
through etee_bridge.py).

While you hold a direction the arm keeps moving at a constant slow speed; when you let go it stops at once.
Each hold is ONE straight-line MoveIt path (collision checked: table, block, power box, fence walls), sent
straight to the arm's trajectory controller so a release can cancel it immediately.

  Joy axes: [left x (left/right), left y (forward/back), right x (unused), right y (up/down)]
  Joy buttons: [left touched, right touched, close gripper, open gripper]

  python3 etee_hold.py                    constant 0.01 m/s (default)
  python3 etee_hold.py --speed 0.005      even slower
  python3 etee_hold.py --analog           speed follows how hard the pad is pushed (3 levels)
  python3 etee_hold.py --dry-run          read the input and print what would happen; the arm never moves

v4: closing the gripper on a scene object (perceived block or the demo block) attaches it automatically, so it
lifts with the arm; opening releases it and it drops onto the table or the block below. --no-auto-grasp turns this off.

v6/merged: single motion authority (/twin/motion_request -> MotionGate -> /twin/motion_result), Airbus envelope
protection with exact 3D tilted-gripper + D435i lowest_tool_z clearance, 5-check Zero F/T guard, bounded
F/T-guarded touch_off lease, input/F/T spike filters, predictive intent ghost, target slots, Q/E/I/J/K/L/U/Z/X
fine twist/tilt/level/joint control, and --confirm-token-file single-use startup authentication.
Real arm: supervisor present, E-stop in reach, simulate first.
"""
import argparse
import copy
import json
import math
import os
import sys
import time
import uuid

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose, TwistStamped, WrenchStamped
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    PlanningScene,
    PlanningSceneComponents,
    RobotState,
    RobotTrajectory,
)
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPlanningScene, GetStateValidity
from rclpy.action import ActionClient, get_action_names_and_types
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState, Joy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float32MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import build_scene as bs
import etee_input
import go_home
import intent_preview as ipv
import motion_gate as mg
import pick_place_sim as pp
import twin_grasp as tg
from envelope_protection import (
    DRIVE_CLOSED,
    EnvelopeConfig,
    FTSpikeFilter,
    InputSpikeFilter,
    TouchOffLease,
    check_ft_tare_guard,
    evaluate_envelope,
    evaluate_semantic_caution,
    half_gap_from_drive,
    lowest_tool_z,
    tool_envelope_bounds,
)
try:                                   # PR #1 (hand clearance ramp / CBF); absent on older envelope_protection
    from envelope_protection import HandClearanceConfig
except ImportError:                    # pragma: no cover - depends on merge order
    HandClearanceConfig = None
from etee_input import describe_direction, pad_command, speed_fraction
from ft_gravity_comp import FTGravityCompensator, ToolGravityModel, predicted_gravity_shift_n
from held_object_feedback import TOPIC as HELD_OBJECT_TOPIC, HeldObjectFeedback
from wp3_health_caution import HealthCaution
from target_slots import DEFAULT_SLOTS, check_slot_alignment
from xarm_kin import fk_tcp

TOPIC = '/etee/joy'
STALE_S = 0.5
PLAN_LENGTH = 0.50           # m, longest single hold; it normally ends at a limit first
RAMP_M = 0.015               # m, eases in and out over this distance at the start and end of a path
MIN_SPEED_FRACTION = 0.35
HAND_HOLD_FRAC = 0.02        # ramp/cbf hand modes: below 2 % of full speed the hold stops instead of crawling
JOINT_STEP_MAX = 0.30        # rad: the arm's measured start must match MoveIt's start state within this
MIN_CLEARANCE = 0.0015       # m above the MODELLED table top (fingertip height); v4: was 6 mm
_fx0, _fx1, _fy0, _fy1 = bs.fence_limits()     # fingertips stay inside the table-edge walls (see build_scene.py)
REACH_X = 0.65               # m: forward limit. Tool-down reach is ~0.70 m at table height, ~0.59 m at z=0.30
LIMITS = {'x': (max(0.12, _fx0), min(REACH_X, _fx1)), 'y': (_fy0, _fy1), 'z_max': 0.40}
DIR_CHANGE_DEG = 25.0
LIMIT_STOP_M = 0.001         # stop when the lowest tool point is within this distance of a limit
MIN_PATH_M = 0.002           # shortest path worth planning
MAX_STEP = 0.005             # m between planned points (smaller = safer joint steps, slower planning)
TCP_CLOSED_M = bs.FINGERTIP_CLOSED  # flange to fingertips, gripper CLOSED (measured 24 Nov)
TCP_OPEN_M = bs.FINGERTIP_OPEN      # gripper fully OPEN (measured 24 Nov)
FINGER_LINKS = ['left_outer_knuckle', 'left_inner_knuckle', 'left_finger',
                'right_outer_knuckle', 'right_inner_knuckle', 'right_finger', 'link_tcp']
JS_GAP_STOP_S = 0.10         # stop if the driver's joint states pause this long while moving
FAST_JS_TOPIC = '/xarm/joint_states'  # driver's own joint states (~150 Hz on the real arm)
CMD_VEL_TOPIC = '/twin/cmd_vel'       # velocity commands from other nodes (WP5); see INTERFACE.md
CMD_VEL_TIMEOUT = 0.3        # s: a velocity command older than this stops the arm
LEVEL_CHANGE_S = 0.2         # a speed level must hold this long before the path is restarted
# v6/v8: fine control for picking (twist / tilt the gripper about the fingertip, move one joint)
JOG_TOPIC = '/twin/joint_jog'        # Float32MultiArray [joint 1..6, rad/s signed]; same 0.3 s timeout as cmd_vel
TILT_MAX_DEG = 50.0          # the gripper may lean at most this far from pointing straight down
ROT_CHUNK_DEG = 90.0         # one held twist/tilt plans at most this far (it re-plans if you keep holding)
ROT_STEP_DEG = 3.0           # degrees between orientation waypoints
JOINT_CHUNK = 0.8            # rad, one held joint move plans at most this far
JOINT_CHECK_STEP = 0.02      # rad between collision-checked states on a joint move
JOINT_RAMP = 0.06            # rad of ease-in/out on twist, tilt and joint moves
# xArm 6 joint limits (rad), a little inside the hardware ones
JOINT_LIMITS = [(-6.2, 6.2), (-2.03, 2.07), (-3.90, 0.17), (-6.2, 6.2), (-1.67, 3.12), (-6.2, 6.2)]


def ang_cap(speed):
    """rad/s for twist, tilt and single-joint moves, tied to the tool speed (real 30 mm/s -> 0.3 rad/s = 17 deg/s)."""
    return max(0.12, min(0.6, speed * 10.0))


def quat_to_R(q):
    return tg.quat_to_matrix((q.x, q.y, q.z, q.w))


def axis_angle_R(axis, a):
    axis = np.asarray(axis, float) / (np.linalg.norm(axis) or 1.0)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def tilt_deg(R):
    """How far the tool axis (its z) leans away from straight down."""
    return math.degrees(math.acos(max(-1.0, min(1.0, -float(R[2, 2])))))


def time_parameterise_joint(traj, qdot):
    """Timing by joint motion: the fastest joint moves at qdot rad/s, easing in and out over JOINT_RAMP rad."""
    pts = traj.joint_trajectory.points
    if len(pts) < 2:
        return
    q = [np.array(p.positions) for p in pts]
    ds = [float(np.max(np.abs(q[i + 1] - q[i]))) for i in range(len(q) - 1)]
    total, t, s = sum(ds), 0.0, 0.0
    pts[0].time_from_start.sec, pts[0].time_from_start.nanosec = 0, 0
    for i in range(1, len(pts)):
        mid = s + ds[i - 1] / 2.0
        ramp = min(1.0, mid / JOINT_RAMP, (total - mid) / JOINT_RAMP)
        v = qdot * max(0.3, math.sqrt(max(ramp, 0.0)))
        t += max(ds[i - 1] / v, 0.005)
        s += ds[i - 1]
        pts[i].time_from_start.sec, pts[i].time_from_start.nanosec = int(t), int((t - int(t)) * 1e9)
    for p in pts:
        p.velocities, p.accelerations = [], []


def limit_reason(p, d, zmin=None, lowest_z=None):
    """Which limit stops a move from point p along d (for the message)."""
    if zmin is None:
        zmin = bs.Z_FLOOR + bs.Z_MARGIN + MIN_CLEARANCE
    z_eff = float(p[2]) if lowest_z is None else float(lowest_z)
    names = (('FORWARD', 'x', LIMITS['x'][1]), ('BACK', 'x', LIMITS['x'][0]),
             ('LEFT', 'y', LIMITS['y'][1]), ('RIGHT', 'y', LIMITS['y'][0]),
             ('UP', 'z', LIMITS['z_max']), ('DOWN (table)', 'z', zmin))
    for name, ax, lim in names:
        i = 'xyz'.index(ax)
        cur = z_eff if i == 2 and d[i] < -0.3 else p[i]
        if (d[i] > 0.3 and cur >= lim - 0.005 and lim == (LIMITS['x'][1], LIMITS['y'][1], LIMITS['z_max'])[i]) or \
           (d[i] < -0.3 and cur <= lim + 0.005 and lim == (LIMITS['x'][0], LIMITS['y'][0], zmin)[i]):
            return f'{name} limit ({ax}={lim:.2f} m)'
    return 'workspace limit'


def max_length(p, d, zmin=None, lowest_z=None):
    """Longest distance along unit vector d that keeps the fingertips and lowest tool point inside the limits."""
    if zmin is None:
        zmin = bs.Z_FLOOR + bs.Z_MARGIN + MIN_CLEARANCE
    lo = (LIMITS['x'][0], LIMITS['y'][0], zmin)
    hi = (LIMITS['x'][1], LIMITS['y'][1], LIMITS['z_max'])
    z_eff = float(p[2]) if lowest_z is None else float(lowest_z)
    L = PLAN_LENGTH
    for i in range(3):
        if d[i] > 1e-6:
            L = min(L, (hi[i] - p[i]) / d[i])
        elif d[i] < -1e-6:
            cur = z_eff if i == 2 else p[i]
            L = min(L, (lo[i] - cur) / d[i])
    return max(L, 0.0)


def max_length_for_pose(p_flange, R_wf, tcp_off, half_gap_m, d, zmin=None):
    """Straight-line clearance accounting for exact 3D tilted-gripper + D435i lowest_tool_z."""
    tip_xyz, low_z = tool_envelope_bounds(p_flange, R_wf, tcp_off, half_gap_m)
    return max_length(tip_xyz, d, zmin=zmin, lowest_z=low_z)


def joint_speed_cap(speed):
    """rad/s limit on any joint, tied to the tool speed (legit joint motion is about 4-10 rad per metre of tool travel)."""
    return max(0.15, speed * 14.0)


def max_joint_step(traj):
    q = [np.array(p.positions) for p in traj.joint_trajectory.points]
    return max((float(np.max(np.abs(q[i + 1] - q[i]))) for i in range(len(q) - 1)), default=0.0)


FLIP_STEP = 0.5          # rad: any neighbouring points this far apart in one joint are a flip, whatever the spacing
FLIP_MIN_STEP = 0.10     # rad: below this a step is never a flip
FLIP_RATIO = 20.0        # rad of joint motion per metre of fingertip travel; legit paths are about 4-10, flips 50+


def find_flip_at(traj, tcp_offset):
    """(index, message) of the first IK flip (between point index and index + 1), or (None, None) if smooth."""
    pts = traj.joint_trajectory.points
    q = [np.array(p.positions) for p in pts]
    pos = [fk_tcp(qi, tcp_offset)[0] for qi in q]
    for i in range(len(q) - 1):
        step = float(np.max(np.abs(q[i + 1] - q[i])))
        ds = float(np.linalg.norm(pos[i + 1] - pos[i]))
        if step > FLIP_STEP:
            return i, f'IK flip: one joint jumps {step:.2f} rad between neighbouring path points'
        if step > FLIP_MIN_STEP and step / max(ds, 0.002) > FLIP_RATIO:
            return i, f'IK flip: joints moved {step:.2f} rad while the fingertips moved only {ds * 100:.1f} cm'
    return None, None


def find_flip(traj, tcp_offset):
    return find_flip_at(traj, tcp_offset)[1]


def path_length(traj, upto, tcp_offset):
    pts = traj.joint_trajectory.points[:upto + 1]
    if len(pts) < 2:
        return 0.0
    a = fk_tcp(np.array(pts[0].positions), tcp_offset)[0]
    b = fk_tcp(np.array(pts[-1].positions), tcp_offset)[0]
    return float(np.linalg.norm(np.asarray(b) - np.asarray(a)))


def time_parameterise(traj, speed, tcp_offset):
    """Give a MoveIt joint path timing: tool speed `speed` m/s with a gentle ease-in and ease-out."""
    pts = traj.joint_trajectory.points
    if len(pts) < 2:
        return
    q = [np.array(p.positions) for p in pts]
    pos = [fk_tcp(qi, tcp_offset)[0] for qi in q]
    ds = [float(np.linalg.norm(pos[i + 1] - pos[i])) for i in range(len(q) - 1)]
    total = sum(ds)
    t, s = 0.0, 0.0
    pts[0].time_from_start.sec, pts[0].time_from_start.nanosec = 0, 0
    pts[0].velocities, pts[0].accelerations = [], []
    for i in range(1, len(pts)):
        s_mid = s + ds[i - 1] / 2.0
        ramp = min(1.0, s_mid / RAMP_M, (total - s_mid) / RAMP_M)
        v = speed * max(MIN_SPEED_FRACTION, math.sqrt(max(ramp, 0.0)))
        dt = ds[i - 1] / v if v > 0 else 0.0
        dt = max(dt, float(np.max(np.abs(q[i] - q[i - 1]))) / joint_speed_cap(speed), 0.005)
        t += dt
        s += ds[i - 1]
        pts[i].time_from_start.sec = int(t)
        pts[i].time_from_start.nanosec = int((t - int(t)) * 1e9)
        pts[i].velocities, pts[i].accelerations = [], []
    n = len(pts)
    tt = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
    for i in range(n):
        if i == 0 or i == n - 1 or tt[i + 1] - tt[i - 1] <= 1e-6:
            v = np.zeros_like(q[i])
        else:
            v = (q[i + 1] - q[i - 1]) / (tt[i + 1] - tt[i - 1])
        pts[i].velocities = [float(x) for x in v]
        pts[i].accelerations = []


class EteeHold(pp.PickPlace):
    def __init__(self, args):
        super().__init__()
        self.speed = args.speed
        self.dry = args.dry_run
        self.analog = args.analog
        self.blocked = None                 # direction that hit a limit; ignored until released or moved elsewhere
        self.settle = args.settle
        self.flips = (-1.0 if args.flip_x else 1.0, -1.0 if args.flip_y else 1.0, -1.0 if args.flip_z else 1.0)
        self.armed = False
        self.rest_since = None
        self.grip_close = pp.GRIP_CLOSE
        self.joy = None
        self.joy_time = 0.0
        self.prev_buttons = []
        self.goal_handle = None
        self.result_future = None
        self.active_dir = None
        self.active_frac = None
        self.ref_orientation = None
        self.pending_level = (None, 0.0)
        self.cache, self.cache_pose = {}, None
        self.retry_after = 0.0
        self.info = {}
        self.max_step = args.max_step
        self.auto_grasp = not args.no_auto_grasp
        self.held = None                     # id of the object attached to the gripper
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.events = self.create_publisher(String, '/twin/object_events', 10)
        self.explained = None
        self.length_cap = None               # set only while lifting before a close
        self.cmd_vel, self.cmd_vel_time = None, 0.0
        self.grip_request = None
        self.sim = bool(getattr(args, 'sim', False))
        self.home_request = None             # only 'stop' emergency cancel is honoured on /twin/home
        self.last_reason = ''
        self.create_subscription(TwistStamped, CMD_VEL_TOPIC, self.on_cmd_vel, 10)
        self.create_subscription(String, '/twin/gripper_cmd', self.on_grip_cmd, 10)
        self.create_subscription(String, '/twin/home', self.on_home, 10)
        self.jog, self.jog_time = None, 0.0
        self.last_response_ms = None
        self.last_plan_ms = None
        self.sent_at, self.sent_q = None, None
        self.create_subscription(Float32MultiArray, JOG_TOPIC, self.on_jog, 10)
        self.active_spec = None              # ('rot', axis, 1, frac) / ('level', 0, 1, frac) / ('joint', j, sign, frac)
        self.spec_name = ''
        self.state_pub = self.create_publisher(String, '/twin/state', 10)
        self.last_state = 0.0
        self.create_subscription(Joy, TOPIC, self.on_joy, 10)
        self.js = None
        self.js_t = 0.0
        self.hist = []                       # (time, arm joint angles) for the watchdog
        self.pending = None                  # goal being sent to the controller
        self.to_cancel = []                  # goals to cancel as soon as the controller accepts them
        self.cancel_pending = False
        self.fjt = None
        self.grip_fjt = None                # the gripper's own trajectory controller (found on first use)
        self.grip_fjt_tried = False
        self.last_stop = 0.0
        self.motion_since = None
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.fast_q, self.fast_t = None, 0.0
        self.js_gap_stops = 0
        self.create_subscription(JointState, FAST_JS_TOPIC, self.on_fast_js, 50)

        # v6: Airbus envelope protection, input & F/T spike filters, touch-off lease, target slots, ghost preview
        self.touch_off = TouchOffLease()
        self.env_cfg = EnvelopeConfig(
            enabled=not args.no_envelope,
            table_z_min=self.normal_z_min(),
            limits_xy=(LIMITS['x'][0], LIMITS['x'][1], LIMITS['y'][0], LIMITS['y'][1]),
            z_max=LIMITS['z_max'],
        )
        self.last_env = {'enabled': self.env_cfg.enabled, 'min_clearance_mm': None, 'nearest': '', 'speed_scale': 1.0}
        self.input_filter = InputSpikeFilter()
        self.spike_filter_on = not args.no_spike_filter
        self.ft_filter = FTSpikeFilter(auto_tare_samples=0)
        self.force_limit_n = float(args.force_limit_n)
        self.last_ft = None
        self.last_ft_pub = 0.0
        self.last_ft_t = 0.0
        self.last_input_t = 0.0
        self.ft_boot_attempted = False
        self.ft_untared_reason = 'awaiting_samples'
        self.ft_pub = self.create_publisher(String, '/twin/ft_wrench', 10)
        self.twin_events_pub = self.create_publisher(String, '/twin/events', 10)
        self.create_subscription(WrenchStamped, '/xarm/uf_ftsensor_ext_states', self.on_ft_wrench, 20)
        self.create_subscription(WrenchStamped, '/xarm/uf_ft_sensor_ext_data', self.on_ft_wrench, 20)
        self.create_subscription(String, '/twin/ft_tare', self.on_ft_tare_cmd, 10)
        self.create_subscription(String, '/twin/touch_off_lease', self.on_touch_off_lease, 10)
        self.hand_slowdown_on = not getattr(args, 'no_hand_slowdown', False)
        self._last_gpu_dets = None
        self._last_gpu_dets_t = 0.0
        self.create_subscription(String, '/wp3_live/gpu_detections', self.on_gpu_detections, 5)
        # Tier 2: degraded /wp3_live/health -> advisory speed cap (min() with envelope + hand caution)
        self.health_caution = HealthCaution(enabled=not getattr(args, 'no_health_caution', False),
                                            degraded_scale=float(getattr(args, 'health_caution_scale', 0.40)))
        self.last_health_c = {'active': False, 'speed_scale': 1.0, 'reason': 'no_health_topic', 'reasons': []}
        self.create_subscription(String, '/wp3_live/health', self.on_wp3_health, 5)
        # Hand clearance ramp / CBF (envelope_protection PR #1). Default 'flat' = the legacy 0.35x cap.
        self.hand_mode = str(getattr(args, 'hand_clearance_mode', 'flat') or 'flat')
        if self.hand_mode != 'flat' and HandClearanceConfig is None:
            print(f'  WARNING: --hand-clearance-mode {self.hand_mode} needs the envelope_protection hand-clearance '
                  f'update (PR #1); using flat')
            self.hand_mode = 'flat'
        self.hand_cfg = None if self.hand_mode == 'flat' else HandClearanceConfig(mode=self.hand_mode, tcp_frame='world')
        self.T_world_table = None                  # (R, t) from /twin/table_calibration: WP3 jenga_table -> world
        self.last_hand_c = {'active': False, 'hold': False}
        self.create_subscription(String, '/twin/table_calibration', self.on_table_calibration, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        # Tier 2: tilted-wrist tool gravity compensation on the F/T reading (OFF unless --ft-gravity-comp)
        com = getattr(args, 'tool_com_m', None) or (0.0, 0.0, 0.0)
        self.ft_grav = FTGravityCompensator(
            ToolGravityModel(mass_kg=float(getattr(args, 'tool_mass_kg', 0.0) or 0.0), com_s=com),
            enabled=bool(getattr(args, 'ft_gravity_comp', False)))
        self._grav_warned_at = 0.0
        # Tier 2: Twin -> WP3 held-object feedback (latched; on change + 1 Hz heartbeat)
        self.held_fb = HeldObjectFeedback()
        self.held_pub = self.create_publisher(String, HELD_OBJECT_TOPIC, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

        self._scene_cache_t = 0.0
        self._scene_fixed_boxes = []
        self._scene_dyn_boxes = []
        self.slots = list(DEFAULT_SLOTS)
        self.plan_cli = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.ghost_pub = self.create_publisher(String, '/twin/ghost_trajectory', 5)
        self.create_subscription(String, '/twin/envelope_cmd', self.on_envelope_cmd, 10)
        self.create_subscription(String, '/twin/target_slots', self.on_target_slots, 10)
        self.create_subscription(String, '/twin/ghost_cmd', self.on_ghost_cmd, 10)

        # v6: single motion authority (/twin/motion_request -> MotionGate -> /twin/motion_result)
        self.real = bool(getattr(args, 'real', False))
        self.gate = mg.MotionGate(mg.GateConfig(
            real=self.real, allow_active_calibration=bool(getattr(args, 'allow_active_calibration', False))))
        self._req_queue = []
        self.gated = None
        self._preview = None
        self.active_jt, self.active_t0 = None, 0.0
        self.result_pub = self.create_publisher(String, '/twin/motion_result', QoSProfile(
            depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String, '/twin/motion_request', self.on_motion_request, 10)
        qos_tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.authority_pub = self.create_publisher(String, '/twin/motion_authority', qos_tl)
        self.intent_pub = self.create_publisher(String, '/twin/intent_preview', 5)
        self._reapply_acm = False
        self._ghost_queue = []
        self.create_subscription(String, '/twin/scene_built', self._on_scene_built, 10)
        self._last_intent = 0.0
        self._publish_authority()
        self.create_timer(1.0, self._publish_authority)

    # ---- tool geometry, clearance & lease helpers -----------------------------------------------------------
    def normal_z_min(self) -> float:
        return bs.Z_FLOOR + bs.Z_MARGIN + MIN_CLEARANCE

    def effective_z_min(self, xy, now: float | None = None) -> float:
        t = time.monotonic() if now is None else float(now)
        return self.touch_off.effective_z_min(self.normal_z_min(), xy, t)

    def _traj_min_above_floor(self, xy, now: float | None = None) -> float:
        zmin = self.effective_z_min(xy, now)
        return (zmin - bs.Z_FLOOR) - 0.0005

    def current_half_gap(self) -> float:
        if self.js is not None:
            pos = dict(zip(self.js.name, self.js.position))
            if pp.GRIPPER_JOINT in pos:
                return half_gap_from_drive(pos[pp.GRIPPER_JOINT])
        return half_gap_from_drive(None)

    def current_flange_and_R(self):
        q = self.q_now()
        if q is not None:
            return fk_tcp(np.asarray(q, dtype=float), 0.0)
        tip = self.tip_now()
        if tip is None:
            return None, None
        return np.array([tip.position.x, tip.position.y, tip.position.z], dtype=float), quat_to_R(tip.orientation)

    def current_tool_bounds(self):
        p_flange, R_wf = self.current_flange_and_R()
        if p_flange is None or R_wf is None:
            return None
        return tool_envelope_bounds(p_flange, R_wf, self.tcp_off(), self.current_half_gap())

    def _on_touch_off_restored(self, reason: str) -> None:
        self.env_cfg.table_z_min = self.normal_z_min()
        self.cache = {}
        self.blocked = None
        print(f'CALIB_CLEARANCE_RESTORED ({reason})')
        self.twin_events_pub.publish(String(data=json.dumps({
            'event': 'CALIB_CLEARANCE_RESTORED', 'reason': reason, 'stamp_wall': time.time(),
        })))

    def on_gpu_detections(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self._last_gpu_dets = data
                self._last_gpu_dets_t = time.monotonic()
        except Exception:
            pass

    def on_wp3_health(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = None
        self.health_caution.on_health(data, time.monotonic())

    def publish_held(self, payload):
        if payload is not None:
            self.held_pub.publish(String(data=json.dumps(payload)))

    def on_table_calibration(self, msg):
        try:
            c = json.loads(msg.data)
            R = tg.quat_to_matrix(tuple(float(v) for v in c['rotation_xyzw']))
            t = np.asarray([float(v) for v in c['translation']], dtype=np.float64)
            if np.all(np.isfinite(R)) and np.all(np.isfinite(t)) and t.shape == (3,):
                self.T_world_table = (np.asarray(R, dtype=np.float64), t)
        except Exception:
            pass

    def combined_caution_scale(self, now, tcp=None, move_dir=None, frac=1.0):
        """min() of the YOLOE hand caution and the degraded-WP3 health caution (both advisory, never > 1.0).

        With --hand-clearance-mode ramp|cbf the hand caution follows the TCP-to-hand distance (WP3 hand points
        are in jenga_table; /twin/table_calibration supplies table -> world). Without a TCP or table transform
        envelope_protection falls back to the flat cap. Straight-line holds can only be scaled, so the CBF's
        uniform `speed_scale` is used, not its redirected velocity."""
        kw = {}
        if self.hand_cfg is not None:
            kw = dict(clearance=self.hand_cfg, tcp_xyz=tcp, hand_to_tcp_frame=self.T_world_table,
                      move_dir=move_dir, cmd_speed_frac=float(frac))
        sem_c = evaluate_semantic_caution(self._last_gpu_dets, now, self._last_gpu_dets_t,
                                          enabled=self.hand_slowdown_on, **kw)
        self.last_hand_c = sem_c
        self.last_env['hand_hold'] = bool(sem_c.get('hold', False))
        if sem_c.get('clearance_m') is not None:
            self.last_env['hand_clearance_m'] = sem_c['clearance_m']
        hc = self.health_caution.evaluate(now)
        self.last_health_c = hc
        self.last_env['hand_caution'] = sem_c['active']
        self.last_env['health_caution'] = hc['active']
        self.last_env['health_caution_reasons'] = list(hc.get('reasons') or [])
        return min(float(sem_c['speed_scale']), float(hc['speed_scale']))

    def on_touch_off_lease(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(d, dict):
            return
        act = str(d.get('action') or d.get('command') or '').strip().lower()
        lid = d.get('lease_id')
        now = time.monotonic()
        if act == 'acquire':
            ok, why = self.touch_off.acquire(
                str(lid or ''), str(d.get('source', '')), str(d.get('approval', '')), now,
            )
            self.twin_events_pub.publish(String(data=json.dumps({
                'event': 'touch_off_lease', 'action': 'acquire', 'ok': ok, 'reason': why, 'lease_id': lid,
            })))
            if ok:
                self.cache = {}
                self.blocked = None
                print(f'  [touch_off] lease acquired ({lid}): bounded cylinder floor active, 5 mm/s cap, 2.5 N F/T limit')
            else:
                self.last_reason = f'touch_off_lease refused ({why})'
                print(f'  [touch_off] lease acquire refused: {why}')
        elif act == 'heartbeat':
            ok, why = self.touch_off.heartbeat(str(lid or ''), now)
            if not ok and why in ('heartbeat_ttl_expired', 'max_duration_expired'):
                self._on_touch_off_restored(why)
        elif act == 'release':
            ok, why = self.touch_off.release(None if lid is None else str(lid))
            if ok:
                self._on_touch_off_restored(why)

    # ---- v6 motion authority -------------------------------------------------------------------------------
    def _publish_authority(self):
        self.authority_pub.publish(String(data=json.dumps({
            'node': self.get_name(), 'pid': os.getpid(), 'real': self.real, 'dry_run': self.dry,
            'gate': mg.REQUEST_SCHEMA, 'calib_pose_set': mg.CALIB_POSE_SET_ID,
            'active_calibration_enabled': self.gate.cfg.allow_active_calibration, 'stamp_wall': time.time()})))

    def _on_scene_built(self, _msg):
        self._reapply_acm = True

    def on_motion_request(self, msg):
        if len(self._req_queue) < 8:
            self._req_queue.append(msg.data)

    def _result(self, request_id, status, reason='', **extra):
        res = mg.make_result(request_id, status, reason, **extra)
        self.gate.record_result(request_id, res)
        self.result_pub.publish(String(data=json.dumps(res)))
        print(f'  [gate] {request_id[:8]} {status}{": " + reason if reason else ""}')

    def js_fresh(self):
        return self.fast_fresh() or (self.js is not None and time.monotonic() - self.js_t < 0.1)

    def q_now(self):
        if self.fast_fresh():
            return [float(v) for v in self.fast_q]
        if self.js is None:
            return None
        pos = dict(zip(self.js.name, self.js.position))
        names = ['joint%d' % i for i in range(1, 7)]
        return [float(pos[n]) for n in names] if all(n in pos for n in names) else None

    def process_motion_requests(self, operator_active, cv_active):
        while self._req_queue:
            text = self._req_queue.pop(0)
            req, why = self.gate.parse(text)
            if req is None:
                print(f'  [gate] ignored malformed request: {why}')
                continue
            rid = req['request_id']
            ctx = mg.GateContext(
                now_wall=time.time(), operator_active=operator_active, cmd_vel_active=cv_active,
                moving=self.moving() or self.gated is not None, dry_run=self.dry, js_fresh=self.js_fresh(),
                q_now=self.q_now(), preview=self._preview)
            dec = self.gate.evaluate(req, ctx)
            if dec.duplicate_replay:
                if dec.cached_result:
                    self.result_pub.publish(String(data=json.dumps(dec.cached_result)))
                continue
            if not dec.ok:
                self.last_reason = f'{dec.kind or req.get("kind")}: {dec.reason}'
                self._result(rid, 'rejected', dec.reason, kind=dec.kind)
                continue
            self._result(rid, 'received', '', kind=dec.kind)
            jt, why = self._gated_trajectory(dec)
            if jt is None:
                self.last_reason = f'{dec.kind}: {why}'
                self._result(rid, 'rejected', why, kind=dec.kind)
                continue
            self.stop()
            self.goal_handle, self.result_future = None, None
            self.send_trajectory(jt)
            self.active_jt, self.active_t0 = jt, time.monotonic()
            self.gated = {'request_id': rid, 'kind': dec.kind, 'goal_q': dec.goal_q, 'started': time.monotonic(),
                          'duration': jt.points[-1].time_from_start.sec + jt.points[-1].time_from_start.nanosec * 1e-9}
            self._preview = None                   # a preview is single-use
            self.cache = {}
            self._result(rid, 'accepted', '', kind=dec.kind, duration_s=round(self.gated['duration'], 2))

    def _gated_trajectory(self, dec):
        """Plan (or reuse the reviewed preview), then apply the same checks and timing as jog paths."""
        if self.fjt is None:
            return None, 'no_arm_controller'
        q_meas = self.q_now()
        if dec.kind == 'execute_preview' and self._preview is not None:
            sol = RobotTrajectory()
            sol.joint_trajectory = copy.deepcopy(self._preview['jt'])
        else:
            if not self.plan_cli.wait_for_service(timeout_sec=2.0):
                return None, 'planner_unavailable'
            req = GetMotionPlan.Request()
            mpr = MotionPlanRequest()
            mpr.group_name = pp.ARM_GROUP
            mpr.max_velocity_scaling_factor = 0.1
            mpr.max_acceleration_scaling_factor = 0.1
            mpr.allowed_planning_time = 5.0
            if self.js is not None:
                mpr.start_state.joint_state = self.js
            c = Constraints()
            for i, v in enumerate(dec.goal_q, start=1):
                c.joint_constraints.append(JointConstraint(
                    joint_name=f'joint{i}', position=float(v), tolerance_above=0.005, tolerance_below=0.005, weight=1.0))
            mpr.goal_constraints.append(c)
            req.motion_plan_request = mpr
            res = self.call(self.plan_cli, req).motion_plan_response
            if res.error_code.val != MoveItErrorCodes.SUCCESS or not res.trajectory.joint_trajectory.points:
                return None, f'plan_failed(code={res.error_code.val})'
            sol = res.trajectory
        jt = sol.joint_trajectory
        names = ['joint%d' % i for i in range(1, 7)]
        if list(jt.joint_names) != names:
            if not all(n in jt.joint_names for n in names):
                return None, 'trajectory_missing_arm_joints'
            idx = [list(jt.joint_names).index(n) for n in names]
            for p in jt.points:
                p.positions = [p.positions[i] for i in idx]
            jt.joint_names = names
        pts_q = [list(p.positions) for p in jt.points]
        ok, why = mg.check_trajectory_points(pts_q, half_gap_m=self.current_half_gap())
        if not ok:
            return None, why
        if float(np.max(np.abs(np.asarray(pts_q[-1]) - np.asarray(dec.goal_q)))) > 0.02:
            return None, 'trajectory_does_not_end_at_goal'
        flip = find_flip(sol, self.tcp_off())
        if flip:
            return None, flip
        time_parameterise(sol, self.speed, self.tcp_off())
        if q_meas is not None:
            gap = float(np.max(np.abs(np.asarray(q_meas) - np.asarray(jt.points[0].positions))))
            if gap > 0.02:
                return None, f'plan_start_differs_from_arm({gap:.3f}rad)'
            jt.points[0].positions = [float(x) for x in q_meas]
        return jt, ''

    def supervise_gated(self, operator_active, cv_active):
        """Called every loop while a gated motion runs. Returns True while it is still running."""
        g = self.gated
        if operator_active or cv_active:
            self.stop()
            self.gated, self.active_jt = None, None
            self._result(g['request_id'], 'preempted', 'operator_input', kind=g['kind'])
            return False
        if self.moving():
            if time.monotonic() - g['started'] > g['duration'] + 10.0:
                self.stop()
                self.gated, self.active_jt = None, None
                self._result(g['request_id'], 'aborted', 'execution_timeout', kind=g['kind'])
                return False
            return True
        q = self.q_now()
        self.gated, self.active_jt = None, None
        err = None if q is None else float(np.max(np.abs(np.asarray(q) - np.asarray(g['goal_q']))))
        if err is not None and err < 0.02:
            self._result(g['request_id'], 'completed', '', kind=g['kind'], final_err_rad=round(err, 4))
        else:
            self._result(g['request_id'], 'aborted', 'did_not_reach_goal', kind=g['kind'],
                         final_err_rad=None if err is None else round(err, 4))
        self.last_stop = time.monotonic()
        return False

    def publish_intent(self, now, d, frac):
        """Predictive ghost: 1.5 s of the CURRENT intent (display only, never sent to a controller)."""
        if now - self._last_intent < 0.1:
            return
        self._last_intent = now
        q = self.q_now()
        bounds = self.current_tool_bounds()
        if q is None or bounds is None:
            return
        tcp, low_z = bounds
        zmin = self.effective_z_min(tcp[:2], now)
        plan_q = plan_t = None
        source = 'none'
        if self.active_jt is not None and self.moving():
            plan_q = [list(p.positions) for p in self.active_jt.points]
            plan_t = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in self.active_jt.points]
            source = 'gated' if self.gated else 'jog'
            elapsed = now - self.active_t0
        elif d is not None:
            k = self.dir_key(d)
            cached = self.cache.get(k) if self.cache_pose == self.pose_key() else None
            if cached and cached[0] is not None:
                sol = copy.deepcopy(cached[0])
                time_parameterise(sol, self.speed * frac, self.tcp_off())
                plan_q = [list(p.positions) for p in sol.joint_trajectory.points]
                plan_t = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in sol.joint_trajectory.points]
                source = 'intent_cached_plan'
            elapsed = 0.0
        else:
            elapsed = 0.0
        speed = self.speed * frac if d is not None else 0.0
        out = ipv.project_intent(
            q_now=q, tcp_now=tcp, direction=d, speed_m_s=speed, plan_q=plan_q, plan_t=plan_t, elapsed_s=elapsed,
            horizon_s=1.5, clip=lambda p, u: max_length(p, u, zmin=zmin, lowest_z=low_z),
            tcp_offset=self.tcp_off(), held_object=self.held)
        out['source'] = source
        self.intent_pub.publish(String(data=json.dumps(out)))

    # ---- telemetry & controller callbacks ------------------------------------------------------------------
    def on_fast_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        names = ['joint%d' % i for i in range(1, 7)]
        if not all(n in pos for n in names):
            return
        t = time.monotonic()
        self.fast_q, self.fast_t = np.array([pos[n] for n in names]), t
        self.check_response(self.fast_q)
        self.hist.append((t, self.fast_q))
        while self.hist and t - self.hist[0][0] > 1.0:
            self.hist.pop(0)

    def allow_fingers_near_table(self):
        """The robot model's finger shapes reach the table ~14 mm before the real open fingertips do, so MoveIt stopped
        the open gripper 16 mm up (too high to grip a 15 mm block). The fingers may touch the table in MoveIt's check;
        the fingertip limit (measured lengths, 2.5 to 3.5 mm above the real table) protects it instead."""
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        acm = self.call(self.get_scene, req).scene.allowed_collision_matrix
        scene = PlanningScene(is_diff=True)
        scene.allowed_collision_matrix = bs.add_acm_pairs(acm, 'table', FINGER_LINKS)
        if self.apply(scene):
            print('  fingers may come close to the table; the fingertip limit protects it')

    def tcp_off(self):
        """Flange-to-fingertip length for the gripper's current opening (fingertips rise as the gripper opens)."""
        if self.js is not None:
            pos = dict(zip(self.js.name, self.js.position))
            if pp.GRIPPER_JOINT in pos:
                c = max(0.0, min(1.0, pos[pp.GRIPPER_JOINT] / DRIVE_CLOSED))
                return TCP_OPEN_M + (TCP_CLOSED_M - TCP_OPEN_M) * c
        return TCP_CLOSED_M

    def fast_fresh(self):
        return self.fast_q is not None and time.monotonic() - self.fast_t < 0.1

    def on_js(self, msg):
        self.js = msg
        t = time.monotonic()
        self.js_t = t
        pos = dict(zip(msg.name, msg.position))
        names = ['joint%d' % i for i in range(1, 7)]
        if all(n in pos for n in names) and not self.fast_fresh():
            self.hist.append((t, np.array([pos[n] for n in names])))
            self.check_response(self.hist[-1][1])
            while self.hist and t - self.hist[0][0] > 1.0:
                self.hist.pop(0)

    def arm_moved(self, window=0.3):
        """Largest joint change (rad) over the last `window` seconds, or None if there is not enough data yet."""
        if len(self.hist) < 2:
            return None
        t_now, q_now = self.hist[-1]
        old = [h for h in self.hist if t_now - h[0] >= window]
        if not old:
            return None
        return float(np.max(np.abs(q_now - old[-1][1])))

    def on_cmd_vel(self, msg):
        self.cmd_vel = msg
        self.cmd_vel_time = time.monotonic()
        v = msg.twist.linear
        w = msg.twist.angular
        if (v.x * v.x + v.y * v.y + v.z * v.z + w.x * w.x + w.y * w.y + w.z * w.z) > 1e-8 or \
                msg.header.frame_id == 'level':
            self.last_input_t = self.cmd_vel_time

    def on_grip_cmd(self, msg):
        word = msg.data.strip().lower()
        if word in ('open', 'close'):
            self.grip_request = word

    def on_home(self, msg):
        word = msg.data.strip().lower()
        if word in ('go', 'home'):
            self.last_reason = 'go_home must use gated /twin/motion_request'
            return
        if word == 'stop':
            self.home_request = 'stop'
            self.stop()

    def on_jog(self, msg):
        self.jog = list(msg.data)
        self.jog_time = time.monotonic()
        if len(self.jog) >= 2 and abs(float(self.jog[1])) > 1e-4:
            self.last_input_t = self.jog_time

    def special_command(self, now):
        """v6/v8: twist / tilt (angular part of /twin/cmd_vel, rad/s, world frame) or one joint (/twin/joint_jog).
        Returns a tuple, or None. Linear motion always wins (handled before this)."""
        cap = ang_cap(self.speed)
        if self.jog is not None and now - self.jog_time <= CMD_VEL_TIMEOUT and len(self.jog) >= 2:
            j, v = int(round(self.jog[0])), float(self.jog[1])
            if 1 <= j <= 6 and abs(v) > 1e-4:
                frac = max(0.1, round(min(1.0, abs(v) / cap) * 10.0) / 10.0)
                return ('joint', j, 1 if v > 0 else -1, frac)
        if self.cmd_vel is not None and now - self.cmd_vel_time <= CMD_VEL_TIMEOUT:
            a = self.cmd_vel.twist.angular
            w = np.array([a.x, a.y, a.z], dtype=float)
            n = float(np.linalg.norm(w))
            if self.cmd_vel.header.frame_id == 'level':
                return ('level', 0, 1, 1.0)
            if n > 1e-4:
                axis = tuple(int(round(v)) for v in w / n)
                frac = max(0.1, round(min(1.0, n / cap) * 10.0) / 10.0)
                return ('rot', axis, 1, frac)
        return None

    @staticmethod
    def spec_text(spec):
        if spec[0] == 'joint':
            return f'joint {spec[1]} {"+" if spec[2] > 0 else "-"}'
        if spec[0] == 'level':
            return 'gripper back to straight down'
        names = {(0, 0, 1): 'twist gripper left', (0, 0, -1): 'twist gripper right',
                 (0, -1, 0): 'tilt gripper forward', (0, 1, 0): 'tilt gripper back',
                 (1, 0, 0): 'tilt gripper left', (-1, 0, 0): 'tilt gripper right'}
        return names.get(tuple(spec[1]), 'rotate gripper')

    def warn_gravity_shift(self, R_target):
        """Tier 2: with a tool mass given but compensation OFF, say when a tilt will read as F/T 'contact'."""
        if self.ft_grav.enabled or not self.ft_grav.model.valid or self.ft_grav.tare_R is None:
            return 0.0
        shift = predicted_gravity_shift_n(self.ft_grav.model, self.ft_grav.tare_R, R_target)
        now = time.monotonic()
        if shift > 1.5 and now - self._grav_warned_at > 5.0:
            self._grav_warned_at = now
            print(f'  note: this turn shifts the tool weight on the F/T sensor by ~{shift:.1f} N '
                  f'(reads as contact; --ft-gravity-comp removes it)')
        return shift

    def plan_rotation(self, spec):
        """Turn the gripper about the FINGERTIP (it stays where it is): twist about the vertical, or tilt; 'level'
        turns it back to pointing straight down (keeping its twist). Returns (solution, reason)."""
        tip = self.tip_now()
        if tip is None:
            return None, 'no TF yet (arm position unknown)'
        off = self.tcp_off()
        hg = self.current_half_gap()
        R0 = quat_to_R(tip.orientation)
        P = np.array([tip.position.x, tip.position.y, tip.position.z]) + R0[:, 2] * off       # fingertip, fixed
        zmin = self.effective_z_min(P[:2])
        Rs = []
        if spec[0] == 'level':
            heading = math.degrees(math.atan2(R0[1, 0], R0[0, 0]))
            q = pp.quat_tool_down(heading)
            R1 = tg.quat_to_matrix(q)
            rel = R1 @ R0.T
            ang = math.acos(max(-1.0, min(1.0, (np.trace(rel) - 1) / 2)))
            if ang < math.radians(0.5):
                return None, 'the gripper is already straight down'
            w = np.array([rel[2, 1] - rel[1, 2], rel[0, 2] - rel[2, 0], rel[1, 0] - rel[0, 1]])
            axis = w / (np.linalg.norm(w) or 1.0)
            n = max(2, int(math.ceil(math.degrees(ang) / ROT_STEP_DEG)))
            for k in range(1, n + 1):
                Rk = axis_angle_R(axis, ang * k / n) @ R0
                fl = P - Rk[:, 2] * off
                if lowest_tool_z(fl, Rk, off, hg) < zmin:
                    return None, 'tool (fingertip or D435i) would hit the table while levelling'
                Rs.append(Rk)
        else:
            axis = np.array(spec[1], float)
            step = math.radians(ROT_STEP_DEG)
            for k in range(1, int(ROT_CHUNK_DEG / ROT_STEP_DEG) + 1):
                Rk = axis_angle_R(axis, step * k) @ R0
                if axis[2] == 0 and tilt_deg(Rk) > TILT_MAX_DEG:
                    break                                   # tilt limit (twisting about the vertical never tilts)
                fl = P - Rk[:, 2] * off                     # flange position that keeps the fingertip at P
                if lowest_tool_z(fl, Rk, off, hg) < zmin:
                    break
                Rs.append(Rk)
            if not Rs:
                return None, f'at the tilt or table limit ({TILT_MAX_DEG:.0f} deg / z>={zmin:.3f} m)'
        self.warn_gravity_shift(Rs[-1])
        waypoints = []
        for Rk in Rs:
            fl = P - Rk[:, 2] * off
            w = Pose()
            w.position.x, w.position.y, w.position.z = (float(v) for v in fl)
            qx, qy, qz, qw = tg.matrix_to_quat(Rk)
            w.orientation.x, w.orientation.y, w.orientation.z, w.orientation.w = qx, qy, qz, qw
            waypoints.append(w)
        req = GetCartesianPath.Request()
        req.header.frame_id = bs.FRAME
        req.start_state.is_diff = True
        if self.js is not None:
            req.start_state.joint_state = self.js
        req.group_name = pp.ARM_GROUP
        req.link_name = pp.TIP_LINK
        req.waypoints = waypoints
        req.max_step = self.max_step
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        res = self.call(self.cart_srv, req)
        n = len(res.solution.joint_trajectory.points)
        if res.fraction < 0.02 or n < 2:
            return None, f'MoveIt cannot turn the gripper that way here ({res.fraction * 100:.0f}%: collision or out of reach)'
        q = [np.array(pt.positions) for pt in res.solution.joint_trajectory.points]
        if max(float(np.max(np.abs(q[i + 1] - q[i]))) for i in range(n - 1)) > FLIP_STEP:
            return None, 'IK flip while turning the gripper'
        pts_q = [list(pt.positions) for pt in res.solution.joint_trajectory.points]
        ok_traj, why_traj = mg.check_trajectory_points(
            pts_q, min_above_floor_m=self._traj_min_above_floor(P[:2]), half_gap_m=hg,
        )
        if not ok_traj:
            return None, f'rotation refused by workspace check ({why_traj})'
        return res.solution, ''

    def plan_joint(self, spec):
        """Move ONE joint. Every state along the way is checked for collisions and 3D tool workspace limits
        before anything moves; the path stops at the first state that fails."""
        _, j, sign, _ = spec
        if self.js is None:
            return None, 'no joint states yet'
        pos = dict(zip(self.js.name, self.js.position))
        names = ['joint%d' % i for i in range(1, 7)]
        if not all(nm in pos for nm in names):
            return None, 'joint states incomplete'
        q0 = np.array([float(pos[nm]) for nm in names])
        lo, hi = JOINT_LIMITS[j - 1]
        end = min(hi, q0[j - 1] + JOINT_CHUNK) if sign > 0 else max(lo, q0[j - 1] - JOINT_CHUNK)
        if abs(end - q0[j - 1]) < 0.005:
            return None, f'joint {j} is at its limit'
        n = max(2, int(math.ceil(abs(end - q0[j - 1]) / JOINT_CHECK_STEP)))
        off = self.tcp_off()
        hg = self.current_half_gap()
        good = [q0]
        reason = ''
        last_xy = None
        for k in range(1, n + 1):
            q = q0.copy()
            q[j - 1] = q0[j - 1] + (end - q0[j - 1]) * k / n
            p_flange, R_wf = fk_tcp(q, 0.0)
            tipp, low_z = tool_envelope_bounds(p_flange, R_wf, off, hg)
            last_xy = tipp[:2]
            zmin = self.effective_z_min(tipp[:2])
            if low_z < zmin:
                reason = 'the tool (fingertips or D435i) would go below the table limit'
                break
            if not (LIMITS['x'][0] - 0.05 <= tipp[0] <= LIMITS['x'][1] + 0.05 and
                    LIMITS['y'][0] - 0.02 <= tipp[1] <= LIMITS['y'][1] + 0.02):
                reason = 'the fingertips would leave the workspace'
                break
            req = GetStateValidity.Request()
            req.group_name = pp.ARM_GROUP
            req.robot_state.is_diff = True
            js = JointState()
            js.name = names + [nm for nm in self.js.name if nm not in names]
            js.position = [float(v) for v in q] + [float(pos[nm]) for nm in self.js.name if nm not in names]
            req.robot_state.joint_state = js
            res = self.call(self.validity, req)
            if res is None or not res.valid:
                reason = 'collision'
                break
            good.append(q)
        if len(good) < 2:
            return None, f'joint {j} cannot move that way: {reason}'
        pts_q = [[float(v) for v in q] for q in good]
        if last_xy is not None:
            ok_traj, why_traj = mg.check_trajectory_points(
                pts_q, min_above_floor_m=self._traj_min_above_floor(last_xy), half_gap_m=hg,
            )
            if not ok_traj:
                return None, f'joint {j} refused by workspace check ({why_traj})'
        sol = RobotTrajectory()
        sol.joint_trajectory.joint_names = names
        for q in good:
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            sol.joint_trajectory.points.append(pt)
        if reason:
            print(f'  joint {j}: stops early ({reason})')
        return sol, ''

    def handle_special(self, spec, now):
        """Hold-to-move for twist / tilt / level / joint: same rules as the pads (release = stop)."""
        same = self.active_spec is not None and self.active_spec[:3] == spec[:3]
        if self.moving():
            if same:
                bounds = self.current_tool_bounds()
                if bounds is not None:
                    tcp, low_z = bounds
                    zmin = self.effective_z_min(tcp[:2], now)
                    if low_z < zmin - 0.001:
                        print('  lowest tool point at the table limit: stopped')
                        self.stop()
                        self.retry_after = now + 1.0
                return
            self.stop()
            self.settle_wait()
        if now < self.retry_after or self.dry:
            return
        t0 = time.monotonic()
        sol, reason = self.plan_joint(spec) if spec[0] == 'joint' else self.plan_rotation(spec)
        if sol is None:
            self.last_reason = reason
            print(f'  not able to {self.spec_text(spec)}: {reason}')
            self.retry_after = time.monotonic() + 1.0
            return
        qdot = ang_cap(self.speed) * spec[-1]
        bounds = self.current_tool_bounds()
        if bounds is not None:
            tcp, low_z = bounds
            eff_sp = self.touch_off.effective_speed_cap(self.speed, low_z, tcp[:2], now)
            if eff_sp < self.speed:
                qdot = min(qdot, ang_cap(eff_sp))
        time_parameterise_joint(sol, qdot)
        jt = sol.joint_trajectory
        if self.js is not None and jt.points:
            pos = dict(zip(self.js.name, self.js.position))
            if all(nm in pos for nm in jt.joint_names):
                meas = np.array([float(pos[nm]) for nm in jt.joint_names])
                if float(np.max(np.abs(meas - np.array(jt.points[0].positions)))) > JOINT_STEP_MAX:
                    print('  refused: planned start differs from the measured arm. Not moving.')
                    return
                jt.points[0].positions = [float(x) for x in meas]
        self.goal_handle, self.result_future = None, None
        self.send_trajectory(jt)
        self.active_jt, self.active_t0 = jt, time.monotonic()
        self.active_spec = spec
        self.spec_name = self.spec_text(spec)
        self.ref_orientation = None                  # the next straight move keeps the NEW orientation
        self.cache = {}
        print(f'  {self.spec_name} ({int(spec[-1] * 100)}%) started in {(time.monotonic() - t0) * 1000:.0f} ms')

    def cmd_vel_command(self):
        """TwistStamped (world frame, m/s) -> (unit direction [forward, left, up], speed fraction) or (None, 0)."""
        v = self.cmd_vel.twist.linear
        vec = np.array([v.x, v.y, v.z], dtype=float)
        n = float(np.linalg.norm(vec))
        if n < 1e-4:
            return None, 0.0
        frac = min(1.0, n / self.speed)
        return vec / n, max(0.1, round(frac * 10.0) / 10.0)

    def publish_state(self, now, source, d, frac):
        if now - self.last_state < 0.2:
            return
        self.last_state = now
        bounds = self.current_tool_bounds()
        tcp = None if bounds is None else bounds[0]
        low_z = None if bounds is None else bounds[1]
        _, R_f = self.current_flange_and_R()
        tcp_yaw = 0.0 if R_f is None else math.degrees(math.atan2(R_f[1, 0], R_f[0, 0]))
        grip_open = True
        if self.js is not None:
            pos = dict(zip(self.js.name, self.js.position))
            if pp.GRIPPER_JOINT in pos:
                grip_open = pos[pp.GRIPPER_JOINT] < 0.35
        zmin_cur = self.normal_z_min()
        speed_cap_cur = self.speed
        if tcp is not None and low_z is not None:
            zmin_cur = self.effective_z_min(tcp[:2], now)
            speed_cap_cur = self.touch_off.effective_speed_cap(self.speed, low_z, tcp[:2], now)
            self.env_cfg.table_z_min = zmin_cur
            self._refresh_box_cache(now)
            self.last_env = evaluate_envelope(
                tcp, d, self.env_cfg,
                fixed_obstacles=self._scene_fixed_boxes,
                dynamic_obstacles=self._scene_dyn_boxes,
                held_object=self.held,
                gripper_open=grip_open,
                lowest_z=low_z,
            )
            self.last_env['spike_rejects'] = self.input_filter.rejects
            caution = self.combined_caution_scale(now, tcp=tcp, move_dir=d, frac=frac)
            if caution < 1.0:
                self.last_env['speed_scale'] = round(min(float(self.last_env.get('speed_scale', 1.0)), caution), 3)
        if self.held is not None:
            self.publish_held(self.held_fb.tick(now, tip_xyz=tcp))
        slot_status = check_slot_alignment(tcp, tcp_yaw, self.slots)
        self.state_pub.publish(String(data=json.dumps({
            'fingertips_m': None if tcp is None else [round(float(v), 4) for v in tcp],
            'tcp_yaw_deg': round(float(tcp_yaw), 2),
            'gripper_open': grip_open,
            'moving': bool(self.moving()),
            'source': source,
            'direction': None if d is None else [round(float(v), 3) for v in d],
            'speed_m_s': round(self.speed * frac, 4) if d is not None else 0.0,
            'held_object': self.held,
            'armed': self.armed,
            'last_refusal': self.last_reason,
            'speed_cap_m_s': round(float(speed_cap_cur), 4),
            'homing': bool(self.gated is not None and self.gated.get('kind') == 'go_home'),
            'special': self.spec_name if self.active_spec is not None else '',
            'ang_cap_rad_s': round(ang_cap(self.speed), 3),
            'tilt_deg': self.tilt_now(),
            'last_response_ms': self.last_response_ms,
            'last_plan_ms': self.last_plan_ms,
            'limits': {'x': list(LIMITS['x']), 'y': list(LIMITS['y']),
                       'z': [round(float(zmin_cur), 4), LIMITS['z_max']]},
            'envelope': self.last_env,
            'slots': slot_status,
            'ft': self.last_ft,
            'touch_off_active': bool(self.touch_off._currently_valid(now)),
            'wp3_health_caution': self.last_health_c,
        })))

    def _refresh_box_cache(self, now):
        if now - self._scene_cache_t < 0.8 or not self.get_scene.service_is_ready():
            return
        self._scene_cache_t = now
        try:
            boxes = self.world_boxes()
        except Exception:
            return
        fixed, dyn = [], []
        for oid, dims, xyz, _ in boxes:
            if tg.is_fixed(oid):
                fixed.append((oid, dims, xyz))
            else:
                dyn.append((oid, dims, xyz))
        self._scene_fixed_boxes = fixed
        self._scene_dyn_boxes = dyn

    def try_tare_ft(self, reason_tag: str = 'gui', force_initial: bool = False) -> tuple[bool, str]:
        now = time.monotonic()
        last_input_age_s = 1e9 if self.last_input_t <= 0.0 else max(0.0, now - self.last_input_t)
        ft_age_s = 1e9 if self.last_ft_t <= 0.0 else max(0.0, now - self.last_ft_t)
        samples, mean6, _max_dev_n, raw_force_norm = self.ft_filter.evaluate_tare_window(now=now, window_s=0.4)
        bounds = self.current_tool_bounds()
        lowest_z = None if bounds is None else float(bounds[1])
        ok, why = check_ft_tare_guard(
            moving=self.moving(),
            gated_active=self.gated is not None,
            arm_moved_04s=self.arm_moved(0.4),
            last_input_age_s=last_input_age_s,
            js_fresh=self.js_fresh(),
            ft_age_s=ft_age_s,
            raw_samples=samples,
            held_object=self.held,
            lowest_tool_z=lowest_z,
            table_top_z=bs.Z_FLOOR,
            prior_tared=self.ft_filter.tared,
            prior_offset=self.ft_filter.tare_offset,
            raw_force_norm=raw_force_norm,
            force_initial_tare=force_initial,
        )
        if ok and mean6 is not None:
            self.ft_filter.tare_now(mean6)
            _, R_tare = self.current_flange_and_R()
            self.ft_grav.on_tare(R_tare)          # gravity comp subtracts only the change since THIS pose
            self.ft_untared_reason = ''
            offset_n = round(float(np.linalg.norm(mean6[:3])), 3)
            ev = {'event': 'ft_tare', 'ok': True, 'reason': reason_tag, 'offset_n': offset_n}
        else:
            if not self.ft_filter.tared:
                self.ft_untared_reason = why
            offset_n = round(float(np.linalg.norm(self.ft_filter.tare_offset[:3])), 3) if self.ft_filter.tared else 0.0
            self.last_reason = f'ft_tare refused ({why})'
            ev = {'event': 'ft_tare', 'ok': False, 'reason': why, 'offset_n': offset_n}
        if self.last_ft is not None:
            self.last_ft['tared'] = self.ft_filter.tared
            self.last_ft['untared'] = not self.ft_filter.tared
            self.last_ft['untared_reason'] = '' if self.ft_filter.tared else self.ft_untared_reason
        self.twin_events_pub.publish(String(data=json.dumps(ev)))
        return ok, why

    def on_ft_tare_cmd(self, _msg):
        self.try_tare_ft(reason_tag='gui', force_initial=False)

    def on_ft_wrench(self, msg):
        w = msg.wrench
        raw = [w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z]
        now = time.monotonic()
        self.last_ft_t = now
        stationary = not self.moving() and self.gated is None
        was_tared = self.ft_filter.tared
        med, spike = self.ft_filter.push(raw, stationary=stationary, now=now)
        if not self.ft_filter.tared and not self.ft_boot_attempted and len(self.ft_filter._raw_hist) >= 20:
            self.ft_boot_attempted = True
            ok, _ = self.try_tare_ft(reason_tag='auto_boot', force_initial=True)
            if ok and not was_tared:
                med = med - self.ft_filter.tare_offset
        src_frame = str(msg.header.frame_id or '')
        out_frame = src_frame or 'world'
        R_wf = None
        if src_frame != 'world':
            q = self.q_now()
            if q is not None:
                _, R_wf = fk_tcp(np.asarray(q, dtype=np.float64), self.tcp_off())
        # Tier 2 (default OFF): remove the tool-weight change since the tare pose before any contact logic
        if self.ft_filter.tared and src_frame != 'world':
            med, grav_info = self.ft_grav.compensate(med, R_wf)
        else:
            _, grav_info = self.ft_grav.compensate(med, None)
            if self.ft_grav.enabled:
                grav_info['reason'] = 'untared' if not self.ft_filter.tared else 'world_frame_input'
        f_vec = med[:3].copy()
        t_vec = med[3:].copy()
        # Sensor frame (+Z down along tool) -> world frame (+Z up) so GUI 3D force arrow matches physical force
        if R_wf is not None:
            f_vec = R_wf @ f_vec
            t_vec = R_wf @ t_vec
            out_frame = 'world'
        fn = float(np.linalg.norm(f_vec))
        tn = float(np.linalg.norm(t_vec))
        eff_force_limit = self.touch_off.effective_force_limit(self.force_limit_n, now)
        contact = 'overlimit' if fn > eff_force_limit else ('contact' if fn > 1.5 else 'free')
        self.last_ft = {
            'fx': round(float(f_vec[0]), 3), 'fy': round(float(f_vec[1]), 3), 'fz': round(float(f_vec[2]), 3),
            'tx': round(float(t_vec[0]), 4), 'ty': round(float(t_vec[1]), 4), 'tz': round(float(t_vec[2]), 4),
            'force_norm_n': round(fn, 3), 'torque_norm_nm': round(tn, 4),
            'contact_state': contact, 'spike_rejected': spike,
            'force_limit_n': round(float(eff_force_limit), 2),
            'tared': self.ft_filter.tared,
            'untared': not self.ft_filter.tared,
            'untared_reason': '' if self.ft_filter.tared else self.ft_untared_reason,
            'frame_id': out_frame, 'sensor_frame_id': src_frame,
            'gravity_comp': grav_info,
        }
        if now - self.last_ft_pub >= 0.05:
            self.last_ft_pub = now
            self.ft_pub.publish(String(data=json.dumps(self.last_ft)))
        if fn > eff_force_limit and self.moving():
            self.last_reason = f'F/T contact limit ({fn:.1f} N > {eff_force_limit:.1f} N)'
            self.stop()
            if self.gated is not None:
                g, self.gated, self.active_jt = self.gated, None, None
                self._result(g['request_id'], 'aborted', 'ft_contact_limit', kind=g['kind'])

    def on_envelope_cmd(self, msg):
        try:
            d = json.loads(msg.data)
            if 'enabled' in d:
                self.env_cfg.enabled = bool(d['enabled'])
            if 'slow_zone_mm' in d:
                self.env_cfg.slow_zone_m = max(0.01, float(d['slow_zone_mm']) * 0.001)
            if d.get('tare_ft'):
                self.try_tare_ft(reason_tag='gui', force_initial=False)
        except Exception:
            pass

    def on_target_slots(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, list) and data:
                self.slots = data
        except Exception:
            pass

    def on_ghost_cmd(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if isinstance(d, dict) and len(self._ghost_queue) < 4:
            self._ghost_queue.append(d)

    def handle_ghost_cmd(self, d):
        act = str(d.get('action', '')).lower()
        if act == 'execute_preview':
            self.last_reason = 'execute_preview must be sent as /twin/motion_request kind=execute_preview'
            return
        if act not in ('preview_home', 'preview_slot'):
            return
        if self.moving() or self.gated is not None:
            return
        if not self.plan_cli.wait_for_service(timeout_sec=1.0):
            return
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = pp.ARM_GROUP
        mpr.max_velocity_scaling_factor = 0.15
        mpr.max_acceleration_scaling_factor = 0.15
        mpr.allowed_planning_time = 3.0
        if self.js is not None:
            mpr.start_state.joint_state = self.js
        if act == 'preview_home':
            c = Constraints()
            for i, v in enumerate(go_home.HOME_Q, start=1):
                c.joint_constraints.append(JointConstraint(
                    joint_name=f'joint{i}', position=float(v), tolerance_above=0.005, tolerance_below=0.005, weight=1.0
                ))
            mpr.goal_constraints.append(c)
        else:
            slot_id = int(d.get('slot_id', 0))
            slot = next((s for s in self.slots if int(s['id']) == slot_id), self.slots[0])
            sx, sy, sz = slot['xyz']
            target = pp.tip_pose(sx, sy, sz + 0.045, float(slot.get('yaw_deg', 0.0)))
            creq = GetCartesianPath.Request()
            creq.header.frame_id = bs.FRAME
            creq.start_state.is_diff = True
            if self.js is not None:
                creq.start_state.joint_state = self.js
            creq.group_name, creq.link_name = pp.ARM_GROUP, pp.TIP_LINK
            creq.waypoints, creq.max_step, creq.avoid_collisions = [target], 0.01, True
            res = self.call(self.cart_srv, creq)
            self._store_preview(act, res.solution.joint_trajectory, res.fraction >= 0.999,
                                fraction=round(res.fraction, 3), slot_id=slot_id)
            return
        req.motion_plan_request = mpr
        res = self.call(self.plan_cli, req).motion_plan_response
        jt = res.trajectory.joint_trajectory
        ok = (res.error_code.val == MoveItErrorCodes.SUCCESS) and bool(jt.points)
        self._store_preview(act, jt, ok)

    def _store_preview(self, act, jt, ok, **extra):
        """Publish a preview for display and remember it (single use, 5 s) for a later gated execute_preview."""
        names = ['joint%d' % i for i in range(1, 7)]
        q_start = self.q_now()
        pid = None
        self._preview = None
        if ok and jt.points and all(n in jt.joint_names for n in names) and q_start is not None:
            idx = [list(jt.joint_names).index(n) for n in names]
            jt = copy.deepcopy(jt)
            for p in jt.points:
                p.positions = [p.positions[i] for i in idx]
            jt.joint_names = names
            pid = uuid.uuid4().hex[:12]
            self._preview = {'id': pid, 'created_wall': time.time(), 'q_start': q_start,
                             'q_goal': list(jt.points[-1].positions), 'jt': jt}
        self.ghost_pub.publish(String(data=json.dumps(dict({
            'action': act, 'ok': bool(ok), 'preview_id': pid,
            'joint_names': list(jt.joint_names),
            'points': [list(p.positions) for p in jt.points],
        }, **extra))))

    def lift_before_close(self):
        """Closing swings the fingertips down to TCP_CLOSED_M. Near the table that would scrape it,
        so lift first by just enough that the closed tool's lowest_tool_z ends at zmin."""
        p_flange, R_wf = self.current_flange_and_R()
        if p_flange is None or R_wf is None:
            return
        zmin = self.effective_z_min(p_flange[:2])
        closed_low_z = lowest_tool_z(p_flange, R_wf, TCP_CLOSED_M, half_gap_m=0.0)
        lift = zmin - closed_low_z
        if lift < 0.0005:
            return
        print(f'  lifting {lift * 1000:.1f} mm before closing (the fingertips swing down as the gripper closes)')
        self.cache = {}
        self.length_cap = lift + 0.0005
        try:
            self.start_path(np.array([0.0, 0.0, 1.0]), 0.5)
        finally:
            self.length_cap = None
        end = time.monotonic() + 3.0 + lift / max(self.speed * 0.5, 1e-3)
        while time.monotonic() < end and self.moving():
            rclpy.spin_once(self, timeout_sec=0.02)
            self.service_goal()
        self.stop()
        self.settle_wait()

    def do_grip(self, close):
        self.stop()
        self.settle_wait()
        self.cache = {}                                   # the fingertip length changes with the opening
        if close and not self.dry:
            self.lift_before_close()
        target = self.grip_close if close else pp.GRIP_OPEN
        if close and self.sim and self.auto_grasp and not self.dry:
            target = self.sim_grip_target()
        ok = self.gripper(target)
        if not ok:
            self.settle_wait()
            ok = self.gripper(target)
        print('  gripper', 'closed' if close else 'opened', '' if ok else '(command failed)')
        if self.auto_grasp and not self.dry:
            if close and self.held is None:
                self.try_grasp()
            elif not close and self.held is not None:
                self.release()

    def sim_grip_target(self):
        """v6, simulation only: close until the fingers meet the block between them, not through it."""
        tip = self.tcp_now()
        if tip is None:
            return self.grip_close
        try:
            boxes = self.world_boxes()
        except Exception:                                   # noqa: BLE001
            return self.grip_close
        oid = tg.find_graspable(tip, boxes)
        if oid is None:
            return self.grip_close
        dims = [b[1] for b in boxes if b[0] == oid][0]
        width = min(dims[0], dims[1])
        drive = DRIVE_CLOSED * (1.0 - (width - 0.001) / tg.MAX_GRIP_WIDTH)
        return float(min(DRIVE_CLOSED, max(0.0, drive)))

    def on_joy(self, msg):
        self.joy = msg
        self.joy_time = time.monotonic()
        if pad_command(msg, self.flips)[0] is not None or (len(msg.buttons) > 2 and any(msg.buttons[2:4])):
            self.last_input_t = self.joy_time

    # ---- helpers -------------------------------------------------------------------------------------------
    def tip_now(self):
        try:
            t = self.tf_buffer.lookup_transform(bs.FRAME, pp.TIP_LINK, Time())
        except Exception:                                  # noqa: BLE001
            return None
        p = Pose()
        p.position.x, p.position.y, p.position.z = (t.transform.translation.x, t.transform.translation.y,
                                                    t.transform.translation.z)
        p.orientation = t.transform.rotation
        return p

    def tcp_now(self):
        if self.fast_fresh():
            p, _ = fk_tcp(self.fast_q, self.tcp_off())
            return np.asarray(p, dtype=float)
        tip = self.tip_now()
        return None if tip is None else self.fingertip_of(tip)

    def tilt_now(self):
        _, R_wf = self.current_flange_and_R()
        return None if R_wf is None else round(tilt_deg(R_wf), 1)

    def fingertip_of(self, tip):
        """Fingertip point from the flange pose: along the tool axis, so it is right when the gripper is tilted too."""
        R = quat_to_R(tip.orientation)
        return np.array([tip.position.x, tip.position.y, tip.position.z]) + R[:, 2] * self.tcp_off()

    def find_controller(self):
        """Find the arm's trajectory controller action. Execution goes straight to it: it accepts a new goal at
        once and its cancel stops the arm (MoveIt's ExecuteTrajectory queues goals and can ignore a cancel)."""
        name = None
        for _ in range(60):
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                actions = get_action_names_and_types(self)
            except Exception:
                actions = []
            found = [n for n, types in actions
                     if n.endswith('follow_joint_trajectory') and 'gripper' not in n
                     and any('FollowJointTrajectory' in t for t in types)]
            if found:
                found.sort(key=lambda n: ('xarm6' not in n, len(n)))
                name = found[0]
                break
        if name is None:
            name = '/xarm6_traj_controller/follow_joint_trajectory'
            print(f'  could not list the controller actions; trying {name}')
        self.fjt = ActionClient(self, FollowJointTrajectory, name)
        ok = self.fjt.wait_for_server(timeout_sec=5.0)
        print(f'  arm controller: {name} ({"ready" if ok else "NOT answering"})')
        return ok

    def service_goal(self):
        """Non-blocking bookkeeping of the goal being sent and of goals that must be cancelled."""
        if self.pending is not None and self.pending.done():
            gh = self.pending.result()
            self.pending = None
            if gh is None or not gh.accepted:
                print('  the arm controller rejected the move')
                self.goal_handle, self.result_future, self.active_dir = None, None, None
            elif self.cancel_pending:
                gh.cancel_goal_async()
                self.cancel_pending = False
                self.goal_handle, self.result_future, self.active_dir = None, None, None
            else:
                self.goal_handle = gh
                self.result_future = gh.get_result_async()
        for fut in list(self.to_cancel):
            if fut.done():
                self.to_cancel.remove(fut)
                gh = fut.result()
                if gh is not None and gh.accepted:
                    gh.cancel_goal_async()

    def moving(self):
        if self.pending is not None:
            return True
        return self.goal_handle is not None and self.result_future is not None and not self.result_future.done()

    def send_trajectory(self, jt):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = jt
        self.cancel_pending = False
        self.pending = self.fjt.send_goal_async(goal)
        self.sent_at, self.sent_q = time.monotonic(), self.current_q()

    def current_q(self):
        if self.fast_q is not None and self.fast_fresh():
            return np.array(self.fast_q)
        if self.js is None:
            return None
        pos = dict(zip(self.js.name, self.js.position))
        names = ['joint%d' % i for i in range(1, 7)]
        return np.array([pos[n] for n in names]) if all(n in pos for n in names) else None

    def check_response(self, q):
        """First measurable joint motion after a path was sent = response time (input to motion)."""
        if self.sent_at is None or self.sent_q is None or q is None:
            return
        if float(np.max(np.abs(np.asarray(q) - self.sent_q))) > 0.002:
            self.last_response_ms = round((time.monotonic() - self.sent_at) * 1000)
            self.sent_at = None
        elif time.monotonic() - self.sent_at > 3.0:
            self.sent_at = None

    def stop(self):
        """Stop at once and never wait for anything."""
        if self.pending is not None:
            self.to_cancel.append(self.pending)
            self.pending = None
        if self.goal_handle is not None and self.result_future is not None and not self.result_future.done():
            self.goal_handle.cancel_goal_async()
        self.goal_handle, self.result_future = None, None
        self.active_dir, self.active_frac = None, None
        self.active_spec = None
        self.active_jt = None
        self.last_stop = time.monotonic()

    def hold_here(self):
        """Make the controller hold the arm where it is now (used by the watchdog)."""
        if self.js is None or self.fjt is None:
            return
        pos = dict(zip(self.js.name, self.js.position))
        names = ['joint%d' % i for i in range(1, 7)]
        if not all(n in pos for n in names):
            return
        jt = JointTrajectory()
        jt.joint_names = names
        p = JointTrajectoryPoint()
        p.positions = [float(pos[n]) for n in names]
        p.velocities = [0.0] * 6
        p.time_from_start.sec, p.time_from_start.nanosec = 0, 300_000_000
        jt.points = [p]
        self.send_trajectory(jt)
        self.goal_handle, self.result_future = None, None

    def watchdog(self, now):
        """Safety net: if the program thinks the arm is stopped but the joints keep moving, hold position."""
        if self.dry or self.moving() or now - self.last_stop < 0.5:
            self.motion_since = None
            return
        moved = self.arm_moved(0.3)
        if moved is not None and moved > 0.006:
            if self.motion_since is None:
                self.motion_since = now
            elif now - self.motion_since > 0.2:
                print('  SAFETY: the arm is still moving after stop; holding position')
                self.hold_here()
                self.last_stop = now
                self.motion_since = None
        else:
            self.motion_since = None

    def settle_wait(self):
        end = time.monotonic() + self.settle
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    # ---- planning (the slow part), with a cache so a push can start at once --------------------------------
    AXES = [np.array(v, float) for v in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))]

    @staticmethod
    def dir_key(d):
        return tuple(int(round(x * 100)) for x in d)

    def plan(self, d, quiet=False):
        """Plan one straight path from where the tool is now along unit vector d.
        Returns (solution, '') or (None, reason). Details of the last plan are kept in self.info."""
        self.info = {}
        tip = self.tip_now()
        if tip is None:
            return None, 'no TF yet (arm position unknown)'
        if self.ref_orientation is None:
            self.ref_orientation = tip.orientation
        p_flange = np.array([tip.position.x, tip.position.y, tip.position.z], dtype=float)
        R_wf = quat_to_R(tip.orientation)
        off = self.tcp_off()
        hg = self.current_half_gap()
        tcp, low_z = tool_envelope_bounds(p_flange, R_wf, off, hg)
        zmin = self.effective_z_min(tcp[:2])
        L = max_length(tcp, d, zmin=zmin, lowest_z=low_z)
        if self.length_cap is not None:
            L = min(L, self.length_cap)
        if L < MIN_PATH_M:
            return None, f'at the {limit_reason(tcp, d, zmin=zmin, lowest_z=low_z)}'
        reason = ''
        for attempt, scale in enumerate((1.0, 0.5, 0.2, 0.08)):
            Ls = L * scale
            if Ls < MIN_PATH_M:
                break
            sol, reason = self.plan_segment(tip, d, Ls)
            if sol is not None:
                if attempt:
                    self.info['shortened'] = f'{Ls * 100:.1f} cm of {L * 100:.0f} cm'
                return sol, ''
            if not reason.startswith('IK flip'):
                return None, reason
        return None, reason

    def plan_segment(self, tip, d, L):
        """One straight path of length L along d from the flange pose `tip`. Returns (solution, reason)."""
        target = Pose()
        target.position.x, target.position.y, target.position.z = (tip.position.x + d[0] * L,
                                                                   tip.position.y + d[1] * L,
                                                                   tip.position.z + d[2] * L)
        target.orientation = self.ref_orientation
        req = GetCartesianPath.Request()
        req.header.frame_id = bs.FRAME
        req.start_state.is_diff = True
        if self.js is not None:
            req.start_state.joint_state = self.js
        req.group_name = pp.ARM_GROUP
        req.link_name = pp.TIP_LINK
        req.waypoints = [target]
        req.max_step = self.max_step
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        res = self.call(self.cart_srv, req)
        n = len(res.solution.joint_trajectory.points)
        self.info = {'fraction': res.fraction, 'points': n, 'length_m': L}
        if res.fraction < 0.98 and n:
            self.info['cut_state'] = res.solution.joint_trajectory
        if res.fraction < 0.03:
            return None, f'MoveIt found only {res.fraction * 100:.0f}% of a {L * 100:.0f} cm path (collision or no IK solution)'
        self.info['joint_step'] = max_joint_step(res.solution)
        at, flip = find_flip_at(res.solution, self.tcp_off())
        if flip:
            keep = path_length(res.solution, at, self.tcp_off())
            if at >= 1 and keep >= MIN_PATH_M:
                del res.solution.joint_trajectory.points[at + 1:]
                self.info['cut_before_flip'] = f'{keep * 100:.1f} cm ({flip})'
                print(f'  path stops {keep * 100:.1f} cm along, before an IK flip')
            else:
                return None, flip
        pts_q = [list(pt.positions) for pt in res.solution.joint_trajectory.points]
        hg = self.current_half_gap()
        tcp0 = self.fingertip_of(tip)
        ok_traj, why_traj = mg.check_trajectory_points(
            pts_q, min_above_floor_m=self._traj_min_above_floor(tcp0[:2]), half_gap_m=hg,
        )
        if not ok_traj:
            return None, f'trajectory_safety_refused({why_traj})'
        return res.solution, ''

    def pose_key(self):
        tip = self.tip_now()
        if tip is None:
            return None
        o = tip.orientation
        return (round(tip.position.x, 3), round(tip.position.y, 3), round(tip.position.z, 3),
                round(o.x, 2), round(o.y, 2), round(o.z, 2), round(o.w, 2))

    def precompute_one(self):
        """While idle, plan one of the six axis directions ahead of time (one per call)."""
        key = self.pose_key()
        if key is None:
            return
        if key != self.cache_pose:
            self.cache, self.cache_pose = {}, key
        for d in self.AXES:
            k = self.dir_key(d)
            if k not in self.cache:
                self.cache[k] = self.plan(d)
                return

    def start_path(self, d, frac):
        t0 = time.monotonic()
        how = 'planned now'
        k = self.dir_key(d)
        if self.cache_pose == self.pose_key() and k in self.cache:
            sol, reason = self.cache[k]
            how = 'from the stored plan'
            if sol is not None:
                sol = copy.deepcopy(sol)
        else:
            sol, reason = self.plan(d)
        if sol is None:
            p = self.tcp_now()
            self.last_reason = reason
            where = '' if p is None else f'; fingertips x={p[0]:.3f} y={p[1]:.3f}'
            print(f'  not moving {describe_direction(d)}: {reason}{where}')
            return False
        if how == 'planned now' and self.info.get('fraction', 1.0) < 0.98:
            self.explain_cut(d)
        eff_speed = self.speed * frac
        bounds = self.current_tool_bounds()
        if bounds is not None:
            eff_speed = self.touch_off.effective_speed_cap(eff_speed, bounds[1], bounds[0][:2], t0)
        time_parameterise(sol, eff_speed, self.tcp_off())
        jt = sol.joint_trajectory
        if self.js is not None and jt.points:
            pos = dict(zip(self.js.name, self.js.position))
            if all(n in pos for n in jt.joint_names):
                meas = np.array([float(pos[n]) for n in jt.joint_names])
                gap = float(np.max(np.abs(meas - np.array(jt.points[0].positions))))
                if gap > JOINT_STEP_MAX:
                    print(f'  refused: MoveIt start differs from the measured arm by {gap:.2f} rad. Not moving.')
                    return False
                jt.points[0].positions = [float(x) for x in meas]
        self.goal_handle, self.result_future = None, None
        self.send_trajectory(sol.joint_trajectory)
        self.active_jt, self.active_t0 = sol.joint_trajectory, time.monotonic()
        self.active_dir, self.active_frac = d, eff_speed / max(self.speed, 1e-6)
        self.last_plan_ms = round((time.monotonic() - t0) * 1000)
        print(f'  started in {(time.monotonic() - t0) * 1000:.0f} ms ({how})')
        return True

    def find_gripper_controller(self):
        """The xArm gripper is a GripperCommand action (e.g. /xarm_gripper/gripper_action), not a trajectory action."""
        self.grip_fjt_tried = True
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                actions = get_action_names_and_types(self)
            except Exception:
                actions = []
            found = [n for n, types in actions
                     if any('GripperCommand' in t for t in types) and 'bio' not in n]
            if found:
                found.sort(key=lambda n: ('xarm_gripper' not in n, len(n)))
                client = ActionClient(self, GripperCommand, found[0])
                if client.wait_for_server(timeout_sec=3.0):
                    self.grip_fjt = client
                    print(f'  gripper action: {found[0]}')
                    return True
        print('  no gripper action found; using MoveIt for the gripper')
        return False

    def gripper(self, value):
        """Open/close through the gripper's own action; falls back to MoveIt if missing/rejected."""
        if self.grip_fjt is None and not self.grip_fjt_tried:
            self.find_gripper_controller()
        if self.grip_fjt is None:
            return super().gripper(value)
        goal = GripperCommand.Goal()
        goal.command.position = float(value)
        goal.command.max_effort = 20.0
        fut = self.grip_fjt.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            print('  the gripper action did not accept the command; trying MoveIt')
            return super().gripper(value)
        res = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=5.0)
        return True

    # ---- explain cut & auto-grasp --------------------------------------------------------------------------
    def explain_cut(self, d):
        """MoveIt stopped a straight path early: name the colliding bodies just past the cut."""
        jt = self.info.get('cut_state')
        if jt is None or not jt.points:
            return
        L, frac = self.info['length_m'], self.info['fraction']
        key = (self.dir_key(d), round(frac, 2))
        if self.explained == key:
            return
        self.explained = key
        tip = self.tip_now()
        if tip is None or not self.validity.service_is_ready():
            print(f'  MoveIt can only go {frac * L * 100:.1f} cm {describe_direction(d)} (collision in the model)')
            return
        extra = frac * L + 0.004
        target = Pose()
        target.position.x = tip.position.x + d[0] * extra
        target.position.y = tip.position.y + d[1] * extra
        target.position.z = tip.position.z + d[2] * extra
        target.orientation = self.ref_orientation
        req = GetCartesianPath.Request()
        req.header.frame_id = bs.FRAME
        req.start_state.is_diff = True
        if self.js is not None:
            req.start_state.joint_state = self.js
        req.group_name, req.link_name = pp.ARM_GROUP, pp.TIP_LINK
        req.waypoints, req.max_step, req.jump_threshold, req.avoid_collisions = [target], self.max_step, 0.0, False
        res = self.call(self.cart_srv, req)
        pts = res.solution.joint_trajectory.points
        if not pts:
            return
        vr = GetStateValidity.Request()
        vr.group_name = pp.ARM_GROUP
        vr.robot_state = RobotState(is_diff=True)
        vr.robot_state.joint_state.name = list(res.solution.joint_trajectory.joint_names)
        vr.robot_state.joint_state.position = list(pts[-1].positions)
        out = self.call(self.validity, vr)
        pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in out.contacts})
        what = ', '.join(f'{a} <-> {b}' for a, b in pairs[:3]) or 'no contact reported (IK or joint limit)'
        print(f'  MoveIt can only go {frac * L * 100:.1f} cm {describe_direction(d)}: {what}')

    def world_boxes(self):
        """[(id, dims, xyz, quat)] for every box in the planning scene world, in the world frame."""
        req = GetPlanningScene.Request()
        req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES |
                                     PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        scene = self.call(self.get_scene, req).scene
        out = []
        for obj in scene.world.collision_objects:
            if not obj.primitives or obj.primitives[0].type != SolidPrimitive.BOX or not obj.primitive_poses:
                continue
            op, pp0 = obj.pose, obj.primitive_poses[0]
            pose = ((op.position.x, op.position.y, op.position.z),
                    (op.orientation.x, op.orientation.y, op.orientation.z, op.orientation.w or 0.0))
            if pose[1] == (0.0, 0.0, 0.0, 0.0):
                pose = (pose[0], (0.0, 0.0, 0.0, 1.0))
            prim = ((pp0.position.x, pp0.position.y, pp0.position.z),
                    (pp0.orientation.x, pp0.orientation.y, pp0.orientation.z, pp0.orientation.w))
            xyz, quat = tg.compose(pose, prim)
            out.append((obj.id, tuple(obj.primitives[0].dimensions[:3]), xyz, quat))
        return out

    def publish_event(self, **kw):
        self.events.publish(String(data=json.dumps(kw)))

    def try_grasp(self):
        tip = self.tcp_now()
        if tip is None:
            return
        boxes = self.world_boxes()
        oid = tg.find_graspable(tip, boxes)
        if oid is None:
            print(f'  nothing between the fingers (fingertips x={tip[0]:.3f} y={tip[1]:.3f} z={tip[2]:.3f})')
            return
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        acm = self.call(self.get_scene, req).scene.allowed_collision_matrix
        aco = AttachedCollisionObject()
        aco.link_name = pp.ATTACH_LINK
        aco.object = CollisionObject(id=oid, operation=CollisionObject.ADD)
        aco.object.header.frame_id = bs.FRAME
        aco.touch_links = pp.GRIPPER_LINKS
        scene = PlanningScene(is_diff=True)
        scene.allowed_collision_matrix = bs.set_acm_entries(acm, {oid: pp.GRIPPER_LINKS})
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        if self.apply(scene):
            self.held = oid
            self.cache = {}
            print(f'  grasped {oid}: it now moves with the gripper')
            self.publish_event(event='grasped', id=oid)
            dims = next((b[1] for b in boxes if b[0] == oid), None)
            self.publish_held(self.held_fb.grasped(oid, time.monotonic(), tip_xyz=tip, dims_m=dims))
        else:
            print(f'  could not attach {oid}')

    def release(self):
        oid, self.held = self.held, None
        aco = AttachedCollisionObject()
        aco.link_name = pp.ATTACH_LINK
        aco.object = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        if not self.apply(scene):
            print(f'  could not release {oid}')
            return
        boxes = self.world_boxes()
        mine = [b for b in boxes if b[0] == oid]
        if not mine:
            print(f'  released {oid}')
            self.publish_held(self.held_fb.released(time.monotonic()))
            return
        _, dims, xyz, quat = mine[0]
        new_xyz, new_q = tg.drop_pose(xyz, quat, dims, boxes, bs.Z_FLOOR + bs.Z_MARGIN, oid)
        obj = CollisionObject(id=oid, operation=CollisionObject.ADD)
        obj.header.frame_id = bs.FRAME
        obj.pose.orientation.w = 1.0
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(dims)))
        p = Pose()
        p.position.x, p.position.y, p.position.z = new_xyz
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = new_q
        obj.primitive_poses.append(p)
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects.append(obj)
        self.apply(scene)
        self.cache = {}
        fell = xyz[2] - new_xyz[2]
        print(f'  released {oid}: dropped {fell * 100:.1f} cm onto z={new_xyz[2] - dims[2] / 2:.3f}')
        self.publish_event(event='released', id=oid, xyz=list(new_xyz), yaw=tg.yaw_of(new_q))
        self.publish_held(self.held_fb.released(time.monotonic(), release_xyz=new_xyz, release_yaw_deg=tg.yaw_of(new_q)))

    def grip_events(self, msg):
        def edge(i):
            now = len(msg.buttons) > i and bool(msg.buttons[i])
            was = len(self.prev_buttons) > i and bool(self.prev_buttons[i])
            return now and not was
        close, opn = edge(2), edge(3)
        self.prev_buttons = list(msg.buttons)
        if close or opn:
            self.do_grip(close)

    # ---- main loop -----------------------------------------------------------------------------------------
    def run(self):
        if not self.dry:
            self.allow_gripper_contact()
            self.allow_fingers_near_table()
            if not self.find_controller():
                print('  Cannot reach the arm controller. Not starting.')
                return
        mode = 'Speed follows the push, max' if self.analog else 'Constant slow speed'
        print(f'Hold-to-move ready. {mode} {self.speed} m/s. Left pad: left/right + forward/back. '
              f'Right pad: up/down. Ctrl+C to stop.')
        last_report = 0.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            for _ in range(15):
                if not rclpy.ok():
                    break
                rclpy.spin_once(self, timeout_sec=0.0)
            now = time.monotonic()
            expired, exp_why = self.touch_off.check_expiry(now)
            if expired:
                self._on_touch_off_restored(exp_why)
            self.service_goal()
            self.watchdog(now)
            if self._reapply_acm and not self.dry and not self.moving():
                self._reapply_acm = False
                self.allow_gripper_contact()
                self.allow_fingers_near_table()
                self.cache = {}
                print('  scene rebuilt: gripper/finger allowances re-applied')
            if self.home_request == 'stop':
                self.home_request = None
                self.stop()
                if self.gated is not None:
                    g, self.gated, self.active_jt = self.gated, None, None
                    self._result(g['request_id'], 'preempted', 'emergency_stop', kind=g['kind'])
                self.blocked = None
                continue
            # 100 ms stall stop: driver topic when present; for fake sim allow WSL2 jitter up to 0.50 s
            js_t = self.fast_t if self.fast_q is not None else (self.js_t if self.gated is not None else None)
            js_gap_limit = JS_GAP_STOP_S if (self.fast_q is not None or self.real) else 0.50
            if js_t is not None and self.moving() and now - js_t > js_gap_limit:
                self.js_gap_stops += 1
                print(f'  joint states paused for {(now - js_t) * 1000:.0f} ms while moving: stopped '
                      f'(stall {self.js_gap_stops}). Push again to continue.')
                self.stop()
                self.blocked = None
                if self.gated is not None:
                    g, self.gated, self.active_jt = self.gated, None, None
                    self._result(g['request_id'], 'aborted', 'joint_state_stall', kind=g['kind'])
                continue
            msg = self.joy
            fresh = msg is not None and now - self.joy_time <= STALE_S
            cv_fresh = self.cmd_vel is not None and now - self.cmd_vel_time <= CMD_VEL_TIMEOUT
            jog_fresh = self.jog is not None and now - self.jog_time <= CMD_VEL_TIMEOUT
            operator_active = fresh and pad_command(msg, self.flips)[0] is not None
            cv_lin_active = cv_fresh and self.cmd_vel_command()[0] is not None
            spec_preview = self.special_command(now)
            any_manual = operator_active or cv_lin_active or (spec_preview is not None)
            self.process_motion_requests(operator_active, cv_lin_active or (spec_preview is not None))
            while self._ghost_queue and not self.dry:
                self.handle_ghost_cmd(self._ghost_queue.pop(0))
            if self.gated is not None:
                kind = self.gated['kind']
                if self.supervise_gated(operator_active, cv_lin_active or (spec_preview is not None)):
                    self.publish_state(now, 'gate:' + kind, None, 0.0)
                    self.publish_intent(now, None, 0.0)
                    continue
            if self.grip_request is not None and not self.dry:
                req, self.grip_request = self.grip_request, None
                self.do_grip(req == 'close')
            if now - last_report > 1.0:
                last_report = now
                if cv_fresh and not fresh:
                    tip = self.tcp_now()
                    where = '' if tip is None else f' fingertips x={tip[0]:.3f} y={tip[1]:.3f} z={tip[2]:.3f}'
                    cd, cf = self.cmd_vel_command()
                    print(f'  [status]{where} | {"moving" if self.moving() else "stopped"} | {CMD_VEL_TOPIC}: '
                          f'{"nothing" if cd is None else describe_direction(cd) + f" {int(cf * 100)}%"}')
                elif msg is None:
                    print('  [status] no /etee/joy messages yet. Is etee_bridge.py running and the Windows reader connected?')
                elif not fresh:
                    print('  [status] /etee/joy has stopped arriving, stopping.')
                else:
                    tip = self.tip_now()
                    ft = self.fingertip_of(tip) if tip else None
                    where = f' fingertips x={ft[0]:.3f} y={ft[1]:.3f} z={ft[2]:.3f}' if ft is not None else ''
                    ax = list(msg.axes) + [0.0] * 4
                    bt = list(msg.buttons) + [0] * 4
                    dd, mm = pad_command(msg, self.flips)
                    cmd = 'nothing' if dd is None else f'{describe_direction(dd)} {int(speed_fraction(mm) * 100)}%'
                    print(f'  [status]{where} | {"moving" if self.moving() else "stopped"} | cmd: {cmd} | '
                          f'left pad x {ax[0]:+.2f} y {ax[1]:+.2f} touch {int(bt[0])} | '
                          f'right pad y {ax[3]:+.2f} touch {int(bt[1])}'
                          f'{"" if self.armed else " | NOT ARMED: release both pads"}')
            if not fresh and not cv_fresh and not jog_fresh:
                self.stop()
                self.publish_state(now, 'none', None, 0.0)
                self.publish_intent(now, None, 0.0)
                if not self.dry and not self.moving():
                    self.precompute_one()
                continue
            if fresh and not self.dry:
                self.grip_events(msg)
            d, mag = pad_command(msg, self.flips) if fresh else (None, 0.0)
            frac = speed_fraction(mag) if self.analog else 1.0
            source = 'operator'
            if d is None and cv_fresh:
                d, frac = self.cmd_vel_command()
                source = CMD_VEL_TOPIC
            if self.spike_filter_on:
                d, _ = self.input_filter.filter(d)
            spec = self.special_command(now) if d is None else None
            if d is not None:
                bounds = self.current_tool_bounds()
                if bounds is not None:
                    tcp_now, low_z = bounds
                    self.env_cfg.table_z_min = self.effective_z_min(tcp_now[:2], now)
                    self.last_env = evaluate_envelope(
                        tcp_now, d, self.env_cfg,
                        fixed_obstacles=self._scene_fixed_boxes,
                        dynamic_obstacles=self._scene_dyn_boxes,
                        held_object=self.held,
                        lowest_z=low_z,
                    )
                    comb_scale = min(float(self.last_env.get('speed_scale', 1.0)),
                                     self.combined_caution_scale(now, tcp=tcp_now, move_dir=d, frac=frac))
                    if self.hand_cfg is None:
                        env_frac = max(0.10, frac * comb_scale)          # legacy flat mode: unchanged
                    else:
                        # ramp/cbf: no 0.10 floor, it would override the hand ramp; below HAND_HOLD_FRAC = hold
                        env_frac = frac * comb_scale
                        if self.last_hand_c.get('hold') or env_frac < HAND_HOLD_FRAC:
                            if self.moving():
                                self.stop()
                            self.last_reason = (f'hand clearance hold ({self.last_hand_c.get("clearance_m")} m)'
                                                if self.last_hand_c.get('active') else 'speed scale ~0 (envelope)')
                            self.publish_state(now, source, d, 0.0)
                            continue
                        env_frac = max(HAND_HOLD_FRAC, env_frac)
                    eff_cap = self.touch_off.effective_speed_cap(self.speed, low_z, tcp_now[:2], now)
                    if eff_cap < self.speed:
                        frac = min(env_frac, eff_cap / max(self.speed, 1e-6))
                    else:
                        frac = env_frac
            self.publish_state(now, source if d is not None else ('/twin/cmd_vel' if spec else 'none'), d, frac)
            self.publish_intent(now, d, frac)
            if not self.armed:
                if d is None and spec is None and not any_manual:
                    if not self.dry and not self.moving():
                        self.precompute_one()
                    self.rest_since = self.rest_since or now
                    if now - self.rest_since > 0.5:
                        self.armed = True
                        print('  armed: inputs at rest, ready to move')
                else:
                    self.rest_since = None
                continue
            if d is None and spec is not None:
                self.blocked = None
                self.handle_special(spec, now)
                continue
            if d is None:
                self.blocked = None
                self.stop()
                self.pending_level = (None, 0.0)
                if not self.dry and not self.moving():
                    self.precompute_one()
                continue
            if self.blocked is not None and float(np.dot(d, self.blocked)) > math.cos(math.radians(DIR_CHANGE_DEG)):
                continue
            self.blocked = None
            if self.moving() and self.active_dir is None:
                self.stop()
                self.settle_wait()
            if self.moving():
                bounds = self.current_tool_bounds()
                if bounds is not None:
                    tcp, low_z = bounds
                    zmin = self.effective_z_min(tcp[:2], now)
                    if max_length(tcp, self.active_dir, zmin=zmin, lowest_z=low_z) < LIMIT_STOP_M:
                        print(f'  limit reached ({limit_reason(tcp, self.active_dir, zmin=zmin, lowest_z=low_z)}); '
                              f'stopped. Release, then push another way.')
                        self.blocked = self.active_dir
                        self.stop()
                        continue
                    eff_cap = self.touch_off.effective_speed_cap(self.speed, low_z, tcp[:2], now)
                    if eff_cap < self.speed and self.active_frac is not None and self.active_frac * self.speed > eff_cap + 1e-4:
                        self.stop()
                        self.settle_wait()
                        self.pending_level = (None, 0.0)
                        continue
                angle = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(d, self.active_dir))))))
                changed = angle > DIR_CHANGE_DEG
                if frac != self.active_frac:
                    if self.pending_level[0] != frac:
                        self.pending_level = (frac, now)
                    elif now - self.pending_level[1] > LEVEL_CHANGE_S:
                        changed = True
                else:
                    self.pending_level = (None, 0.0)
                if changed:
                    self.stop()
                    self.settle_wait()
                    self.pending_level = (None, 0.0)
                else:
                    continue
            elif self.goal_handle is not None:
                self.goal_handle = None
                bounds = self.current_tool_bounds()
                if bounds is not None:
                    tcp, low_z = bounds
                    zmin = self.effective_z_min(tcp[:2], now)
                    if max_length(tcp, d, zmin=zmin, lowest_z=low_z) < 0.01:
                        print(f'  limit reached ({limit_reason(tcp, d, zmin=zmin, lowest_z=low_z)}); '
                              f'stopped. Release, then push another way.')
                        self.blocked = d
                        continue
                self.settle_wait()
            if self.dry:
                print(f'  [dry-run] would move {describe_direction(d)} at {int(frac * 100)}% speed')
                time.sleep(0.25)
                continue
            if not self.moving():
                if now < self.retry_after:
                    continue
                if not self.start_path(d, frac):
                    self.retry_after = time.monotonic() + 1.0


def _consume_confirm_token(path: str) -> tuple[bool, str]:
    """Read and immediately unlink a single-use hex confirmation token file (>= 16 hex chars)."""
    if not path or not os.path.isfile(path):
        return False, 'confirm token file missing'
    try:
        with open(path, 'r', encoding='utf-8') as f:
            tok = f.read().strip()
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass
    if len(tok) < 16 or not all(c in '0123456789abcdefABCDEF' for c in tok):
        return False, 'confirm token invalid (expected >= 16 hex characters)'
    return True, 'ok'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.01, help='top tool speed in m/s with the pad fully pushed')
    ap.add_argument('--settle', type=float, default=0.1, help='pause (s) after stopping before planning again')
    ap.add_argument('--scale', type=float, default=pp.SCALE, help='gripper speed scaling')
    ap.add_argument('--flip-x', action='store_true', help='reverse forward/back')
    ap.add_argument('--flip-y', action='store_true', help='reverse left/right')
    ap.add_argument('--flip-z', action='store_true', help='reverse up/down')
    ap.add_argument('--deadzone', type=float, default=0.30, help='ignore pad movement below this (0-0.8)')
    ap.add_argument('--curve', type=float, default=1.6, help='response curve, 1 = linear, 2 = gentler light pushes')
    ap.add_argument('--max-step', type=float, default=MAX_STEP, help='metres between planned path points')
    ap.add_argument('--analog', action='store_true', help='speed follows how hard you push (3 levels)')
    ap.add_argument('--no-auto-grasp', action='store_true', help='v4: do not attach objects when the gripper closes')
    ap.add_argument('--no-hand-slowdown', action='store_true', help='disable advisory speed cap when YOLOE detects human_hand')
    ap.add_argument('--reach', type=float, default=None, help='v4: forward limit in m (default 0.65)')
    ap.add_argument('--clearance-mm', type=float, default=None, help='v4: stop this far above the modelled table (default 1.5)')
    ap.add_argument('--hand-clearance-mode', choices=('flat', 'ramp', 'cbf'), default='flat',
                    help='hand caution: flat 0.35x (default), ramp = 35->10 cm TCP-to-hand ramp, cbf = brake only the '
                         'approach component (needs envelope_protection PR #1 + /twin/table_calibration)')
    ap.add_argument('--no-health-caution', action='store_true',
                    help='Tier 2: disable the 0.40x advisory cap while /wp3_live/health reports degraded perception')
    ap.add_argument('--health-caution-scale', type=float, default=0.40,
                    help='Tier 2: speed scale while WP3 is degraded (clamped to 0.05..1.0)')
    ap.add_argument('--ft-gravity-comp', action='store_true',
                    help='Tier 2 (supervised testing only): subtract the tool-weight change since the tare pose '
                         'from the F/T reading when the wrist tilts; needs --tool-mass-kg')
    ap.add_argument('--tool-mass-kg', type=float, default=0.0,
                    help='Tier 2: mass below the F/T sensor (gripper + D435i + bracket), kg')
    ap.add_argument('--tool-com-m', type=float, nargs=3, default=None, metavar=('X', 'Y', 'Z'),
                    help='Tier 2: tool centre of mass in the sensor frame, m')
    ap.add_argument('--no-envelope', action='store_true', help='v6: disable Airbus proximity envelope velocity scaling')
    ap.add_argument('--no-spike-filter', action='store_true', help='v6: disable 2-sample input direction spike filter')
    ap.add_argument('--force-limit-n', type=float, default=12.0, help='v6: F/T contact stop threshold in Newtons')
    ap.add_argument('--sim', action='store_true', help='v6: simulated arm (the gripper closes to the block width)')
    ap.add_argument('--dry-run', action='store_true', help='read the pads and print what would happen; the arm never moves')
    ap.add_argument('--real', action='store_true', help='v6: real arm (stricter gate: launcher may not home the arm)')
    ap.add_argument('--allow-active-calibration', action='store_true',
                    help='v6: accept reviewed calib_pose requests from fiducial_self_calib.py (twin.sh --auto-calibrate)')
    ap.add_argument('--confirm-token-file', default=None,
                    help='single-use hex token file (>=16 hex chars) replacing interactive YES prompt')
    args = ap.parse_args()
    global MIN_CLEARANCE
    if args.reach is not None:
        LIMITS['x'] = (LIMITS['x'][0], min(args.reach, _fx1))
    if args.clearance_mm is not None:
        MIN_CLEARANCE = max(0.0, args.clearance_mm / 1000.0)
    print(f'  limits: x {LIMITS["x"][0]:.2f}..{LIMITS["x"][1]:.2f} m, y {LIMITS["y"][0]:.2f}..{LIMITS["y"][1]:.2f} m, '
          f'fingertips stop {(bs.Z_MARGIN + MIN_CLEARANCE) * 1000:.1f} mm above the real table')
    args.speed = min(args.speed, 0.15)
    etee_input.DEADZONE = max(0.05, min(0.8, args.deadzone))
    etee_input.CURVE = max(1.0, min(3.0, args.curve))
    pp.SCALE = args.scale

    confirmed = False
    if args.dry_run:
        confirmed = True
    elif args.confirm_token_file is not None:
        ok_tok, why_tok = _consume_confirm_token(args.confirm_token_file)
        if not ok_tok:
            print(f'REFUSED: {why_tok}')
            sys.exit(2)
        confirmed = True

    if args.ft_gravity_comp:
        if not (0.0 < args.tool_mass_kg <= 10.0):
            print('  WARNING: --ft-gravity-comp needs --tool-mass-kg in (0, 10]; compensation stays inactive')
        else:
            print(f'  F/T gravity compensation ON (tool {args.tool_mass_kg:.3f} kg). Supervised testing only.')
    rclpy.init()
    node = EteeHold(args)
    print('Fake hardware first. Real arm: supervisor present, E-stop in reach, --speed 0.02.')
    if confirmed or input('Type YES to start: ').strip() == 'YES':
        try:
            node.run()
        except KeyboardInterrupt:
            pass
        finally:
            node.stop()
            ok_rel, why_rel = node.touch_off.release()
            if ok_rel:
                node._on_touch_off_restored('shutdown_' + why_rel)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

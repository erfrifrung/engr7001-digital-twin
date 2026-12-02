#!/usr/bin/env python3
"""Single motion-authority gate for the digital twin (ROS-free policy, used by etee_hold.py).

Every non-jog arm motion request in the twin (Go Home, active-calibration poses, executing a ghost preview, and any
policy/VLA proposal) arrives as ONE JSON message on /twin/motion_request and is decided here. etee_hold.py is the only
node that turns an accepted request into controller goals, through the same trajectory controller, watchdog,
100 ms joint-state stall stop, table/fence limits and operator override as hold-to-move jogging.

Request (std_msgs/String JSON on /twin/motion_request):
    {"schema": "twin_motion_request_v1", "request_id": "<uuid>", "kind": "go_home"|"calib_pose"|"execute_preview",
     "source": "operator_cli"|"gui"|"launcher"|"calibration"|"policy", "stamp_wall": <unix s>,
     "approval": "YES", "pose_set_id": "...", "pose_index": 0, "preview_id": "..."}
Result (std_msgs/String JSON on /twin/motion_result):
    {"schema": "twin_motion_result_v1", "request_id": ..., "status": "received"|"accepted"|"completed"|"aborted"|
     "rejected"|"succeeded"|"failed"|"preempted", "reason": "...", "stamp_wall": ...}

The `source` field is a label, not authentication: anything on the DDS domain can publish. Protection comes from the
rules below (fresh, approved, known kind, reviewed goal, arm idle, operator not pushing) plus the GUI server stamping
and labelling browser requests itself, and the launcher keeping web endpoints on localhost.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
import hashlib
import json
import math
import time
from typing import Any, Sequence

import numpy as np

import build_scene as bs
from envelope_protection import OPEN_HALF_GAP_M, lowest_tool_z
from xarm_kin import fk_tcp

REQUEST_SCHEMA = 'twin_motion_request_v1'
RESULT_SCHEMA = 'twin_motion_result_v1'
KINDS = ('go_home', 'calib_pose', 'execute_preview')
SOURCES = ('operator_cli', 'gui', 'launcher', 'calibration', 'policy')

# xArm6 joint limits (rad) from xarm_description xarm6 'limited' joints (link order joint1..joint6).
JOINT_LIMITS = (
    (-2 * math.pi, 2 * math.pi),
    (-2.059, 2.0944),
    (-3.927, 0.19198),
    (-2 * math.pi, 2 * math.pi),
    (-1.69297, math.pi),
    (-2 * math.pi, 2 * math.pi),
)

# Active-calibration pose set v6.1 (8 poses, J6 near 0 rad). Changing ANY value changes the pose-set id, so a
# calibration client built against a different table is rejected by the gate, and twin.sh --real --auto-calibrate
# needs --reviewed-poses <id>.
#
# Why these: per third.jpg / wrist.jpg and current_board_tf.json (26 Nov), jenga_table has ~180 deg yaw relative
# to world, so the lab third camera sits IN FRONT of the table at world ~(+0.821, -0.077, +0.607) looking back
# toward the robot base. These 8 poses were searched against that true camera geometry with J6 ~ 0 (no 180 deg
# wrist half-turn / cable wrap): tag in frame (px = 64..106), facing <= 45 deg, fingertips >= 0.11 m above the
# table and inside the fence, ordered by nearest joint-space neighbour. 8-seed synthetic recovery of T_world_cam3:
# 0.614 mm / 0.053 deg mean (max 0.989 mm / 0.100 deg) at 0.3 mm / 0.05 deg noise.
# STATUS: simulation-validated only. Physically review clearances and exact camera pose on the rig before --real use.
CALIB_POSE_SET_STATUS = 'sim_validated_not_physically_reviewed'
CALIB_POSES_RAD = (
    (-0.027, -0.599, -0.684,  0.055, 1.421, -0.089),
    (-0.066, -0.366, -0.934,  0.557, 0.902,  0.514),
    (-0.149, -0.233, -1.091, -0.518, 1.026,  0.628),
    ( 0.419, -0.227, -0.988, -0.509, 0.979,  0.498),
    ( 0.526, -0.454, -0.552, -0.634, 1.536,  0.593),
    ( 0.013, -0.224, -1.111, -0.735, 1.122, -0.237),
    ( 0.149, -0.399, -0.806,  0.669, 0.835, -0.585),
    (-0.475, -0.668, -0.361,  0.670, 0.773, -0.533),
)


def pose_set_id(poses: Sequence[Sequence[float]] = CALIB_POSES_RAD) -> str:
    blob = json.dumps([[round(float(v), 6) for v in q] for q in poses]).encode()
    return f'calib{len(poses)}-' + hashlib.sha256(blob).hexdigest()[:12]


CALIB_POSE_SET_ID = pose_set_id()


@dataclass
class GateConfig:
    real: bool = False
    allow_active_calibration: bool = False   # etee_hold --allow-active-calibration (twin.sh --auto-calibrate)
    allow_policy_motion: bool = False        # not exposed on any CLI in this release: policy intent is advisory
    max_age_s: float = 2.0                   # requests older than this are stale
    max_future_s: float = 0.5
    max_preview_age_s: float = 5.0
    preview_start_tol_rad: float = 0.02      # arm must still be where the preview started
    min_tip_z_above_floor_m: float = 0.030   # goal fingertips must stay this far above the real table
    seen_ids_max: int = 256


@dataclass
class GateContext:
    now_wall: float
    operator_active: bool = False   # fresh pad/keyboard input with a direction
    cmd_vel_active: bool = False    # fresh /twin/cmd_vel
    moving: bool = False            # a trajectory goal is pending or executing
    dry_run: bool = False
    js_fresh: bool = False          # driver/sim joint states < 100 ms old
    q_now: Sequence[float] | None = None
    preview: dict[str, Any] | None = None   # {'id', 'created_wall', 'q_start', 'q_goal'}


def canonical_payload_digest(req: dict[str, Any]) -> str:
    """SHA-256 of canonical JSON of payload fields, ignoring stamp_wall."""
    fields = {k: req.get(k) for k in ('kind', 'source', 'approval', 'pose_set_id', 'pose_index', 'preview_id')}
    blob = json.dumps(fields, sort_keys=True, separators=(',', ':'), ensure_ascii=True).encode('utf-8')
    return hashlib.sha256(blob).hexdigest()


@dataclass
class GateDecision:
    ok: bool
    reason: str
    goal_q: list[float] | None = None
    kind: str = ''
    duplicate_replay: bool = False
    cached_result: dict[str, Any] | None = None


@dataclass
class MotionGate:
    cfg: GateConfig = field(default_factory=GateConfig)
    _state_by_id: OrderedDict[str, tuple[str, dict[str, Any] | None]] = field(default_factory=OrderedDict)

    def parse(self, text: str) -> tuple[dict[str, Any] | None, str]:
        try:
            req = json.loads(text)
        except Exception:
            return None, 'malformed_json'
        if not isinstance(req, dict):
            return None, 'malformed_request'
        if req.get('schema') != REQUEST_SCHEMA:
            return None, 'unknown_schema'
        rid = req.get('request_id')
        if not isinstance(rid, str) or not (4 <= len(rid) <= 80):
            return None, 'missing_request_id'
        return req, ''

    def record_result(self, request_id: str, result_dict: dict[str, Any]) -> None:
        """Cache the latest /twin/motion_result for idempotent duplicate replays."""
        if request_id in self._state_by_id:
            digest, _ = self._state_by_id[request_id]
            self._state_by_id[request_id] = (digest, dict(result_dict))

    def evaluate(self, req: dict[str, Any], ctx: GateContext) -> GateDecision:
        kind, source = str(req.get('kind', '')), str(req.get('source', ''))
        rid = req.get('request_id')
        if kind not in KINDS:
            return GateDecision(False, 'unknown_kind', kind=kind)
        if source not in SOURCES:
            return GateDecision(False, 'unknown_source', kind=kind)
        if not isinstance(rid, str) or not (4 <= len(rid) <= 80):
            return GateDecision(False, 'missing_request_id', kind=kind)
        digest = canonical_payload_digest(req)
        if rid in self._state_by_id:
            stored_digest, stored_res = self._state_by_id[rid]
            if digest == stored_digest:
                return GateDecision(
                    False, 'duplicate_replay', kind=kind,
                    duplicate_replay=True, cached_result=stored_res,
                )
            return GateDecision(False, 'request_id_payload_conflict', kind=kind)
        self._state_by_id[rid] = (digest, None)
        while len(self._state_by_id) > self.cfg.seen_ids_max:
            self._state_by_id.popitem(last=False)
        try:
            stamp = float(req.get('stamp_wall'))
        except (TypeError, ValueError):
            return GateDecision(False, 'missing_stamp', kind=kind)
        age = ctx.now_wall - stamp
        if age > self.cfg.max_age_s:
            return GateDecision(False, f'stale_request({age:.2f}s)', kind=kind)
        if age < -self.cfg.max_future_s:
            return GateDecision(False, 'request_from_future', kind=kind)
        if source == 'policy' and not self.cfg.allow_policy_motion:
            return GateDecision(False, 'policy_intent_is_advisory_only', kind=kind)
        if str(req.get('approval', '')).strip() != 'YES':
            return GateDecision(False, 'operator_approval_missing', kind=kind)
        if source == 'launcher' and (kind != 'go_home' or self.cfg.real):
            return GateDecision(False, 'launcher_may_only_home_the_simulated_arm', kind=kind)
        if ctx.dry_run:
            return GateDecision(False, 'dry_run', kind=kind)
        if ctx.moving:
            return GateDecision(False, 'busy_arm_moving', kind=kind)
        if ctx.operator_active or ctx.cmd_vel_active:
            return GateDecision(False, 'operator_input_active', kind=kind)
        if not ctx.js_fresh or ctx.q_now is None:
            return GateDecision(False, 'joint_states_stale', kind=kind)

        if kind == 'go_home':
            goal = list(bs.HOME_Q)
        elif kind == 'calib_pose':
            if not self.cfg.allow_active_calibration:
                return GateDecision(False, 'active_calibration_not_enabled', kind=kind)
            if source != 'calibration':
                return GateDecision(False, 'calib_pose_source_must_be_calibration', kind=kind)
            if req.get('pose_set_id') != CALIB_POSE_SET_ID:
                return GateDecision(False, 'unreviewed_pose_set', kind=kind)
            try:
                idx = int(req.get('pose_index'))
            except (TypeError, ValueError):
                return GateDecision(False, 'bad_pose_index', kind=kind)
            if not 0 <= idx < len(CALIB_POSES_RAD):
                return GateDecision(False, 'bad_pose_index', kind=kind)
            goal = list(CALIB_POSES_RAD[idx])
        else:  # execute_preview
            pv = ctx.preview
            if not pv or req.get('preview_id') != pv.get('id'):
                return GateDecision(False, 'preview_unknown_or_replaced', kind=kind)
            if ctx.now_wall - float(pv.get('created_wall', 0.0)) > self.cfg.max_preview_age_s:
                return GateDecision(False, 'preview_stale', kind=kind)
            q0 = np.asarray(pv.get('q_start') or [], float)
            if q0.shape != (6,) or float(np.max(np.abs(q0 - np.asarray(ctx.q_now[:6], float)))) > self.cfg.preview_start_tol_rad:
                return GateDecision(False, 'arm_moved_since_preview', kind=kind)
            goal = [float(v) for v in (pv.get('q_goal') or [])]
        ok, why = self.check_goal(goal)
        if not ok:
            return GateDecision(False, why, kind=kind)
        return GateDecision(True, 'accepted', goal_q=goal, kind=kind)

    def check_goal(self, q: Sequence[float]) -> tuple[bool, str]:
        if len(q) != 6 or not all(math.isfinite(float(v)) for v in q):
            return False, 'goal_not_6_finite_joints'
        if bs.is_dangerous_all_zero_pose(q):
            return False, 'all_zero_pose_forbidden'
        for i, (v, (lo, hi)) in enumerate(zip(q, JOINT_LIMITS), start=1):
            if not lo <= float(v) <= hi:
                return False, f'joint{i}_outside_limits'
        return check_tip_inside_workspace(q, self.cfg.min_tip_z_above_floor_m)


def _tcp_off_for_half_gap(half_gap_m: float) -> float:
    hg = max(0.0, float(half_gap_m))
    c = max(0.0, min(1.0, 1.0 - hg / OPEN_HALF_GAP_M))
    return bs.FINGERTIP_OPEN + (bs.FINGERTIP_CLOSED - bs.FINGERTIP_OPEN) * c


def check_tip_inside_workspace(
    q: Sequence[float],
    min_above_floor_m: float = 0.030,
    half_gap_m: float = 0.0,
) -> tuple[bool, str]:
    """Tool at q (open/tilted fingertips + D435i) must stay above table (+margin) and inside fence."""
    hg = max(0.0, float(half_gap_m))
    tcp_off = _tcp_off_for_half_gap(hg)
    p_flange, R_wf = fk_tcp(np.asarray(q, float), 0.0)
    p = p_flange + R_wf[:, 2] * tcp_off
    low_z = lowest_tool_z(p_flange, R_wf, tcp_off, half_gap_m=hg)
    x0, x1, y0, y1 = bs.fence_limits()
    if low_z < bs.Z_FLOOR + min_above_floor_m:
        return False, f'goal_tip_too_low(z={low_z:.3f})'
    if not (x0 <= float(p[0]) <= x1 and y0 <= float(p[1]) <= y1):
        return False, f'goal_tip_outside_fence(x={p[0]:.3f},y={p[1]:.3f})'
    return True, 'ok'


def check_trajectory_points(
    points_q: Sequence[Sequence[float]],
    min_above_floor_m: float = 0.010,
    half_gap_m: float = 0.0,
) -> tuple[bool, str]:
    """Every planned waypoint: no all-zero pose, lowest tool point above the table margin and tip inside the fence.

    Escape rule: if the arm STARTS outside the limits (only possible in simulation, e.g. the unpatched all-zero SRDF
    start inside the table), a leading run of violating waypoints is accepted only while the lowest tool point never
    goes more than 2 mm below the start; every waypoint after the first clear one must be clear, and all-zero is never
    a later waypoint."""
    hg = max(0.0, float(half_gap_m))
    tcp_off = _tcp_off_for_half_gap(hg)
    escaping = True
    z0 = None
    for k, q in enumerate(points_q):
        zero = bs.is_dangerous_all_zero_pose(q)
        ok, why = check_tip_inside_workspace(q, min_above_floor_m, half_gap_m=hg)
        if ok and not zero:
            escaping = False
            continue
        if not escaping:
            return False, f'waypoint{k}_{"all_zero" if zero else why}'
        p_flange, R_wf = fk_tcp(np.asarray(q, float), 0.0)
        z = lowest_tool_z(p_flange, R_wf, tcp_off, half_gap_m=hg)
        if zero and k > 0:
            return False, f'waypoint{k}_all_zero'
        if z0 is None:
            z0 = z
        elif z < z0 - 0.002:
            return False, f'waypoint{k}_escape_goes_deeper'
    if escaping:
        return False, 'no_waypoint_clear_of_limits'
    return True, 'ok'


def make_request(kind: str, source: str, *, approval: str = '', request_id: str | None = None, **extra) -> dict:
    import uuid
    req = {'schema': REQUEST_SCHEMA, 'request_id': request_id or uuid.uuid4().hex, 'kind': kind, 'source': source,
           'stamp_wall': time.time(), 'approval': approval}
    req.update(extra)
    return req


def make_result(request_id: str, status: str, reason: str = '', **extra) -> dict:
    out = {'schema': RESULT_SCHEMA, 'request_id': request_id, 'status': status, 'reason': reason,
           'stamp_wall': time.time()}
    out.update(extra)
    return out

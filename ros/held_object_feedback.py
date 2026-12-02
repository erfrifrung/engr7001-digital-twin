"""Twin -> WP3 held-object feedback (ROS-free message builder + consumer helper).

When the twin attaches a block to the gripper (auto-grasp), WP3 still sees that block in its cameras, now moving
with the arm or hidden by the fingers. Without being told, WP3 may report it DISPLACED / missing, re-detect it as a
new block next to the gripper, or a stale copy may stay on the table. etee_hold.py publishes this message on
/twin/held_object (latched, on every change plus a 1 Hz heartbeat) so WP3 can:

  - skip DISPLACED / missing transitions and re-association for `wp3_track_id` while `held` is true,
  - ignore points inside `keepout` (an axis-aligned box around the fingertips sized to the held block), and
  - re-seed the track at `release_xyz` when `event` == 'released'.

Schema twin_held_object_v1 (std_msgs/String JSON):
  {schema, seq, stamp_wall, event: grasped|released|heartbeat, held: bool, id: str|null,
   wp3_track_id: int|null, dims_m: [3]|null, tip_xyz: [3]|null, keepout: {centre:[3], half_extents:[3]}|null,
   release_xyz: [3]|null, release_yaw_deg: float|null, frame_id: 'world'}

`parse_held_object` is the receiving side: it returns the WP3 track id only for a fresh message, so a twin that
stopped publishing never freezes a track forever.
"""
from __future__ import annotations

import re
import time
from typing import Any, Sequence

SCHEMA = 'twin_held_object_v1'
TOPIC = '/twin/held_object'
HEARTBEAT_S = 1.0
MAX_AGE_S = 3.0
KEEPOUT_MARGIN_M = 0.015
_WP3_ID = re.compile(r'^wp3_blocks_(\d+)$')


def wp3_track_id(object_id: str | None) -> int | None:
    """'wp3_blocks_7' -> 7 (wp3_link.scene_id naming); any other id (demo block, depth object) -> None."""
    if not object_id:
        return None
    m = _WP3_ID.match(str(object_id))
    return int(m.group(1)) if m else None


def _vec(v: Sequence[float] | None, nd: int = 4) -> list[float] | None:
    if v is None:
        return None
    return [round(float(a), nd) for a in list(v)[:3]]


def build_held_object_msg(
    held_id: str | None,
    seq: int,
    *,
    event: str,
    tip_xyz: Sequence[float] | None = None,
    dims_m: Sequence[float] | None = None,
    release_xyz: Sequence[float] | None = None,
    release_yaw_deg: float | None = None,
    stamp_wall: float | None = None,
    keepout_margin_m: float = KEEPOUT_MARGIN_M,
) -> dict[str, Any]:
    held = held_id is not None
    keepout = None
    if held and tip_xyz is not None:
        d = [0.05, 0.05, 0.05] if dims_m is None else [float(a) for a in list(dims_m)[:3]]
        half = max(d) / 2.0 + float(keepout_margin_m)       # yaw-agnostic: the block can turn in the gripper
        keepout = {'centre': _vec(tip_xyz), 'half_extents': [round(half, 4)] * 3}
    return {
        'schema': SCHEMA,
        'seq': int(seq),
        'stamp_wall': float(time.time() if stamp_wall is None else stamp_wall),
        'event': str(event),
        'held': held,
        'id': held_id,
        'wp3_track_id': wp3_track_id(held_id),
        'dims_m': _vec(dims_m) if held else None,
        'tip_xyz': _vec(tip_xyz) if held else None,
        'keepout': keepout,
        'release_xyz': _vec(release_xyz),
        'release_yaw_deg': None if release_yaw_deg is None else round(float(release_yaw_deg), 2),
        'frame_id': 'world',
    }


class HeldObjectFeedback:
    """Decides when to publish: immediately on grasp / release, otherwise a heartbeat every `heartbeat_s`."""

    def __init__(self, heartbeat_s: float = HEARTBEAT_S) -> None:
        self.heartbeat_s = float(heartbeat_s)
        self.seq = 0
        self.held_id: str | None = None
        self.dims_m: list[float] | None = None
        self._last_pub = -1e9

    def _emit(self, now_mono: float, event: str, **kw: Any) -> dict[str, Any]:
        self.seq += 1
        self._last_pub = float(now_mono)
        return build_held_object_msg(self.held_id, self.seq, event=event, dims_m=self.dims_m, **kw)

    def grasped(self, object_id: str, now_mono: float, *, tip_xyz=None, dims_m=None) -> dict[str, Any]:
        self.held_id = str(object_id)
        self.dims_m = None if dims_m is None else [float(a) for a in list(dims_m)[:3]]
        return self._emit(now_mono, 'grasped', tip_xyz=tip_xyz)

    def released(self, now_mono: float, *, release_xyz=None, release_yaw_deg=None) -> dict[str, Any]:
        oid = self.held_id
        self.held_id, self.dims_m = None, None
        msg = self._emit(now_mono, 'released', release_xyz=release_xyz, release_yaw_deg=release_yaw_deg)
        msg['released_id'] = oid
        msg['released_wp3_track_id'] = wp3_track_id(oid)
        return msg

    def tick(self, now_mono: float, *, tip_xyz=None) -> dict[str, Any] | None:
        if float(now_mono) - self._last_pub < self.heartbeat_s:
            return None
        return self._emit(now_mono, 'heartbeat', tip_xyz=tip_xyz)


def parse_held_object(payload: Any, now_wall: float, *, max_age_s: float = MAX_AGE_S) -> dict[str, Any]:
    """Receiver side: {'held', 'wp3_track_id', 'keepout', 'reason'}; anything stale or malformed means 'not held'."""
    none = {'held': False, 'wp3_track_id': None, 'keepout': None, 'reason': ''}
    if not isinstance(payload, dict) or payload.get('schema') != SCHEMA:
        return dict(none, reason='bad_schema')
    try:
        age = float(now_wall) - float(payload.get('stamp_wall', 0.0))
    except (TypeError, ValueError):
        return dict(none, reason='bad_stamp')
    if age > float(max_age_s) or age < -float(max_age_s):
        return dict(none, reason='stale')
    if not payload.get('held'):
        return dict(none, reason='not_held')
    return {'held': True, 'wp3_track_id': payload.get('wp3_track_id'), 'keepout': payload.get('keepout'), 'reason': ''}

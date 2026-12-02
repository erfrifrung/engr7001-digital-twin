#!/usr/bin/env python3
"""Predictive ghost (ROS-free): project 1.5 s of the CURRENT operator / shared-autonomy intent.

Display only. The output is a JSON-able dict published on /twin/intent_preview; nothing here can reach a controller.
Sources, best first:
  1. the trajectory that is executing now (jog path or gated motion), sampled from `elapsed_s` to `elapsed_s + horizon`;
  2. the planner's cached path for the direction being pushed (same plan the jog would execute), retimed to the
     current speed (including the envelope slow-down);
  3. otherwise a straight fingertip line along the pushed direction, clipped at the table/fence/reach limits (no arm).
"""
from __future__ import annotations

from typing import Callable, Sequence

import numpy as np

from xarm_kin import fk_tcp

SCHEMA = 'twin_intent_preview_v1'


def _sample_traj(plan_q, plan_t, t0, horizon, n):
    t = np.asarray(plan_t, float)
    q = np.asarray(plan_q, float)
    ts = np.linspace(t0, t0 + horizon, n)
    ts = np.clip(ts, t[0], t[-1])
    out = np.empty((n, q.shape[1]))
    for j in range(q.shape[1]):
        out[:, j] = np.interp(ts, t, q[:, j])
    return ts - t0, out


def project_intent(*, q_now: Sequence[float], tcp_now: Sequence[float], direction, speed_m_s: float,
                   plan_q=None, plan_t=None, elapsed_s: float = 0.0, horizon_s: float = 1.5, n: int = 16,
                   clip: Callable[[np.ndarray, np.ndarray], float] | None = None, tcp_offset: float = 0.238,
                   held_object: str | None = None) -> dict:
    out = {'schema': SCHEMA, 'horizon_s': horizon_s, 'arm_q': [], 'tip_path': [], 't': [], 'held_object': held_object,
           'kind': 'idle'}
    tip0 = np.asarray(tcp_now, float)
    if plan_q is not None and plan_t is not None and len(plan_q) >= 2 and len(plan_q) == len(plan_t):
        ts, qs = _sample_traj(plan_q, plan_t, float(elapsed_s), horizon_s, n)
        tips = [fk_tcp(qi, tcp_offset)[0] for qi in qs]
        out.update(kind='trajectory', t=[round(float(v), 3) for v in ts],
                   arm_q=[[round(float(v), 5) for v in qi] for qi in qs],
                   tip_path=[[round(float(v), 4) for v in p] for p in tips])
        return out
    if direction is None or speed_m_s <= 0.0:
        out.update(t=[0.0], tip_path=[[round(float(v), 4) for v in tip0]], arm_q=[[round(float(v), 5) for v in q_now]])
        return out
    u = np.asarray(direction, float)
    u = u / max(float(np.linalg.norm(u)), 1e-9)
    dist = speed_m_s * horizon_s
    if clip is not None:
        dist = min(dist, max(0.0, float(clip(tip0, u))))
    ts = np.linspace(0.0, horizon_s, n)
    s = np.minimum(ts * speed_m_s, dist)
    tips = tip0[None, :] + s[:, None] * u[None, :]
    out.update(kind='tip_line', t=[round(float(v), 3) for v in ts],
               tip_path=[[round(float(v), 4) for v in p] for p in tips], clipped_m=round(dist, 4))
    return out

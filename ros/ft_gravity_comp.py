"""Tilted-wrist tool gravity compensation for the 6-axis F/T sensor (ROS-free, default OFF).

Why: the software tare (FTSpikeFilter.tare_now) zeroes sensor bias AND the tool's weight at the pose it was taken
in, usually gripper straight down. When the wrist then tilts (plan_rotation: Q/E twist, I/J/K/L tilt, level) the
tool's weight turns in the sensor frame, so the tared reading drifts by

    |dF| = 2 m g sin(theta / 2)          (theta = rotation of the sensor away from the tare pose)

e.g. a 0.9 kg gripper + D435i tilted 40 deg reads ~6 N of "contact" with nothing touching it. The contact state
('contact' above 1.5 N) and, for heavier tools, the F/T hard stop then react to the tool's own weight.

Model (sensor frame s, world frame w, R_ws = R_wf @ R_fs, gravity g_w = [0, 0, -9.80665]):

    F_grav_s(R) = m * R_ws^T g_w
    T_grav_s(R) = c_s x F_grav_s(R)          (c_s = tool centre of mass in the sensor frame, m)

The tare already removed F/T_grav(R_tare), so the compensated reading is

    w_comp = (w_raw - tare) - [w_grav(R_now) - w_grav(R_tare)]

Only the change since the tare is subtracted, so a wrong bias never enters and, with the arm in the tare pose,
the output is exactly the existing tared reading. `fit_tool_gravity` estimates m, c_s and the sensor bias from a
few static poses (least squares) for supervised calibration.

This changes what the F/T contact stop sees, so it is OFF unless etee_hold.py is started with --ft-gravity-comp
and a tool mass. Real arm: supervised testing only (see the PR notes).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Sequence

import numpy as np

G_WORLD = np.array([0.0, 0.0, -9.80665], dtype=np.float64)


def _skew(v: Sequence[float]) -> np.ndarray:
    x, y, z = (float(a) for a in v)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def rotation_angle_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    """Angle (deg) of the relative rotation between two 3x3 rotation matrices."""
    rel = np.asarray(R_a, dtype=np.float64).T @ np.asarray(R_b, dtype=np.float64)
    c = (float(np.trace(rel)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


@dataclass
class ToolGravityModel:
    """Tool (everything below the sensor: gripper, D435i bracket, fiducial, held nothing) mass properties."""

    mass_kg: float = 0.0
    com_s: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))   # m, sensor frame
    R_flange_sensor: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))

    def __post_init__(self) -> None:
        self.mass_kg = float(self.mass_kg)
        self.com_s = np.asarray(self.com_s, dtype=np.float64).reshape(3)
        self.R_flange_sensor = np.asarray(self.R_flange_sensor, dtype=np.float64).reshape(3, 3)

    @property
    def valid(self) -> bool:
        return math.isfinite(self.mass_kg) and 0.0 < self.mass_kg <= 10.0 and bool(np.all(np.isfinite(self.com_s)))

    def gravity_wrench(self, R_wf: np.ndarray) -> np.ndarray:
        """6D wrench [Fx Fy Fz Tx Ty Tz] the tool's weight puts on the sensor (sensor frame) at flange rotation R_wf."""
        R_ws = np.asarray(R_wf, dtype=np.float64) @ self.R_flange_sensor
        f = self.mass_kg * (R_ws.T @ G_WORLD)
        t = np.cross(self.com_s, f)
        return np.concatenate((f, t))


def predicted_gravity_shift_n(model: ToolGravityModel, R_a: np.ndarray, R_b: np.ndarray) -> float:
    """Force change (N) an uncompensated tared reading shows when the wrist turns from R_a to R_b."""
    if not model.valid:
        return 0.0
    d = model.gravity_wrench(R_b) - model.gravity_wrench(R_a)
    return float(np.linalg.norm(d[:3]))


class FTGravityCompensator:
    """Subtracts the change in tool gravity load since the last tare. Pass-through unless enabled AND valid."""

    def __init__(self, model: ToolGravityModel | None = None, *, enabled: bool = False) -> None:
        self.model = model or ToolGravityModel()
        self.enabled = bool(enabled)
        self.tare_R: np.ndarray | None = None
        self._tare_wrench: np.ndarray | None = None

    @property
    def configured(self) -> bool:
        return self.enabled and self.model.valid

    def on_tare(self, R_wf: np.ndarray | None) -> None:
        """Record the flange rotation at the moment the software tare was latched (None = unknown pose)."""
        if R_wf is None:
            self.tare_R, self._tare_wrench = None, None
            return
        self.tare_R = np.asarray(R_wf, dtype=np.float64).copy()
        self._tare_wrench = self.model.gravity_wrench(self.tare_R)

    def clear_tare(self) -> None:
        self.tare_R, self._tare_wrench = None, None

    def compensate(self, wrench6_tared: Sequence[float], R_wf: np.ndarray | None) -> tuple[np.ndarray, dict[str, Any]]:
        """Return (compensated 6D wrench in the sensor frame, info dict for /twin/ft_wrench)."""
        w = np.asarray(wrench6_tared[:6], dtype=np.float64).copy()
        info: dict[str, Any] = {
            'enabled': self.enabled, 'active': False, 'reason': '',
            'mass_kg': round(self.model.mass_kg, 4), 'delta_force_n': 0.0, 'tilt_from_tare_deg': None,
        }
        if not self.enabled:
            info['reason'] = 'disabled'
            return w, info
        if not self.model.valid:
            info['reason'] = 'no_tool_mass'
            return w, info
        if self.tare_R is None or self._tare_wrench is None:
            info['reason'] = 'no_tare_pose'
            return w, info
        if R_wf is None:
            info['reason'] = 'no_arm_pose'
            return w, info
        R = np.asarray(R_wf, dtype=np.float64)
        if not np.all(np.isfinite(R)):
            info['reason'] = 'no_arm_pose'
            return w, info
        delta = self.model.gravity_wrench(R) - self._tare_wrench
        info.update(active=True, delta_force_n=round(float(np.linalg.norm(delta[:3])), 3),
                    tilt_from_tare_deg=round(rotation_angle_deg(self.tare_R, R), 2))
        return w - delta, info


def fit_tool_gravity(
    rotations: Sequence[np.ndarray],
    wrenches: Sequence[Sequence[float]],
    *,
    R_flange_sensor: np.ndarray | None = None,
    min_poses: int = 4,
    min_spread_deg: float = 30.0,
    max_cond: float = 1e4,
) -> dict[str, Any]:
    """Least-squares tool mass, CoM and sensor bias from static (arm still, nothing touching) samples.

    rotations: flange rotations R_wf (3x3) per pose; wrenches: RAW (untared) 6D sensor readings per pose.
      F_i = m R_ws_i^T g + b_f            -> linear in [m, b_f]
      T_i = -[m R_ws_i^T g]_x c + b_t     -> linear in [c, b_t] once m is known
    Returns {'ok', 'reason', 'mass_kg', 'com_s', 'force_bias', 'torque_bias', 'rms_force_n', 'rms_torque_nm'}.
    """
    R_fs = np.eye(3) if R_flange_sensor is None else np.asarray(R_flange_sensor, dtype=np.float64)
    out: dict[str, Any] = {'ok': False, 'reason': '', 'mass_kg': None, 'com_s': None, 'force_bias': None,
                           'torque_bias': None, 'rms_force_n': None, 'rms_torque_nm': None}
    if len(rotations) != len(wrenches):
        out['reason'] = 'length_mismatch'
        return out
    n = len(rotations)
    if n < int(min_poses):
        out['reason'] = f'too_few_poses({n}<{min_poses})'
        return out
    Rs = [np.asarray(R, dtype=np.float64) @ R_fs for R in rotations]
    W = np.asarray([np.asarray(w[:6], dtype=np.float64) for w in wrenches])
    if not np.all(np.isfinite(W)):
        out['reason'] = 'non_finite_sample'
        return out
    spread = max(rotation_angle_deg(Rs[0], R) for R in Rs)
    if spread < float(min_spread_deg):
        out['reason'] = f'poses_too_similar({spread:.1f}<{min_spread_deg:.0f}deg)'
        return out
    gs = [R.T @ G_WORLD for R in Rs]
    A = np.zeros((3 * n, 4))
    for i, gi in enumerate(gs):
        A[3 * i:3 * i + 3, 0] = gi
        A[3 * i:3 * i + 3, 1:4] = np.eye(3)
    if np.linalg.cond(A) > max_cond:
        out['reason'] = 'ill_conditioned_force_fit'
        return out
    xf, *_ = np.linalg.lstsq(A, W[:, :3].reshape(-1), rcond=None)
    m = float(xf[0])
    if not (0.0 < m <= 10.0):
        out['reason'] = f'implausible_mass({m:.3f} kg)'
        return out
    B = np.zeros((3 * n, 6))
    for i, gi in enumerate(gs):
        B[3 * i:3 * i + 3, 0:3] = -_skew(m * gi)
        B[3 * i:3 * i + 3, 3:6] = np.eye(3)
    if np.linalg.cond(B) > max_cond:
        out['reason'] = 'ill_conditioned_torque_fit'
        return out
    xt, *_ = np.linalg.lstsq(B, W[:, 3:6].reshape(-1), rcond=None)
    rf = A @ xf - W[:, :3].reshape(-1)
    rt = B @ xt - W[:, 3:6].reshape(-1)
    out.update(
        ok=True, mass_kg=m, com_s=xt[0:3].copy(), force_bias=xf[1:4].copy(), torque_bias=xt[3:6].copy(),
        rms_force_n=float(np.sqrt(np.mean(rf ** 2))), rms_torque_nm=float(np.sqrt(np.mean(rt ** 2))),
    )
    return out

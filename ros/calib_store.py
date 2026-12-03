#!/usr/bin/env python3
"""Calibration candidate / active / rollback store for world -> jenga_table (ROS-free).

  wp3_table_tf.candidate.yaml   every solve writes here first (never consumed by the twin)
  wp3_table_tf.yaml             ACTIVE transform; replaced atomically (os.replace) only by a validated candidate
  calib_history/epoch_<N>.yaml  every previously active file, for rollback

Active files carry `calibration_epoch`, `validated: true`, `method`, residuals and `created_wall`. Consumers
(wp3_table_tf.py) refuse files that are not validated or lack an epoch, so a half-written, manual or failed result
is never broadcast as the table frame.

  python3 calib_store.py --status
  python3 calib_store.py --activate            promote the current candidate (only if it passes validation)
  python3 calib_store.py --rollback            restore the previous epoch's file as a NEW epoch
"""
from __future__ import annotations

import argparse
import datetime
import math
import os
from pathlib import Path
import sys
import tempfile
import time

import yaml

HERE = Path(__file__).resolve().parent
ACTIVE = 'wp3_table_tf.yaml'
CANDIDATE = 'wp3_table_tf.candidate.yaml'
HISTORY = 'calib_history'

# Acceptance thresholds (see ARCHITECTURE_AND_CALIBRATION.md section "Acceptance")
MAX_FIT_RMS_MM = 1.5
MAX_HELDOUT_RMS_MM = 2.5
MAX_FIT_RMS_DEG = 0.5
MAX_Z_FLOOR_RESIDUAL_MM = 4.0
MIN_SAMPLES = 5
MIN_ROT_SPREAD_DEG = 15.0
MIN_TOUCH_POINTS = 3


def _dir(base: str | os.PathLike | None) -> Path:
    return Path(base) if base else HERE


def validate(cfg: dict) -> tuple[bool, list[str]]:
    """Return (ok, problems) for a candidate or active calibration dict."""
    probs: list[str] = []
    for k in ('parent', 'child', 'translation', 'rotation_xyzw'):
        if k not in cfg:
            probs.append(f'missing {k}')
    if probs:
        return False, probs
    t, q = cfg['translation'], cfg['rotation_xyzw']
    if len(t) != 3 or len(q) != 4 or not all(math.isfinite(float(v)) for v in list(t) + list(q)):
        probs.append('translation/rotation not finite 3+4 vectors')
    elif abs(math.sqrt(sum(float(v) ** 2 for v in q)) - 1.0) > 1e-3:
        probs.append('rotation not a unit quaternion')
    m = cfg.get('method', '')
    if m == 'manual':
        probs.append('manual transforms are never activated')
    q_ = cfg.get('quality', {}) or {}

    def num(key, default):
        # A missing, None, non-numeric or NaN quality value fails the check: `float('nan') > limit` is False, so a
        # plain comparison would ACCEPT a NaN residual (audit E11).
        v = q_.get(key, default)
        try:
            v = float(v)
        except (TypeError, ValueError):
            return float('nan')
        return v

    def over(key, limit, default=99.0):
        v = num(key, default)
        return not (v <= limit)                  # NaN -> True (fails)

    if m == 'fiducial_hand_eye':
        if not (num('samples_inlier', 0) >= MIN_SAMPLES):
            probs.append(f'inlier samples {q_.get("samples_inlier")} < {MIN_SAMPLES}')
        if over('fit_rms_mm', MAX_FIT_RMS_MM):
            probs.append(f'fit rms {q_.get("fit_rms_mm")} mm > {MAX_FIT_RMS_MM}')
        if over('fit_rms_deg', MAX_FIT_RMS_DEG):
            probs.append(f'fit rms {q_.get("fit_rms_deg")} deg > {MAX_FIT_RMS_DEG}')
        if over('heldout_rms_mm', MAX_HELDOUT_RMS_MM):
            probs.append(f'held-out rms {q_.get("heldout_rms_mm")} mm > {MAX_HELDOUT_RMS_MM}')
        if not (num('rot_spread_deg', 0) >= MIN_ROT_SPREAD_DEG):
            probs.append(f'rotation spread {q_.get("rot_spread_deg")} deg < {MIN_ROT_SPREAD_DEG} (poorly conditioned)')
        if not (abs(num('z_floor_residual_mm', 99)) <= MAX_Z_FLOOR_RESIDUAL_MM):
            probs.append(f'|z floor residual| {q_.get("z_floor_residual_mm")} mm > {MAX_Z_FLOOR_RESIDUAL_MM}')
    elif m == 'touch_off':
        if over('fit_rms_mm', 3.0) or over('fit_max_mm', 5.0):
            probs.append('touch-off fit exceeds rms 3 mm / max 5 mm')
        # Two touched points always fit (the residual only checks their spacing): no redundancy to catch a bad touch
        # or a mislabelled corner. Require 3 (planar) or 4 (3-D).
        need = 4 if q_.get('fit') == '3-D' else MIN_TOUCH_POINTS
        if not (num('points', 0) >= need):
            probs.append(f'touch-off uses {q_.get("points")} points < {need} (no redundancy)')
    elif m not in ('fiducial_hand_eye', 'touch_off'):
        probs.append(f'unknown method {m!r}')
    return not probs, probs


def load(path: Path) -> dict | None:
    if not path.is_file():
        return None
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    return d if isinstance(d, dict) else None


def _atomic_write(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=path.name + '.', suffix='.tmp', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(f'# written {datetime.datetime.now().isoformat(timespec="seconds")} by calib_store.py\n')
            yaml.safe_dump(data, f, sort_keys=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def write_candidate(cfg: dict, base=None) -> Path:
    d = _dir(base)
    out = dict(cfg)
    out['validated'] = False
    out['created_wall'] = time.time()
    p = d / CANDIDATE
    _atomic_write(p, out)
    return p


def active_epoch(base=None) -> int:
    a = load(_dir(base) / ACTIVE)
    return int(a.get('calibration_epoch', 0)) if a else 0


def activate(base=None, cfg: dict | None = None) -> tuple[bool, str, int]:
    """Validate `cfg` (or the candidate file) and atomically make it active with epoch = previous + 1."""
    d = _dir(base)
    cand = cfg if cfg is not None else load(d / CANDIDATE)
    if cand is None:
        return False, 'no candidate', active_epoch(base)
    ok, probs = validate(cand)
    if not ok:
        return False, '; '.join(probs), active_epoch(base)
    prev = load(d / ACTIVE)
    prev_epoch = int(prev.get('calibration_epoch', 0)) if prev else 0
    if prev is not None:
        _atomic_write(d / HISTORY / f'epoch_{prev_epoch:04d}.yaml', prev)
    new = dict(cand)
    new['validated'] = True
    new['calibration_epoch'] = prev_epoch + 1
    new['activated_wall'] = time.time()
    _atomic_write(d / ACTIVE, new)
    return True, f'activated epoch {prev_epoch + 1}', prev_epoch + 1


def rollback(base=None) -> tuple[bool, str, int]:
    """Re-activate the newest history entry as a NEW epoch (epochs only ever increase, so consumers reset)."""
    d = _dir(base)
    hist = sorted((d / HISTORY).glob('epoch_*.yaml'))
    if not hist:
        return False, 'no history to roll back to', active_epoch(base)
    old = load(hist[-1])
    if old is None:
        return False, f'unreadable {hist[-1].name}', active_epoch(base)
    cur = load(d / ACTIVE)
    cur_epoch = int(cur.get('calibration_epoch', 0)) if cur else 0
    restored = dict(old)
    restored['rolled_back_from_epoch'] = cur_epoch
    restored['restored_epoch'] = int(old.get('calibration_epoch', 0))
    ok, probs = validate(restored)
    if not ok:
        return False, 'history entry invalid: ' + '; '.join(probs), cur_epoch
    if cur is not None:
        _atomic_write(d / HISTORY / f'epoch_{cur_epoch:04d}.yaml', cur)
    hist[-1].rename(hist[-1].with_suffix('.yaml.restored'))
    restored['validated'] = True
    restored['calibration_epoch'] = cur_epoch + 1
    restored['activated_wall'] = time.time()
    _atomic_write(d / ACTIVE, restored)
    return True, f'rolled back to former epoch {restored["restored_epoch"]} as epoch {cur_epoch + 1}', cur_epoch + 1


def consumer_accepts(cfg: dict | None, *, min_epoch: int = 1) -> tuple[bool, str]:
    """What wp3_table_tf.py checks before broadcasting a file."""
    if cfg is None:
        return False, 'missing'
    if cfg.get('validated') is not True:
        return False, 'not validated'
    if int(cfg.get('calibration_epoch', 0)) < min_epoch:
        return False, 'no calibration_epoch'
    ok, probs = validate(cfg)
    return ok, 'ok' if ok else '; '.join(probs)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dir', default=str(HERE))
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--status', action='store_true')
    g.add_argument('--activate', action='store_true')
    g.add_argument('--rollback', action='store_true')
    a = ap.parse_args()
    d = Path(a.dir)
    if a.status:
        act, cand = load(d / ACTIVE), load(d / CANDIDATE)
        print('active   :', 'none' if act is None else
              f'epoch {act.get("calibration_epoch")} method {act.get("method")} -> {consumer_accepts(act)[1]}')
        print('candidate:', 'none' if cand is None else f'method {cand.get("method")} -> {validate(cand)}')
        print('history  :', [p.name for p in sorted((d / HISTORY).glob('epoch_*'))])
        return 0
    ok, msg, ep = activate(d) if a.activate else rollback(d)
    print(('OK: ' if ok else 'REFUSED: ') + msg)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())

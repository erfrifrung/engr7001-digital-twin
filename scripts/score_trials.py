#!/usr/bin/env python3
"""Score WP3 block poses against independently measured ground truth (RC 4 Dec lab trials).

Inputs
  gt.csv   one row per block per trial, table frame `jenga_table` (the frame of `pose_table_m`):
           trial_id, block_id, x_mm, y_mm, z_mm, yaw_deg, measured_by, uncertainty_mm, t_start, t_end
           * x/y/z: block centre in mm; yaw in degrees.  Leave a measurement cell blank if not measured
             (that error is then reported as null, never as 0).
           * t_start / t_end: the trial's window, either unix seconds (e.g. 1796238352.4) or
             nanoseconds. Blank = use --window / the whole file.
  live_predictions.jsonl(.gz)   WP3 scene observations (schema wp3_scene_observation_v2.x),
           as written to runs/<run>/wp3_live/.

Per trial, the scorer takes the LAST observation in the window whose status is `ok` (the pose the
receiver would have acted on), matches ground-truth blocks to tracks by nearest XY within --gate-mm
(greedy, closest pairs first), and reports for each block:
  xy_err_mm, z_err_mm, yaw_err_deg (|Δyaw| folded mod 180° into [0, 90]), pose_age_ms
  (publish stamp − track observation stamp), track state;
and per trial: misses (GT block with no track within the gate), duplicates (extra tracks within the
gate of an already matched GT block) and unmatched extra tracks.
Summary: median and p95 of each error over all matched blocks, plus total misses / duplicates.

Usage
  score_trials.py gt.csv live_predictions.jsonl.gz [--window T0 T1] [--gate-mm 30] [--json out.json]
  score_trials.py --selftest     # synthetic case: +5 mm x, +10° yaw on one block, one block missing
Exit code: 0 always for a completed scoring run (pass/fail judgement is the runbook's), 2 on bad input.
"""
from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import sys
from pathlib import Path

GT_COLUMNS = ['trial_id', 'block_id', 'x_mm', 'y_mm', 'z_mm', 'yaw_deg', 'measured_by', 'uncertainty_mm',
              't_start', 't_end']


def _f(v):
    try:
        return None if v is None or str(v).strip() == '' else float(v)
    except ValueError:
        return None


def _to_ns(v):
    x = _f(v)
    if x is None:
        return None
    return int(x * 1e9) if x < 1e12 else int(x)


def yaw_err_mod180(a_deg: float, b_deg: float) -> float:
    d = abs((a_deg - b_deg) % 180.0)
    return min(d, 180.0 - d)


def pct(vals, q):
    v = sorted(x for x in vals if x is not None)
    if not v:
        return None
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return round(v[lo] + (v[hi] - v[lo]) * (k - lo), 3)


def read_gt(path) -> dict[str, list[dict]]:
    trials: dict[str, list[dict]] = {}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            if not (row.get('trial_id') or '').strip():
                continue
            trials.setdefault(row['trial_id'].strip(), []).append(row)
    return trials


def iter_obs(path):
    op = gzip.open if str(path).endswith('.gz') else open
    with op(path, 'rt', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue


def pick_observation(obs_list, t0, t1):
    best = None
    for o in obs_list:
        t = o.get('publish_stamp_ns') or 0
        if t0 is not None and t < t0:
            continue
        if t1 is not None and t > t1:
            continue
        if o.get('status') != 'ok':
            continue
        best = o
    return best


def score_trial(gt_rows, obs, gate_mm):
    tracks = list((obs or {}).get('tracks') or [])
    pub = (obs or {}).get('publish_stamp_ns')
    cand = []
    for gi, g in enumerate(gt_rows):
        gx, gy = _f(g.get('x_mm')), _f(g.get('y_mm'))
        if gx is None or gy is None:
            continue
        for ti, t in enumerate(tracks):
            p = t.get('pose_table_m') or [None, None, None]
            if p[0] is None:
                continue
            d = math.hypot(p[0] * 1e3 - gx, p[1] * 1e3 - gy)
            if d <= gate_mm:
                cand.append((d, gi, ti))
    cand.sort()
    g_used, t_used, pairs, dup = set(), set(), {}, 0
    for d, gi, ti in cand:
        if ti in t_used:
            continue
        if gi in g_used:
            dup += 1            # a second track sitting on an already matched block
            t_used.add(ti)
            continue
        g_used.add(gi); t_used.add(ti); pairs[gi] = ti
    blocks = []
    for gi, g in enumerate(gt_rows):
        row = {'block_id': g.get('block_id'), 'measured_by': g.get('measured_by'),
               'uncertainty_mm': _f(g.get('uncertainty_mm'))}
        if gi not in pairs:
            row.update(matched=False, miss=True)
            blocks.append(row)
            continue
        t = tracks[pairs[gi]]
        p = t['pose_table_m']
        gx, gy, gz, gyaw = (_f(g.get(k)) for k in ('x_mm', 'y_mm', 'z_mm', 'yaw_deg'))
        tyaw = t.get('yaw_rad')
        row.update(
            matched=True, miss=False, track_id=t.get('track_id'), wp3_block_id=t.get('block_id'), state=t.get('state'),
            pred_mm=[round(p[0] * 1e3, 2), round(p[1] * 1e3, 2), None if p[2] is None else round(p[2] * 1e3, 2)],
            xy_err_mm=round(math.hypot(p[0] * 1e3 - gx, p[1] * 1e3 - gy), 3),
            z_err_mm=None if (gz is None or p[2] is None) else round(abs(p[2] * 1e3 - gz), 3),
            yaw_err_deg=None if (gyaw is None or tyaw is None) else round(yaw_err_mod180(math.degrees(tyaw), gyaw), 3),
            pose_age_ms=None if (pub is None or not t.get('observation_stamp_ns')) else round((pub - t['observation_stamp_ns']) / 1e6, 1),
        )
        blocks.append(row)
    extra = len(tracks) - len(t_used)
    return {'n_gt': len(gt_rows), 'n_tracks': len(tracks), 'misses': sum(b['miss'] for b in blocks),
            'duplicates': dup, 'unmatched_tracks': extra, 'observation_publish_ns': pub,
            'observation_status': (obs or {}).get('status'), 'calibration_epoch': (obs or {}).get('calibration_epoch'),
            'blocks': blocks}


def score(gt_path, pred_path, window=None, gate_mm=30.0):
    trials = read_gt(gt_path)
    obs_list = list(iter_obs(pred_path))
    out = {'gt': str(gt_path), 'predictions': str(pred_path), 'gate_mm': gate_mm, 'trials': {}}
    for tid, rows in trials.items():
        t0 = _to_ns(rows[0].get('t_start')) or (window[0] if window else None)
        t1 = _to_ns(rows[0].get('t_end')) or (window[1] if window else None)
        obs = pick_observation(obs_list, t0, t1)
        out['trials'][tid] = score_trial(rows, obs, gate_mm) if obs else {'error': 'no ok observation in window',
                                                                          'n_gt': len(rows), 'misses': len(rows)}
    allb = [b for t in out['trials'].values() for b in t.get('blocks', []) if b.get('matched')]
    summ = {'trials': len(trials), 'matched_blocks': len(allb),
            'misses': sum(t.get('misses', 0) for t in out['trials'].values()),
            'duplicates': sum(t.get('duplicates', 0) for t in out['trials'].values())}
    for k in ('xy_err_mm', 'z_err_mm', 'yaw_err_deg', 'pose_age_ms'):
        vals = [b.get(k) for b in allb]
        summ[k] = {'median': pct(vals, 50), 'p95': pct(vals, 95), 'n': sum(v is not None for v in vals)}
    out['summary'] = summ
    return out


def print_table(res, fh=sys.stdout):
    print(f"{'trial':<10}{'block':<8}{'xy mm':>8}{'z mm':>8}{'yaw°':>8}{'age ms':>9}  state / note", file=fh)
    for tid, t in res['trials'].items():
        if 'error' in t:
            print(f'{tid:<10}{"-":<8}{"":>33}  {t["error"]}', file=fh)
            continue
        for b in t['blocks']:
            if b['miss']:
                print(f'{tid:<10}{b["block_id"]:<8}{"":>33}  MISS', file=fh)
            else:
                fmt = lambda v: '' if v is None else f'{v:.1f}'  # noqa: E731
                print(f'{tid:<10}{b["block_id"]:<8}{fmt(b["xy_err_mm"]):>8}{fmt(b["z_err_mm"]):>8}'
                      f'{fmt(b["yaw_err_deg"]):>8}{fmt(b["pose_age_ms"]):>9}  {b["state"]}', file=fh)
        if t['duplicates'] or t['unmatched_tracks']:
            print(f'{tid:<10}{"":<8}{"":>33}  duplicates={t["duplicates"]} unmatched_tracks={t["unmatched_tracks"]}', file=fh)
    s = res['summary']
    print(f"SUMMARY trials={s['trials']} matched={s['matched_blocks']} misses={s['misses']} duplicates={s['duplicates']}", file=fh)
    for k in ('xy_err_mm', 'z_err_mm', 'yaw_err_deg', 'pose_age_ms'):
        print(f"  {k:<12} median={s[k]['median']}  p95={s[k]['p95']}  n={s[k]['n']}", file=fh)


def selftest(tmp: Path) -> int:
    """Synthetic: 3 measured blocks; B1 predicted +5 mm x and +10° yaw, B2 exact, B3 missing."""
    tmp.mkdir(parents=True, exist_ok=True)
    gt = tmp / 'gt_synth.csv'
    with open(gt, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(GT_COLUMNS)
        w.writerow(['T1', 'B1', 400.0, 0.0, 7.5, 30.0, 'synthetic', 0.5, '', ''])
        w.writerow(['T1', 'B2', 500.0, 100.0, 7.5, 0.0, 'synthetic', 0.5, '', ''])
        w.writerow(['T1', 'B3', 450.0, -150.0, 7.5, 90.0, 'synthetic', 0.5, '', ''])
    obs = {'status': 'ok', 'publish_stamp_ns': 2_000_000_000, 'calibration_epoch': 'synthetic', 'tracks': [
        {'track_id': 1, 'block_id': 'B01', 'state': 'MEASURED', 'pose_table_m': [0.405, 0.0, 0.0075],
         'yaw_rad': math.radians(40.0), 'observation_stamp_ns': 1_900_000_000},
        {'track_id': 2, 'block_id': 'B02', 'state': 'MEASURED', 'pose_table_m': [0.5, 0.1, 0.0075],
         'yaw_rad': math.radians(180.0), 'observation_stamp_ns': 1_950_000_000}]}
    pred = tmp / 'pred_synth.jsonl'
    pred.write_text(json.dumps(obs) + '\n')
    res = score(gt, pred)
    print_table(res)
    b = {x['block_id']: x for x in res['trials']['T1']['blocks']}
    ok = (b['B1']['xy_err_mm'] == 5.0 and b['B1']['yaw_err_deg'] == 10.0 and b['B1']['z_err_mm'] == 0.0
          and b['B2']['xy_err_mm'] == 0.0 and b['B2']['yaw_err_deg'] == 0.0
          and b['B3']['miss'] and res['summary']['misses'] == 1 and res['summary']['duplicates'] == 0
          and b['B1']['pose_age_ms'] == 100.0)
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('gt', nargs='?')
    ap.add_argument('predictions', nargs='?')
    ap.add_argument('--window', nargs=2, type=float, metavar=('T0', 'T1'), help='unix s or ns; per-row t_start/t_end win')
    ap.add_argument('--gate-mm', type=float, default=30.0)
    ap.add_argument('--json', default='')
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--tmp', default='/tmp/score_trials_selftest')
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest(Path(a.tmp))
    if not (a.gt and a.predictions):
        ap.error('gt and predictions are required (or --selftest)')
    win = (_to_ns(a.window[0]), _to_ns(a.window[1])) if a.window else None
    res = score(a.gt, a.predictions, win, a.gate_mm)
    print_table(res)
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1), encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())

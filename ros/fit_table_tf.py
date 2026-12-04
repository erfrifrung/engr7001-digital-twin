#!/usr/bin/env python3
"""Measure where WP3's table frame (`jenga_table`, origin at the 8x6 checkerboard centre) sits in the twin's `world` frame.

WP3 publishes blocks in `jenga_table`. MoveIt works in `world` (robot base at the origin). This fits the
fixed transform between them from points you know in both frames, then wp3_table_tf.py publishes it on TF.

1. Leave the 8x6 inner-corner checkerboard exactly where WP3 calibrated it with register_board.py.
   Check the saved overlay PNGs (`wrist_board.png`, `tripod_board.png`, `third_board.png`) which label
   the four outer inner-corners: 0 (top-left), 7 (top-right), 40 (bottom-left), and 47 (bottom-right).
2. Real arm, slowest speed, supervisor present: python3 teach_keyboard.py, jog the fingertip onto each
   labelled inner corner until it just touches the paper, press `v`, note the printed x y z.
3. Write them in a CSV, either by corner index (4 numbers per line: corner_idx, world_x, world_y, world_z)
   or full 6-column coordinates (table_x, table_y, table_z, world_x, world_y, world_z in metres):
        # corner_idx, world_x, world_y, world_z   (uses --pitch-mm, default 20.0 mm for 8x6 grid)
        0,   0.2412, -0.0421, -0.0049
        7,   0.3810, -0.0418, -0.0051
        40,  0.2415, -0.1420, -0.0048
        47,  0.3812, -0.1419, -0.0050
4. python3 fit_table_tf.py points.csv --pitch-mm 20  # planar fit (yaw + offset), writes wp3_table_tf.yaml
   python3 fit_table_tf.py points.csv --full-3d      # full rotation, needs 3+ non-collinear points

Accept the result if RMS < 3 mm and no point is off by more than 5 mm; otherwise re-touch the worst point.
"""
import argparse
import datetime
import sys

import numpy as np

from wp3_link import board_corner_table_xyz, fit_table_transform

OUT = 'wp3_table_tf.yaml'


def read_points(path, pitch_m=0.020):
    table_rows, world_rows = [], []
    with open(path) as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            vals = [float(v) for v in line.replace(',', ' ').split()]
            if len(vals) == 4:
                tx, ty, tz = board_corner_table_xyz(int(round(vals[0])), pitch_m=pitch_m)
                table_rows.append([tx, ty, tz])
                world_rows.append(vals[1:4])
            elif len(vals) == 6:
                table_rows.append(vals[:3])
                world_rows.append(vals[3:])
            else:
                sys.exit(f'bad line (need 4 numbers [corner_idx, wx, wy, wz] or 6 numbers [tx, ty, tz, wx, wy, wz]): {line}')
    return np.array(table_rows, dtype=float), np.array(world_rows, dtype=float)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv')
    ap.add_argument('--pitch-mm', type=float, default=20.0, help='checkerboard square pitch in mm (default: 20.0)')
    ap.add_argument('--full-3d', action='store_true', help='fit a full 3-D rotation instead of yaw only')
    ap.add_argument('--parent', default='world')
    ap.add_argument('--child', default='jenga_table')
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--accept-yaw-flip', action='store_true',
                    help='activate even if the fit is turned more than 90 deg from the active calibration (only after '
                         'checking the corner labels on the overlay PNG: a reversed corner order fits just as well)')
    ap.add_argument('--cross-check-only', action='store_true',
                    help='v6: compare against the active self-calibration instead of activating the touch-off result')
    args = ap.parse_args()

    table, world = read_points(args.csv, pitch_m=args.pitch_mm * 0.001)
    fit = fit_table_transform(table, world, planar=not args.full_3d)
    t, q = fit['t'], fit['quat']
    print(f'{len(table)} points, {"3-D" if args.full_3d else "planar"} fit')
    for i, r in enumerate(fit['residuals_m']):
        flag = '  <-- re-touch this one' if r > 0.005 else ''
        print(f'  point {i + 1}: residual {r * 1000:5.1f} mm{flag}')
    print(f'RMS {fit["rms_m"] * 1000:.1f} mm, max {fit["max_m"] * 1000:.1f} mm')
    print(f'{args.child} in {args.parent}: xyz = ({t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}) m, yaw = {fit["yaw_deg"]:.2f} deg')
    ok = fit['rms_m'] < 0.003 and fit['max_m'] < 0.005
    print('ACCEPT' if ok else 'CHECK: RMS >= 3 mm or a point > 5 mm off. Re-touch and refit before trusting it.')

    # v6: touch-off goes through the same candidate -> validated/epoch -> rollback store as self-calibration.
    import os
    import calib_store
    cand = {
        'parent': args.parent, 'child': args.child, 'method': 'touch_off',
        'translation': [round(float(v), 6) for v in t], 'rotation_xyzw': [round(float(v), 8) for v in q],
        'yaw_deg': round(float(fit['yaw_deg']), 4),
        'quality': {'points': len(table), 'fit_rms_mm': round(fit['rms_m'] * 1000, 3),
                    'fit_max_mm': round(fit['max_m'] * 1000, 3), 'fit': '3-D' if args.full_3d else 'planar'},
    }
    base = os.path.dirname(os.path.abspath(args.out))
    p = calib_store.write_candidate(cand, base)
    print(f'wrote candidate {p}')
    if args.cross_check_only:
        act = calib_store.load(calib_store.Path(base) / calib_store.ACTIVE)
        if act:
            import math
            dt = math.dist(act['translation'], cand['translation']) * 1000
            dyaw = (cand['yaw_deg'] - float(act.get('yaw_deg', 0.0)) + 180) % 360 - 180
            print(f'cross-check vs active epoch {act.get("calibration_epoch")}: {dt:.1f} mm, {dyaw:+.2f} deg')
        return
    # The 8x6 board is 180-deg symmetric: touching corner 47 where the overlay says 0 (and so on) gives the SAME
    # residuals and a table frame turned 180 deg (audit E1). RMS cannot catch it; the previous calibration can.
    act = calib_store.load(calib_store.Path(base) / calib_store.ACTIVE)
    if act and 'yaw_deg' in act:
        dyaw = (cand['yaw_deg'] - float(act['yaw_deg']) + 180) % 360 - 180
        if abs(dyaw) > 90.0 and not args.accept_yaw_flip:
            print(f'NOT ACTIVATED: yaw {cand["yaw_deg"]:.1f} deg is {dyaw:+.1f} deg from the active epoch '
                  f'{act.get("calibration_epoch")} ({float(act["yaw_deg"]):.1f} deg). Most likely the corner labels are '
                  f'reversed (0<->47, 7<->40). Check the overlay PNG; re-run with --accept-yaw-flip only if the table '
                  f'really was turned.')
            sys.exit(1)
    okA, msg, ep = calib_store.activate(base)
    print(('ACTIVATED: ' if okA else 'NOT ACTIVATED: ') + msg)
    if okA:
        import shutil
        active_path = os.path.join(base, calib_store.ACTIVE)
        out_abs = os.path.abspath(args.out)
        if os.path.exists(active_path) and os.path.abspath(active_path) != out_abs:
            shutil.copy2(active_path, out_abs)
            print(f'wrote {out_abs} (epoch {ep})')


if __name__ == '__main__':
    main()

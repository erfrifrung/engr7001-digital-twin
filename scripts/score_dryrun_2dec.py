#!/usr/bin/env python3
"""Dry run of score_trials.py on a slice of a 2 Dec recording (read in place, nothing copied).

No physical ground truth exists for 2 Dec, so the pseudo ground truth is WP3's own track poses at the
start of the slice (measured_by=wp3_self_t0) and the scored window is SLICE_S later: this exercises the
real schema end to end and measures short-term pose stability, not accuracy.
Usage: score_dryrun_2dec.py <live_predictions.jsonl.gz> <out_dir> [offset_s] [slice_s]
"""
import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import score_trials as st  # noqa: E402


def main():
    pred, out = Path(sys.argv[1]), Path(sys.argv[2])
    off_s = float(sys.argv[3]) if len(sys.argv) > 3 else 60.0
    slice_s = float(sys.argv[4]) if len(sys.argv) > 4 else 10.0
    out.mkdir(parents=True, exist_ok=True)
    obs = [o for o in st.iter_obs(pred) if o.get('status') == 'ok' and o.get('tracks')]
    t_first = obs[0]['publish_stamp_ns']
    ref = next(o for o in obs if o['publish_stamp_ns'] >= t_first + off_s * 1e9)
    t0 = ref['publish_stamp_ns'] + int(slice_s * 1e9)
    gt = out / 'gt_pseudo_2dec.csv'
    with open(gt, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(st.GT_COLUMNS)
        for t in ref['tracks']:
            p = t['pose_table_m']
            w.writerow(['S1', t['block_id'], round(p[0] * 1e3, 2), round(p[1] * 1e3, 2),
                        '' if p[2] is None else round(p[2] * 1e3, 2), round(math.degrees(t.get('yaw_rad') or 0.0), 2),
                        'wp3_self_t0', '', t0, t0 + int(2e9)])
    res = st.score(gt, pred, None, 30.0)
    with open(out / 'score_2dec_slice.txt', 'w') as fh:
        print(f'pred={pred} ref_publish_ns={ref["publish_stamp_ns"]} scored_window=[+{slice_s}s, +{slice_s + 2}s]', file=fh)
        st.print_table(res, fh)
    st.print_table(res)


if __name__ == '__main__':
    main()

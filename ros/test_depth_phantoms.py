#!/usr/bin/env python3
"""v9.2 phantom-object tests for depth_objects.py (offline, no ROS graph needed).

  python3 test_depth_phantoms.py            # or: python3 -m pytest -q test_depth_phantoms.py

1. Synthetic: three ray-traced cameras that DISAGREE like the lab cameras on 4 Dec (+5 mm / +5 mm / 0 mm height,
   0.8-1.6 deg tilt) see a raised board with two blocks and a hand. The old merge (4 mm threshold, no levelling)
   makes phantoms; the v9.2 pipeline must level the cameras, find the board as the support surface and report
   the 3 real things with stable ids.
2. Real captures (capture_depth.py files, ~/depth_capture_*.npz or $DEPTH_CAPTURES): no id churn after confirmation,
   far fewer objects than the 17-32 seen on 4 Dec, and on a capture with the touch-off frame (4 Dec onwards) the
   board is found and exactly the 3 wooden cubes stand on it. Skipped when no capture is on this machine.
"""
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import depth_objects as do                                   # noqa: E402
import sim_depth_scene as sim                                 # noqa: E402


def Rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])


def biased_clouds(seed, bias):
    """{camera: world points} from sim_depth_scene with a per-camera height offset + tilt (the 4 Dec disagreement)."""
    sim.rng = np.random.default_rng(seed)
    out = {}
    for name, (off, tx, ty) in bias.items():
        eye, tgt, up = sim.CAMS[name]
        dep, R, t = sim.render(eye, tgt, up)
        P = do.depth_to_points(dep, sim.K) @ R.T + t
        P[:, 2] += off + math.tan(math.radians(tx)) * (P[:, 0] - 0.4) + math.tan(math.radians(ty)) * P[:, 1]
        out[name] = P.astype(np.float32)
    return out


BIAS = {'tripod': (0.005, 0.8, 0.0), 'third': (0.005, 0.0, -0.9), 'wrist': (0.0, 1.6, 0.0)}
BOARD = sim.TRUTH[0]                                          # ('board', centre, yaw deg, size): top at 12 mm
TABLE_POSE = np.eye(4)
TABLE_POSE[:3, :3] = Rz(math.radians(BOARD[2]))
TABLE_POSE[:3, 3] = (BOARD[1][0], BOARD[1][1], BOARD[1][2] + BOARD[3][2] / 2)     # touch-off = board top
REGION = (0.05, 0.85, -0.40, 0.40)


def test_synthetic_disagreeing_cameras():
    # the old way: merged cloud, 4 mm threshold, no levelling -> phantoms
    P = np.concatenate(list(biased_clouds(1, BIAS).values()))
    z0 = do.table_height(P[:, 2], 0.0)
    old = do.find_objects(do.height_map(P, REGION) - z0, REGION, min_h=0.004, min_cells=8)

    pl = do.DepthPipeline(REGION, z_floor=0.0, log=lambda *_: None, level_half=(0.12, 0.08))
    pl_hist = []
    for k in range(8):
        res = pl.update(biased_clouds(10 + k, BIAS), k * 0.25, table_pose=TABLE_POSE)
        pl_hist.append(dict(res[0]) if res else {})
    final = pl_hist[-1]
    print(f'old merge: {len(old)} boxes; v9.2: {len(final)} objects {sorted(final)}; status {pl.status}')
    for name, (off, tx, ty) in BIAS.items():
        c = pl.corr[name]
        assert c['ok'], (name, c)
    # board found as the support surface, about the right size
    bf = pl.board_fixture()
    assert bf is not None, 'board not found'
    dims = sorted([bf[2], bf[3]])
    assert abs(dims[0] - 0.20) < 0.03 and abs(dims[1] - 0.30) < 0.03, dims
    assert abs(bf[0] - BOARD[1][0]) < 0.02 and abs(bf[1] - BOARD[1][1]) < 0.02, bf
    # the real things: 2 blocks on the board + the hand (may come as 1-2 parts)
    assert 3 <= len(final) <= 4, final
    blocks = [o for o in final.values() if math.hypot(o['cx'] - 0.47, o['cy']) < 0.12]
    assert len(blocks) == 2, blocks
    for o in blocks:
        assert abs(o['z0'] - 0.012) < 0.004 and 0.010 < o['top'] < 0.022, o     # 15 mm block standing on the board
    # stable ids: once confirmed, the same names every update
    assert pl_hist[3].keys() <= pl_hist[-1].keys() and len(pl_hist[-1]) == len(pl_hist[4]), \
        [sorted(h) for h in pl_hist]
    assert len(old) > len(final), 'the synthetic scene should reproduce phantoms with the old settings'


def test_levelling_caps_refuse_a_bad_camera():
    bad = dict(BIAS, third=(0.025, 0.0, 0.0))                  # 25 mm off: beyond the 15 mm cap
    pl = do.DepthPipeline(REGION, z_floor=0.0, log=lambda *_: None, level_half=(0.12, 0.08))
    pl.update(biased_clouds(3, bad), 0.0, table_pose=TABLE_POSE)
    assert pl.corr['third']['refused'] and 'REFUSED' in pl.status['third'], pl.status
    assert pl.corr['tripod']['ok'] and pl.corr['wrist']['ok']
    for k in range(1, 7):                                      # the flagged camera is used raw: still no phantoms
        res = pl.update(biased_clouds(3 + k, bad), k * 0.25, table_pose=TABLE_POSE)
    assert res is not None and 3 <= len(res[0]) <= 4, sorted(res[0]) if res else res


def test_touch_off_surface_missing_falls_back_to_consensus():
    T = TABLE_POSE.copy()
    T[2, 3] += 0.040                                           # touch-off says 40 mm higher than anything seen
    logs = []
    pl = do.DepthPipeline(REGION, z_floor=0.0, log=logs.append, level_half=(0.12, 0.08))
    for k in range(5):
        res = pl.update(biased_clouds(20 + k, BIAS), k * 0.25, table_pose=T)
    assert any('NO camera sees the touched-off surface' in m for m in logs), logs
    assert res is not None and len(res[0]) >= 2, res       # still sees things (not blind)


def test_tracker_hysteresis():
    tr = do.Tracker()
    det = dict(kind='single', cx=0.4, cy=0.0, lx=0.045, ly=0.045, yaw=0.0, bottom=0.0, top=0.038, cells=80)
    blip = dict(det, cx=0.6, cells=20)
    seen = []
    for k in range(4):
        shown, _ = tr.update([det] + ([blip] if k == 1 else []), k * 0.25)
        seen.append(sorted(shown))
    assert seen == [[], [], ['obj_1'], ['obj_1']], seen      # 3 hits to appear, a one-off blip never does
    for k in range(4, 6):                                     # two misses: still there
        shown, gone = tr.update([], k * 0.25)
        assert 'obj_1' in shown and not gone
    shown, gone = tr.update([], 6 * 0.25)                      # third miss: removed
    assert not shown and gone == ['obj_1']


def test_boxes_hold_still_within_noise_and_follow_real_moves():
    rng = np.random.default_rng(5)
    tr = do.Tracker()
    base = dict(kind='single', cx=0.40, cy=0.05, lx=0.045, ly=0.045, yaw=0.3, bottom=0.0, top=0.038, z0=0.017, cells=80)
    pubs = []
    for k in range(40):                                      # depth noise: +-3 mm centre, +-4 mm size, +-4 deg yaw
        d = dict(base, cx=base['cx'] + rng.normal(0, 0.0015), cy=base['cy'] + rng.normal(0, 0.0015),
                 lx=base['lx'] + rng.normal(0, 0.002), ly=base['ly'] + rng.normal(0, 0.002),
                 yaw=base['yaw'] + rng.normal(0, math.radians(2)) + (math.pi / 2 if k % 7 == 0 else 0.0),
                 top=base['top'] + rng.normal(0, 0.0015))
        shown, _ = tr.update([d], k * 0.25)
        if 'obj_1' in shown:
            pubs.append((shown['obj_1']['ver'], shown['obj_1']['cx'], shown['obj_1']['cy']))
    vers = {v for v, *_ in pubs}
    assert len(vers) <= 2, f'published box changed {len(vers)} times while the object stood still'
    for k in range(40, 52):                                  # a real 25 mm move: the box follows
        shown, _ = tr.update([dict(base, cx=base['cx'] + 0.025)], k * 0.25)
    assert abs(shown['obj_1']['cx'] - (base['cx'] + 0.025)) < 0.009, shown['obj_1']['cx']


def test_object_permanence_when_the_arm_hides_it():
    """v9.4: hide block A from every camera (as the robot mask does when the gripper is over it): it stays, at the
    same place. Then really take it away (cameras see the board there): it goes after DROP_MISSES updates."""
    pl = do.DepthPipeline(REGION, z_floor=0.0, log=lambda *_: None, level_half=(0.12, 0.08))
    for k in range(6):
        res = pl.update(biased_clouds(40 + k, BIAS), k * 0.25, table_pose=TABLE_POSE)
    blk = [k for k, o in res[0].items() if math.hypot(o['cx'] - 0.42, o['cy'] - 0.04) < 0.03]
    assert len(blk) == 1, res[0]
    bid = blk[0]
    before = (res[0][bid]['cx'], res[0][bid]['cy'])
    hide = np.array([0.42, 0.04, 0.03])
    for k in range(6, 18):                                     # 3 s with the arm over it
        cl = {n: P[np.linalg.norm(P - hide, axis=1) > 0.085] for n, P in biased_clouds(40 + k, BIAS).items()}
        res = pl.update(cl, k * 0.25, table_pose=TABLE_POSE)
        assert bid in res[0], f'update {k}: hidden block dropped'
        assert math.hypot(res[0][bid]['cx'] - before[0], res[0][bid]['cy'] - before[1]) < 0.005
    saved = sim.boxes
    sim.boxes = [b for b in saved if b[0] != 'block A']          # really gone: the board is visible there
    try:
        gone_at = None
        for k in range(18, 30):
            res = pl.update(biased_clouds(40 + k, BIAS), k * 0.25, table_pose=TABLE_POSE)
            if bid not in res[0]:
                gone_at = k - 18 + 1
                break
    finally:
        sim.boxes = saved
    assert gone_at is not None and gone_at <= do.DROP_MISSES + 1, gone_at


def captures():
    pat = os.environ.get('DEPTH_CAPTURES', os.path.expanduser('~/depth_capture_*.npz'))
    out = []
    for f in sorted(glob.glob(pat)):
        try:
            np.load(f)['streams']
            out.append(f)
        except Exception:                                      # noqa: BLE001  (a cut-off capture file)
            continue
    return out


def test_real_captures_are_stable():
    files = captures()
    if not files:
        print('no depth captures on this machine: real-data replay skipped')
        return
    for f in files:
        pl, hist = do.replay_capture(f, updates=12)
        objs = {k: o for k, o in pl.tracker.objs.items() if k.startswith('obj_')}
        print(f'{os.path.basename(f)}: {len(objs)} objects, ids per update {[len(h) for h in hist]}, '
              f'board {pl.board_fixture() is not None}, {pl.status}')
        assert len(objs) <= 12, f'{f}: {len(objs)} objects (phantoms?)'
        # no churn: once 6 updates in, objects are only ever added (a late confirm), never swapped
        for a, b in zip(hist[6:], hist[7:]):
            assert a <= b, f'{f}: ids changed {sorted(a)} -> {sorted(b)}'
        churn = {k: o.get('ver', 0) for k, o in objs.items()}
        assert np.median(list(churn.values()) or [0]) <= 2 and max(churn.values() or [0]) <= 5, \
            f'{f}: boxes re-published too often {churn}'
        frames, _, T = do.load_capture(f)
        if T is not None:
            bf = pl.board_fixture()
            assert bf is not None, f'{f}: board not found'
            on_board = [o for o in objs.values()
                        if do.rect_mask_points(np.array([[o['cx'], o['cy'], 0.0]]), bf[:5])[0]]
            assert len(on_board) == 3, f'{f}: {len(on_board)} objects on the board (expected the 3 cubes)'
            for o in on_board:
                assert 0.030 < o['top'] < 0.048, o             # 38 mm cubes above the board top



def test_slid_cube_stays_one_box_with_its_id():
    """v9.5: a cube slid 35 mm every 1.5 s (further than the match gate) next to a cube that stays put."""
    saved = (sim.boxes, sim.spheres, sim.rng)
    try:
        pl = do.DepthPipeline((0.15, 0.75, -0.30, 0.30), z_floor=0.0, board_mode='off', log=lambda *_: None)
        t, counts, ids = 0.0, [], set()
        for s in range(5):
            cubes = [(0.33 + 0.035 * s, -0.06), (0.45, 0.12)]
            for k in range(6):
                sim.rng = np.random.default_rng(100 * s + k)
                sim.boxes = [(f'c{i}', np.array([x, y, 0.019]), sim.Rz(0.0), np.array([0.045, 0.045, 0.038]))
                             for i, (x, y) in enumerate(cubes)]
                sim.spheres = []
                cl = {}
                for name in ('tripod', 'third', 'wrist'):
                    eye, tgt, up = sim.CAMS[name]
                    dep, R, tt = sim.render(eye, tgt, up)
                    cl[name] = (do.depth_to_points(dep, sim.K) @ R.T + tt).astype(np.float32)
                shown, _ = pl.update(cl, t, arm_still=True)
                t += 0.25
                counts.append(len(shown))
                ids |= set(shown)
        assert max(counts[3:]) == 2, counts
        assert len(ids) == 2, ids
        slid = min(shown.values(), key=lambda o: o['cy'])
        assert abs(slid['cx'] - (0.33 + 0.035 * 4)) < 0.01, slid['cx']
    finally:
        sim.boxes, sim.spheres, sim.rng = saved


def test_reacquire_never_pulls_a_hidden_object():
    """v9.5: re-acquire only when the old spot is visible (empty or trailing-edge overlap 'unclear'), never 'occluded'."""
    det = dict(kind='single', cx=0.40, cy=0.0, lx=0.045, ly=0.045, yaw=0.0, bottom=0.0, top=0.038, cells=80)
    for ev, same in (('occluded', False), ('unclear', True), ('empty', True)):
        tr = do.Tracker()
        for i in range(4):
            shown, _ = tr.update([det], i * 0.25, evidence=lambda o: 'unclear')
        (oid,) = shown
        moved = dict(det, cx=0.44)
        shown, _ = tr.update([moved], 1.0, evidence=lambda o, ev=ev: ev)
        assert (abs(tr.objs[oid]['cx'] - 0.44) < 1e-6) == same, (ev, tr.objs[oid]['cx'])
        if not same:
            assert abs(shown[oid]['cx'] - 0.40) < 1e-6


def test_occluded_neighbour_does_not_block_visible_reacquire():
    """Claude Opus review: a closer occluded cube must not block re-acquiring a slightly further visible-empty cube."""
    c_occ = dict(kind='single', cx=0.40, cy=0.00, lx=0.045, ly=0.045, yaw=0.0, bottom=0.0, top=0.038, cells=80)
    c_vis = dict(kind='single', cx=0.40, cy=0.08, lx=0.045, ly=0.045, yaw=0.0, bottom=0.0, top=0.038, cells=80)
    tr = do.Tracker()
    for i in range(4):
        shown, _ = tr.update([c_occ, c_vis], i * 0.25, evidence=lambda o: 'unclear')
    occ_id = min(shown, key=lambda k: shown[k]['cy'])
    vis_id = max(shown, key=lambda k: shown[k]['cy'])
    # New detection at (0.43, 0.035): 46 mm from c_occ (closer!), 54 mm from c_vis (within 67.5 mm slide gate)
    moved = dict(c_vis, cx=0.43, cy=0.035)
    ev_map = {occ_id: 'occluded', vis_id: 'empty'}
    shown, _ = tr.update([moved], 1.0, evidence=lambda o: ev_map[occ_id if o['cy'] < 0.04 else vis_id])
    assert abs(tr.objs[occ_id]['cx'] - 0.40) < 1e-6, 'occluded track was pulled!'
    assert abs(tr.objs[vis_id]['cx'] - 0.43) < 1e-6 and abs(tr.objs[vis_id]['cy'] - 0.035) < 1e-6, 'visible slid cube blocked by occluded neighbour!'


def test_hybrid_retires_twin_box_under_a_wp3_block():
    """v9.5 hybrid: a confirmed twin obj_ box under a corroborated wp3_* block retires cleanly within DROP_MISSES."""
    saved = (sim.boxes, sim.spheres, sim.rng)
    try:
        pl = do.DepthPipeline((0.15, 0.75, -0.30, 0.30), z_floor=0.0, board_mode='off', log=lambda *_: None)
        cubes = [(0.40, -0.06), (0.45, 0.12)]
        sim.boxes = [(f'c{i}', np.array([x, y, 0.019]), sim.Rz(0.0), np.array([0.045, 0.045, 0.038]))
                     for i, (x, y) in enumerate(cubes)]
        sim.spheres = []
        def clouds(seed):
            sim.rng = np.random.default_rng(seed)
            out = {}
            for name in ('tripod', 'third', 'wrist'):
                eye, tgt, up = sim.CAMS[name]
                dep, R, tt = sim.render(eye, tgt, up)
                out[name] = (do.depth_to_points(dep, sim.K) @ R.T + tt).astype(np.float32)
            return out
        t = 0.0
        for k in range(5):
            shown, _ = pl.update(clouds(k), t, arm_still=True)
            t += 0.25
        assert len(shown) == 2, shown
        wp3 = [(0.402, -0.058, 0.045, 0.045, 0.0)]
        for k in range(do.DROP_MISSES + 1):
            shown, _ = pl.update(clouds(50 + k), t, arm_still=True, wp3_boxes=wp3)
            t += 0.25
        assert len(shown) == 1, shown
        (o,) = shown.values()
        assert abs(o['cy'] - 0.12) < 0.01, o
    finally:
        sim.boxes, sim.spheres, sim.rng = saved


if __name__ == '__main__':
    ok = True
    for fn in (test_synthetic_disagreeing_cameras, test_levelling_caps_refuse_a_bad_camera,
               test_touch_off_surface_missing_falls_back_to_consensus, test_tracker_hysteresis,
               test_boxes_hold_still_within_noise_and_follow_real_moves, test_object_permanence_when_the_arm_hides_it,
               test_real_captures_are_stable, test_slid_cube_stays_one_box_with_its_id,
               test_reacquire_never_pulls_a_hidden_object,
               test_occluded_neighbour_does_not_block_visible_reacquire,
               test_hybrid_retires_twin_box_under_a_wp3_block):
        try:
            fn()
            print(f'PASS {fn.__name__}')
        except AssertionError as e:
            ok = False
            print(f'FAIL {fn.__name__}: {e}')
    print('all depth phantom checks passed' if ok else 'SOME CHECKS FAILED')
    sys.exit(0 if ok else 1)

#!/usr/bin/env python3
"""Offline tests (no ROS) for gui/semantic_overlay.py: YOLOE mask outlines + calibration-board reminder.

Run:  python3 -m pytest -q gui/test_semantic_overlay.py     (or just: python3 gui/test_semantic_overlay.py)
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from semantic_overlay import (  # noqa: E402
    BOARD_MESSAGE,
    BoardGuard,
    SemanticMaskCache,
    board_evidence,
    camera_matches_role,
    clean_mask_rows,
)

SQUARE16 = [[100 + 10 * i, 60] for i in range(5)] + [[140, 60 + 15 * i] for i in range(1, 5)] + \
           [[140 - 10 * i, 120] for i in range(1, 5)] + [[100, 120 - 20 * i] for i in range(1, 4)]


def payload(masks=(), dets=()):
    return {'schema': 'wp3_gpu_detections_v1', 'detections': list(dets), 'semantic_masks': list(masks)}


def mask(role='tripod', cls='tool', conf=0.8, wh=(1280, 720), pts=None):
    return {'camera_role': role, 'class_name': cls, 'confidence': conf, 'image_wh': list(wh),
            'contour': pts if pts is not None else SQUARE16}


def test_contour_fixture_is_16_points():
    assert len(SQUARE16) == 16


def test_camera_role_matching():
    assert camera_matches_role('tripod', 'tripod')
    assert camera_matches_role('tripod2', 'tripod')
    assert camera_matches_role('third', 'third')
    assert not camera_matches_role('wrist', 'tripod')
    assert not camera_matches_role('', 'tripod')
    assert not camera_matches_role('tripod_third_mix', 'third')


def test_clean_rows_drops_malformed_input():
    rows = clean_mask_rows(payload([
        mask(),
        {'camera_role': 'tripod', 'contour': [[1, 2]], 'image_wh': [10, 10]},          # too few points
        {'camera_role': 'tripod', 'contour': SQUARE16, 'image_wh': [0, 10]},            # bad size
        {'camera_role': 'tripod', 'contour': SQUARE16},                                 # no size
        'junk',
        mask(pts=[[1, 2], [3, 'x'], [float('nan'), 4], [5, 6]]),                         # non-numbers -> 0
    ]))
    assert len(rows) == 2
    assert clean_mask_rows(None) == [] and clean_mask_rows({'semantic_masks': 'nope'}) == []
    assert clean_mask_rows({}) == []                                                      # older WP3 without outlines


def test_cache_rescales_to_gui_camera_and_filters_role():
    c = SemanticMaskCache(max_age_s=1.5)
    c.update(payload([mask('tripod', 'checkerboard', 0.9, (1280, 720)), mask('third', 'tool')]), now=10.0)
    out = c.for_camera('tripod', 640, 360, now=10.5)
    assert len(out) == 1 and out[0]['cls'] == 'checkerboard' and out[0]['conf'] == 0.9
    assert out[0]['pts'][0] == [50.0, 30.0]                     # (100, 60) at half resolution
    assert len(out[0]['pts']) == 16
    assert c.for_camera('wrist', 640, 360, now=10.5) == []
    assert c.for_camera('tripod', 640, 360, now=12.0) == []     # stale outlines are not drawn
    json.dumps(out)


def test_board_evidence_from_geometry_semantics_and_masks():
    assert board_evidence(payload()) is None
    geo = board_evidence(payload(dets=[{'class_name': 'checkerboard', 'confidence': 0.60,
                                        'method': 'geometry_footprint_v1', 'camera_role': 'multi_view'}]))
    assert geo and geo['source'] == 'geometry_footprint_v1'
    fused = board_evidence(payload(dets=[{'class_name': 'unknown_obstacle', 'confidence': 0.7,
                                          'semantic_class': 'checkerboard', 'semantic_conf': 0.85}]))
    assert fused and fused['source'] == 'yoloe_fused' and fused['confidence'] == 0.85
    m = board_evidence(payload([mask('third', 'checkerboard', 0.95)]))
    assert m and m['source'] == 'yoloe_mask' and m['camera_role'] == 'third'
    assert board_evidence(payload([mask('third', 'checkerboard', 0.40)])) is None   # weak: ignored
    assert board_evidence(payload([mask('third', 'tool', 0.99)])) is None


def feed(g, t0, t1, p, step=0.2):
    t = t0
    while t <= t1 + 1e-9:
        g.update(p, t)
        t += step
    return t1


def test_board_guard_debounces_and_clears():
    g = BoardGuard(confirm_s=1.0, clear_s=3.0)
    board = payload([mask('tripod', 'checkerboard', 0.9)])
    g.update(board, 0.0)
    assert not g.present(0.0)                                   # one frame is not enough
    feed(g, 0.2, 1.2, board)
    assert g.present(1.2)
    # brief misses do not clear it
    g.update(payload(), 2.0)
    assert g.present(2.0)
    # gone for longer than clear_s: cleared, and a new sighting has to be confirmed again
    feed(g, 4.4, 5.0, payload())
    assert not g.present(5.0)
    g.update(board, 5.2)
    assert not g.present(5.2)


def test_board_guard_ages_out_when_perception_goes_quiet():
    g = BoardGuard(confirm_s=1.0, clear_s=3.0)
    feed(g, 0.0, 2.0, payload([mask('tripod', 'checkerboard', 0.9)]))
    assert g.present(2.0)
    assert not g.present(5.5)                                   # no messages at all for 3.5 s


def test_board_guard_levels():
    g = BoardGuard(confirm_s=1.0)
    off = g.status(0.0, real=True, armed=True, calibrating=False)
    assert off['level'] == 'off' and off['board_on_table'] is False and off['message'] == ''
    feed(g, 0.0, 1.4, payload([mask('tripod', 'checkerboard', 0.9)]))
    real = g.status(1.4, real=True, armed=True, calibrating=False)
    assert real['level'] == 'warn' and real['message'] == BOARD_MESSAGE and real['armed'] is True
    assert real['source'] == 'yoloe_mask' and real['confidence'] == 0.9 and real['seen_for_s'] >= 1.0
    assert g.status(1.4, real=False, armed=True, calibrating=False)['level'] == 'info'
    cal = g.status(1.4, real=True, armed=True, calibrating=True)
    assert cal['level'] == 'off' and cal['board_on_table'] is True      # expected while calibrating
    json.dumps(real)


if __name__ == '__main__':
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_') and callable(v)]
    for fn in fns:
        fn()
        print('PASS', fn.__name__)
    print(f'{len(fns)} semantic overlay tests passed')

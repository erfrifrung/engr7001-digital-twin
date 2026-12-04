"""A cancelled wizard must not become the reference: current_camera_cal() skips diagnostic-less fits."""
import json

import numpy as np
import pytest

import calib_launcher as cl


def _fit(p, diag=True):
    p.mkdir(parents=True)
    matrix = np.eye(4).tolist()
    d = {"parent": "jenga_table", "transforms": {"wrist_link": matrix},
         "passed_stationary_smoke_gate": True}
    if diag:
        d["diagnostics"] = {"wrist": {"board_top_from_optical": matrix}}
    (p / "current_board_tf.json").write_text(json.dumps(d))
    return p


def test_newest_cancelled_fit_is_skipped(tmp_path):
    good = _fit(tmp_path / "wp3_board_20261201_131549")
    _fit(tmp_path / "wp3_board_20261204_090000", diag=False)  # cancelled wizard, newer mtime
    assert cl.current_camera_cal(last_cal_file=str(tmp_path / "none.txt"), home=str(tmp_path)) == str(good)


def test_last_cal_pointing_at_unusable_fit_falls_back(tmp_path):
    good = _fit(tmp_path / "wp3_board_20261201_131549")
    bad = _fit(tmp_path / "wp3_board_20261204_090000", diag=False)
    last = tmp_path / "last.txt"; last.write_text(str(bad))
    assert cl.current_camera_cal(last_cal_file=str(last), home=str(tmp_path)) == str(good)


def test_no_usable_fit_returns_none(tmp_path):
    _fit(tmp_path / "wp3_board_20261204_090000", diag=False)
    assert cl.current_camera_cal(last_cal_file=str(tmp_path / "x"), home=str(tmp_path)) is None


@pytest.mark.parametrize("invalid", [
    {"passed_stationary_smoke_gate": False},
    {"diagnostics": {"wrist": {"board_frames": 7}}},
    {"diagnostics": {"wrist": {"board_from_optical": np.zeros((4, 4)).tolist()}}},
    {"transforms": {}},
])
def test_invalid_pointed_fit_cannot_displace_a_passed_fit(tmp_path, invalid):
    good = _fit(tmp_path / "wp3_board_good")
    bad = _fit(tmp_path / "wp3_board_bad")
    path = bad / "current_board_tf.json"
    path.write_text(json.dumps({**json.loads(path.read_text()), **invalid}))
    pointer = tmp_path / "last.txt"
    pointer.write_text(str(bad))
    assert cl.current_camera_cal(str(pointer), str(tmp_path)) == str(good)

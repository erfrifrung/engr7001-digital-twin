"""Offline tests for the GUI Recalibrate button: calib_launcher.py, the GUI server's answer filter,
calib_wizard.py's typed answers and wrist_mount_tf.py --follow.   python3 -m pytest -q test_recalibrate.py"""
import json
import os
import sys
import time

import pytest

import calib_launcher as cl
import wrist_mount_tf as wm

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'gui'))


def _fit(d, diagnostics=True):
    os.makedirs(d, exist_ok=True)
    body = {'parent': 'jenga_table', 'passed_stationary_smoke_gate': True,
            'transforms': {'tripod_link': [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]}}
    if diagnostics:
        body['diagnostics'] = {'tripod': {'board_from_optical': [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]}}
    p = os.path.join(d, 'current_board_tf.json')
    with open(p, 'w') as f:
        json.dump(body, f)
    return p


# ---------------------------------------------------------------- calib_launcher.parse_request
@pytest.mark.parametrize('token,mode', [('YES', 'full'), ('yes', 'full'), (' TABLE ', 'table'), ('table', 'table')])
def test_parse_request_start(token, mode):
    assert cl.parse_request(json.dumps({'cmd': 'recalibrate', 'yes_token': token})) == ('start', mode)


@pytest.mark.parametrize('token', ['', 'Y', 'NO', 'YESS', None])
def test_parse_request_needs_confirmation(token):
    with pytest.raises(ValueError):
        cl.parse_request(json.dumps({'cmd': 'recalibrate', 'yes_token': token}))


def test_parse_request_cancel_and_foreign():
    assert cl.parse_request(json.dumps({'cmd': 'recalibrate_cancel'})) == ('cancel', None)
    for other in ({'cmd': 'capture'}, {'cmd': 'auto_calibrate', 'yes_token': 'YES'}, ['x'], 'not json'):
        data = other if isinstance(other, str) else json.dumps(other)
        assert cl.parse_request(data) == (None, None)        # fiducial_self_calib's commands are left alone


# ---------------------------------------------------------------- reference / current calibration
def test_current_camera_cal_prefers_last_cal_file(tmp_path):
    a, b = tmp_path / 'wp3_board_a', tmp_path / 'wp3_board_b'
    _fit(str(a))
    time.sleep(0.01)
    _fit(str(b))
    last = tmp_path / 'last_camera_cal.txt'
    last.write_text(str(a) + '\n')
    assert cl.current_camera_cal(str(last), home=str(tmp_path)) == str(a)


def test_current_camera_cal_falls_back_to_newest_fit_file_not_folder(tmp_path):
    a, b = tmp_path / 'wp3_board_a', tmp_path / 'wp3_board_b'
    _fit(str(a))
    time.sleep(0.02)
    _fit(str(b))
    os.utime(a, None)                       # touch the OLDER folder (a later run wrote into it): must not win
    assert cl.current_camera_cal(str(tmp_path / 'missing.txt'), home=str(tmp_path)) == str(b)


def test_usable_reference(tmp_path):
    assert cl.usable_reference(_fit(str(tmp_path / 'ok')))[0]
    ok, why = cl.usable_reference(_fit(str(tmp_path / 'bare'), diagnostics=False))
    assert not ok and 'diagnostics' in why
    assert not cl.usable_reference(str(tmp_path / 'nope.json'))[0]


def test_lab_fit_is_a_usable_reference():
    import glob
    fits = glob.glob(os.path.expanduser('~/wp3_board_*/current_board_tf.json'))
    if not fits:
        pytest.skip('no lab fits on this machine')
    selected = cl.current_camera_cal()
    assert selected is not None, 'lab fits exist but none is a usable current reference'
    ok, why = cl.usable_reference(os.path.join(selected, 'current_board_tf.json'))
    assert ok, why


def test_wizard_command():
    full = cl.wizard_command('py', '/wp3', '/cal', 'full')
    table = cl.wizard_command('py', '/wp3', '/cal', 'table')
    assert full[1].endswith('calib_wizard.py') and full[2:] == ['--wp3', '/wp3', '--ref', '/cal/current_board_tf.json', '--no-terminal']
    assert table[-2:] == ['--skip-a', '/cal'] and '--skip-a' not in full


# ---------------------------------------------------------------- GUI server filter for /twin/calib
def test_gui_calib_answer_filter():
    srv = pytest.importorskip('twin_gui_server')
    f = srv.calib_wizard_message
    assert f('capture') == 'capture' and f('ok') == 'ok'
    assert f('answer:third') == 'answer:third'
    assert f('answer: Wrist  TRIPOD ') == 'answer:wrist tripod'
    assert f('answer:r') == 'answer:r'
    for bad in ('answer:', 'answer:rm -rf', 'answer:third; ls', 'answer:wrist tripod third r', 'hello',
                'answer:' + 'r ' * 40, None, 12):
        assert f(bad) is None, bad


# ---------------------------------------------------------------- calib_wizard typed answers
def test_wizard_on_calib_answer():
    rclpy = pytest.importorskip('rclpy')
    from std_msgs.msg import String
    import calib_wizard
    rclpy.init()
    try:
        w = calib_wizard.Wizard()
        w.on_calib(String(data='answer:third tripod'))
        assert w.capture.is_set() and w.answer == 'third tripod'
        w.capture.clear()
        w.on_calib(String(data='capture'))
        assert w.capture.is_set() and w.answer == ''
        w.capture.clear()
        w.on_calib(String(data='something else'))
        assert not w.capture.is_set()
        w.destroy_node()
    finally:
        rclpy.shutdown()


# ---------------------------------------------------------------- wrist_mount_tf --follow
def test_followed_fit(tmp_path):
    a = os.path.dirname(_fit(str(tmp_path / 'wp3_board_a')))
    last = tmp_path / 'last_camera_cal.txt'
    assert wm.followed_fit(str(last)) is None
    last.write_text(a + '\n')
    assert wm.followed_fit(str(last)) == os.path.join(a, 'current_board_tf.json')
    last.write_text(str(tmp_path / 'gone') + '\n')
    assert wm.followed_fit(str(last)) is None

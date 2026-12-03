"""State-transition tests for calib_session.py (RC 4 Dec).   python3 -m pytest -q test_calib_session.py"""
import json

import calib_session as cs


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def _running(mode='full'):
    s = cs.CalibSession(clock=Clock())
    ok, _ = s.start(mode)
    assert ok
    return s


def _prompt_continue(s, step=1):
    s.on_prompt({'title': f'Calibration {step} of 2: cameras', 'text': 'board flat', 'button': 'Continue',
                 'phase': 'waiting_operator', 'step': step, 'waiting_for': 'operator: board placed'})


def test_happy_path_to_completed():
    s = _running()
    assert s.state == 'waiting_equipment'
    s.on_prompt({'title': 'Calibration 1 of 2: cameras', 'phase': 'waiting_equipment', 'step': 1,
                 'waiting_for': 'motion: arm going home'})
    assert (s.state, s.waiting_for, s.next_action) == ('waiting_equipment', 'motion: arm going home', None)
    _prompt_continue(s)
    assert s.state == 'waiting_operator' and s.next_action == {'label': 'Continue', 'cmd': 'continue'}
    assert s.operator('continue', s.run_id, 1) == ('forward', '')
    s.on_prompt({'title': 'Calibration 1 of 2: cameras', 'phase': 'processing', 'step': 1, 'waiting_for': 'cameras: measuring board'})
    _prompt_continue(s, step=2)
    assert s.operator('continue', s.run_id, 2)[0] == 'forward'
    s.on_exit(0, cancelled=False)
    assert s.state == 'completed' and s.next_action['cmd'] == 'start'


def test_continue_pressed_during_home_move_is_not_lost_silently():
    """The 2 Dec defect: a press while the arm was moving vanished. Now it is refused with a visible notice."""
    s = _running()
    s.on_prompt({'title': 'Calibration 1 of 2: cameras', 'phase': 'waiting_equipment', 'step': 1,
                 'waiting_for': 'motion: arm going home'})
    action, msg = s.operator('continue', s.run_id, 1)
    assert action is None and 'motion: arm going home' in msg and s.notice == msg


def test_double_click_is_noop():
    s = _running()
    _prompt_continue(s)
    assert s.operator('continue', s.run_id, 1)[0] == 'forward'
    action, msg = s.operator('continue', s.run_id, 1)
    assert action is None and msg.startswith('already received')


def test_stale_run_and_stale_step_are_noops():
    s = _running()
    _prompt_continue(s)
    assert s.operator('continue', 'deadbeef', 1)[0] is None and 'stale request for run' in s.notice
    assert s.operator('continue', s.run_id, 2)[0] is None and 'stale request for step 2' in s.notice
    assert s.state == 'waiting_operator'


def test_only_one_wizard():
    s = _running()
    ok, msg = s.start('full')
    assert not ok and 'already running' in msg
    assert s.operator('start')[0] is None


def test_cancel_at_any_step():
    for prep in (lambda s: None, _prompt_continue,
                 lambda s: s.on_prompt({'title': 'x 1 of 2', 'phase': 'processing', 'step': 1})):
        s = _running()
        prep(s)
        assert s.operator('cancel', s.run_id) == ('cancel', 'cancelling')
        assert s.operator('cancel', s.run_id) == (None, 'already cancelling')     # double-click on Cancel
        s.on_exit(-15, cancelled=True)
        assert s.state == 'idle' and 'cancelled' in s.notice


def test_retry_resumes_from_failed_step():
    s = _running()
    _prompt_continue(s, step=2)            # cameras done, now at table step
    s.on_exit(1, cancelled=False)
    assert s.state == 'failed' and s.failed_step == 2 and s.next_action == {'label': 'Retry step 2', 'cmd': 'retry'}
    action, msg = s.operator('retry', s.run_id, 2)
    assert action == 'start:table' and 'step 2' in msg
    ok, _ = s.start('table')
    assert ok and s.step == 2


def test_in_wizard_failure_retry_forwards():
    s = _running()
    s.on_prompt({'title': 'Camera calibration failed', 'phase': 'failed', 'step': 1, 'button': 'Retry',
                 'waiting_for': 'operator: fix board visibility'})
    assert s.state == 'failed' and s.next_action['cmd'] == 'retry'
    assert s.operator('retry', s.run_id, 1)[0] == 'forward'


def test_missing_prerequisite_then_recovery():
    s = cs.CalibSession(clock=Clock())
    s.mode = 'full'
    s.refuse('cameras not publishing: /perception/third/color/image_raw')
    assert s.state == 'failed' and 'cameras not publishing' in s.waiting_for
    action, _ = s.operator('retry', s.run_id, None)
    assert action == 'start:full'
    assert s.start('full')[0]


def test_refresh_rebuilds_from_server_state():
    s = _running()
    _prompt_continue(s)
    view = json.loads(json.dumps(s.to_dict()))          # what a freshly loaded page receives (latched topic)
    assert view['state'] == 'waiting_operator' and view['step'] == 1 and view['n_steps'] == 2
    assert view['next_action'] == {'label': 'Continue', 'cmd': 'continue'} and view['run_id'] == s.run_id
    assert view['waiting_for'] == 'operator: board placed' and view['started'] is not None


def test_ack_states():
    assert cs.ack_state(100.0, 'e1', None, None, 101.0) == 'unavailable'
    assert cs.ack_state(100.0, 'e1', 'e1', 99.0, 105.0) == 'saved_on_disk'
    assert cs.ack_state(100.0, 'e1', 'e1#r2', 102.0, 105.0) == 'applied'
    assert cs.ack_state(100.0, 'e1', 'e1', 99.0, 100.0 + cs.ACK_TIMEOUT_S + 1) == 'unavailable'
    assert cs.ack_state(100.0, 'e1', 'e1', 103.0, 130.0) == 'saved_on_disk'   # alive but not reloaded: never "applied"

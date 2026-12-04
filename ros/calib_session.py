"""Server-side single source of truth for the GUI Recalibrate wizard (RC 4 Dec).

Owned by calib_launcher.py and published latched on /twin/calib_session (JSON); the GUI only renders it, so a
browser refresh rebuilds the whole view from here. Pure Python, no ROS: unit-tested in test_calib_session.py.

States: idle | waiting_operator | waiting_equipment | processing | failed | completed
Every state carries run_id, step (i of N), waiting_for, exactly one next_action {label, cmd} (or None), timestamps.
Operator requests carry run_id + step; a stale or duplicate request is a no-op that sets `notice`.
"""
from __future__ import annotations

import re
import time
import uuid

STATES = ('idle', 'waiting_operator', 'waiting_equipment', 'processing', 'failed', 'completed')
ACTIVE = ('waiting_operator', 'waiting_equipment', 'processing')
STEP_NAMES = {1: 'cameras', 2: 'table'}
ACK_TIMEOUT_S = 20.0


class CalibSession:
    def __init__(self, clock=time.time):
        self.clock = clock
        self.proc_alive = False
        self.state = 'idle'
        self.run_id = None
        self.mode = None
        self.step = 0
        self.n_steps = 0
        self.first_step = 1
        self.waiting_for = 'nothing: press Recalibrate to start'
        self.next_action = {'label': 'Recalibrate', 'cmd': 'start'}
        self.message = ''
        self.notice = ''
        self.started = None
        self.updated = clock()
        self.failed_step = None
        self.history: list[dict] = []
        self.fits: dict = {}

    # ------------------------------------------------------------------ helpers
    def _set(self, state, waiting_for, next_action, message=None):
        assert state in STATES
        if (state, waiting_for) != (self.state, self.waiting_for):
            self.notice = ''                              # a no-op notice belongs to the state it was raised in
        self.state, self.waiting_for, self.next_action = state, waiting_for, next_action
        if message is not None:
            self.message = message
        self.updated = self.clock()
        self.history.append({'t': round(self.updated, 3), 'state': state, 'step': self.step, 'waiting_for': waiting_for})
        del self.history[:-30]

    def active(self):
        return self.state in ACTIVE

    def _noop(self, why):
        self.notice = why
        self.updated = self.clock()
        return None, why

    # ------------------------------------------------------------------ launcher side
    def start(self, mode):
        """-> (ok, message). Only one wizard at a time."""
        if self.active() or self.proc_alive:
            return False, f'a calibration is already running (run {self.run_id}, step {self.step} of {self.n_steps})'
        self.run_id = uuid.uuid4().hex[:8]
        self.mode = mode
        self.first_step = 2 if mode == 'table' else 1
        self.step, self.n_steps = self.first_step, 2
        self.started, self.failed_step, self.notice = self.clock(), None, ''
        self.proc_alive = True
        self._set('waiting_equipment', 'wizard process starting', None, f'{STEP_NAMES[self.step]} calibration started')
        return True, 'started'

    def refuse(self, reason):
        """A start that could not happen (prerequisite missing): failed with the reason and one recovery action."""
        self.notice = ''
        self._set('failed', reason, {'label': 'Fix it, then Retry', 'cmd': 'retry'}, f'could not start: {reason}')
        self.failed_step = self.failed_step or (2 if self.mode == 'table' else 1)

    def on_prompt(self, p: dict):
        """A structured prompt from calib_wizard.py (/twin/calib_prompt)."""
        if not self.proc_alive:
            return
        if not p.get('title'):
            return                                       # card cleared
        m = re.search(r'(\d) of (\d)', p.get('title', ''))
        if p.get('step'):
            self.step = int(p['step'])
        elif m:
            self.step = int(m.group(1))
        phase = p.get('phase') or ('waiting_operator' if p.get('button') else 'processing')
        wf = p.get('waiting_for') or p.get('title')
        if phase == 'waiting_operator':
            self._set(phase, wf, {'label': p.get('button') or 'Continue', 'cmd': 'continue'}, p.get('text', ''))
        elif phase == 'failed':
            self.failed_step = self.step
            self._set('failed', wf, {'label': p.get('button') or 'Retry', 'cmd': 'retry'}, p.get('text', ''))
        else:
            self._set(phase if phase in STATES else 'processing', wf, None, p.get('text', ''))

    def on_exit(self, rc, cancelled):
        self.proc_alive = False
        if cancelled:
            self._set('idle', 'nothing: press Recalibrate to start', {'label': 'Recalibrate', 'cmd': 'start'},
                      'cancelled')
            self.notice = 'calibration cancelled; previous fits stay active'
        elif rc == 0:
            self._set('completed', 'nothing: calibration finished', {'label': 'Recalibrate again', 'cmd': 'start'},
                      'calibration finished')
        else:
            self.failed_step = self.failed_step or self.step or self.first_step
            self._set('failed', f'operator: wizard exited with code {rc} at step {self.failed_step}',
                      {'label': f'Retry step {self.failed_step}', 'cmd': 'retry'}, f'wizard exited with code {rc}')

    # ------------------------------------------------------------------ operator side
    def operator(self, cmd, run_id=None, step=None):
        """-> (action, message). action: 'forward' (send `next` to the wizard), 'start:<mode>', 'cancel' or None (no-op)."""
        cmd = (cmd or '').lower()
        if cmd == 'start':
            return ('start:full', '') if not (self.active() or self.proc_alive) else \
                self._noop(f'already running (run {self.run_id}); this view was refreshed from the server')
        if run_id != self.run_id:
            return self._noop(f'stale request for run {run_id}; current run is {self.run_id}. View refreshed.')
        if cmd == 'cancel':
            if not (self.active() or self.proc_alive or self.state == 'failed'):
                return self._noop('nothing to cancel')
            if self.waiting_for == 'wizard stopping (cancel)':
                return self._noop('already cancelling')
            if not self.proc_alive:
                self.on_exit(None, cancelled=True)
                return None, 'cancelled'
            self._set('waiting_equipment', 'wizard stopping (cancel)', None)
            return 'cancel', 'cancelling'
        if step is not None and int(step) != self.step:
            return self._noop(f'stale request for step {step}; the wizard is at step {self.step}. View refreshed.')
        if cmd == 'continue':
            if self.state != 'waiting_operator':
                return self._noop(f'already received; now waiting for {self.waiting_for}')
            self._set('processing', 'wizard acknowledging', None)
            return 'forward', ''
        if cmd == 'retry':
            if self.state != 'failed':
                return self._noop(f'nothing to retry (state {self.state})')
            if self.proc_alive:                          # the wizard's own retry loop: it waits for Continue
                self._set('processing', 'wizard retrying', None)
                return 'forward', ''
            mode = 'table' if (self.failed_step or 1) >= 2 else 'full'
            self.proc_alive = False
            self.state = 'idle'
            return f'start:{mode}', f'resuming at step {self.failed_step}'
        return self._noop(f'unknown request {cmd!r}')

    # ------------------------------------------------------------------ fits + acknowledgement
    def set_fit(self, kind, **kw):
        f = self.fits.setdefault(kind, {})
        f.update(kw)
        self.updated = self.clock()

    def to_dict(self):
        return {
            'schema': 'twin_calib_session_v1', 'state': self.state, 'run_id': self.run_id, 'mode': self.mode,
            'step': self.step, 'n_steps': self.n_steps, 'step_name': STEP_NAMES.get(self.step, ''),
            'waiting_for': self.waiting_for, 'next_action': self.next_action, 'message': self.message,
            'notice': self.notice, 'started': self.started, 'updated': self.updated,
            'failed_step': self.failed_step, 'history': self.history[-8:], 'fits': self.fits,
        }


def ack_state(saved_wall, epoch_at_save, receiver_epoch, receiver_seen_wall, now):
    """Three distinct states for a fit and its consumer, never implying an ack that did not happen.
    saved_on_disk: written, consumer not (yet) seen with a new epoch; applied: consumer reports an epoch that
    changed after the save; unavailable: no consumer message at all, or none after the save within ACK_TIMEOUT_S."""
    if receiver_seen_wall is None:
        return 'unavailable'
    if saved_wall is None:
        return 'applied' if receiver_epoch is not None else 'unavailable'
    if receiver_seen_wall >= saved_wall and receiver_epoch is not None and receiver_epoch != epoch_at_save:
        return 'applied'
    if now - saved_wall > ACK_TIMEOUT_S and receiver_seen_wall < saved_wall:
        return 'unavailable'
    return 'saved_on_disk'

#!/usr/bin/env python3
"""Guided calibration for live perception (started by `twin.sh --live` when needed, or with --calibrate).

Step A  cameras -> checkerboard   runs WP3's register_board.py, shows the corner images, re-runs with --flip if needed
Step B  checkerboard -> robot     you put the fingertip on corners 0, 7, 40, 47 using the app; press Capture each time
        then fit_table_tf.py checks the fit (RMS < 3 mm, max < 5 mm) and activates wp3_table_tf.yaml via calib_store

Needs the twin running (arm, hold node, GUI) and the three cameras publishing. Prompts appear here AND in the app;
Capture works from the app button, the P key in the app, or Enter here.

Writes the Step A folder to ~/twin_calibration/last_camera_cal.txt (twin.sh reads it).
"""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid

import rclpy
import rclpy.signals
from rclpy.node import Node
from std_msgs.msg import String

import calib_store
from gate_client import GateClient

HERE = os.path.dirname(os.path.abspath(__file__))
SAVE = os.path.expanduser('~/twin_calibration')
CORNERS = [(0, 'top-left'), (7, 'top-right'), (40, 'bottom-left'), (47, 'bottom-right')]
PITCH = 0.020
GRID = {0: (0, 0), 7: (7, 0), 40: (0, 5), 47: (7, 5)}        # corner -> (col, row)


def corner_distance(a, b):
    (ca, ra), (cb, rb) = GRID[a], GRID[b]
    return math.hypot(ca - cb, ra - rb) * PITCH


class Wizard(Node):
    def __init__(self, terminal=True):
        super().__init__('twin_calib_wizard')
        self.terminal = terminal             # False (--no-terminal, GUI Recalibrate button): only the app answers
        self.prompt_pub = self.create_publisher(String, '/twin/calib_prompt', 10)
        self.lease_pub = self.create_publisher(String, '/twin/touch_off_lease', 10)
        self.gate = GateClient(self)
        self.state = None
        self.capture = threading.Event()
        self.answer = ''                     # typed answer from the app's calibration card ('answer:<text>')
        self.create_subscription(String, '/twin/state', self.on_state, 10)
        self.create_subscription(String, '/twin/calib', self.on_calib, 10)

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except ValueError:
            pass

    def on_calib(self, msg):
        data = msg.data.strip()
        if data.lower() in ('capture', 'next', 'ok'):
            self.answer = ''
            self.capture.set()
        elif data.lower().startswith('answer:'):
            self.answer = data[len('answer:'):].strip()
            self.capture.set()

    def go_home_gated(self, timeout_s: float = 120.0) -> dict:
        """Request go_home through the single motion authority (/twin/motion_request)."""
        return self.gate.request(
            'go_home',
            'calibration',
            approval='YES',
            timeout_s=timeout_s,
            spin=lambda dt: time.sleep(dt),
        )

    def publish_lease(self, action: str, lease_id: str, **extra) -> None:
        payload = {'action': action, 'lease_id': lease_id}
        payload.update(extra)
        self.lease_pub.publish(String(data=json.dumps(payload)))

    def show(self, title, text, capture=False, button='Continue', ask_text=None, phase=None, waiting_for=None,
             step=None):
        """Prompt in the terminal and in the app. ask_text: placeholder for an optional typed answer in the app.
        phase/waiting_for/step feed the server-side session (calib_session.py) that the GUI renders."""
        print(f'\n=== {title} ===\n{text}', flush=True)
        payload = {'title': title, 'text': text, 'capture': capture, 'button': button}
        if phase:
            payload['phase'] = phase
            if phase != 'waiting_operator':
                payload['button'] = None
        if waiting_for:
            payload['waiting_for'] = waiting_for
        if step:
            payload['step'] = step
        if ask_text:
            payload['ask_text'] = ask_text
        self.prompt_pub.publish(String(data=json.dumps(payload)))

    def clear(self):
        self.prompt_pub.publish(String(data=json.dumps({'title': ''})))

    def wait(self, hint='Press Enter here, or the button in the app'):
        """Wait for Enter (terminal) or the app's button. Returns what was typed (terminal, or the app's text box)."""
        self.capture.clear()
        self.answer = ''
        typed = {}

        def read():
            try:
                typed['v'] = input(f'  [{hint}] > ')
            except EOFError:
                typed['v'] = ''
            self.capture.set()
        if self.terminal:
            threading.Thread(target=read, daemon=True).start()
        self.capture.wait()
        return (typed.get('v') or self.answer or '').strip()

    def fingertip(self):
        s = self.state or {}
        return s.get('fingertips_m')


def run_wp3(wp3_dir, cmd):
    """Run a WP3 command with WP3's environment (lab_env.sh). Returns (exit code, output)."""
    full = f'cd "{wp3_dir}" && source scripts/lab_env.sh && {cmd}'
    p = subprocess.run(['bash', '-c', full], capture_output=True, text=True)
    return p.returncode, (p.stdout or '') + (p.stderr or '')


def open_images(paths):
    for p in paths:
        if os.path.exists(p):
            for viewer in ('xdg-open', 'eog'):
                if shutil.which(viewer):
                    subprocess.Popen([viewer, p], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    break


def step_a(w, wp3_dir, ref):
    # 2 Dec: the Continue prompt was shown BEFORE the blocking home move and wait() cleared any press made during
    # it, so an early press vanished and the card never changed. Now: equipment state during the move, then the
    # operator prompt (with its single Continue) only once the arm is home.
    w.show('Calibration 1 of 2: cameras', 'The arm is moving to its home pose (the wrist camera is calibrated from '
           'there). Wait; keep clear of the arm.', phase='waiting_equipment', step=1,
           waiting_for='motion: arm moving to home pose')
    res = w.go_home_gated()
    home_ok = res.get('status') in ('completed', 'succeeded')
    if not home_ok:
        print(f'  WARNING: gated go_home did not complete ({res})')
    w.show('Calibration 1 of 2: cameras',
           ('The arm is at home.\n' if home_ok else
            f'WARNING: the home move did not complete ({res.get("status")}). Bring the arm home, then continue.\n')
           + '1. Lay the 8x6 checkerboard flat on the table, inside the cameras\' view. Do not move it again until '
           'calibration is finished.\n'
           '2. Keep hands and the arm out of the cameras\' view.\nThen press Continue.',
           phase='waiting_operator', step=1, waiting_for='operator: board flat in view, hands clear, press Continue')
    w.wait()
    flips = []
    while True:
        out = os.path.expanduser('~/wp3_board_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
        flag = ''.join(f' --flip {f}' for f in flips)
        w.show('Calibration 1 of 2: cameras', 'Measuring the board with all three cameras (about 20 s) ...',
               phase='processing', step=1, waiting_for='cameras: measuring the board (about 20 s)')
        code, text = run_wp3(wp3_dir, f'python3 scripts/register_board.py "{out}" "{ref}" --pitch-mm 20{flag}')
        print(text[-3000:])
        pngs = [os.path.join(out, f'{r}_board.png') for r in ('wrist', 'tripod', 'third')]
        if not os.path.exists(os.path.join(out, 'current_board_tf.json')):
            w.show('Camera calibration failed', 'register_board.py did not finish (see above: a camera missing, '
                   'or the board not fully visible). Fix it, then continue to try again.',
                   phase='failed', step=1, button='Retry', waiting_for='camera or board: a camera missing or board not fully visible')
            w.wait()
            continue
        open_images(pngs)
        w.show('Check corner 0 in the three pictures',
               'Three pictures have opened (also saved in ' + out + ').\n'
               'Each shows red numbers 0, 7, 40, 47 on the board corners.\n'
               'Is corner 0 on the SAME physical corner in all three?\n'
               '  - yes: press Enter (or the button)\n'
               '  - no: type the camera(s) where it is on the opposite corner, e.g.  third   or   wrist tripod',
               button='Yes, all the same', ask_text='cameras with corner 0 on the opposite corner, e.g. third')
        answer = w.wait('Enter = yes, or type camera names').lower().split()
        wrong = [a for a in answer if a in ('wrist', 'tripod', 'third')]
        if wrong:
            flips = sorted(set(flips) ^ set(wrong))
            print(f'  re-measuring with --flip {" ".join(flips)}')
            continue
        fit = json.load(open(os.path.join(out, 'current_board_tf.json')))
        if not fit.get('passed_stationary_smoke_gate'):
            w.show('Camera calibration not good enough',
                   'The board checks did not pass (numbers above: reprojection, drift, depth). Usually: board not '
                   'flat, partly hidden, glare, or something moved. Fix it, then continue to measure again.',
                   phase='failed', step=1, button='Retry', waiting_for='board: fit rejected (not flat, hidden, glare or moved)')
            w.wait()
            continue
        print(f'  Step A passed: {out}')
        return out


def step_b(w, pitch_mm):
    points = {}
    order = [c for c, _ in CORNERS]
    lease_id = f'calib_{uuid.uuid4().hex[:12]}'
    stop_hb = threading.Event()

    # Wait briefly for /twin/touch_off_lease subscriber match before acquiring
    t_end = time.monotonic() + 1.5
    while w.lease_pub.get_subscription_count() == 0 and time.monotonic() < t_end:
        time.sleep(0.05)

    w.publish_lease('acquire', lease_id, source='calibration', approval='YES')

    def _heartbeat_loop():
        while not stop_hb.wait(1.0):
            w.publish_lease('heartbeat', lease_id)

    hb_thread = threading.Thread(target=_heartbeat_loop, daemon=True)
    hb_thread.start()

    try:
        i = 0
        while i < len(order):
            c = order[i]
            name = dict(CORNERS)[c]
            w.show(f'Calibration 2 of 2: corner {c} ({i + 1} of 4)',
                   f'Close the gripper (C). Run etee_hold with --speed 0.005 (or use slow touch-off approach: '
                   f'lease enforces <= 5 mm/s and 2.5 N F/T stop near the board).\n'
                   f'Move the fingertip SLOWLY onto inner corner {c} ({name} in the pictures) until it just '
                   f'touches the paper, or the twin stops it at the table.\n'
                   f'Look from the side and from above: the tip must be exactly on the corner.\n'
                   f'Then press Capture.', capture=True, button='Capture point')
            typed = w.wait('Enter or the app\'s Capture button = capture this corner; b = go back one corner')
            if typed.lower() == 'b' and i > 0:
                i -= 1
                continue
            tip = w.fingertip()
            if not tip:
                print('  no fingertip position from the twin yet; try again')
                continue
            points[c] = tip
            print(f'  corner {c}: x={tip[0]:.4f} y={tip[1]:.4f} z={tip[2]:.4f}')
            bad = []
            for o in order[:i]:
                want = corner_distance(c, o) * pitch_mm / 20.0
                got = math.dist(points[c][:2], points[o][:2])
                if abs(got - want) > 0.006:
                    bad.append(f'{o}: {got * 1000:.0f} mm apart, should be {want * 1000:.0f} mm')
            if bad:
                w.show('That does not look like the right corner',
                       'Distance check failed (' + '; '.join(bad) + ').\nType r to redo this corner, or press Enter to '
                       'keep it anyway.', button='Keep it', ask_text='r = redo this corner')
                if w.wait('r = redo, Enter = keep').lower() == 'r':
                    continue
            i += 1
    finally:
        stop_hb.set()
        hb_thread.join(timeout=1.0)
        w.publish_lease('release', lease_id)
        time.sleep(0.1)

    os.makedirs(SAVE, exist_ok=True)
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    csv = os.path.join(SAVE, f'points_{stamp}.csv')
    with open(csv, 'w') as f:
        f.write('# corner_idx, world_x, world_y, world_z   (fingertip, from calib_wizard.py)\n')
        for c in order:
            f.write(f'{c}, {points[c][0]:.5f}, {points[c][1]:.5f}, {points[c][2]:.5f}\n')
    out = os.path.join(SAVE, f'wp3_table_tf_{stamp}.yaml')
    prev_here_ep = calib_store.active_epoch(HERE)
    p = subprocess.run([sys.executable, os.path.join(HERE, 'fit_table_tf.py'), csv, '--pitch-mm', str(pitch_mm),
                        '--out', out], capture_output=True, text=True, cwd=HERE)
    print(p.stdout, p.stderr)
    ok = ('ACCEPT' in p.stdout) and ('ACTIVATED:' in p.stdout) and os.path.exists(out)
    if ok:
        cfg = calib_store.load(Path(out))
        if cfg is None:
            return False, out, p.stdout
        ok_h, msg_h, new_ep = calib_store.activate(HERE, cfg)
        if not ok_h or new_ep <= prev_here_ep:
            print(f'  ERROR: calib_store could not activate {HERE}/wp3_table_tf.yaml: {msg_h}')
            return False, out, p.stdout
        act_cfg = calib_store.load(Path(HERE) / calib_store.ACTIVE)
        acc, acc_why = calib_store.consumer_accepts(act_cfg)
        if not acc:
            print(f'  ERROR: activated {HERE}/wp3_table_tf.yaml failed validation: {acc_why}')
            return False, out, p.stdout
        print(f'  verified {HERE}/wp3_table_tf.yaml epoch {new_ep}')
    return ok, out, p.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--wp3', required=True, help='WP3-Live-Implementation-v2-Three-View folder')
    ap.add_argument('--ref', required=True, help='board orientation reference JSON')
    ap.add_argument('--pitch-mm', type=float, default=20.0)
    ap.add_argument('--skip-a', default=None, help='use this Step A folder and only do Step B')
    ap.add_argument('--no-terminal', action='store_true',
                    help='answers come only from the app (GUI Recalibrate button via calib_launcher.py)')
    args = ap.parse_args()

    def _on_term(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_term)

    # Our own SIGINT/SIGTERM handling: rclpy's handler would shut the context down first, and the touch-off lease
    # release in step_b's `finally` could then no longer be published.
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    w = Wizard(terminal=not args.no_terminal)
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(w)

    def _spin():
        try:
            executor.spin()
        except Exception:                                  # noqa: BLE001  (context shut down at exit)
            pass
    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()
    time.sleep(1.0)
    try:
        cal = args.skip_a or step_a(w, args.wp3, args.ref)
        while True:
            ok, out, report = step_b(w, args.pitch_mm)
            if ok:
                break
            w.show('Table calibration not good enough',
                   'The four corners do not fit well (see the residuals above: RMS must be < 3 mm, every point '
                   '< 5 mm). Usually one corner was touched in the wrong place. Continue to touch all four again.')
            w.wait()
        os.makedirs(SAVE, exist_ok=True)
        here_active = os.path.join(HERE, calib_store.ACTIVE)
        final = os.path.join(SAVE, calib_store.ACTIVE)
        shutil.copy2(here_active, final)
        w.show('Calibration done',
               'Both calibrations passed and are saved. The arm goes back to its home pose (where the wrist camera '
               'was calibrated); keep it there while perception is running. You can remove the checkerboard now.',
               button='Start perception')
        res = w.go_home_gated()
        if res.get('status') not in ('completed', 'succeeded'):
            print(f'  WARNING: gated go_home did not complete ({res})')
        w.wait()
        w.clear()
        open(os.path.join(SAVE, 'last_camera_cal.txt'), 'w').write(cal + '\n')
        return 0
    except KeyboardInterrupt:
        w.clear()
        return 1
    finally:
        # stop the spin thread BEFORE tearing down: a still-spinning executor at interpreter exit aborts the process
        # ("terminate called without an active exception"), which would turn a successful run into a crash code
        time.sleep(0.2)                                    # let the last prompt / lease release go out
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        w.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())

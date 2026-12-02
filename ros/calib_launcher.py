#!/usr/bin/env python3
"""Backend for the GUI's Recalibrate button: runs calib_wizard.py while the twin is running (no relaunch).

Started by `twin.sh --live`. Listens on /twin/calib_cmd (already allow-listed by the GUI server):
  {"cmd": "recalibrate", "yes_token": "YES"}     Step A (cameras -> checkerboard) + Step B (fingertip touch-off)
  {"cmd": "recalibrate", "yes_token": "TABLE"}   Step B only, keeping the current camera calibration
  {"cmd": "recalibrate_cancel"}                  stop a running wizard (SIGTERM: the touch-off lease is released)
Anything else on /twin/calib_cmd belongs to fiducial_self_calib.py and is ignored here.

The wizard's prompts already reach the GUI's calibration card (/twin/calib_prompt) and its Capture button / typed
answers come back on /twin/calib. Every arm motion still goes through the single motion authority: go_home via
MotionGate, touch-off moves at <= 5 mm/s under the wizard's lease. This node only starts / stops the wizard and
reports RECALIB_* events on /twin/events (shown as toasts).

Orientation reference for register_board.py: the current camera calibration's current_board_tf.json (its
`diagnostics` seed the corner order), so no separate board_orientation_reference.json is needed.

  python3 calib_launcher.py --wp3 <engr7001-perception>/versions/v3 [--log-dir DIR]
"""
import argparse
import glob
import json
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
LAST_CAL = os.path.expanduser('~/twin_calibration/last_camera_cal.txt')
CAMERA_TOPICS = tuple(f'/perception/{r}/color/image_raw' for r in ('wrist', 'tripod', 'third'))
MODES = {'YES': 'full', 'TABLE': 'table'}


def current_camera_cal(last_cal_file=LAST_CAL, home=None):
    """The Step A folder in use: last_camera_cal.txt if it holds a fit, else the newest fit by file time."""
    try:
        d = open(last_cal_file, encoding='utf-8').read().strip()
        if d and os.path.isfile(os.path.join(d, 'current_board_tf.json')):
            return d
    except OSError:
        pass
    fits = glob.glob(os.path.join(home or os.path.expanduser('~'), 'wp3_board_*', 'current_board_tf.json'))
    return os.path.dirname(max(fits, key=os.path.getmtime)) if fits else None


def usable_reference(fit_path):
    """(ok, why): register_board.py seeds corner order from `diagnostics` (or `poses`) of a passed fit."""
    try:
        d = json.load(open(fit_path, encoding='utf-8'))
    except (OSError, ValueError) as e:
        return False, f'cannot read {fit_path}: {e}'
    seeds = d.get('diagnostics', d.get('poses'))
    if not isinstance(seeds, dict) or not seeds:
        return False, f'{fit_path} has no diagnostics/poses to seed the corner order'
    return True, ''


def parse_request(data):
    """-> ('start', mode) | ('cancel', None) | (None, None) for messages that are not ours. Raises ValueError on a
    recalibrate request without a valid confirmation."""
    try:
        d = json.loads(data)
    except (TypeError, ValueError):
        return None, None
    if not isinstance(d, dict):
        return None, None
    cmd = str(d.get('cmd', '')).lower()
    if cmd == 'recalibrate_cancel':
        return 'cancel', None
    if cmd != 'recalibrate':
        return None, None
    mode = MODES.get(str(d.get('yes_token', '')).strip().upper())
    if mode is None:
        raise ValueError('confirmation must be YES (cameras + table) or TABLE (table only)')
    return 'start', mode


def _die_with_parent():
    """Child pre-exec (Linux): SIGTERM the wizard if this launcher dies, so no orphan keeps a touch-off lease."""
    try:
        import ctypes
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(1, signal.SIGTERM)    # PR_SET_PDEATHSIG = 1
    except Exception:                                                         # noqa: BLE001
        pass


def wizard_command(python, wp3_dir, cal_dir, mode):
    ref = os.path.join(cal_dir, 'current_board_tf.json')
    cmd = [python, os.path.join(HERE, 'calib_wizard.py'), '--wp3', wp3_dir, '--ref', ref, '--no-terminal']
    if mode == 'table':
        cmd += ['--skip-a', cal_dir]
    return cmd


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--wp3', required=True, help='WP3 versions/v3 folder (scripts/register_board.py)')
    ap.add_argument('--log-dir', default=os.path.expanduser('~/twin_logs'))
    args = ap.parse_args()

    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('twin_calib_launcher')
    log = node.get_logger()
    events = node.create_publisher(String, '/twin/events', 10)
    st = {'proc': None, 'mode': None, 'log': None, 'cancelled': False, 't0': 0.0, 'term_t': None}

    def event(name, **kw):
        kw.update(event=name, stamp_wall=time.time())
        text = json.dumps(kw)
        events.publish(String(data=text))
        if name in ('RECALIB_FAILED', 'RECALIB_REFUSED'):     # rclpy: one severity per logging call site
            log.warning(text)
        else:
            log.info(text)

    def running():
        return st['proc'] is not None and st['proc'].poll() is None

    def start(mode):
        if running():
            return event('RECALIB_REFUSED', reason='a recalibration is already running')
        if not os.path.isfile(os.path.join(args.wp3, 'scripts', 'register_board.py')):
            return event('RECALIB_REFUSED', reason=f'register_board.py not found under {args.wp3}')
        cal = current_camera_cal()
        if cal is None:
            return event('RECALIB_REFUSED', reason='no current_board_tf.json to use as orientation reference')
        ok, why = usable_reference(os.path.join(cal, 'current_board_tf.json'))
        if not ok:
            return event('RECALIB_REFUSED', reason=why)
        if mode == 'full':
            missing = [t for t in CAMERA_TOPICS if node.count_publishers(t) == 0]
            if missing:
                return event('RECALIB_REFUSED', reason='cameras not publishing: ' + ', '.join(missing))
        os.makedirs(args.log_dir, exist_ok=True)
        st['log'] = os.path.join(args.log_dir, time.strftime('calib_wizard_%Y%m%d_%H%M%S.log'))
        cmd = wizard_command(sys.executable, args.wp3, cal, mode)
        # --no-terminal: the wizard only listens to the app (/twin/calib); it gets no stdin at all
        st['proc'] = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=open(st['log'], 'w'),
                                      stderr=subprocess.STDOUT, cwd=HERE, start_new_session=True,
                                      preexec_fn=_die_with_parent, env=dict(os.environ, PYTHONUNBUFFERED='1'))
        st.update(mode=mode, cancelled=False, t0=time.monotonic(), term_t=None)
        event('RECALIB_STARTED', mode=mode, reference=cal, log=st['log'], pid=st['proc'].pid)

    def cancel():
        if not running():
            return event('RECALIB_REFUSED', reason='no recalibration is running')
        st['cancelled'], st['term_t'] = True, time.monotonic()
        st['proc'].send_signal(signal.SIGTERM)        # wizard: KeyboardInterrupt -> lease released, card cleared
        event('RECALIB_CANCELLING')

    def on_cmd(msg):
        try:
            what, mode = parse_request(msg.data)
        except ValueError as e:
            return event('RECALIB_REFUSED', reason=str(e))
        if what == 'start':
            start(mode)
        elif what == 'cancel':
            cancel()

    def poll():
        p = st['proc']
        if p is None:
            return
        rc = p.poll()
        if rc is None:
            if st['term_t'] and time.monotonic() - st['term_t'] > 8.0:
                p.kill()                                   # wizard ignored SIGTERM for 8 s
            return
        st['proc'] = None
        dur = round(time.monotonic() - st['t0'], 1)
        if rc == 0:
            event('RECALIB_DONE', mode=st['mode'], seconds=dur, camera_cal=current_camera_cal(), log=st['log'])
        elif st['cancelled']:
            event('RECALIB_CANCELLED', mode=st['mode'], seconds=dur, log=st['log'])
        else:
            event('RECALIB_FAILED', mode=st['mode'], seconds=dur, exit_code=rc, log=st['log'])

    node.create_subscription(String, '/twin/calib_cmd', on_cmd, 10)
    node.create_timer(0.5, poll)
    log.info(f'Recalibrate button ready (wizard: {os.path.join(HERE, "calib_wizard.py")}, WP3: {args.wp3})')
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C, or SIGTERM from twin.sh --cleanup
        pass
    finally:
        if running():
            st['proc'].send_signal(signal.SIGTERM)
            try:
                st['proc'].wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                st['proc'].kill()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

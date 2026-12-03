#!/usr/bin/env python3
"""Read-only Linux diagnostic for xArm `ros2_control` hardware `Read` stalls (2 Dec: ~335 ms gaps).

It only READS /proc, /sys and the output of `ip`, `ethtool` (query flags only) and `ping`; it never changes NIC,
IRQ, governor or scheduler settings. Every finding prints the command a human could run to fix it, so nothing is
applied behind the operator's back.

What it checks, and why each can turn a 1-10 ms control cycle into a few-hundred-ms stall:
  NIC      link speed / duplex, interrupt coalescing (rx-usecs), Energy-Efficient Ethernet (EEE wake latency),
           GRO/LRO batching, rx/tx drop + error counters sampled over --sample-s.
  IRQ      which CPUs service the NIC IRQs, whether irqbalance is moving them, threadirqs on the cmdline.
  Kernel   PREEMPT_RT / PREEMPT_DYNAMIC, isolcpus / nohz_full, sched_rt_runtime_us throttling.
  CPU      scaling governor (powersave/schedutil ramps), RLIMIT_RTPRIO / RLIMIT_MEMLOCK for this user.
  Threads  scheduling class + RT priority of ros2_control_node / controller_manager / xarm driver threads.
  Path     ICMP RTT + loss to the arm (default 192.168.1.214 as in ros/start_real.sh:4) - harmless echo only.

Usage (on the lab PC, with the real arm launched so the controller threads exist):
    python3 tools/xarm_rt_diag.py                  # human report
    python3 tools/xarm_rt_diag.py --json out.json  # also save machine-readable report
    python3 tools/xarm_rt_diag.py --ping 0         # skip ping
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import resource
import shutil
import subprocess
import sys
import time
from typing import Any, Callable

DEFAULT_ARM_IP = '192.168.1.214'
CONTROL_COMM_RE = re.compile(r'(ros2_control|controller_mana|xarm|uf_ros|hw_interface)', re.IGNORECASE)
CONTROL_CMD_RE = re.compile(r'(ros2_control_node|controller_manager|xarm_driver|xarm_api|xarm_controller)', re.IGNORECASE)
SCHED_NAMES = {0: 'SCHED_OTHER', 1: 'SCHED_FIFO', 2: 'SCHED_RR', 3: 'SCHED_BATCH', 5: 'SCHED_IDLE', 6: 'SCHED_DEADLINE'}

Runner = Callable[[list[str]], str | None]


def default_runner(cmd: list[str], timeout: float = 30.0) -> str | None:
    """Run a read-only query command; return stdout or None if missing / failed."""
    if shutil.which(cmd[0]) is None:
        return None
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return r.stdout if r.returncode == 0 or r.stdout else None


def _read(root: Path, rel: str) -> str | None:
    try:
        return (root / rel.lstrip('/')).read_text(encoding='utf-8', errors='replace').strip()
    except OSError:
        return None


# ---------------------------------------------------------------- parsers (pure, unit-tested)

def parse_route_dev(text: str | None) -> str | None:
    m = re.search(r'\bdev\s+(\S+)', text or '')
    return m.group(1) if m else None


def parse_ethtool_coalesce(text: str | None) -> dict[str, int]:
    out: dict[str, int] = {}
    for line in (text or '').splitlines():
        m = re.match(r'\s*(rx-usecs|rx-frames|tx-usecs|tx-frames|Adaptive RX|Adaptive TX)\s*:\s*(\S+)', line)
        if m:
            v = m.group(2)
            out[m.group(1)] = 1 if v == 'on' else 0 if v == 'off' else int(v) if v.isdigit() else -1
    # "Adaptive RX: on  TX: off" layout
    m = re.search(r'Adaptive RX:\s*(on|off)\s+TX:\s*(on|off)', text or '')
    if m:
        out['Adaptive RX'] = int(m.group(1) == 'on')
        out['Adaptive TX'] = int(m.group(2) == 'on')
    return out


def parse_ethtool_eee(text: str | None) -> bool | None:
    m = re.search(r'EEE status:\s*(enabled|disabled)', text or '', re.IGNORECASE)
    if not m:
        return None
    return m.group(1).lower() == 'enabled'


def parse_ethtool_features(text: str | None) -> dict[str, bool]:
    out = {}
    for line in (text or '').splitlines():
        m = re.match(r'\s*([a-z0-9-]+):\s*(on|off)', line)
        if m:
            out[m.group(1)] = m.group(2) == 'on'
    return out


def parse_proc_interrupts(text: str | None, iface: str) -> list[dict[str, Any]]:
    """IRQ lines whose action name mentions the interface (e.g. 'enp3s0-rx-0', 'eno1')."""
    lines = (text or '').splitlines()
    if not lines:
        return []
    n_cpu = len(lines[0].split())
    out = []
    for line in lines[1:]:
        if iface not in line:
            continue
        parts = line.split()
        irq = parts[0].rstrip(':')
        if not irq.isdigit():
            continue
        counts = [int(x) for x in parts[1:1 + n_cpu] if x.isdigit()]
        out.append({'irq': int(irq), 'per_cpu': counts, 'name': parts[-1],
                    'busy_cpus': [i for i, c in enumerate(counts) if c > 0]})
    return out


def parse_ping(text: str | None) -> dict[str, float] | None:
    if not text:
        return None
    out: dict[str, float] = {}
    m = re.search(r'([\d.]+)% packet loss', text)
    if m:
        out['loss_pct'] = float(m.group(1))
    m = re.search(r'=\s*([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+)\s*ms', text)
    if m:
        out.update(min_ms=float(m.group(1)), avg_ms=float(m.group(2)), max_ms=float(m.group(3)), mdev_ms=float(m.group(4)))
    return out or None


def parse_cmdline_flags(cmdline: str | None) -> dict[str, str | bool]:
    out: dict[str, str | bool] = {}
    for tok in (cmdline or '').split():
        k, _, v = tok.partition('=')
        if k in ('isolcpus', 'nohz_full', 'rcu_nocbs', 'irqaffinity', 'preempt', 'threadirqs', 'processor.max_cstate',
                 'intel_idle.max_cstate', 'idle', 'amd_pstate'):
            out[k] = v if v else True
    return out


def parse_task_stat(text: str) -> tuple[str, int, int] | None:
    """Return (comm, policy, rt_priority) from /proc/<pid>/task/<tid>/stat."""
    m = re.match(r'\d+ \((.*)\) (.*)$', text.strip(), re.DOTALL)
    if not m:
        return None
    rest = m.group(2).split()
    # rest[0] is field 3 (state); rt_priority is field 40, policy is field 41 (1-based, man 5 proc)
    try:
        return m.group(1), int(rest[41 - 3]), int(rest[40 - 3])
    except (IndexError, ValueError):
        return None


# ---------------------------------------------------------------- collectors

def collect_threads(root: Path) -> list[dict[str, Any]]:
    out = []
    proc = root / 'proc'
    try:
        pids = [p for p in proc.iterdir() if p.name.isdigit()]
    except OSError:
        return out
    for pdir in pids:
        try:
            pcomm = (pdir / 'comm').read_text(encoding='utf-8', errors='replace').strip()
            cmd = (pdir / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if pdir.name == str(os.getpid()) or pcomm.startswith('python'):
            pass_cmd = CONTROL_CMD_RE.search(cmd) and 'xarm_rt_diag' not in cmd
            if not pass_cmd:
                continue
        elif not (CONTROL_COMM_RE.search(pcomm) or CONTROL_CMD_RE.search(cmd)):
            continue
        try:
            tids = list((pdir / 'task').iterdir())
        except OSError:
            continue
        for tdir in tids:
            try:
                st = parse_task_stat((tdir / 'stat').read_text(encoding='utf-8', errors='replace'))
            except OSError:
                continue
            if st is None:
                continue
            comm, pol, prio = st
            out.append({'pid': int(pdir.name), 'tid': int(tdir.name), 'process': pcomm, 'thread': comm,
                        'policy': SCHED_NAMES.get(pol, str(pol)), 'rt_priority': prio})
    return out


def collect(arm_ip: str, *, root: Path = Path('/'), run: Runner = default_runner, ping_count: int = 20,
            sample_s: float = 2.0, iface: str | None = None) -> dict[str, Any]:
    rep: dict[str, Any] = {'arm_ip': arm_ip, 'stamp': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    iface = iface or parse_route_dev(run(['ip', '-o', 'route', 'get', arm_ip]))
    rep['iface'] = iface
    if iface:
        net = f'sys/class/net/{iface}'
        rep['link'] = {k: _read(root, f'{net}/{k}') for k in ('speed', 'duplex', 'operstate', 'mtu')}
        rep['coalesce'] = parse_ethtool_coalesce(run(['ethtool', '-c', iface]))
        rep['eee_enabled'] = parse_ethtool_eee(run(['ethtool', '--show-eee', iface]))
        feats = parse_ethtool_features(run(['ethtool', '-k', iface]))
        rep['offloads'] = {k: feats.get(k) for k in ('generic-receive-offload', 'large-receive-offload')}
        rep['driver'] = (re.search(r'driver:\s*(\S+)', run(['ethtool', '-i', iface]) or '') or [None, None])[1]
        stats = ('rx_dropped', 'rx_errors', 'tx_errors', 'rx_missed_errors', 'rx_fifo_errors', 'rx_packets')
        s0 = {k: _read(root, f'{net}/statistics/{k}') for k in stats}
        if sample_s > 0:
            time.sleep(sample_s)
        s1 = {k: _read(root, f'{net}/statistics/{k}') for k in stats}
        rep['counters'] = {k: int(s1[k]) for k in stats if s1.get(k) and s1[k].isdigit()}
        rep['counter_delta'] = {k: int(s1[k]) - int(s0[k]) for k in stats
                                if (s0.get(k) or '').isdigit() and (s1.get(k) or '').isdigit()}
        irqs = parse_proc_interrupts(_read(root, 'proc/interrupts'), iface)
        for irq in irqs:
            irq['affinity'] = _read(root, f"proc/irq/{irq['irq']}/smp_affinity_list")
        rep['irqs'] = irqs
    rep['irqbalance_running'] = any(
        (p / 'comm').exists() and _read(root, f'proc/{p.name}/comm') == 'irqbalance'
        for p in (root / 'proc').glob('[0-9]*'))
    rep['kernel'] = {
        'release': _read(root, 'proc/sys/kernel/osrelease'),
        'version': _read(root, 'proc/sys/kernel/version'),
        'realtime_flag': _read(root, 'sys/kernel/realtime'),
        'preempt_mode': _read(root, 'sys/kernel/debug/sched/preempt'),
        'sched_rt_runtime_us': _read(root, 'proc/sys/kernel/sched_rt_runtime_us'),
        'cmdline': parse_cmdline_flags(_read(root, 'proc/cmdline')),
    }
    govs = sorted({g for g in (_read(root, f'sys/devices/system/cpu/{c.name}/cpufreq/scaling_governor')
                               for c in (root / 'sys/devices/system/cpu').glob('cpu[0-9]*')) if g})
    rep['cpu_governors'] = govs
    if root == Path('/'):
        rt = resource.getrlimit(resource.RLIMIT_RTPRIO)
        ml = resource.getrlimit(resource.RLIMIT_MEMLOCK)
        rep['rlimits'] = {'rtprio_soft': rt[0], 'rtprio_hard': rt[1], 'memlock_soft': ml[0]}
    rep['control_threads'] = collect_threads(root)
    if ping_count > 0:
        rep['ping'] = parse_ping(run(['ping', '-n', '-q', '-c', str(int(ping_count)), '-i', '0.2', '-W', '1', arm_ip]))
    return rep


# ---------------------------------------------------------------- findings

def findings(rep: dict[str, Any]) -> list[dict[str, str]]:
    out: list[dict[str, str]] = []

    def add(sev: str, what: str, fix: str) -> None:
        out.append({'severity': sev, 'finding': what, 'suggested_fix (not applied)': fix})

    iface = rep.get('iface') or '<iface>'
    if not rep.get('iface'):
        add('FAIL', f"no route/interface found for arm {rep.get('arm_ip')}", 'check cable / static IP 192.168.1.10/24 (README.md:46)')
    link = rep.get('link') or {}
    if link.get('operstate') not in (None, 'up'):
        add('FAIL', f"{iface} operstate={link.get('operstate')}", 'reseat the Ethernet cable')
    if (link.get('speed') or '').lstrip('-').isdigit() and int(link['speed']) < 1000:
        add('WARN', f"{iface} negotiated {link['speed']} Mb/s", f'check cable/port; `sudo ethtool -s {iface} autoneg on`')
    if link.get('duplex') not in (None, 'full'):
        add('WARN', f"{iface} duplex={link.get('duplex')}", 'half duplex causes collisions/retransmits; replace cable/switch')
    co = rep.get('coalesce') or {}
    if co.get('Adaptive RX') == 1 or co.get('rx-usecs', 0) > 50:
        add('WARN', f"RX interrupt coalescing rx-usecs={co.get('rx-usecs')} adaptive={co.get('Adaptive RX')}",
            f'`sudo ethtool -C {iface} adaptive-rx off rx-usecs 0` for the control NIC')
    if rep.get('eee_enabled'):
        add('WARN', 'Energy-Efficient Ethernet enabled (link sleeps; wake latency + some NICs stall for 100s of ms)',
            f'`sudo ethtool --set-eee {iface} eee off`')
    off = rep.get('offloads') or {}
    if off.get('large-receive-offload'):
        add('INFO', 'LRO on (batches small control packets)', f'`sudo ethtool -K {iface} lro off`')
    delta = rep.get('counter_delta') or {}
    bad = {k: v for k, v in delta.items() if k != 'rx_packets' and v > 0}
    if bad:
        add('WARN', f'NIC drop/error counters increased during sampling: {bad}', 'check ring size `ethtool -g`, cable, CPU starvation')
    irqs = rep.get('irqs') or []
    if irqs and rep.get('irqbalance_running'):
        add('WARN', f'irqbalance is running and may migrate NIC IRQs {[i["irq"] for i in irqs]}',
            'pin the NIC IRQ to one housekeeping core (`echo N | sudo tee /proc/irq/<irq>/smp_affinity_list`) and ban it from irqbalance')
    if not irqs and rep.get('iface'):
        add('INFO', f'no /proc/interrupts line names {iface} (shared or MSI-X naming)', 'inspect /proc/interrupts manually')
    k = rep.get('kernel') or {}
    ver = (k.get('version') or '') + ' ' + (k.get('release') or '')
    is_rt = 'PREEMPT_RT' in ver or k.get('realtime_flag') == '1'
    if not is_rt:
        add('WARN', f"kernel is not PREEMPT_RT ({(k.get('release') or '?')}; preempt={k.get('preempt_mode') or 'n/a'})",
            'for hard real-time use a PREEMPT_RT kernel, or at least boot with `preempt=full threadirqs`')
    if k.get('sched_rt_runtime_us') not in (None, '-1') and not is_rt:
        add('INFO', f"RT throttling active (sched_rt_runtime_us={k.get('sched_rt_runtime_us')})",
            'RT threads are throttled to 95% per second; a busy RT loop can be parked for up to 50 ms')
    govs = rep.get('cpu_governors') or []
    if govs and govs != ['performance']:
        add('WARN', f'CPU governor(s) {govs} (frequency ramp + deep C-states add wake latency)',
            '`sudo cpupower frequency-set -g performance` during lab runs')
    rl = rep.get('rlimits') or {}
    if rl and rl.get('rtprio_hard') == 0:
        add('WARN', 'RLIMIT_RTPRIO is 0: ros2_control cannot raise itself to SCHED_FIFO',
            'add `@realtime - rtprio 99` + `@realtime - memlock unlimited` in /etc/security/limits.d and join the group')
    thr = rep.get('control_threads') or []
    if not thr:
        add('INFO', 'no ros2_control / xarm threads found', 'run this while the real-arm launch (ros/start_real.sh) is up')
    elif not any(t['policy'] in ('SCHED_FIFO', 'SCHED_RR') for t in thr):
        add('WARN', f'all {len(thr)} ros2_control/xarm threads are SCHED_OTHER',
            'controller_manager falls back to SCHED_OTHER without RT permissions; see RLIMIT_RTPRIO finding')
    p = rep.get('ping')
    if p:
        if p.get('loss_pct', 0.0) > 0:
            add('WARN', f"{p['loss_pct']}% ICMP loss to the arm", 'check cable/switch; use a direct link')
        if p.get('max_ms', 0.0) > 20.0:
            add('WARN', f"ping max {p['max_ms']} ms (avg {p.get('avg_ms')} ms) to the arm",
                'latency spikes on the path itself; check EEE/coalescing/power management above')
    return out


def render(rep: dict[str, Any], fnd: list[dict[str, str]]) -> str:
    lines = [f"xArm RT diagnostic  arm={rep.get('arm_ip')}  iface={rep.get('iface')}  ({rep.get('stamp')})", '']
    for key in ('link', 'coalesce', 'eee_enabled', 'offloads', 'driver', 'counter_delta', 'irqs', 'irqbalance_running',
                'kernel', 'cpu_governors', 'rlimits', 'ping'):
        if key in rep:
            lines.append(f'  {key:20s} {json.dumps(rep[key])}')
    thr = rep.get('control_threads') or []
    lines.append(f'  control_threads      {len(thr)} found')
    for t in thr[:40]:
        lines.append(f"    {t['process']:18s} tid={t['tid']:<7d} {t['thread']:18s} {t['policy']:12s} prio={t['rt_priority']}")
    lines += ['', 'Findings (nothing was changed; fixes are suggestions only):']
    if not fnd:
        lines.append('  none')
    for f in fnd:
        lines.append(f"  [{f['severity']}] {f['finding']}\n         fix: {f['suggested_fix (not applied)']}")
    return '\n'.join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--arm-ip', default=os.environ.get('ARM_IP', DEFAULT_ARM_IP))
    ap.add_argument('--iface', default=None, help='override the NIC (default: route to --arm-ip)')
    ap.add_argument('--ping', type=int, default=20, help='ICMP echo count to the arm (0 = skip)')
    ap.add_argument('--sample-s', type=float, default=2.0, help='seconds between NIC counter samples')
    ap.add_argument('--json', default='', help='also write the full report to this JSON file')
    args = ap.parse_args(argv)
    if not sys.platform.startswith('linux'):
        print('Linux only.', file=sys.stderr)
        return 2
    rep = collect(args.arm_ip, ping_count=args.ping, sample_s=args.sample_s, iface=args.iface)
    fnd = findings(rep)
    rep['findings'] = fnd
    print(render(rep, fnd))
    if args.json:
        Path(args.json).write_text(json.dumps(rep, indent=2), encoding='utf-8')
    return 1 if any(f['severity'] == 'FAIL' for f in fnd) else 0


if __name__ == '__main__':
    sys.exit(main())

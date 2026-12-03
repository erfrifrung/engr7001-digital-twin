#!/usr/bin/env python3
"""Tests for the read-only xArm NIC/IRQ/RT diagnostic, run against a fake /proc + /sys tree."""
from __future__ import annotations

from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import xarm_rt_diag as d  # noqa: E402

COALESCE = """Coalesce parameters for enp3s0:
Adaptive RX: on  TX: off
rx-usecs: 100
rx-frames: 0
tx-usecs: 0
"""
EEE = "EEE settings for enp3s0:\n\tEEE status: enabled - active\n"
FEATURES = "Features for enp3s0:\ngeneric-receive-offload: on\nlarge-receive-offload: off [fixed]\n"
PING = ("--- 192.168.1.214 ping statistics ---\n20 packets transmitted, 19 received, 5% packet loss, time 3800ms\n"
        "rtt min/avg/max/mdev = 0.210/18.400/335.100/72.000 ms\n")
INTERRUPTS = ("           CPU0       CPU1       CPU2       CPU3\n"
              " 128:      12000          0        500          0  IR-PCI-MSI 1048576-edge      enp3s0\n"
              " 129:          5          0          0          0  IR-PCI-MSI 1048577-edge      nvme0q0\n")


def _stat(tid: int, comm: str, policy: int, prio: int) -> str:
    fields = ['S'] + ['0'] * 37          # fields 3..40
    fields[40 - 3] = str(prio)
    fields.append(str(policy))           # field 41
    fields += ['0', '0', '0']
    return f"{tid} ({comm}) " + ' '.join(fields)


def make_fake_root(tmp: Path, *, rt: bool = False, fifo: bool = False) -> Path:
    def w(rel: str, text: str) -> None:
        p = tmp / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text, encoding='utf-8')

    net = 'sys/class/net/enp3s0'
    w(f'{net}/speed', '100'); w(f'{net}/duplex', 'full'); w(f'{net}/operstate', 'up'); w(f'{net}/mtu', '1500')
    for k, v in {'rx_dropped': '7', 'rx_errors': '0', 'tx_errors': '0', 'rx_missed_errors': '0',
                 'rx_fifo_errors': '0', 'rx_packets': '1000'}.items():
        w(f'{net}/statistics/{k}', v)
    w('proc/interrupts', INTERRUPTS)
    w('proc/irq/128/smp_affinity_list', '0-3')
    w('proc/sys/kernel/osrelease', '6.8.0-49-generic' if not rt else '6.8.0-rt-amd64')
    w('proc/sys/kernel/version', '#49 SMP PREEMPT_DYNAMIC' if not rt else '#1 SMP PREEMPT_RT')
    w('proc/sys/kernel/sched_rt_runtime_us', '950000')
    w('proc/cmdline', 'BOOT_IMAGE=/vmlinuz quiet splash threadirqs isolcpus=3')
    w('sys/devices/system/cpu/cpu0/cpufreq/scaling_governor', 'powersave' if not rt else 'performance')
    w('sys/devices/system/cpu/cpu1/cpufreq/scaling_governor', 'powersave' if not rt else 'performance')
    w('proc/4242/comm', 'ros2_control_no'); w('proc/4242/cmdline', 'ros2_control_node\0--ros-args\0')
    w('proc/4242/task/4242/stat', _stat(4242, 'ros2_control_no', 1 if fifo else 0, 50 if fifo else 0))
    w('proc/4242/task/4250/stat', _stat(4250, 'xarm_report', 0, 0))
    w('proc/77/comm', 'irqbalance'); w('proc/77/cmdline', '/usr/sbin/irqbalance\0')
    w('proc/1/comm', 'systemd'); w('proc/1/cmdline', '/sbin/init\0')
    return tmp


def fake_runner(cmd: list[str]) -> str | None:
    if cmd[:2] == ['ip', '-o']:
        return '192.168.1.214 dev enp3s0 src 192.168.1.10 uid 1000 \\    cache'
    if cmd[:2] == ['ethtool', '-c']:
        return COALESCE
    if cmd[:2] == ['ethtool', '--show-eee']:
        return EEE
    if cmd[:2] == ['ethtool', '-k']:
        return FEATURES
    if cmd[:2] == ['ethtool', '-i']:
        return 'driver: r8169\nversion: 6.8\n'
    if cmd[0] == 'ping':
        return PING
    return None


def test_parsers():
    assert d.parse_route_dev('192.168.1.214 dev enp3s0 src 192.168.1.10') == 'enp3s0'
    assert d.parse_route_dev('') is None
    co = d.parse_ethtool_coalesce(COALESCE)
    assert co['rx-usecs'] == 100 and co['Adaptive RX'] == 1 and co['Adaptive TX'] == 0
    assert d.parse_ethtool_eee(EEE) is True and d.parse_ethtool_eee('EEE status: disabled') is False
    assert d.parse_ethtool_eee('Operation not supported') is None
    f = d.parse_ethtool_features(FEATURES)
    assert f['generic-receive-offload'] is True and f['large-receive-offload'] is False
    p = d.parse_ping(PING)
    assert p == {'loss_pct': 5.0, 'min_ms': 0.21, 'avg_ms': 18.4, 'max_ms': 335.1, 'mdev_ms': 72.0}
    irqs = d.parse_proc_interrupts(INTERRUPTS, 'enp3s0')
    assert [i['irq'] for i in irqs] == [128] and irqs[0]['busy_cpus'] == [0, 2]
    assert d.parse_cmdline_flags('quiet threadirqs isolcpus=3') == {'threadirqs': True, 'isolcpus': '3'}
    assert d.parse_task_stat(_stat(9, 'a (weird) name', 1, 80)) == ('a (weird) name', 1, 80)


def test_collect_and_findings_on_untuned_box(tmp_path):
    root = make_fake_root(tmp_path)
    rep = d.collect('192.168.1.214', root=root, run=fake_runner, ping_count=20, sample_s=0.0)
    assert rep['iface'] == 'enp3s0' and rep['link']['speed'] == '100'
    assert rep['irqbalance_running'] is True
    assert {t['thread'] for t in rep['control_threads']} == {'ros2_control_no', 'xarm_report'}
    assert all(t['policy'] == 'SCHED_OTHER' for t in rep['control_threads'])
    text = ' | '.join(f['finding'] for f in d.findings(rep))
    for needle in ('100 Mb/s', 'coalescing', 'Energy-Efficient', 'irqbalance', 'not PREEMPT_RT', 'governor',
                   'SCHED_OTHER', 'ICMP loss', 'ping max 335.1'):
        assert needle.lower() in text.lower() or needle in text, needle


def test_tuned_box_is_quiet(tmp_path):
    root = make_fake_root(tmp_path, rt=True, fifo=True)

    def tuned(cmd):
        if cmd[:2] == ['ethtool', '-c']:
            return 'Adaptive RX: off  TX: off\nrx-usecs: 0\n'
        if cmd[:2] == ['ethtool', '--show-eee']:
            return 'EEE status: disabled\n'
        if cmd[0] == 'ping':
            return '20 packets transmitted, 20 received, 0% packet loss\nrtt min/avg/max/mdev = 0.2/0.3/0.6/0.1 ms\n'
        return fake_runner(cmd)

    rep = d.collect('192.168.1.214', root=root, run=tuned, ping_count=20, sample_s=0.0)
    rep['link']['speed'] = '1000'
    rep['irqbalance_running'] = False
    sev = {f['severity'] for f in d.findings(rep)}
    assert 'FAIL' not in sev
    msgs = ' '.join(f['finding'] for f in d.findings(rep))
    assert 'PREEMPT_RT' not in msgs and 'SCHED_OTHER' not in msgs and 'governor' not in msgs


def test_no_route_is_fail_and_render_runs(tmp_path):
    rep = d.collect('10.9.9.9', root=tmp_path, run=lambda cmd: None, ping_count=0, sample_s=0.0)
    fnd = d.findings(rep)
    assert any(f['severity'] == 'FAIL' for f in fnd)
    assert 'Findings' in d.render(rep, fnd)


def test_script_is_read_only():
    """Guard: the tool must never issue a state-changing command itself."""
    src = (HERE / 'xarm_rt_diag.py').read_text(encoding='utf-8')
    code = src.split('def findings', 1)[0]           # everything that executes commands lives above findings()
    for forbidden in ("'-C'", "'-K'", "'-s'", '--set-eee', 'write_text(', "open(", 'tee ', 'sched_setscheduler', 'cpupower'):
        assert forbidden not in code, forbidden

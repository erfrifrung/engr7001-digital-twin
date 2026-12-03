"""Smoke test: the benchmark suite runs end-to-end on a handful of trials without ROS installed."""
import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def _load():
    spec = importlib.util.spec_from_file_location('grb', HERE / 'generate_report_benchmarks.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_suite_smoke(tmp_path):
    grb = _load()
    assert grb.main(['--trials', '4', '--jobs', '1', '--out', str(tmp_path), '--formats', 'png',
                     '--noise-px', '0.5']) == 0
    report = (tmp_path / 'REPORT_BENCHMARKS.md').read_text()
    for heading in ('## 1. Hand-eye', '## 2. Multi-camera', '## 3. Envelope'):
        assert heading in report
    meta = json.loads((tmp_path / 'run_metadata.json').read_text())
    assert set(meta['suites']) == {'calib', 'occlusion', 'envelope'}
    for f in ('calib_noise_trials.csv', 'occlusion_trials.csv', 'envelope_trials.csv'):
        assert (tmp_path / 'csv' / f).stat().st_size > 0


def test_envelope_scale_is_monotone_and_never_accelerates():
    grb = _load()
    c = grb.envelope_cfg(True)
    vals = [grb.envelope_scale(d / 1000.0, 1.0, c) for d in range(0, 60, 2)]
    assert all(0.0 < v <= 1.0 for v in vals)
    assert all(b >= a for a, b in zip(vals, vals[1:]))

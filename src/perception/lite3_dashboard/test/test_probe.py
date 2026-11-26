"""D-A3: the status probes, run in a local bash against a fake log folder."""

import os
import subprocess

from lite3_dashboard.core import probe


def _bash(script, cwd=None):
    return subprocess.run(['bash', '-c', script], capture_output=True, text=True,
                          timeout=20, cwd=cwd).stdout


def test_fast_probe_live_stack(tmp_path):
    logs = tmp_path / 'mn_logs'
    logs.mkdir()
    sleeper = subprocess.Popen(['sleep', '30'])
    try:
        (logs / 'stack.pid').write_text(str(sleeper.pid))
        (logs / 'rec.pid').write_text('999999999')     # stale pid file
        (logs / 'launch_20261126_090000.log').write_text(
            '[x]: arena frame published\n[y]: Nav2 active\n')
        ai = tmp_path / 'ai'
        ai.write_text('1')
        s = probe.parse_fast(_bash(probe.fast_probe(str(logs), str(ai))))
    finally:
        sleeper.kill()
    assert s.nav is True and s.rec is False and s.perception is False
    assert s.ai is True and s.ready is True
    assert s.nav_since_boot is True
    assert s.cpu_pct is not None and 0 <= s.cpu_pct <= 100
    assert '/' in s.mem and s.load is not None


def test_fast_probe_nothing_started(tmp_path):
    logs = tmp_path / 'mn_logs'
    logs.mkdir()
    s = probe.parse_fast(_bash(probe.fast_probe(str(logs), str(tmp_path / 'none'))))
    assert s.nav is False and s.ai is False and s.ready is False
    assert s.nav_since_boot is False


def test_fast_probe_log_older_than_boot(tmp_path):
    logs = tmp_path / 'mn_logs'
    logs.mkdir()
    old = logs / 'launch_20200101_000000.log'
    old.write_text('Nav2 active\n')
    os.utime(old, (0, 0))
    s = probe.parse_fast(_bash(probe.fast_probe(str(logs), str(tmp_path / 'none'))))
    assert s.nav_since_boot is False


def test_slow_probe(tmp_path):
    logs = tmp_path / 'mn_logs'
    logs.mkdir()
    (logs / 'perception_1.log').write_text(
        '[scoring_client]: scoring: DRY RUN, nothing is sent\n')
    repo = os.path.dirname(os.path.abspath(__file__))
    # Port 9 (discard) on localhost: no HTTP answer within the timeout.
    out = _bash(probe.slow_probe('http://127.0.0.1:9/health', 'http://127.0.0.1:9/h',
                                 1, str(logs)), cwd=repo)
    s = probe.parse_slow(out)
    assert len(s.commit) >= 7
    assert s.scoring_mode == 'dry'
    assert probe.http_ok(s.vlm_http) is False      # 000: no answer
    assert s.scoring_arena == ''                   # older log: no arena
    (logs / 'perception_2.log').write_text(
        '[scoring_client]: scoring_client started (http://x/task_report_B); '
        'arena=B http://x/task_report_B; group g\n')
    s = probe.parse_slow(_bash(probe.slow_probe('', '', 1, str(logs)), cwd=repo))
    assert s.scoring_mode == 'live'
    assert s.scoring_arena == 'B'


def test_unknown_output_is_unknown():
    for text in ('', 'garbage\n\x00\n', 'Permission denied (publickey).',
                 'nav=maybe\ncpu=lots\ndirty=x\nscoring_mode=perhaps'):
        f = probe.parse_fast(text)
        assert f.nav is None and f.cpu_pct is None and f.nav_since_boot is None
        s = probe.parse_slow(text)
        assert s.scoring_mode == 'unknown' and s.dirty is None
        assert s.scoring_arena == ''
    assert probe.parse_slow('scoring_arena=AB').scoring_arena == ''


def test_http_ok():
    assert probe.http_ok('200') is True
    assert probe.http_ok('000') is False
    assert probe.http_ok('503') is False
    assert probe.http_ok('') is None

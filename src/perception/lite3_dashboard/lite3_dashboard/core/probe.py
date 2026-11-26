"""
Status probes run on the robot over ssh, and their parsers.

The probes print key=value lines themselves, so the dashboard does not depend
on the wording of rr status. They read run_robot.sh's pid files, launch logs
and AI state file (src/mission_nav/tools/run_robot.sh); if those paths change
there, update the probe here.
"""

from dataclasses import dataclass
import shlex
from typing import Dict, Optional


def _home_path(path: str) -> str:
    if path.startswith('~/'):
        return '"$HOME"/' + shlex.quote(path[2:])
    return shlex.quote(path)


def fast_probe(logs_dir: str, ai_state_file: str) -> str:
    """Return the script for the frequent probe: stacks, AI file, load."""
    logs = _home_path(logs_dir)
    ai = _home_path(ai_state_file)
    return '\n'.join([
        f'L={logs}',
        'alive() { [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null && echo 1 || echo 0; }',
        'echo nav=$(alive "$L/stack.pid")',
        'echo perception=$(alive "$L/perception.pid")',
        'echo cameras=$(alive "$L/side_cameras.pid")',
        'echo rec=$(alive "$L/rec.pid")',
        f'echo ai=$(cat {ai} 2>/dev/null || echo 0)',
        # Our stack has published since boot if a launch log is newer than the
        # boot: the domain bridge's QoS is then set by us (plan 3.3).
        'B=$(uptime -s 2>/dev/null)',
        'N=$(find "$L" -maxdepth 1 -name "launch_*.log" -newermt "$B" 2>/dev/null | wc -l)',
        'echo nav_since_boot=$([ -n "$B" ] && [ "$N" -gt 0 ] && echo 1 || echo 0)',
        'F=$(ls -t "$L"/launch_*.log 2>/dev/null | head -1)',
        'echo ready=$([ -n "$F" ] && grep -q "Nav2 active" "$F" '
        '&& grep -q "arena frame published" "$F" && echo 1 || echo 0)',
        "echo cpu=$(top -bn1 | awk -F',' '/Cpu\\(s\\)/{for(i=1;i<=NF;i++)"
        " if($i ~ / id/){gsub(/[^0-9.]/,\"\",$i); print 100-$i}}')",
        "echo mem=$(free -m | awk '/^Mem:/{print $3\"/\"$2}')",
        "echo load=$(cut -d' ' -f1 /proc/loadavg)",
    ])


def slow_probe(vlm_url: str, scoring_url: str, timeout_s: float, logs_dir: str) -> str:
    """Return the script for the slow probe: commit, servers, scoring mode."""
    logs = _home_path(logs_dir)
    t = f'{float(timeout_s):g}'
    curl = 'curl -s -o /dev/null -m ' + t + " -w '%{http_code}'"
    return '\n'.join([
        f'L={logs}',
        'echo commit=$(git log -1 --format=%h 2>/dev/null)',
        "echo dirty=$(git status --short 2>/dev/null | grep -vc '^??')",
        f'echo vlm=$({curl} {shlex.quote(vlm_url)})',
        f'echo scoring=$({curl} {shlex.quote(scoring_url)})',
        'P=$(ls -t "$L"/perception_*.log 2>/dev/null | head -1)',
        'if [ -z "$P" ]; then echo scoring_mode=unknown;'
        ' elif grep -q "DRY RUN, nothing is sent" "$P"; then echo scoring_mode=dry;'
        ' elif grep -q "scoring" "$P"; then echo scoring_mode=live;'
        ' else echo scoring_mode=unknown; fi',
        # scoring_client logs "arena=A" (or "arena=-") when it starts.
        'echo scoring_arena=$([ -n "$P" ] && grep -o "arena=[A-Z-]" "$P"'
        ' | tail -1 | cut -d= -f2)',
    ])


def parse_kv(text: str) -> Dict[str, str]:
    """Parse key=value lines; other lines are ignored, the last value wins."""
    out = {}
    for line in text.splitlines():
        if '=' not in line:
            continue
        k, v = line.split('=', 1)
        k = k.strip()
        if k and k.replace('_', '').isalnum():
            out[k] = v.strip()
    return out


def _flag(d: Dict[str, str], key: str) -> Optional[bool]:
    v = d.get(key)
    if v == '1':
        return True
    if v == '0':
        return False
    return None


def _float(d: Dict[str, str], key: str) -> Optional[float]:
    try:
        return float(d[key])
    except (KeyError, ValueError):
        return None


@dataclass
class FastStatus:
    """Result of the fast probe; None means unknown."""

    nav: Optional[bool] = None
    perception: Optional[bool] = None
    cameras: Optional[bool] = None
    rec: Optional[bool] = None
    ai: Optional[bool] = None
    nav_since_boot: Optional[bool] = None
    ready: Optional[bool] = None
    cpu_pct: Optional[float] = None
    mem: str = ''
    load: Optional[float] = None


@dataclass
class SlowStatus:
    """Result of the slow probe; empty or None means unknown."""

    commit: str = ''
    dirty: Optional[int] = None
    vlm_http: str = ''
    scoring_http: str = ''
    scoring_mode: str = 'unknown'
    scoring_arena: str = ''        # endpoint in use: A, B, or '' if unknown


def parse_fast(text: str) -> FastStatus:
    """Parse the fast probe's output."""
    d = parse_kv(text)
    return FastStatus(
        nav=_flag(d, 'nav'), perception=_flag(d, 'perception'),
        cameras=_flag(d, 'cameras'), rec=_flag(d, 'rec'), ai=_flag(d, 'ai'),
        nav_since_boot=_flag(d, 'nav_since_boot'), ready=_flag(d, 'ready'),
        cpu_pct=_float(d, 'cpu'), mem=d.get('mem', ''), load=_float(d, 'load'))


def parse_slow(text: str) -> SlowStatus:
    """Parse the slow probe's output."""
    d = parse_kv(text)
    dirty = d.get('dirty', '')
    mode = d.get('scoring_mode', 'unknown')
    arena = d.get('scoring_arena', '')
    return SlowStatus(
        commit=d.get('commit', ''),
        dirty=int(dirty) if dirty.isdigit() else None,
        vlm_http=d.get('vlm', ''), scoring_http=d.get('scoring', ''),
        scoring_mode=mode if mode in ('dry', 'live', 'unknown') else 'unknown',
        scoring_arena=arena if len(arena) == 1 and arena.isupper() else '')


def http_ok(code: str) -> Optional[bool]:
    """Return True for a 2xx code, False for no answer or an error, None if unknown."""
    if not code:
        return None
    return code.startswith('2')

"""CPU and memory of processes from /proc (Linux), for resource checks."""

from dataclasses import dataclass, field
import os
from typing import Dict, Iterable, List, Optional, Sequence


@dataclass
class ProcSample:
    """One reading of a process."""

    pid: int
    name: str
    cpu_ticks: int          # utime + stime
    rss_kb: int
    pss_kb: Optional[int]   # None if smaps_rollup is unreadable


@dataclass
class ProcSummary:
    """Accumulated readings of one process."""

    pid: int
    name: str
    cpu_percent: List[float] = field(default_factory=list)
    rss_kb: List[int] = field(default_factory=list)
    pss_kb: List[int] = field(default_factory=list)


def parse_stat_ticks(stat: str) -> int:
    """Return utime + stime from the text of /proc/<pid>/stat."""
    # The command name is in parentheses and may contain spaces.
    rest = stat[stat.rindex(')') + 2:].split()
    # rest[0] is field 3 (state); utime and stime are fields 14 and 15.
    return int(rest[11]) + int(rest[12])


def parse_kb_field(text: str, key: str) -> Optional[int]:
    """Return a 'Key:   123 kB' value from /proc status or smaps text."""
    for line in text.splitlines():
        if line.startswith(key + ':'):
            return int(line.split()[1])
    return None


def cmdline_name(cmdline: bytes) -> str:
    """Short readable name from /proc/<pid>/cmdline (NUL-separated)."""
    parts = [p.decode(errors='replace') for p in cmdline.split(b'\0') if p]
    if not parts:
        return ''
    # For 'python3 /path/to/script', show the script.
    exe = os.path.basename(parts[0])
    if exe.startswith('python') and len(parts) > 1:
        return os.path.basename(parts[1])
    return exe


def matches(cmdline: bytes, patterns: Sequence[str]) -> bool:
    """Return True if any pattern is a substring of the command line."""
    text = cmdline.replace(b'\0', b' ').decode(errors='replace')
    return any(p in text for p in patterns)


def cpu_percent(ticks_before: int, ticks_after: int, wall_s: float,
                clk_tck: int) -> float:
    """CPU use over an interval, in percent of one core."""
    if wall_s <= 0:
        return 0.0
    return 100.0 * (ticks_after - ticks_before) / clk_tck / wall_s


def read_sample(pid: int, proc_root: str = '/proc') -> Optional[ProcSample]:
    """Read one process; None if it has exited or is unreadable."""
    base = os.path.join(proc_root, str(pid))
    try:
        with open(os.path.join(base, 'stat'), 'r') as f:
            ticks = parse_stat_ticks(f.read())
        with open(os.path.join(base, 'status'), 'r') as f:
            rss = parse_kb_field(f.read(), 'VmRSS') or 0
        with open(os.path.join(base, 'cmdline'), 'rb') as f:
            name = cmdline_name(f.read())
    except (OSError, ValueError, IndexError):
        return None
    pss = None
    try:
        with open(os.path.join(base, 'smaps_rollup'), 'r') as f:
            pss = parse_kb_field(f.read(), 'Pss')
    except OSError:
        pass
    return ProcSample(pid, name, ticks, rss, pss)


def find_pids(patterns: Sequence[str], proc_root: str = '/proc',
              exclude: Iterable[int] = ()) -> List[int]:
    """Pids whose command line contains any of the patterns."""
    skip = set(exclude)
    pids = []
    for entry in os.listdir(proc_root):
        if not entry.isdigit() or int(entry) in skip:
            continue
        try:
            with open(os.path.join(proc_root, entry, 'cmdline'), 'rb') as f:
                if matches(f.read(), patterns):
                    pids.append(int(entry))
        except OSError:
            continue
    return sorted(pids)


def summarise(summaries: Dict[int, ProcSummary]) -> List[str]:
    """Lines with mean and peak CPU and peak memory, plus a total."""
    lines = []
    total_cpu_mean = 0.0
    total_rss_peak = 0
    total_pss_peak = 0
    for s in sorted(summaries.values(), key=lambda s: s.name):
        cpu_mean = (sum(s.cpu_percent) / len(s.cpu_percent)
                    if s.cpu_percent else 0.0)
        cpu_peak = max(s.cpu_percent, default=0.0)
        rss_peak = max(s.rss_kb, default=0)
        pss_peak = max(s.pss_kb, default=0)
        total_cpu_mean += cpu_mean
        total_rss_peak += rss_peak
        total_pss_peak += pss_peak
        lines.append(
            f'{s.name:<32} pid={s.pid:<7} cpu_mean={cpu_mean:6.1f}% '
            f'cpu_peak={cpu_peak:6.1f}% rss_peak={rss_peak / 1024:7.1f}MB '
            f'pss_peak={pss_peak / 1024:7.1f}MB')
    lines.append(
        f'{"TOTAL":<32} {"":<11} cpu_mean={total_cpu_mean:6.1f}% '
        f'{"":<17} rss_peak={total_rss_peak / 1024:7.1f}MB '
        f'pss_peak={total_pss_peak / 1024:7.1f}MB')
    return lines

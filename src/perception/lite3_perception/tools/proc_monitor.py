#!/usr/bin/env python3
"""
Sample CPU and memory of processes matching command-line patterns.

CPU is in percent of one core. PSS (proportional set size) splits shared
pages between processes, so the PSS total is the better "RAM used" figure;
the RSS total double-counts shared libraries.

Usage:
  python3 tools/proc_monitor.py detector_node v4l2_camera_node --duration 120
"""

import argparse
import os
import time
from typing import Dict

from lite3_perception.core.proc_stats import (
    cpu_percent, find_pids, ProcSummary, read_sample, summarise)


def main() -> None:
    """Sample until the duration ends or Ctrl-C."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('patterns', nargs='+',
                        help='substrings of the process command line')
    parser.add_argument('--interval', type=float, default=1.0)
    parser.add_argument('--duration', type=float, default=60.0)
    args = parser.parse_args()

    clk_tck = os.sysconf('SC_CLK_TCK')
    me = os.getpid()
    last: Dict[int, tuple] = {}            # pid -> (ticks, monotonic time)
    summaries: Dict[int, ProcSummary] = {}
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            now = time.monotonic()
            for pid in find_pids(args.patterns, exclude=[me]):
                sample = read_sample(pid)
                if sample is None:
                    continue
                s = summaries.setdefault(pid, ProcSummary(pid, sample.name))
                s.rss_kb.append(sample.rss_kb)
                if sample.pss_kb is not None:
                    s.pss_kb.append(sample.pss_kb)
                if pid in last:
                    ticks, t = last[pid]
                    s.cpu_percent.append(cpu_percent(
                        ticks, sample.cpu_ticks, now - t, clk_tck))
                last[pid] = (sample.cpu_ticks, now)
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    if not summaries:
        print('no matching processes')
        return
    for line in summarise(summaries):
        print(line)


if __name__ == '__main__':
    main()

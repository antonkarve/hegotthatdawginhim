"""
P3 Q3 and Q5: QR stops from a walk_cells replay against truth.yaml.

Q3 pass: every 10 cm code in view of a side camera at a centre stop
(offset 0 or not given) decodes to its true text at least once by the
full-frame scan (the COCO model has no qr_code class, so the crop path is
idle); off-centre and front-camera results are printed; no decode anywhere
in the bag gives a text that is not in truth.yaml. Only 10 cm codes are
gated (Anton, 2026-11-24; the walks have no 15 cm code).

Q5: the scan cost per camera from qr_reader's stats lines in the launch
log, flagged above 25% of one core at the configured scan rates.

Environment as test_bag_cells.py (LITE3_BAG_WALK_CELLS, LITE3_TRUTH,
LITE3_REPLAY_CACHE). A skip does not pass the gate.
"""

import os
import re

from _bag_gate import qr_setup
from lite3_perception.core.bag_eval import qr_stops
import yaml

SIDE = ('left', 'right')
SIZES = (10.0,)
MAX_CORE_SHARE = 0.25
STATS_RE = re.compile(r'(\w+): scan [\d.]+ Hz ([\d.]+) ms')


def test_bag_qr_stops():
    """Q3: every side-camera centre sighting decodes; no wrong text."""
    truth, records, _ = qr_setup('P3 Q3')
    sightings, wrong = qr_stops(truth, records)
    for s in sightings:
        kind = 'centre' if s.centre else f'offset {s.offset_m:g} m'
        print(f'{s.stop_t[0]:6.1f}-{s.stop_t[1]:6.1f} s {s.code_id}@'
              f'{s.camera} ({s.size_cm} cm, {kind}): {s.decodes} decodes; '
              f'texts {dict(s.texts)}')
    print(f'{len(records)} decodes in the bag; wrong texts: {dict(wrong)}')
    gated = [s for s in sightings if s.camera in SIDE and s.centre
             and s.size_cm in SIZES]
    missed = [f'{s.code_id}@{s.camera} at {s.stop_t[0]:g} s'
              for s in gated if not s.found]
    sizes = {s.size_cm for s in gated}
    assert gated, 'no side-camera centre sightings of 10 cm codes'
    assert not wrong, f'decodes with texts not in truth.yaml: {dict(wrong)}'
    assert not missed, f'not decoded: {missed}'
    assert set(SIZES) <= sizes, f'sizes covered {sorted(sizes)}'


def test_bag_qr_scan_cost():
    """Q5: ms per scanned frame per camera, against 25% of one core."""
    _, _, launch_log = qr_setup('P3 Q5')
    if not launch_log or not os.path.isfile(launch_log):
        import pytest
        pytest.skip('set LITE3_REPLAY_CACHE so the launch log is kept')
    ms = {}
    with open(launch_log) as f:
        for line in f:
            if 'qr_reader:' not in line:
                continue
            for cam, value in STATS_RE.findall(line):
                if float(value) > 0:
                    ms.setdefault(cam, []).append(float(value))
    share = os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), 'config', 'perception.yaml')
    with open(share) as f:
        p = yaml.safe_load(f)['qr_reader']['ros__parameters']
    rates = dict(zip(p['scan_cameras'], p['scan_rate_hz']))
    assert ms, 'no qr_reader stats lines in the launch log'
    total = 0.0
    for cam, values in sorted(ms.items()):
        mean = sum(values) / len(values)
        load = mean / 1000.0 * rates[cam]
        total += load
        print(f'{cam}: {mean:.1f} ms per frame at {rates[cam]:g} Hz = '
              f'{100 * load:.1f}% of one core')
    print(f'all cameras: {100 * total:.1f}% of one core (flag above '
          f'{100 * MAX_CORE_SHARE:.0f}%)')
    assert total <= MAX_CORE_SHARE

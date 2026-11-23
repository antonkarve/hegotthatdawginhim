"""
P8 (added): hints from a walk_cells replay against truth.yaml.

Pass: every stairs, terrain and curtain feature in truth.yaml gets hints
with exactly one hint_id, with the right kind and cell (a curtain: its
near/far pair, in the order seen from the robot's side, both orders if the
walk approached it from both sides); no hint matches no feature. Only hints
inside the truth's pose_valid_s count. Hints are read from the replay
cache, so the replay must have run on code that records them.
Environment as test_bag_cells.py (LITE3_BAG_WALK_CELLS, LITE3_TRUTH,
LITE3_REPLAY_CACHE). A skip does not pass the gate.
"""

import os

from _bag_gate import _replay, _truth_or_skip
from lite3_perception.core.bag_eval import hint_check
import pytest


def test_bag_hints():
    """One stable hint_id per feature, right kind and cells, no extras."""
    truth = _truth_or_skip('P8 hints')
    cache = os.environ.get('LITE3_REPLAY_CACHE', '')
    if not cache:
        pytest.skip('set LITE3_REPLAY_CACHE (hints are read from it; a '
                    'skip does not pass the gate)')
    _replay(truth)
    from lite3_perception.replay import load_hints
    hints = load_hints(cache)
    results, false = hint_check(truth, hints)
    print(f'{len(hints)} hint messages, {len({h.hint_id for h in hints})} '
          f'hint ids')
    failures = []
    for r in results:
        print(f'  {r.feature_id} {r.kind}: ids {list(r.hint_ids)}, pairs '
              f'{[list(map(list, p)) for p in r.orders]}')
        if not r.ok:
            failures.append(f'{r.feature_id}: {len(r.hint_ids)} hint ids')
    for h in sorted({(h.hint_id, h.kind, h.near, h.far) for h in false}):
        print(f'  false hint {h}')
    if false:
        failures.append(f'{len({h.hint_id for h in false})} hint ids match '
                        f'no feature')
    assert results, 'no features in truth.yaml'
    assert not failures, '; '.join(failures)

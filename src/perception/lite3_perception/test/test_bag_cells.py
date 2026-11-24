"""
P2 H2: survivor cells, from a walk_cells replay against truth.yaml.

Pass: every print in view at the survivor stops has a valid persistent
survivor track on its camera assigned to its true cell (target), and the
stops cover at least 6 prints over at least 4 cells. A valid track is one
that casts a survivor vote: at least one valid, positioned detection, as
the reporter votes (owner decision 2026-11-24, was "most detections
valid"); its cell is the one most of its votes point to. Stops after the
truth's pose_valid_s are left out (no arena pose).

Environment: LITE3_BAG_WALK_CELLS (bag), LITE3_TRUTH (default
<bag>/truth.yaml), LITE3_REPLAY_CACHE (optional JSON-lines cache of the
replay, shared with test_bag_people.py). Run with ROS_LOCALHOST_ONLY=1 and
a ROS_DOMAIN_ID no live system uses. A skip does not pass the gate.
"""

from _bag_gate import gate_setup
from lite3_perception.core.bag_eval import survivor_cells

MIN_PRINTS = 6
MIN_CELLS = 4


def test_bag_survivor_cells():
    """Every print in the survivor stops is found in its true cell."""
    truth, records, tracking, pitch, threshold, bias = gate_setup('H2')
    results = survivor_cells(truth, records, tracking, pitch, threshold,
                             bias)
    for r in results:
        print(f'{r.stop_t[0]:6.1f}-{r.stop_t[1]:6.1f} s {r.print_id}@'
              f'{r.camera} true {r.true_cell}: '
              f'{"FOUND" if r.found else "missed"}, track cells '
              f'{r.track_cells}')
    prints = {r.print_id for r in results}
    cells = {r.true_cell for r in results}
    missed = [f'{r.print_id}@{r.camera} at {r.stop_t[0]:g} s'
              for r in results if not r.found]
    print(f'{len(results) - len(missed)} of {len(results)} found; '
          f'{len(prints)} prints over {len(cells)} cells')
    assert results, 'no prints in view at survivor stops with a valid pose'
    assert not missed, f'missed: {missed}'
    assert len(prints) >= MIN_PRINTS and len(cells) >= MIN_CELLS, (
        f'{len(prints)} prints over {len(cells)} cells; the gate needs '
        f'{MIN_PRINTS} over {MIN_CELLS}')

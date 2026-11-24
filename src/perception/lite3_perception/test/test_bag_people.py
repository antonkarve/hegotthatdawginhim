"""
P2 H3: people outside, from a walk_cells replay against truth.yaml.

Pass, at every people stop with a valid pose: every valid persistent
survivor track matches a print in view (same camera, median range within
0.3 m of the print's true distance), so no real person is accepted; every
print at 0.5-3 m has a valid track; and every print in view has its
distance in truth.yaml (otherwise the stop cannot be judged). A valid
track casts a survivor vote (at least one valid, positioned detection, as
the reporter votes; owner decision 2026-11-24, was "most detections valid").

Environment as test_bag_cells.py. A skip does not pass the gate.
"""

from _bag_gate import gate_setup
from lite3_perception.core.bag_eval import people_outside


def test_bag_people_outside():
    """No real person accepted; every near print kept."""
    truth, records, tracking, pitch, threshold, bias = gate_setup('H3')
    results = people_outside(truth, records, tracking, pitch, threshold,
                             bias)
    failures = []
    for r in results:
        valid = [t for t in r.tracks if t.is_valid]
        print(f'{r.stop_t[0]:6.1f}-{r.stop_t[1]:6.1f} s: {len(r.tracks)} '
              f'tracks, {len(valid)} valid; false {len(r.false_tracks)}, '
              f'missed {r.missed_prints}, unchecked {r.unchecked_prints}')
        for t in r.tracks:
            print(f'    {t.camera}#{t.track_id}: {t.detections} dets, '
                  f'valid {t.valid}, positioned {t.positioned}, range '
                  f'{t.range_m:.2f}, xy {t.xy}, cell {t.cell}, '
                  f'rejected {dict(t.reasons)}')
        failures += [f'{r.stop_t[0]:g} s: valid track {t.camera}#'
                     f'{t.track_id} at {t.range_m:.2f} m matches no print'
                     for t in r.false_tracks]
        failures += [f'{r.stop_t[0]:g} s: missed {p}' for p in r.missed_prints]
        failures += [f'{r.stop_t[0]:g} s: no distance for {p}'
                     for p in r.unchecked_prints]
    assert results, 'no people stops with a valid pose'
    assert not failures, '; '.join(failures)

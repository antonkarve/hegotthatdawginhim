"""One feature of a kind: the candidate with the most evidence (core/evidence.py)."""

from lite3_mission.core.evidence import SingleFeature


def test_first_is_kept_then_the_strongest():
    f = SingleFeature()
    assert f.add('a', 0.7) == (True, None)
    assert f.add('b', 0.9) == (True, 'a')       # 0.9 > 0.7
    assert f.add('a', 0.3) == (True, 'b')       # 1.0 > 0.9
    assert f.kept == 'a'


def test_replaced_only_when_overtaken():
    f = SingleFeature()
    f.add('a', 0.8)
    assert f.add('b', 0.8) == (False, 'a')      # equal: kept
    assert f.add('b', 0.1) == (True, 'a')       # 0.9 > 0.8
    assert f.kept == 'b'


def test_frozen_keeps_but_counts():
    f = SingleFeature()
    f.add('a', 0.6)
    assert f.add('b', 0.9, frozen=True) == (False, 'a')
    assert f.kept == 'a' and f.evidence['b'] == 0.9
    assert f.add('b', 0.1) == (True, 'a')


def test_run4_stairs_sequence_keeps_the_real_stairs():
    # Run4, 25 Nov: hint 1 for (2, -1) (real) 1-113 s, hint 12 for (2, -2)
    # (false) 112-122 s, last; confidences as recorded (accepted >= 0.6).
    f = SingleFeature()
    for _ in range(30):
        f.add((2, -1), 0.75)
    for _ in range(12):
        f.add((2, -2), 0.7)
    assert f.kept == (2, -1)


def test_run2_curtain_blocks():
    # Run2: id 2 (west side) 19 sightings, id 6 (south side) 95 sightings.
    west, south = ((1, -2), (2, -2)), ((2, -3), (2, -2))
    f = SingleFeature()
    for _ in range(6):
        f.add(west, 0.8)
    for _ in range(73):
        f.add(south, 0.85)
    for _ in range(13):
        f.add(west, 0.85)
    assert f.kept == south

"""Tests for core/hints.py: hint identity, freshness, validity (P3 G1)."""

from lite3_mission.core.hints import (
    Hint, HintStore, KIND_CURTAIN, KIND_FINAL_BOUNDARY, KIND_SLOTS,
    KIND_STAIRS, KIND_UNEVEN_TERRAIN, valid)


def hint(hid=1, kind=KIND_CURTAIN, near=(0, 0), far=(1, 0), stamp=10.0,
         conf=0.8):
    return Hint(hid, kind, near, far, (0.51, 0.0), conf, stamp)


def test_validity():
    assert valid(hint()) == ''
    assert valid(hint(far=(1, 1))) != ''
    assert valid(hint(kind=KIND_STAIRS, far=(0, 0))) == ''
    assert valid(hint(kind=KIND_STAIRS, far=(1, 0))) != ''
    assert valid(hint(kind=9)) != ''
    assert valid(hint(conf=1.5)) != ''


def test_merge_by_id_newest_stamp_wins():
    st = HintStore(1.0)
    assert st.add(hint(stamp=10.0)) == 'new'
    assert st.add(hint(stamp=10.5)) == 'updated'
    assert st.add(hint(stamp=10.2)) == 'stale'
    assert len(st) == 1
    assert st.add(hint(hid=2, stamp=10.0)) == 'new'
    assert len(st) == 2


def test_curtain_freshness_uses_frame_stamp():
    st = HintStore(1.0)
    st.add(hint(stamp=10.0))
    assert [h.hint_id for h in st.fresh_curtains(10.9)] == [1]
    assert st.fresh_curtains(11.1) == []
    assert st.fresh_curtains(9.0) == []           # stamp in the future


def test_stairs_kept_whatever_age_and_terrain_cells():
    st = HintStore(1.0)
    st.add(hint(hid=5, kind=KIND_STAIRS, near=(2, 3), far=(2, 3), stamp=1.0))
    st.add(hint(hid=6, kind=KIND_UNEVEN_TERRAIN, near=(1, 1), far=(1, 1)))
    assert [h.hint_id for h in st.stairs_candidates()] == [5]
    assert st.terrain_cells() == [(1, 1)]
    assert st.add(hint(hid=7, far=(2, 0))) == 'curtain cells not adjacent'


def test_slots_and_final_boundary_hints():
    # docs/SPEC.md 7.2 and 7.3 (2026-11-25): slots as terrain, one cell;
    # the final boundary between the final cell and the cell beyond.
    assert valid(hint(kind=KIND_SLOTS, far=(0, 0))) == ''
    assert valid(hint(kind=KIND_SLOTS, far=(1, 0))) != ''
    assert valid(hint(kind=KIND_FINAL_BOUNDARY, far=(0, 1))) == ''
    assert valid(hint(kind=KIND_FINAL_BOUNDARY, far=(0, 0))) != ''
    assert valid(hint(kind=KIND_FINAL_BOUNDARY, far=(1, 1))) != ''
    st = HintStore(1.0)
    st.add(hint(hid=1, kind=KIND_UNEVEN_TERRAIN, near=(2, 0), far=(2, 0)))
    st.add(hint(hid=2, kind=KIND_SLOTS, near=(1, 1), far=(1, 1)))
    st.add(hint(hid=3, kind=KIND_FINAL_BOUNDARY, near=(3, 1), far=(4, 1)))
    assert st.terrain_cells() == [(1, 1), (2, 0)]
    assert st.fresh_curtains(10.0) == []


def test_kinds_match_the_contract_message():
    # docs/SPEC.md 7.2: core/hints.py keeps plain copies of the constants.
    from lite3_interfaces.msg import Hint as HintMsg
    assert (HintMsg.KIND_CURTAIN, HintMsg.KIND_STAIRS,
            HintMsg.KIND_UNEVEN_TERRAIN, HintMsg.KIND_SLOTS,
            HintMsg.KIND_FINAL_BOUNDARY) == (
        KIND_CURTAIN, KIND_STAIRS, KIND_UNEVEN_TERRAIN, KIND_SLOTS,
        KIND_FINAL_BOUNDARY)

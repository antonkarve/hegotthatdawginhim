"""Shared set-up for the truth.yaml bag gate tests (P2 H2, H3; P3 Q3)."""

import os

from ament_index_python.packages import get_package_share_directory
from lite3_perception.core.cells import load_cell_pitch
from lite3_perception.core.competition import load_competition
from lite3_perception.core.truth import load_truth
import pytest
import yaml

SHARE = get_package_share_directory('lite3_perception')
ARENA_YAML = os.path.join(get_package_share_directory('lite3_bringup'),
                          'config', 'arena.yaml')


def _truth_or_skip(gate: str):
    """Load the bag's truth.yaml, or skip with the reason."""
    bag = os.environ.get('LITE3_BAG_WALK_CELLS', '')
    truth_path = os.environ.get('LITE3_TRUTH', '')
    if not bag or not os.path.isdir(bag):
        pytest.skip(f'set LITE3_BAG_WALK_CELLS to the walk_cells bag '
                    f'(a skip does not pass the gate, {gate})')
    if not truth_path:
        truth_path = os.path.join(bag, 'truth.yaml')
    if not os.path.isfile(truth_path):
        pytest.skip(f'set LITE3_TRUTH to the bag\'s truth.yaml '
                    f'(a skip does not pass the gate, {gate})')
    comp = load_competition(os.path.join(SHARE, 'config', 'competition.yaml'))
    truth = load_truth(truth_path, comp.vocab, [t.task_id for t in comp.tasks])
    if truth.layout != 'B':
        print(f'NOTE: layout {truth.layout}: a development run, not a gate '
              f'run (gates run on walk_cells_B, spec 15)')
    return truth


def truth_path() -> str:
    """LITE3_TRUTH, or truth.yaml in the bag directory."""
    return os.environ.get('LITE3_TRUTH', '') or os.path.join(
        os.environ.get('LITE3_BAG_WALK_CELLS', ''), 'truth.yaml')


def _replay(truth):
    from lite3_perception.replay import cached_replay, walk_extrinsics
    return cached_replay(os.environ['LITE3_BAG_WALK_CELLS'], truth.arena,
                         os.environ.get('LITE3_REPLAY_CACHE', ''),
                         extrinsics=walk_extrinsics(truth_path()))


def gate_setup(gate: str):
    """(truth, located records, tracking, pitch, threshold, bias) or skip."""
    truth = _truth_or_skip(gate)
    with open(os.path.join(SHARE, 'config', 'perception.yaml')) as f:
        p = yaml.safe_load(f)['reporter']['ros__parameters']
    tracking = dict(iou_threshold=p['track_iou'],
                    persist_frames=p['persist_frames'],
                    persist_window_s=p['persist_window_s'],
                    max_age_s=p['track_max_age_s'])
    records, _ = _replay(truth)
    return (truth, records, tracking, load_cell_pitch(ARENA_YAML),
            p['cell_margin_threshold_m'], p['cell_bias_m'])


def qr_setup(gate: str):
    """(truth, QR records, launch log path or '') or skip."""
    truth = _truth_or_skip(gate)
    _, qr = _replay(truth)
    cache = os.environ.get('LITE3_REPLAY_CACHE', '')
    return truth, qr, (cache + '.launch.log') if cache else ''

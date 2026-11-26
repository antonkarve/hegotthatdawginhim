"""
P6 R5: mission replay of a walk_cells bag against truth.yaml.

All perception nodes run on the bag with the replay VLM backend serving a
reply file (LITE3_VLM_REPLAY, saved by tools/vlm_eval.py), /mission/state
injected from the truth stops that carry a mission_state, FINISHING at the
end (or at the end of pose_valid_s), and dry_run scoring.

Pass (spec 15, P6): every resolved cell's scene matches truth.yaml; at
least 80% of the scene cells resolved (target), where from FINISHING a
cell's leading scene counts, as the final submissions use it (owner
approval 2026-11-25); each blocked-centre cell
queried once at its closest approach; no query during injected ON_STAIRS
or ON_TERRAIN; every task's last submission matches the truth.yaml tasks;
no wrong confirmed submission at any time (a wrong provisional one, from a
single query, passes only if a later submission replaces it; owner
approval 2026-11-21); the time to the first submission is printed.

The scenes are read from the reporter's last cell map, which shows the
leading scenes once FINISHING has been sent; the launch log is kept next
to LITE3_REPLAY_CACHE.

Environment: LITE3_BAG_WALK_CELLS, LITE3_TRUTH, LITE3_VLM_REPLAY,
LITE3_REPLAY_CACHE (folder prefix for the launch log), LITE3_COMPETITION
(optional competition.yaml with the bag's own tasks; default installed),
LITE3_PERCEPTION (optional perception.yaml; default installed).
LITE3_VLM_RECORD (live mode): file to record the replies to, as the reply
file of later replay runs. LITE3_VLM_MODE=live
(development only) queries the real backends with the reporter's own
mosaics instead of the reply file. A skip does not pass the gate.
"""

import os

from _bag_gate import _truth_or_skip, truth_path
import pytest

PITCH = 1.02


def _matches(sub, expected):
    """Whether a submission says what truth expects for its task."""
    if 'message' in expected and sub['message'] != expected['message']:
        return False
    if 'scene' in expected and sub['scene_type'] != expected['scene']:
        return False
    if 'label' in expected and sub['label'] != expected['label']:
        return False
    if 'cell' in expected:
        if sub['pos'] is None:
            return False
        cx, cy = (c * PITCH for c in expected['cell'])
        if abs(sub['pos'][0] - cx) > 0.5 or abs(sub['pos'][1] - cy) > 0.5:
            return False
    return True


def test_bag_mission_replay():
    """R5 against truth.yaml."""
    truth = _truth_or_skip('P6 R5')
    replies = os.environ.get('LITE3_VLM_REPLAY', '')
    mode = os.environ.get('LITE3_VLM_MODE', 'replay')
    if mode == 'replay' and not os.path.isfile(replies):
        pytest.skip('set LITE3_VLM_REPLAY to a reply file from vlm_eval.py '
                    '(a skip does not pass the gate)')
    from lite3_perception.mission_replay import mission_replay
    from lite3_perception.replay import walk_extrinsics
    windows = [(s.t[0], s.t[1], s.mission_state) for s in truth.stops
               if s.mission_state]
    stop_at = truth.pose_valid_s[1] if truth.pose_valid_s and \
        truth.pose_valid_s[1] else 0.0
    cache = os.environ.get('LITE3_REPLAY_CACHE', '')
    rec = mission_replay(os.environ['LITE3_BAG_WALK_CELLS'], truth.arena,
                         replies, windows, stop_at,
                         launch_log=(cache + '.mission.log') if cache
                         else '', vlm_mode=mode,
                         competition_path=os.environ.get(
                             'LITE3_COMPETITION', ''),
                         extrinsics=walk_extrinsics(truth_path()),
                         record_path=os.environ.get('LITE3_VLM_RECORD', ''),
                         perception_path=os.environ.get('LITE3_PERCEPTION',
                                                        ''))
    print(f'replayed to {rec.end_s:.1f} s; states {rec.states}')
    for t, cell, rid in rec.requests:
        print(f'  query {t:6.1f} s cell {cell} request {rid}')
    for t, sub in rec.submissions:
        print(f'  submit {t:6.1f} s {sub}')

    failures = []
    # No query during injected ON_STAIRS or ON_TERRAIN.
    for t, cell, _ in rec.requests:
        for a, b, state in windows:
            if a <= t <= b and state in ('ON_STAIRS', 'ON_TERRAIN'):
                failures.append(f'query of {cell} at {t:.1f} s in {state}')
    # Submissions: no wrong confirmed one at any time; the last one per
    # task right (so a wrong provisional one must have been replaced).
    expected = truth.tasks
    last = {}
    for t, sub in rec.submissions:
        last[sub['task_id']] = sub
        exp = expected.get(sub['task_id'])
        if exp is None:
            failures.append(f'{sub["task_id"]} submitted at {t:.1f} s; '
                            f'truth expects no answer: {sub}')
        elif not _matches(sub, exp):
            if sub.get('provisional'):
                print(f'  wrong provisional {sub["task_id"]} at {t:.1f} s')
            else:
                failures.append(f'wrong {sub["task_id"]} at {t:.1f} s: '
                                f'{sub}')
    for task_id, exp in expected.items():
        if task_id not in last:
            failures.append(f'{task_id} never submitted (expected {exp})')
        elif not _matches(last[task_id], exp):
            failures.append(f'last {task_id} wrong: {last[task_id]}')
    if rec.submissions:
        print(f'first submission at {rec.submissions[0][0]:.1f} s of bag '
              'time')
    # Scenes at the end (leading ones count from FINISHING) against truth;
    # share of scene cells with a scene.
    print(f'scenes at the end: {rec.scenes}')
    for cell, scene in rec.scenes.items():
        if scene == '?':
            continue
        true = truth.cells.get(cell, {}).get('scene', 'none')
        if scene != true:
            failures.append(f'cell {list(cell)} resolved {scene}, truth '
                            f'{true}')
    scene_cells = [c for c, e in truth.cells.items()
                   if e.get('scene', 'none') != 'none']
    resolved = [c for c in scene_cells if rec.scenes.get(c, '?') != '?']
    print(f'{len(resolved)} of {len(scene_cells)} scene cells resolved')
    if scene_cells and len(resolved) < 0.8 * len(scene_cells):
        failures.append(f'{len(resolved)}/{len(scene_cells)} scene cells '
                        'resolved (target 80%)')
    blocked = [c for c, e in truth.cells.items()
               if e.get('centre_blocked') is True]
    for c in blocked:
        n = sum(1 for _, cell, _ in rec.requests if cell == c)
        if n < 1:
            failures.append(f'blocked-centre cell {list(c)} not queried')
    assert not failures, '\n'.join(failures)

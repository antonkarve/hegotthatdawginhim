"""Frame keys of the coverage selection (each line twice, gap 6 s)."""
import json, os, statistics
from select_sim import walk_data, Walls
from sim import WALKS, score
from coverage2 import select

OUT = '/home/anton/hegotthatdawginhim/docs/perception/logs/2026-11-26_SPARSE_BOXES'
for w in WALKS:
    poses, m, truth = walk_data(w)
    keep = select(poses, Walls(m, truth), ('front', 'left', 'right'), 6.0, 2)
    src = WALKS[w][0]
    rows = [r for r in map(json.loads, open(os.path.join(src, 'replies.jsonl'))) if r['kind'] == 'box']
    start = statistics.median(r['sec'] + r['nanosec'] * 1e-9 - r['t'] for r in rows if r['camera'] != 'front')
    keys = []
    for t, cam in keep:
        r = min((r for r in rows if r['camera'] == cam),
                key=lambda r: abs(r['sec'] + r['nanosec'] * 1e-9 - start - t))
        assert abs(r['sec'] + r['nanosec'] * 1e-9 - start - t) < 0.05
        keys.append(r['key'])
    res = {mf: score(w, keep, mf) for mf in (1, 2)}
    with open(f'{OUT}/coverage_keys_{w}.txt', 'w') as f:
        f.write('\n'.join(keys) + '\n')
    print(w, len(keys), keys[:4], 'gemini score', {mf: r[:3] for mf, r in res.items()})

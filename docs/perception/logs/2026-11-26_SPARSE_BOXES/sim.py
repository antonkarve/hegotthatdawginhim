"""Sparse scene boxes: subsample recorded Gemini box answers and re-score."""
import argparse, contextlib, io, json, os, re, shutil, statistics, sys, tempfile

WS = '/home/anton/hegotthatdawginhim'
sys.path.insert(0, os.path.join(WS, 'src/perception/lite3_perception/tools'))
import scene_boxes as tool  # noqa: E402

WALKS = {
    'A': (os.path.expanduser('~/perception_logs/scene_boxes_A'),
          f'{WS}/bags/walk_cells_A_2026-11-23',
          f'{WS}/docs/perception/truth/walk_cells_A_2026-11-23/truth.yaml'),
    'B': (os.path.expanduser('~/perception_logs/scene_boxes_B'),
          f'{WS}/bags/walk_cells_B_2026-11-23',
          f'{WS}/docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml'),
}


def frames(src):
    """[(t, camera)] of every box request, t = header stamp - bag start."""
    rows = [json.loads(l) for l in open(os.path.join(src, 'replies.jsonl'))]
    rows = [r for r in rows if r['kind'] == 'box']
    start = statistics.median(r['sec'] + r['nanosec'] * 1e-9 - r['t']
                              for r in rows if r['camera'] != 'front')
    return sorted((r['sec'] + r['nanosec'] * 1e-9 - start, r['camera'])
                  for r in rows)


def score(walk, keep, min_frames):
    """(right, wrong, missing, false cells) for the kept (camera, t) frames."""
    src, bag, truth = WALKS[walk]
    tmp = tempfile.mkdtemp(prefix='sparse_')
    keep_by_cam = {}
    for t, c in keep:
        keep_by_cam.setdefault(c, []).append(t)
    with open(os.path.join(src, 'located.jsonl')) as f, \
            open(os.path.join(tmp, 'located.jsonl'), 'w') as out:
        for line in f:
            r = json.loads(line)
            ts = keep_by_cam.get(r['camera'], [])
            if ts and min(abs(r['t'] - t) for t in ts) < 0.05:
                out.write(line)
    shutil.copy(os.path.join(src, 'replies.jsonl'), tmp)
    a = argparse.Namespace(bag=bag, truth=truth, out=tmp, depth_bias=-1.0,
                           boundary_margin=0.0, keep_rejected=False,
                           max_range=0.0, min_views=1, view_sep=0.5,
                           min_frames=min_frames, unique='greedy')
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        tool.cmd_score(a)
    text = buf.getvalue()
    shutil.rmtree(tmp)
    rwm = re.search(r'  boxes: (\d+) / (\d+) / (\d+)', text)
    false = re.search(r"  boxes: (\{.*\})", text)
    nfalse = 0 if false is None or false.group(1) == '{}' else \
        false.group(1).count(':') // 1
    return tuple(int(x) for x in rwm.groups()) + (false.group(1) if false else '{}',)


if __name__ == '__main__':
    for w in WALKS:
        allf = frames(WALKS[w][0])
        print(w, 'baseline all frames, min 4:', score(w, allf, 4))

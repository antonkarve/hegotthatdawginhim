#!/usr/bin/env python3
"""
P5 S6: check the real scoring server in practice mode (NET test).

SENDS REAL SUBMISSIONS with the group ID in competition.yaml, so it refuses
to run without --practice. Run it only while the server is in practice mode
(until 26 Nov), never during a competition run. Sends, in order:

  1. GET /health
  2. the five booklet example payloads (v6.4 p. 14) with our group ID
  3. M01 with an invalid scene_type (expect a rejection)
  4. M01 with pos off by 0.4 m on x (expect pos true), then by 0.6 m
     (expect pos false)
  5. the M01 booklet example again, so the server's last M01 is the
     correct one

Every request and raw response (status, headers, body) goes to --out as
JSON lines, plus a summary. Payloads come from core/scoring.py, the same
code the node uses; only the invalid one skips our own validation.

Usage (workspace sourced, on RI_network):
  python3 tools/score_check.py --practice --out ~/perception_logs/<date>_P5_S6
"""

import argparse
import json
import os
import sys
import time

import requests

from lite3_perception.core.competition import load_competition
from lite3_perception.core.scoring import (
    build_payload, is_placeholder, parse_response, payload_text, Submission,
    validate_payload)
from lite3_perception.nodes.scoring_client_node import health_url

CONFIG = os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'config')

BOOKLET = [
    Submission('M01', 'object', 'workshop', 'hand_tools', (3.06, 2.04)),
    Submission('M02', 'hazard', 'kitchen', 'high_voltage', (4.08, 2.04)),
    Submission('M03', 'survivor', 'kitchen', pos=(2.04, 3.06)),
    Submission('M04', 'qr', 'kitchen', message='Please help me.'),
    Submission('M05', 'survivor', 'market', pos=(3.06, 3.06)),
]


def main() -> int:
    """Run the checks; exit 1 if the server could not be reached."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--practice', action='store_true',
                        help='confirm the server is in practice mode')
    parser.add_argument('--out', required=True, help='output folder')
    parser.add_argument('--competition',
                        default=os.path.join(CONFIG, 'competition.yaml'))
    parser.add_argument('--arena', default='',
                        help='scoring endpoint A or B (default: '
                        'scoring.arena in competition.yaml)')
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument('--gap', type=float, default=1.0,
                        help='seconds between requests')
    args = parser.parse_args()
    if not args.practice:
        print('refusing: this sends real submissions; add --practice to '
              'confirm the server is in practice mode', file=sys.stderr)
        return 2
    comp = load_competition(args.competition)
    scoring_url = comp.scoring_url_for(args.arena)
    if is_placeholder(comp.group_id):
        print('refusing: group_id is the placeholder', file=sys.stderr)
        return 2
    os.makedirs(os.path.expanduser(args.out), exist_ok=True)
    log_path = os.path.join(os.path.expanduser(args.out), 'exchanges.jsonl')
    log = open(log_path, 'a', encoding='utf-8')
    summary = []

    def record(step, method, url, body, r, error):
        entry = {'t': time.time(), 'step': step, 'method': method,
                 'url': url, 'request_body': body}
        if r is not None:
            entry.update(status_code=r.status_code,
                         headers=dict(r.headers), body=r.text)
        entry['error'] = error
        log.write(json.dumps(entry, ensure_ascii=False) + '\n')
        log.flush()
        shown = (f'HTTP {r.status_code} {r.text[:300]}' if r is not None
                 else f'ERROR {error}')
        print(f'[{step}] {method} {url}\n    {body or ""}\n    -> {shown}')
        return entry

    url = health_url(scoring_url)
    try:
        r, err = requests.get(url, timeout=args.timeout), ''
    except requests.RequestException as e:
        r, err = None, f'{type(e).__name__}: {e}'
    record('health', 'GET', url, None, r, err)
    if r is None:
        print('server not reachable; is this machine on RI_network?',
              file=sys.stderr)
        return 1

    def send(step, payload, expect):
        body = payload_text(payload)
        time.sleep(args.gap)
        try:
            r = requests.post(scoring_url, data=body.encode('utf-8'),
                              headers={'Content-Type': 'application/json'},
                              timeout=args.timeout)
            err = ''
        except requests.RequestException as e:
            r, err = None, f'{type(e).__name__}: {e}'
        record(step, 'POST', scoring_url, body, r, err)
        out = parse_response(r.status_code if r is not None else None,
                             r.text if r is not None else None, err)
        summary.append(f'{step:22s} expect {expect:30s} got {out.kind}'
                       f' {out.reason} {out.feedback}'.rstrip())

    for sub in BOOKLET:
        payload = build_payload(comp.group_id, sub)
        assert validate_payload(payload, comp) == [], payload
        send(f'booklet {sub.task_id}', payload, 'accepted, all fields true')
    bad = build_payload(comp.group_id, BOOKLET[0])
    bad['scene_type'] = 'bedroom'
    send('invalid scene_type', bad, 'rejected')
    for dx, expect in ((0.4, 'accepted, pos true'),
                       (0.6, 'accepted, pos false')):
        sub = BOOKLET[0]
        moved = Submission(sub.task_id, sub.task_type, sub.scene_type,
                           sub.label, (sub.pos[0] + dx, sub.pos[1]))
        send(f'M01 pos x+{dx}', build_payload(comp.group_id, moved), expect)
    send('M01 restore', build_payload(comp.group_id, BOOKLET[0]),
         'accepted, all fields true')

    text = '\n'.join(summary)
    print('\nSummary:\n' + text)
    with open(os.path.join(os.path.expanduser(args.out), 'summary.txt'),
              'a', encoding='utf-8') as f:
        f.write(text + '\n')
    log.close()
    print(f'\nexchanges: {log_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

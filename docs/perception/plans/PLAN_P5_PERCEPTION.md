# PLAN P5 | Scoring client | perception

Status: draft for approval (2026-11-21). Started before the P2 gate has passed, by Anton's decision (2026-11-21, logged in the history). Built first among P3-P6 because its NET test **must run before 26 Nov**, when practice mode ends.

## Goal and scope

From spec 15, P5, and sections 6.6 and 13: deliver task results to the scoring server. Transport only: the client decides how to deliver, never what.

- Payload in the booklet format (p. 9-10): `group_id`, `task_id`, `task_type`, `scene_type`, `label`, `pos`, `message`, with `""` for unused strings and `null` for an unused `pos`; checked against `competition.yaml` before sending.
- Delivery: one request in flight; latest payload per task; queue order; an identical accepted payload is never resent.
- Outcomes (13.3): accepted, rejected (no retry, alert), timeout / connection error / 5xx / unparseable (retry with backoff 1, 2, 4 s, cap 5 s, until superseded).
- Practice-mode feedback parsed defensively, logged and copied into `TaskStatus.detail`.
- JSON-lines log of every exchange, `dry_run`, start-up refusal with the placeholder group ID, health probe on `GET /health`.

Out of scope: what to submit (reporter, P6).

## Branch

`perception/p5-scoring`, from `origin/main`: it needs only `core/competition.py` and the P0 stub, both on main, so it can merge as soon as its gate passes, before P2.

## Tasks

1. **Group ID.** `competition.yaml`: `group_id: "group09_80ob"` (Anton, 2026-11-21). The repository is private (checked 2026-11-21), so the PIN may be committed. `core/competition.py` checks the format `group\d{2}_[A-Za-z0-9]{4}` (booklet p. 9) and keeps accepting the placeholder, which the node refuses with `dry_run` false. pytest.
2. **`core/scoring.py`, payloads.** `build_payload(group_id, submission) -> dict` with the booklet key order; `validate_payload(payload, competition) -> list of errors`: known task ID, `task_type` matching the task, `scene_type` in `scene_types` (or `""` only where the task type does not evaluate it), `label` in the right list for object and hazard and `""` otherwise, `pos` two finite numbers or `null`, `message` a string. pytest against the five booklet examples (p. 12), compared as JSON text.
3. **`core/scoring.py`, responses.** `parse_response(http_status, body) -> Outcome` (ACCEPTED, REJECTED with reason, FAILING with reason), and `practice_feedback(body)`: any boolean fields other than the known keys, as `field=true|false`, never raising. 4xx with a `rejected` body is REJECTED; any other 4xx is REJECTED with its code (13.3).
4. **`core/scoring.py`, delivery queue.** A pure state machine with injected time: `submit(payload)`, `next_due(now)`, `on_result(outcome, now)`. Latest per task replaces a queued or retrying one; order by queue time; backoff from `backoff_s`, capped at `backoff_max_s`; an accepted payload identical to a new one is answered at once as ACCEPTED, unsent. pytest for every rule.
5. **`nodes/scoring_client_node.py`.** One worker thread runs HTTP (`requests`, `timeout_s`); the executor only queues and publishes. TaskStatus per transition (PENDING, ACCEPTED, REJECTED, FAILING with attempts, INVALID, DRY_RUN). Alerts on REJECTED, INVALID and health changes. JSON-lines log in `log_dir`, one line per request and per response, with timestamps and attempt number. `dry_run`: validate, log, status DRY_RUN, send nothing. Start-up: exit 1 with one FATAL line if `dry_run` is false and the group ID is the placeholder. Health probe at start-up and every `probe_period_s` while nothing is queued; never delays a send.
6. **Mock scoring server** (`test/mock_scoring.py`): stdlib `http.server` in a thread, scripted per request: accepted, rejected (HTTP 200 and 4xx), delay past the timeout, 5xx, garbage body, health 200/503, and a request log.
7. **Node tests** against the mock (`launch_testing` or a plain rclpy test): every row of the gate below.
8. **`tools/score_check.py`** for the NET test: sends, in order, `GET /health`, the five booklet example payloads with our group ID, one with an invalid `scene_type`, and M01 with `pos` off by 0.4 m and by 0.6 m on one axis, through `core/scoring.py`; prints and saves every request and raw response (status code, headers, body) to a folder. Refuses to run without `--practice` (it sends real submissions).
9. **Docs:** spec 13 (verified response formats, the rejection status code once known), section 3 file list, the history per task, the gate entry.

## Files

- `config/competition.yaml`, `core/competition.py`, `core/scoring.py` (new), `nodes/scoring_client_node.py`, `config/perception.yaml` (scoring_client section if a parameter is added), `tools/score_check.py` (new)
- `test/test_scoring.py`, `test/mock_scoring.py`, `test/test_scoring_client_node.py` (new), `test/test_competition.py`
- `docs/perception/SPEC_PERCEPTION.md`, `docs/perception/HISTORY_PERCEPTION.md`, this plan

## Gate tests

S1-S6 are from spec 15, P5; S7 is added.

| # | Type | Test | Pass when |
|---|---|---|---|
| S1 | AUTO | `pytest` for payload building, `""` and `null` handling, pre-send validation (`test_scoring.py`) | Payloads match the booklet examples (p. 12) exactly |
| S2 | AUTO | Node against a mock scoring server (`test_scoring_client_node.py`) | Accepted, rejected, timeout, 5xx and unparseable cases give the statuses in 13.3; a newer payload supersedes a retrying one; an accepted payload is never resent; one request in flight; every exchange logged |
| S3 | AUTO | `dry_run` | Nothing sent; DRY_RUN status; log written |
| S4 | AUTO | Start-up check (13.4) | Node exits with an error when `dry_run` is false and the group ID is the placeholder; starts with `dry_run` true, or with a non-placeholder ID |
| S5 | AUTO | Health probe against the mock server | Healthy and unhealthy transitions raise one alert each; a failing probe does not delay a queued submission |
| S6 | NET | `tools/score_check.py --practice` from the laptop or NUC on RI_network, with `group09_80ob`. **Before 26 Nov**, as early as possible | `GET :8001/health` returns 200 and its body is recorded; the booklet example payloads are accepted and all fields come back true; a deliberately invalid `scene_type` is rejected; `pos` off by 0.4 m on one axis comes back true and off by 0.6 m false; the exact response format recorded, including the true/false fields and how a rejection is signalled |
| S7 | AUTO (added) | P0-P2 regression: `colcon build --packages-up-to lite3_perception`, `colcon test --packages-select lite3_perception lite3_perception_interfaces` | Build exit 0, no warnings; all tests pass, lint included |

## Facts to verify

- How a rejection is signalled (HTTP 200 or 4xx): UNVERIFIED, S6.
- The `/health` body of the scoring server, and the practice-mode true/false field names: UNVERIFIED, S6.
- Whether `requests` is installed on the NUC (`python3 -c "import requests"`): UNVERIFIED; it is installed on the dev machine (2.25.1). `python3-requests` goes in `package.xml` as an exec dependency.

## Risks and open questions

- Practice submissions use our real group ID; the booklet says only the latest valid submission per task counts and practice submissions are cleared before the competition (assumed, spec 13.4).
- The S6 run needs a machine on RI_network before 26 Nov. I will name the commit to pull.

## Procedures

### S6: scoring server in practice mode (NET)

**Setup:** the laptop or the NUC on RI_network, before 26 Nov. Nothing moves. The script sends real practice submissions with `group09_80ob`; the booklet says only the latest valid submission per task counts, and it ends by re-sending the correct M01 example.

**Steps** (on the NUC; on the laptop, the same from its clone of the repository):

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash
git fetch origin && git checkout perception/p5-scoring && git pull --ff-only
git rev-parse --short HEAD            # must be the commit I name
colcon build --symlink-install --packages-up-to lite3_perception && source install/setup.bash
python3 -c "import requests; print('requests', requests.__version__)"
OUT=~/perception_logs/$(date +%F)_P5_S6
python3 src/perception/lite3_perception/tools/score_check.py --practice --out $OUT
```

**Expected** (the summary at the end prints expected against got):
- `GET /health` answers HTTP 200;
- the five booklet examples are accepted, with every true/false field true;
- the invalid `scene_type` is rejected;
- `pos x+0.4` accepted with pos true, `pos x+0.6` accepted with pos false;
- the final M01 restore accepted.

**Pass:** all of the above, as S6 in the gate table.

**Record:** copy `$OUT` (`exchanges.jsonl`, `summary.txt`) to `docs/perception/logs/<date>_P5_S6/` on the dev machine, or paste the summary and tell me where the folder is. The raw exchanges give the rejection status code, the `/health` body and the practice field names, which go into spec 13.

If the health check fails, the script stops before sending anything; check the machine is on RI_network (`curl http://192.168.10.141:8001/health`).

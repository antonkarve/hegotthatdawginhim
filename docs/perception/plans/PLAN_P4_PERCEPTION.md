# PLAN P4 | Scene query | perception

Status: draft for approval (2026-11-21). Started before the P2 gate has passed, by Anton's decision (2026-11-21).

## Goal and scope

From spec 15, P4, and sections 6.4, 10.2-10.3 and 12: the scene_query node with both backends (course server, Gemini), the prompt, reply validation, per-backend workers, timeouts, retries and circuit breakers, the mosaic layout, the replay backend for bag tests, and `tools/vlm_eval.py`.

## Branch

`perception/p4-scene`, stacked on `perception/p3-qr` (the evaluation tool uses `truth.py` and the bag readers). Rebased onto `main` as earlier phases merge.

## Tasks

1. **`core/validation.py`.** `validate_reply(text, vocab) -> (SceneReply | None, error)` per 12.3: valid JSON, all seven fields, `scene_type` in the list or `none`, labels in their lists, `confidence` in 0..1. pytest with good and malformed fixture replies (`test/fixtures/vlm/`). **Decision for approval:** a reply wrapped in one Markdown code fence (```` ```json ... ``` ````) is unwrapped before parsing and logged. Spec 12.3 counts it as "no answer", and some models add fences despite the prompt. The alternative is to keep it strict and rely on Gemini's JSON response mode.
2. **`config/prompts.yaml`.** `cell_prompt` per 10.3, with the competition-context paragraph from the lab's `prompt.txt`; vocabularies inserted at start-up from `competition.yaml`. The JSON schema is in the prompt for the course server, and also passed as Gemini's response schema.
3. **`core/vlm_backends.py`.**
   - **CourseBackend:** `POST <url>/analyze`, multipart `group_id`, `prompt` and `image` (JPEG), connect timeout 5 s, read `timeout_s`; parse `result`; map `success: false` and `error.code` to failures; keep `Retry-After` in the error text.
   - **GeminiBackend:** REST `generateContent` with `x-goog-api-key`, inline JPEG, JSON response mode; token usage from `usageMetadata` returned with every reply. The request and response shapes are checked against Google's API reference before use (UNVERIFIED until then).
   - **CircuitBreaker** (`fail_limit`, course probe `GET /health` every `probe_period_s`, cloud `cooldown_s` then one request).
   - **BackendWorker:** queue `max_queue` (oldest dropped), one request in flight, `timeout_s` then `retries` (1) then `success=false`.
   - **ReplayBackend:** answers from a saved reply file by cell, the n-th request getting the n-th reply (the last repeated), after the recorded latency; a cell with no reply gets `success=false`.
   - The API key is read from the variable named in `competition.yaml` and never logged.
4. **`core/frames.py` (mosaic part).** `mosaic(views, layout, max_w=1024, max_h=768)` for `grid` and `per_camera`, keeping aspect ratio and never exceeding the limit. The ring buffers, frame choice and open-view check are P6.
5. **`nodes/scene_query_node.py`.** Subscribes to `SceneRequest` and publishes one `SceneResult` per backend per request, as each finishes. HTTP never runs on the executor. `backend_mode: live | replay` (replay set only by test launch arguments, logged at WARN). Breaker changes are published on `/perception/alerts`.
6. **Mock servers** (`test/mock_vlm.py`): a course-server mock (`/analyze`, `/health`) and a Gemini mock (`generateContent`), scripted per request: good, malformed, slow, 413, 5xx, down.
7. **Node test** (`test_scene_query_node.py`): the rows of V2 below, with both mocks.
8. **`tools/vlm_eval.py`.**
   - **Mosaics:** builds per-cell mosaics from a bag's scene stops (truth.yaml `scene_pass` stops and their cell), with frames at the stop time from each camera, for each layout under test.
   - **Queries:** sends them to the chosen backends. `--backend course` runs only on RI_network (NET); `--backend gemini` runs from the dev machine.
   - **Output:** saves every request and reply as the replay file and fixtures, and prints validity, latency (median, p95), and scene, object and hazard accuracy against `truth.yaml`.
   - **Cost:** `--budget-usd` stops before a query would pass the cap, using the token counts and per-model prices given on the command line (from Google's pricing page, recorded in the history). It also prints the spend so far.
9. **Gemini development evaluation on walk A** (dev machine). Candidate models are flash-class: `gemini-2.5-flash`, `gemini-2.5-flash-lite`, `gemini-3.5-flash`, `gemini-3.5-flash-lite` and `gemini-3.8-flash`, from the model list available to our key (2026-11-21); the final shortlist is chosen by price before any query.
   - **Budget:** at most **US$3** (about S$4) of the S$13.20 credit, leaving the rest for P6 replays and the NET test.
   - **Data:** walk A has one scene cell (market at (0, 1)), so this mainly checks validity, latency and the mosaic layouts. It also yields replies for the P6 replay cache. Every query is logged with its cost.
10. **Docs:** spec 10.3, 12.1-12.4 (chosen model, measured latency, price), section 3, the history, the gate entry.

## Files

- `core/validation.py`, `core/vlm_backends.py`, `core/frames.py` (new); `nodes/scene_query_node.py`; `config/prompts.yaml`, `config/perception.yaml`, `config/competition.yaml` (cloud provider and model); `tools/vlm_eval.py` (new)
- `test/test_validation.py`, `test/test_vlm_backends.py`, `test/test_frames.py`, `test/mock_vlm.py`, `test/test_scene_query_node.py` (new), `test/fixtures/vlm/`
- Docs as above

## Gate tests

V1-V3 are from spec 15, P4; V4 and V5 are added.

| # | Type | Test | Pass when |
|---|---|---|---|
| V1 | AUTO | `pytest` for validation with good and malformed replies (fixtures) | All pass |
| V2 | AUTO | Node against two mock HTTP servers | Each backend publishes its own result; a slow backend does not delay the other; timeout then one retry then failure; circuit breaker opens after 3 failures and closes on recovery; images within 1024 x 768; one request in flight per backend |
| V3 | NET | Both real backends from a machine on RI_network, `tools/vlm_eval.py` on per-cell mosaics from the scene cells of `walk_cells_A` and `walk_cells_B` | Valid JSON from both on >= 95% of queries; latency (median, p95) recorded over at least 10 queries each; scene, object and hazard accuracy per backend recorded on `walk_cells_B`; the cloud model, prompt and mosaic layout chosen on `walk_cells_A` and logged; every reply saved as a fixture (the VLM cache for P6) |
| V4 | AUTO (added) | Replay backend: `test_scene_query_node.py` with a saved reply file | Replies by cell in order, the last repeated, after the recorded latency; unknown cell gives `success=false`; WARN logged |
| V5 | AUTO (added) | P0-P3 regression | All pass |

## Facts to verify

- Gemini `generateContent` request and response shapes, JSON response mode with a schema, `usageMetadata` fields: from Google's API reference, before the first call.
- Prices of the candidate models: from Google's pricing page, before the first paid call; recorded with the date.
- Course server behaviour on a malformed or slow request, and `Retry-After`: only on RI_network (V3).

## Risks and open questions

- **Budget:** S$13.20 in total (2026-11-21). The evaluation tool enforces a cap, and every paid call is logged with its cost.
- **People in the mosaics:** walk A's images show team members, and sending them to Gemini sends them to Google. Paid-tier API data is not used for training under Google's terms (UNVERIFIED for this account). If that is not acceptable, say so and I will blur people boxes before sending.
- **Data:** walk A has only one scene cell, so the model and layout choice is weak until walk B. V3's accuracy numbers come from walk B.
- **Code fences:** the decision in task 1.

## Procedures

### V3: both real backends on RI_network (NET)

**Setup:** the laptop or the NUC on RI_network, with the workspace on branch `perception/p4-scene` at the commit I name, built, and `bags/walk_cells_A_2026-11-20` copied there (walk B when it exists). For the cloud backend, the key in the environment (`. ~/.config/lite3/cloud_vlm.env`). Nothing moves.

**Steps:**

```bash
export ROS_DOMAIN_ID=9 && cd ~/hegotthatdawginhim && source /opt/ros/humble/setup.bash && source install/setup.bash
OUT=~/perception_logs/$(date +%F)_P4_V3 && mkdir -p $OUT
curl -s http://192.168.10.141:8000/health | tee $OUT/course_health.txt
T=docs/perception/truth/walk_cells_A_2026-11-20/truth.yaml
B=bags/walk_cells_A_2026-11-20
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend course --layout grid --repeat 2 --out $OUT/course_A
python3 src/perception/lite3_perception/tools/vlm_eval.py $B --truth $T --backend cloud --model gemini-3.1-flash-lite --price-in 0.25 --price-out 1.50 --layout grid --repeat 2 --out $OUT/cloud_A
```

Repeat with walk B's bag and truth when they exist (`course_B`, `cloud_B`).

**Expected and pass (V3):** valid JSON on at least 95% of queries from each backend; latency median and p95 printed (at least 10 queries each: 11 stops x 2); scene, object and hazard accuracy per backend recorded on walk B; every reply saved (`replies.jsonl`, the VLM cache for P6).

**Record:** copy `$OUT` to `docs/perception/logs/<date>_P4_V3/`, or tell me where it is.

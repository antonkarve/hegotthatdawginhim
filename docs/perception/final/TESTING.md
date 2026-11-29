# Testing methodology

## 1. Principles

- **Phase gates.** The work was split into phases (P0-P9, plus P8b and the dashboard), each defined in the spec with its gate tests before any code was written. A phase counted as done only when every gate test passed on the branch rebased onto the latest `main`. The result, with the commit tested, was logged in the history (`GATE P<n> PASSED`).
- **Tests are fixed points.** A gate test could be added to, but not removed, weakened or skipped without the owner's approval, and every such approval is logged with its reason. A skipped test (missing bag, missing hardware) is not a pass. When the code and a test disagreed, the code was fixed, or the owner was asked.
- **Bag-first (from 20 Nov).** Robot time was short and shared with navigation, so from P2 on perception was tested against recorded bags with hand-written ground truth. Robot tests were kept for recording sessions, a few one-off checks, and integration.
- **Tune on A, gate on B.** Thresholds, weights and prompts were tuned, and the detector trained, on walk A and other sessions only. Accuracy gates ran on walk B, which was never used for tuning or training. Where B had to be looked at for a fix, that was logged.
- **No test can submit.** Every replay and launch test runs the scoring client in `dry_run`; the VLM is `disabled` unless a test asks for `replay` (recorded answers) or `live`; tests run on an isolated ROS domain with `ROS_LOCALHOST_ONLY=1`, so they never mix with live traffic on the shared course network.

## 2. Test types

| Type | Runs | Examples |
|---|---|---|
| **AUTO** | The agent, in a terminal, with a pass/fail result | `pytest` on `core/`; node tests with scripted inputs; `launch_testing`; bag replays with assertions; flake8 and pep257 |
| **REVIEW** | The owner judges output made from a bag | Lidar overlays on camera images; debug images; dashboard screenshots |
| **NET** | The owner, on the course network | Course VLM and scoring server in practice mode |
| **ROBOT** | The owner, with the robot | Side-camera bring-up; rates and load with SLAM and Nav2; integration runs |

For every HUMAN test (REVIEW, NET, ROBOT) the procedure was written in the phase plan first: setup, steps, expected result, pass criterion, what to record, the branch and commit to test. Raw evidence (terminal output, logs, screenshots, CSVs) is kept in `../logs/<date>_<phase>_<test>/` with a README giving the test, who ran it, the commit, the bag and the result.

## 3. Layers

### Unit tests on `core/`

Because `core/` imports no ROS, the geometry and decision logic is tested with plain `pytest` on synthetic inputs with known answers:

- projection, transforms, floor rays and the height at a range, for pinhole and fisheye models;
- cells: snapping, margin bias on both axes and both sides, curtain near/far pairs, corner ambiguity;
- fusion: clusters, the four survivor checks, the blind-zone fallback;
- the cell-query trigger on synthetic pose tracks (centre pass, blocked centre, neighbour pass, query limits);
- votes, scene resolution and the overwrite margin; M03 and M05 assignment with and without a QR link; final submissions; ties;
- VLM reply validation against good and malformed fixtures; scoring payloads against the booklet examples byte for byte.

### Node and launch tests

Nodes are started with scripted inputs and checked on their outputs:

- **Mock servers.** `test/mock_vlm.py` and `test/mock_scoring.py` are local HTTP servers that can answer, reject, time out, return 5xx or garbage, or hang. Checked: a slow backend does not delay the other, timeout then one retry then failure, the circuit breaker opens after 3 failures and closes on recovery, one request in flight, a newer payload supersedes a retrying one, an accepted payload is never resent, every exchange logged.
- **Fake devices.** A fake `v4l2` driver and device files in `/dev/shm` test the side-camera supervisor: a silent driver is restarted, one that ignores SIGINT is killed, a device that does not open starts no driver until it does, no driver outlives the supervisor.
- **Reporter scenarios** with scripted detections, mission states and mock backends: the expected submission sequence, no queries on stairs, FINISHING and the 300 s deadline submit the remaining tasks, a provisional answer replaced by a confirmed one, detection-loss alerts raised and cleared, SECOND_VIEW requests for a lost camera's side.
- **Contract checks:** QoS of every contract topic against `docs/SPEC.md` 7.1; the contract sample messages (`samples/contract/`) parse.

### Bag-replay gates against ground truth

Two walks were recorded in a mock arena on 23 Nov: walk A (tuning and training) and walk B (held out). Each has a `truth.yaml` written by the owner from photos: every cell's scene, objects, hazards, survivors and QR text; every print with its wall and height; timed segments (start, overlay stops, survivor stops, people-outside stops, QR stops, stairs, terrain and curtain crossings); the expected answer for each task. `core/truth.py` validates it against `competition.yaml`. The arena frame on replay is re-derived from the start stop, and each walk has its own side-camera mounts.

`replay.py` plays a bag into `perception_bag.launch.py` with sim time and records what perception publishes. A second test on the same bag and code reads a cache instead of replaying again.

| Gate test | Checks |
|---|---|
| `test_bag_rates.py` | Each camera's detector output at >= 90% of its configured rate |
| `test_bag_located.py` | >= 80% of persistent detections get a position |
| `test_bag_cells.py` | Every print at the survivor stops has a valid persistent track in its true cell |
| `test_bag_people.py` | At the people-outside stops, no valid survivor track is a real person, and every print at 0.5-3 m has one |
| `test_bag_qr.py` | Every 10 cm code decodes to its true text from the centre stops, by the full-frame scan alone; no decode gives a text that is not in the truth |
| `test_bag_hints.py` | One hint per feature with the right kind and cells (curtains from both sides), stable `hint_id` |
| `test_bag_mission.py` (R5) | All nodes, VLM from recorded or live answers, mission states injected from the truth's feature segments, FINISHING at the end: every resolved scene right; >= 80% of scene cells resolved; no query on stairs or terrain; every task's last submission right; no wrong confirmed submission at any time |
| `test_bag_compute_fallback.py` | Workstation mode on one machine: no detector on the NUC side, rates kept, located share within 5 points of onboard, commit mismatch alert, detection-loss alert when the remote detector stops |

### Offline tools that served as tests

- `tools/eval_detector.py`: AP50, recall and precision per class on the held-out labelled frames, with our own runtime pipeline, not Ultralytics'.
- `tools/check_parity.py`: our OpenVINO pipeline against Ultralytics `predict` on the same frames, for every export.
- `tools/overlay.py`: lidar points on images (REVIEW of the mounts) and the mount fit.
- `tools/vlm_eval.py`: VLM models and prompts on mosaics from the walks, with a spend ledger and a budget stop; its saved replies became the replay cache for R5.
- A hint simulator over the recorded detections, to tune the hint persistence without replaying.

## 4. Results by phase

| Phase | Content | Gate result |
|---|---|---|
| P0 | Skeleton: packages, stubs, launch, config validation | PASSED 17 Nov |
| P1 | Side cameras; detector with the pretrained model | PASSED 19 Nov. On the NUC with SLAM and Nav2: front 9.8-10.0 Hz, sides 3.0 Hz, 530 MB for perception |
| P2 | Calibration, lidar fusion, cells | Located 96% (target 80%); people outside: no real person accepted; overlays reviewed by the owner (final mounts, 26 Nov); survivor cells 6 of 8 prints on 24 Nov (one print placed 0.2-0.3 m off, into the corridor cell; one detected but never positioned), left open |
| P3 | QR | Every centre sighting on walk B decoded with no wrong text (96 decodes); scan cost about 2% of one core on the dev machine; zxing-cpp installed on the robot. Open at the 24 Nov gate run: no 15 cm code in the bag, so that size was dropped from the gate (owner) |
| P4 | VLM backends | Mock-server tests passed; cloud VLM on walk B: 64 of 64 valid replies, latency median 1.4 s, p95 2.0 s; course server benchmarked on the course network |
| P5 | Scoring client | Mock-server tests passed. NET check against the real server in practice mode, 23 Nov: the five booklet examples accepted with every field true, an invalid scene rejected, a position 0.4 m off still true and 0.6 m off false (`../logs/2026-11-23_NET/P5_S6/`) |
| P6 | Reporter | Unit and scenario tests passed; R5 mission replay on walk B: passed with the restored VLM configuration on 27 Nov (4 of 4 scenes, every task's final answer right) |
| P7 | Integration with navigation | Joint launch on bags, box scaling and compute fallback passed; integration runs on the robot from 25 Nov |
| P8 | Fine-tuned detector | Survivor AP50 0.744 against 0.001 for the baseline; parity passed for FP32 and INT8; same inference time; hints one per feature |
| P8b | Final-cell tape, slots | Tape finder and final-boundary hints deployed; the slots model trained but not deployed |
| P9 | Arena tuning | Not closed as a gate: integration runs and tuning in the practice arena, course-server benchmark and experiments, 25-27 Nov |

Some merges happened before a gate was fully passed, on the owner's explicit decision to get the stack onto the robot for integration tests (for example 25 Nov, P2-P8b); each is logged as an override with the open items. Running the full suite at the end of the 24 Nov session took 653 tests; by 26 Nov the two packages had 925 tests (`colcon test --packages-select lite3_perception lite3_dashboard`), 0 failures, 10 skipped (the bag and network tests, which are run separately with the bags).

## 5. Known open items at the end

- **Stairs-window race.** On walk B, a cell query can be sent within 0.1 s of the injected ON_STAIRS state (the state and the frame time differ by one message). It fails R5's "no query on stairs" check in some replays and passes in others. The frames come from just before the stairs, so the effect is one possibly blurred query.
- **False hints.** Walk B's replay still publishes a few hints that match no feature (for example a stairs hint at a low score). They are passed on to navigation, which decides whether to act.
- **INT8 accuracy criterion.** INT8 survivor recall was 5.2 points *higher* than FP32, which is strictly outside "within 5 points"; reported, not counted as a failure.

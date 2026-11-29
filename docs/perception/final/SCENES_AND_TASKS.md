# Scene understanding, the cell map and tasks

## 1. Why a VLM

Scenes are rooms furnished with miniature and printed props: a toy medical kit, a cardboard stall, a printed radioactive sign. Training a detector for every prop would need box labels for about 20 classes from arena data that did not exist until two days before the competition. A vision-language model reads a scene from a photo with no training, so scenes, objects and hazards come from VLMs, and the detector covers only what navigation and the survivor tasks need.

Two VLMs take the same prompt and reply schema:

| Backend | Access | Notes |
|---|---|---|
| Course server | HTTP on the course network, one query at a time per group | About 3-4 s per query in the lab |
| Cloud | Gemini 3.1 Flash-Lite, REST API, JSON schema with the vocabularies as enums | Chosen on walk A from four models: 11 of 11 valid replies, 1.4 s median latency, best scene accuracy, about US$0.0005 per query |

The prompt states that the images show one cell of an arena, that props are miniatures or printed stand-ins to be read as the real thing, and that every label must come from the given lists. The lists are inserted from `competition.yaml` at start-up, so a vocabulary change needs no prompt edit. Every reply is validated (valid JSON, every field present, every label in its list, confidence in 0..1); anything else counts as no answer.

## 2. Two kinds of VLM request

### Scene boxes (the main path)

Once a second, each camera's sharpest frame from that second (lowest IMU angular rate, then image sharpness) goes to the VLM, which returns a box around every item that shows what a room is set up as, every hazard sign and every printed person, each with a label and the scene it suggests. These boxes go to lidar fusion and are placed exactly like detector boxes. So a scene is located by where its props are, not by where the robot was standing.

Why this path exists: in walk B the robot passed three of the four scene cells without entering them, and the cell-query path (below) resolved only one. Scene boxes resolve scenes from neighbouring cells and through doorways.

- 3 cameras at 1 Hz is 180 requests a minute, about US$0.09 a minute; 8 workers keep up with the 1-3 s latency.
- **Assignment over the arena.** Each scene type occurs in one cell. After every vote, scenes are assigned greedily: (votes, cell, scene) in falling vote order, each cell and each scene used once, with at least 4 votes. A neighbour of the true cell can lead for a while (one led with up to 11 votes before the true cell overtook it on walk B), so a scene is confirmed only at 15 votes.
- On the recorded walks, boxes alone resolved 4 of 4 scene cells on B and 2 of 4 on A with no false cell; the cell queries alone gave 1 and 0.

### Cell queries

When the robot passes a cell, the reporter builds one mosaic from the cameras' views of that cell and sends it to both backends.

- **When.** On each pass through a cell: when the robot comes within 0.25 m of its centre, or at its closest approach if it never does (props can block a centre). Cells passed alongside without entering get a "neighbour pass". At most 2 queries per cell, and none while on stairs, on terrain or pushing a curtain (the body pitches; frames are unusable).
- **Which frames.** For each camera, the frame within 0.5 s of that moment with the lowest IMU angular rate.
- **Open-view check.** A view that looks out through a doorway shows the neighbouring cell and would put its items in the wrong cell. A ray is cast along each camera's axis across the occupancy grid; if no wall of the queried cell closes the view within reach, the view is left out.
- **Mosaic.** The remaining views tiled within 1024 x 768 (the course server's limit), one request per cell.

The answers add votes for the cell's scene, objects, hazards and survivor flag.

## 3. The cell map

Every cell keeps scores for every hypothesis. Evidence and weights:

| Evidence | Votes for | Weight |
|---|---|---|
| Cell query answer with confidence >= 0.5 | its scene; each object and hazard label; survivor if a printed person is visible | 1.0 per backend per request |
| VLM box placed in the cell | that label; survivor for a printed person | 0.5 per frame |
| Persistent, valid detector survivor placed in the cell | survivor | 1.0 per pass |

A cell's scene comes from the box assignment above; a scene that changes needs a clear lead. `none` (a corridor or an empty cell) is a valid answer, and such cells are never used for tasks.

## 4. Tasks

Task targets are written into `competition.yaml` before the run (the organisers allowed this); the robot never reads the task text. A task's answer is the best hypothesis that fits its target:

| Task type | Hypothesis | Score |
|---|---|---|
| object, hazard | (label, cell, the cell's scene) | the cell's score for that label |
| survivor | (cell, the cell's scene) | the cell's survivor score |
| qr | the decoded message | number of decodes |

### Which survivor is M03

Booklet v6.4: exactly two survivors, at most one per cell, one beside the arena's only QR code (M03) and one not (M05).

- **The code's cell** is the cell that holds most of the code's placed decodes.
- **Link:** M03 takes the survivor in the code's cell. If the code is on the near half of a wall and was read from the neighbouring cell, the margin bias pushes it out of its cell. So a neighbouring scene cell with survivor votes also links, when most of the code's points lie within 0.15 m of the shared boundary.
- **M05** takes the best survivor cell other than M03's. Before a link exists it takes the best survivor cell, and moves when the link names that cell.
- **M04** is the linked text, submitted byte for byte as decoded.

### Submit early, overwrite only on a clear lead

Only the latest submission per task counts, and a wrong one scores the same as none. So an early guess costs nothing if it is replaced before the end, but a late flip to a wrong answer loses points.

1. A candidate is **confirmed** when its cell's scene is resolved and **provisional** when the scene leads but is not yet confirmed.
2. Submit as soon as the preferred candidate reaches the threshold (provisional ones too).
3. Replace a submission of the same kind only when a different candidate leads it by a margin (1.0). Ties keep what was submitted, so answers do not flip back and forth.
4. A confirmed candidate replaces a provisional submission as soon as it reaches the threshold.
5. **Final submissions:** on FINISHING, at 300 s after GO, or when the operator presses FINISHED, every task still empty gets its best candidate if it has any support.

In the walk B replay used for the demo video, three provisional survivor submissions were wrong early on (M05 at 20 s, M03 and M05 at 76-78 s) and were all replaced by right ones; the last submission of every task was right.

### Reporting gate

Nothing is collected before GO (`/mission/start`), so the people setting the robot up in front of the cameras do not become survivors. The operator can also switch reporting off and on during a run, for example while the robot is carried back after a fall. Evidence counts only if its image stamp is after the latest opening. The final submissions still run from what was collected.

## 5. Scoring client

- **Payload:** exactly the booklet's JSON, `""` for unused strings and `null` for an unused position, checked against the vocabularies before sending; a payload that fails is not sent (status INVALID) and raises an alert.
- **Delivery:** one request in flight; a queue that holds only the latest payload per task; retries with backoff (1, 2, 4 s, capped at 5 s) on timeouts and server errors; a rejection is never retried; an identical payload that was already accepted is never resent.
- **Evidence:** every request and response is appended to a JSON-lines log, for any scoring dispute.
- **Safety:** `dry_run` is the default for bag replays and every test; the node refuses to start live with the placeholder group ID; the dashboard shows live scoring in red. The arena endpoint (A or B) is a launch argument chosen in the dashboard.

## 6. How scene understanding changed over the week

| Date | Change | Reason |
|---|---|---|
| 21 Nov | Cell queries to both backends, grid mosaic | P4 on walk A: grid mosaics as accurate as per-camera requests at a third of the queries |
| 24 Nov | Neighbour passes; scene boxes added and made the default scene source | Walk B passed three of four scene cells without entering them |
| 26 Nov | Course VLM only (scene boxes off, scenes from cell queries); a course-server benchmark built | Rule update: no cloud VLM for scene detection |
| 27 Nov | Cloud VLM restored exactly as before 26 Nov, from a standby branch | All three owners agreed on competition day that it could be used again |

The standby branch was prepared before the decision, so the restore was a fast-forward merge plus one replay test, not code written on the day.

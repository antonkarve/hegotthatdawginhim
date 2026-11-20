# PLAN P3 | QR | perception

Status: draft for approval (2026-11-21). Started before the P2 gate has passed, by Anton's decision (2026-11-21).

## Goal and scope

From spec 15, P3, and section 6.3: the qr_reader node, with the full-frame scan as the main path and the crop path (idle until the P8 model has a `qr_code` class), a stamp-matched image buffer, and QR message parsing for scene names (`qr_text.py`).

## Branch

`perception/p3-qr`, stacked on `perception/p2-fusion` (the bag test uses `core/truth.py`, `replay.py` and the arena override). Rebased onto `main` once P2 merges.

## Tasks

1. **`core/qr_decode.py`.** `decode(gray) -> [QrResult(text, corners, bbox)]` around `zxingcpp.read_barcodes` (QR only, 1x), and `decode_crop(image, box, margin, upscale)`: crop with margin, decode at 1x, else once more upscaled (cubic). Optional `with_errors` to count codes found but not decoded (for the 6.3 APPROACH question; recorded, not used).
2. **`core/qr_text.py`.** `scene_in_message(text, synonyms) -> scene or None`: case-insensitive, whole words, the first scene by position in the text. "My friend is in the market." gives `market`.
3. **Fixtures** (`tools/qr_fixtures.py`, then `test/fixtures/qr/`): frames and crops from the QR stops of `walk_cells_A` (truth.yaml `qr` stops and the codes in view), plus codes generated at known sizes with `core/qr_sheet.py`. Only frames that a person reading the image can check go in; each with its expected text in `expected.yaml`. Kept small (a few hundred kB).
4. **`nodes/qr_reader_node.py`.**
   - **Scan path:** per camera in `scan_cameras`, the detector's `RateGate` at `scan_rate_hz`; one pending-frame slot per camera, newest wins.
   - **Crop path:** detections of `qr_code` matched to frames by stamp in a per-camera ring buffer of `image_buffer_s`; `crop_queue` (4, oldest dropped); crops first.
   - **One worker thread** decodes; the executor only gates and buffers.
   - **Mission state:** the scan pauses on ON_STAIRS and ON_TERRAIN; crops continue.
   - Publishes `QrDecode` per decode; stats per camera and path every `stats_log_period_s`.
   - Parameters as spec 6.3, added to `perception.yaml`.
5. **Node test** (`test_qr_reader_node.py`): scripted frames, detections and `/mission/state`; the rows of Q4 below.
6. **Bag test** (`test_bag_qr.py`): replays the bag through the detector and qr_reader (the replay harness gains a `/perception/qr` recorder), and checks the QR stops against `truth.yaml`. Development run on walk A; gate run on walk B.
7. **Scan cost:** ms per frame per camera from the replay's stats log; flagged above 25% of one core at the default rates.
8. **Docs:** spec 6.3 (measured cost, the APPROACH finding), section 3, the history, the gate entry.

## Files

- `core/qr_decode.py`, `core/qr_text.py`, `nodes/qr_reader_node.py`, `config/perception.yaml`, `lite3_perception/replay.py`, `tools/qr_fixtures.py` (new)
- `test/test_qr_decode.py`, `test/test_qr_text.py`, `test/test_qr_reader_node.py`, `test/test_bag_qr.py` (new), `test/fixtures/qr/`
- Docs as above

## Gate tests

Q1-Q6 are from spec 15, P3; Q7 is added.

| # | Type | Test | Pass when |
|---|---|---|---|
| Q1 | AUTO | qr_reader on fixture images (crops and frames from the QR stops of `walk_cells_A`, plus generated codes) | All fixture codes decode to the expected text |
| Q2 | AUTO | `pytest` for `qr_text.py` | Scene names and synonyms found; text with no scene returns none |
| Q3 | AUTO | QR stops: replay of `walk_cells_B` through detector and qr_reader against `truth.yaml` (`test_bag_qr.py`) | Every 10 cm and 15 cm code decodes to its true text on each side camera from the centre stops, by the full-frame scan alone; off-centre results recorded; no decode gives a text that is not in `truth.yaml`. JPEG side images in the bag: the harder case |
| Q4 | AUTO (added in spec) | `launch_testing` for qr_reader with frames, scripted detections and scripted `/mission/state` | Scan rates per camera within 10% of `scan_rate_hz`; no scans during ON_STAIRS or ON_TERRAIN while crops still decode; a code too small for the whole frame decodes through a crop with upscaling; with detections delayed 0.5 s, crops still decode (frames matched by stamp); a detection older than `image_buffer_s` is dropped and counted |
| Q5 | AUTO (added in spec) | Scan cost on the dev machine, from the stats log of the bag replay | ms per frame recorded per camera; flagged if the scan would take more than 25% of one core at the default rates |
| Q6 | ROBOT | zxing-cpp on the robot | `pip show` reports 3.1.1 and `import zxingcpp` works on the robot. Logs from 2026-11-20 are in `docs/perception/logs/2026-11-20_zxing_group9/`; I will check them against this criterion and log the result |
| Q7 | AUTO (added) | P0-P2 regression (as P5 S7) | All pass |

Walk A cannot meet Q3: its codes are 10 cm only, and its stops were not the planned centre and off-centre stops. Q3 runs on walk A for development and is logged as such.

## Facts to verify

- Whether zxing-cpp's `return_errors` reports codes too small to decode (6.3): checked on walk A's QR stops.
- Scan cost per 1280 x 720 JPEG-decoded side frame (estimate 25 ms, UNVERIFIED).

## Risks and open questions

- Walk A's `q1` text is the single letter "J", so a false decode of short text is hard to tell from a true one; the "no decode outside truth" rule still applies.
- The left camera saw `q1` from about 1.7 m at the first stop; 10 cm codes at that range may not decode in a 1280 x 720 JPEG. That is recorded, not tuned around.

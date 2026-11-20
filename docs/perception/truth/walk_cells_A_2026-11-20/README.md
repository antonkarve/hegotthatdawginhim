# Ground truth for walk_cells_A_2026-11-20

Fill in `items.csv` and `stops.csv` (Excel or Google Sheets; save as CSV). The agent converts them to `truth.yaml` (`SPEC_PERCEPTION.md` section 15). Delete the example rows (marked `EXAMPLE` in `id` or `notes`).

## Conventions

- **Coordinates:** the `arena` frame.
  - The origin is the start cell's centre, cell (0, 0).
  - +x is the way the robot faced at the start; +y is to its left.
  - Cell (i, j) has its centre at (1.02 i, 1.02 j).
  - Fill in `cell_i` and `cell_j` always. Fill in `x_m` and `y_m` when you know them to about 0.1 m, otherwise leave them blank.
- **Walls:** the side of the cell the item is on: `+x`, `-x`, `+y` or `-y`.
- **Times:** the `t ... s` value in the video header: seconds from the start of the recording.
- **Positions in the video:** the header also shows the robot's position and cell, from SLAM. In this bag SLAM failed at **76.6 s**; after that the header says `POSE LOST`, so take positions from your map.

## items.csv: one row per thing perception should find or avoid

| Column | Meaning |
|---|---|
| `id` | Your short name, used in `stops.csv` (p1, q1, ...) |
| `kind` | `print` (printed survivor), `qr`, `scene` (one row per scene cell), `object` (scene object), `hazard` (hazard sign), `obstacle` (prop), `stairs`, `terrain`, `curtain`, `person_area` (where real people stood) |
| `cell_i`, `cell_j` | Cell index |
| `x_m`, `y_m` | Position in arena, if known |
| `wall` | For items on a wall |
| `height_m` | Height of the item's centre above the floor (prints, QR codes, signs) |
| `size_cm` | QR code size (10 or 15) |
| `label_or_text` | QR text, object label (`food`, `medical_kit`, ...), hazard type, or obstacle description |
| `scene` | For `scene`, `object` and `hazard` rows: the scene type of the cell |
| `centre_blocked` | For `scene` rows: `yes` or `no` |
| `notes` | Anything else |

## stops.csv: one row per stop or crossing, in time order

| Column | Meaning |
|---|---|
| `t_start_s`, `t_end_s` | Bag seconds, from the video |
| `kind` | `start`, `overlay`, `survivor`, `people`, `qr`, `scene_pass`, `stairs`, `terrain`, `curtain`, `walk` (anything else worth noting) |
| `cell_i`, `cell_j`, `x_m`, `y_m` | Where the robot was |
| `cameras` | Cameras that see the thing of interest: `left`, `front`, `right` |
| `in_view` | Items in view: `id@camera`, plus `:distance_m` where the distance is known, separated by `;`. Example: `p7@front:0.5; p8@left:2.0` |
| `size_cm`, `offset_m` | For `qr` stops: code size, and distance from the cell centre (0 at the centre) |
| `notes` | Anything else |

## tasks.csv: the expected answer per task in this layout

| Column | Meaning |
|---|---|
| `task_id` | M01-M05, as in `competition.yaml` |
| `cell_i`, `cell_j` | The answer's cell (blank for M04, whose position is not scored) |
| `scene`, `label`, `message` | The expected `scene_type`, `label` and QR `message`; blank fields are not checked |

A task with no row has no answer in this layout: any submission for it counts as wrong in the mission replay (P6 R5).

## stops.csv: optional `mission_state` column

For a crossing (stairs, terrain, curtain), put `ON_STAIRS`, `ON_TERRAIN` or `PUSHING_CURTAIN` in a `mission_state` column; the mission replay injects that state on `/mission/state` for the stop's time. Leave it blank for stops where a feature is only in view. Walk A has none.

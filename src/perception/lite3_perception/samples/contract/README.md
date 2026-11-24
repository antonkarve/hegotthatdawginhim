# Contract sample messages

Sample messages on the topics perception publishes to mission_nav (`docs/SPEC.md` section 7), for practice runs of mission_nav without the perception stack. They are made up. They follow the message definitions and the section 7 rules, and `test/test_contract_samples.py` checks that. How they are sent is up to mission_nav.

## Mock layout

Cell (i, j) has its centre at (1.02 i, 1.02 j) in `arena`, and the start cell is (0, 0). +x is the robot's initial forward direction and +y is to its left.

```
  y
  ^
  1 |  .     workshop   .        .        terrain
  0 | start  corridor   kitchen  stairs   terrain
 -1 |  .     .          clinic   .        .
    +----------------------------------------------> x
       0     1          2        3        4
```

| Cell | What is there | Used by |
|---|---|---|
| (1, 1) | workshop, `high_voltage` sign | M02; SECOND_VIEW request |
| (2, 0) | kitchen, the survivor with the QR code; the code on its left wall at (2.10, 0.50, 0.35) | M03, M04; APPROACH request |
| (2, -1) | clinic, `hand_tools`, the survivor without a QR code | M01, M05 |
| (2, 0) / (2, -1) boundary | curtain, midpoint (2.04, -0.51) | hint 1 |
| (3, 0) | stairs, foot near x = 2.6 | hint 2 |
| (4, 0), (4, 1) | uneven terrain | hints 3, 4 |

The QR message is "Second survivor is trapped in the clinic".

## Files

| Folder | Topic | Type |
|---|---|---|
| `hints/` | `/perception/hints` | `lite3_interfaces/msg/Hint` |
| `attention/` | `/perception/attention` | `lite3_interfaces/msg/AttentionRequest` |
| `reports/` | `/reports` | `lite3_interfaces/msg/Report` |
| `alerts/` | `/perception/alerts` | `std_msgs/msg/String` |
| `variants/` | any of the above | other outcomes, not in the timeline |

`scenario.yaml` lists every topic with its type and contract QoS, and a timeline of one mock run: when each file is sent, which hints repeat at 2 Hz, and where the robot is at each step.

`/reports/markers` is left out. It is only for RViz on the laptop and is built from the reports.

## Fields to set at send time

- `header.stamp: now`: the "now" placeholder of `ros2 topic pub`. It is meant to be the camera frame time. To test the curtain freshness rule (act only on a hint under about 1 s old), send a curtain hint with a stamp a few seconds in the past.
- `AttentionRequest.expires` is 0 in the files, which means already expired. Set it to the send time + `expires_in_s` (45 s, perception's `request_ttl_s`).

## Example

Each file is a valid `ros2 topic pub` argument. QoS must match section 7.1, for example:

```bash
ros2 topic pub --once --qos-reliability reliable --qos-durability volatile \
  /perception/hints lite3_interfaces/msg/Hint \
  "$(cat src/perception/lite3_perception/samples/contract/hints/curtain_from_kitchen.yaml)"
```

Use `--qos-durability transient_local` for `/reports`, `/perception/alerts` and `/perception/attention`. `ros2 topic pub` cannot set `expires` relative to now, so an attention request sent this way arrives already expired. A short rclpy script that reads `scenario.yaml` handles both stamps and repeats.

## Conventions shown in the samples

- `hint_id` is stable per physical feature. The curtain keeps id 1 when seen from the other side (near and far swap), and the stairs keep id 2 when the floor point is refined.
- Curtain: near and far differ by 1 in exactly one index. Stairs and terrain: near = far = the cell.
- APPROACH has priority 2 and SECOND_VIEW priority 1 (perception's `approach_priority`, `second_view_priority`). A cancel repeats the request's id and type with `cancel: true`.
- `Report`: a newer message with the same `task_id` replaces the older one. M04 (qr) has no cell.
- Alert text is not part of the contract and may change.

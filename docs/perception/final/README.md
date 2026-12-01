# Perception stack and operator dashboard: final report

Owner: Anton (perception section). SUTD 30.119 Legged Robot Challenge, 27 November 2026, DEEP Robotics Lite 3, ROS 2 Humble.

The robot finished **4th overall**, running `main` at commit `2ff5b06`. This folder describes what the perception section built for that run: the perception stack on the robot, and the operator dashboard on the laptop. It is written at the level of architecture, decisions and testing. For node parameters, topic QoS and every threshold, the living documents are the section spec (`../SPEC_PERCEPTION.md`) and the history (`../HISTORY_PERCEPTION.md`), which records each decision with its date and reason.

## What perception had to do

The arena is a grid of 1.02 m cells, set up as an earthquake-damaged building. Some cells are scenes (kitchen, market, workshop, clinic, cleaning room) furnished with miniature props and hazard signs. Two printed "survivors" hang on walls, one of them beside the arena's only QR code. Stairs, rubble ("uneven terrain") and hanging curtains block the way. During one autonomous run of about 6 minutes, the robot reports five tasks to a scoring server:

| Task | Asks for | Answer comes from |
|---|---|---|
| M01 | the cell with a given object (for example a medical kit), and its scene | VLM boxes placed by lidar, cell scene votes |
| M02 | the cell with a hazard sign, its label and scene | VLM boxes placed by lidar, cell scene votes |
| M03 | the survivor beside the QR code, its cell and scene | detector survivors placed by lidar, QR placement, scene votes |
| M04 | the QR code's message, exactly as decoded | QR decoding |
| M05 | the other survivor, its cell and scene | detector survivors placed by lidar, scene votes |

Perception also tells navigation (mission_nav, Luke's section) where the stairs, terrain, curtains and final-cell tape are, and asks it for a second look at cells it could not resolve.

## What was built

- **Five perception nodes on the robot** (ROS 2 Humble, Python): detector, lidar fusion, QR reader, scene query and reporter, plus a scoring client, a side-camera supervisor, a static-frames publisher and an image relay for running the detector on a workstation.
- **A fine-tuned YOLO11n detector** for five classes (survivor, QR code, curtain, stairs, uneven terrain), exported to OpenVINO and run on the robot's CPU. The red tape across the final cell's opening is found by a colour-and-shape finder instead. A sixth class (slots) was trained but not deployed (P8b).
- **Lidar fusion** that places every box, from the detector and from the VLM, in the arena frame and in a cell, with geometric checks that reject people standing outside the arena.
- **Two VLM paths for scenes:** scene boxes on every camera frame once a second, and whole-cell queries when the robot passes a cell. The cloud VLM was Gemini 3.1 Flash-Lite; the course VLM server took the same prompt.
- **A reporter** that keeps a per-cell map of votes, resolves each cell's scene, assigns survivors and the QR code to tasks, submits early and overwrites only on a clear lead.
- **An operator dashboard** (PyQt5, on the laptop): run state, arena map, tasks, hints, scenes, cameras, and every operator command as one button, sent over ssh. It never publishes on ROS.
- **Test infrastructure:** about 530 unit and node tests in `lite3_perception` and 70 in `lite3_dashboard`, bag-replay gate tests checked against hand-written ground truth (`truth.yaml`), mock VLM and scoring servers, and HUMAN test procedures with evidence kept in `../logs/`.

## Documents

| File | Contents |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | Hardware, nodes, data flow, compute placement, interfaces with the other sections |
| [DETECTION_AND_LOCALISATION.md](DETECTION_AND_LOCALISATION.md) | Cameras and calibration, the detector and its training, lidar fusion, cells, QR decoding, navigation hints |
| [SCENES_AND_TASKS.md](SCENES_AND_TASKS.md) | VLM scene boxes and cell queries, the cell map, task assignment, submission rules, the scoring client |
| [DASHBOARD.md](DASHBOARD.md) | The operator dashboard: purpose, layout, data sources, commands, how it was built and tested |
| [SETUP_AND_OPERATION.md](SETUP_AND_OPERATION.md) | Build, configuration, bring-up, the run-day procedure, failure fallbacks |
| [TESTING.md](TESTING.md) | Phase gates, test types, bag replays against ground truth, results per phase |
| [EXPERIMENTS.md](EXPERIMENTS.md) | Approaches tried during prototyping: what failed, what changed, what made the final cut |
| [MEDIA.md](MEDIA.md) | The demo video and the dashboard capture: what they show and how to regenerate them |

## Timeline

| Date (Nov 2026) | Milestone |
|---|---|
| 12-17 | P0 skeleton; shared interface contract agreed; side cameras brought up on the robot (P1 H1) |
| 17-19 | P1 detector: pretrained YOLO11n on OpenVINO, rates and load measured on the robot with SLAM and Nav2 |
| 20 | Session A bags (checkerboards, overlay poses); bag-first testing adopted |
| 20-21 | P2 calibration and lidar fusion; P3 QR; P4 VLM backends; P5 scoring client; P6 reporter |
| 23 | Session B: walks A and B through a mock arena with hand-written ground truth |
| 24 | P8 fine-tuned detector trained and deployed; scene boxes from the VLM; booklet v6.4 task rules |
| 25 | P8b tape and slots; integration with mission_nav; one-command bring-up; operator dashboard |
| 26 | Workstation detector for competition runs; new camera mounts refitted; course-VLM-only rule |
| 27 | Cloud VLM allowed again (all owners agreed); competition: **4th place** |

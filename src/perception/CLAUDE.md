# Perception section

Section: perception. Owner: Anton.

- Spec: `docs/perception/SPEC_PERCEPTION.md` (code layout in section 3, phases and gates in section 12).
- History: `docs/perception/HISTORY_PERCEPTION.md` (current phase and gate status in the latest entries).

Key local rule: logic goes in ROS-free `core/` modules, unit-tested with plain `pytest`. Nodes are thin wrappers: convert messages to plain Python types, call `core/`, convert back.

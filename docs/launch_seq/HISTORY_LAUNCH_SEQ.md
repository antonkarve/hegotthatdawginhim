# Launch_seq Section History

Entries follow `AGENTS.md` section 7 and are appended at the bottom.

## 2026-11-25 | P0 | Section spec written; scope set to balloon alignment
- By: Claude Code (agent), for WS
- Changed: `docs/launch_seq/SPEC_LAUNCH_SEQ.md`, `docs/launch_seq/HISTORY_LAUNCH_SEQ.md`, `docs/launch_seq/plans/PLAN_P0_LAUNCH_SEQ.md`
- Why:
  - Owner decision (WS, 2026-11-25): ignore the drone entirely; launch_seq only turns the robot on the spot until the target balloon is centred in the front colour image, and reports it on `/launch_seq/status`. This fits the existing contract (`docs/SPEC.md` 7.3) unchanged.
  - Classical OpenCV detector (colour threshold plus shape checks) instead of a trained model: a single coloured balloon is a simple target, it needs no training data with two days to the competition, and it runs in milliseconds on the NUC CPU. A trained OpenVINO model remains the fallback if P1 fails.
  - Heading for the 60 deg limit from integrating the `/imu/data` gyro; TF `odom -> base_link` is the alternative.
  - Three phases: P0 without the robot, P1 recordings of the real balloon, P2 closed loop.
- Tests: none
- Open:
  - Balloon colour, size, distance and height UNVERIFIED (owner to supply).
  - Booklet v6.4 (p. 8, drone rules) differs from `docs/SPEC.md` on the drone: the drone is guided automatically and launches are triggered by the Marshal, not flown remotely by the team; the +10 repositioning bonus is missing from table G. Out of scope by the owner's decision; reported to the owner, shared spec not edited.
  - Mission_nav has no STATE_LAUNCH_ALIGN handling or `/launch_seq/cmd_vel` mux input yet (checked `main` and `origin/mission_nav/integration-run`, 2026-11-25). P2 depends on it.
  - The contract allows no search sweep; see spec section 10.

# Proposal for mission_nav: operator Finish and Launch-align services (2026-11-26)

From: perception (Anton). To: mission_nav (Luke). Needs: Luke's implementation in `src/mission_nav/`, and the agreement of all owners for the two contract additions in section 5 (`docs/SPEC.md` 7.3, `AGENTS.md` section 3).

**Status:** proposed, not agreed.

## 1. Why

On the day we want two dashboard buttons:

- **Finished.** The robot is in the final cell and we want the run to end there, whether it got there by itself or by teleop. Rule 3 already lets the team "manually stop the robot in the final cell" (SPEC 3).
- **Launch align.** Hand the robot over to launch_seq to turn it for the drone.

Neither can be done from the dashboard on its own. `/mission/state` has a single publisher, mission control. If anything else published FINISHING or LAUNCH_ALIGN, mission control would overwrite it, the state machine would carry on driving, and the pause lock would not change. So the buttons must ask mission control to change state, as GO (`rr go` → `/mission_nav/start`) and Manual (`rr manual` → `/mission_nav/manual`) already do.

As of `main` at `67f9cc3` and every `origin/mission_nav/*` branch, mission control never enters `STATE_LAUNCH_ALIGN`. `core/states.py` says so: "mission control does not produce it yet". The velocity mux also has no `/launch_seq/cmd_vel` input. SPEC 7.3 already asks mission_nav for an operator command that enters LAUNCH_ALIGN from MANUAL or PAUSED ("Manual entry to launch alignment"). The `launch_align` service below is that command.

Perception is already covered on its side. The reporter treats LAUNCH_ALIGN as FINISHING. Since today it also has `/perception/finish` (`std_srvs/Trigger`), which makes the final submissions on request. The dashboard's FINISHED button calls it now. It does not touch the mission state.

## 2. Two new services on mission control

Both are `std_srvs/Trigger`, declared like `start`, `stop` and `manual`: a name parameter in `mission_nav.yaml` and `create_service` in `mission_control_node.py`. As with `_on_start`, `success` is true only when the state changed; otherwise `message` says why.

### `/mission_nav/finish` (`finish_service`): end the run here

| From | Result |
|---|---|
| EXPLORING, APPROACHING | Cancel the active Nav2 goal (no outcome reported), drop any detour, then FINISHING with `finished = True`. The lock is set, so the robot stops where it is |
| FINISHING, not yet finished | The same: stop now instead of driving on to the middle or turning to the opening |
| MANUAL, PAUSED | FINISHING with `finished = True` (reached by teleop, or the run ended short in the final cell) |
| FINISHING, finished | No change; `success = true`, message "already finished" |
| ON_STAIRS, ON_TERRAIN, PUSHING_CURTAIN | Refused: stopping halfway through a crossing is unsafe. The operator uses STOP or Manual instead |
| LAUNCH_ALIGN | Refused (already past finishing) |

The lock and the state then follow the existing path: `mark_finished()`, `_publish_state()`, `_publish_pause()`. Perception gets FINISHING and flushes. If the robot was teleoperated in, the dashboard will already have called `/perception/finish`; the reporter flushes only once, so the second request does nothing.

### `/mission_nav/launch_align` (`launch_align_service`): hand over to launch_seq

| From | Result |
|---|---|
| FINISHING with `finished = True` | LAUNCH_ALIGN |
| MANUAL, PAUSED | LAUNCH_ALIGN (SPEC 7.3, manual entry) |
| anything else | Refused: the robot must be stopped in the final cell first |

The SPEC 7.3 "Launch handover" row says how LAUNCH_ALIGN is left: teleop (the `manual` service), a stop (the `stop` service or a marshal stop) or an operator command. The existing `MANUAL` and `STOP` events already go to MANUAL and PAUSED from any state, so nothing more is needed.

### Optional: enter LAUNCH_ALIGN by itself

SPEC 10 says that "until answered, mission_nav enters STATE_LAUNCH_ALIGN on arrival". `_finish_in_final()` could fire the same event once the robot has stopped. Your call. Until the coordinators answer the question, the button alone is the safer choice.

## 3. State machine (`core/state_machine.py`)

```python
FINISH = 'finish'               # finish service: stop in the final cell
LAUNCH_ALIGN = 'launch_align'   # launch_align service: hand over to launch_seq
```

`MissionStateMachine.handle()` sets `finished = False` on every change, so FINISH needs its own method rather than a table row, e.g.:

```python
def finish(self) -> bool:
    """Stop in the final cell now; False if not allowed from this state."""
    if self.state not in (S.EXPLORING, S.APPROACHING, S.FINISHING,
                          S.MANUAL, S.PAUSED):
        return False
    self.state, self.finished = S.FINISHING, True
    return True
```

LAUNCH_ALIGN can be a guarded table entry. It is allowed from `(FINISHING, finished)`, MANUAL and PAUSED.

`locked` and `driving` in LAUNCH_ALIGN: `driving` is False, so no Nav2 goals and no behaviours start. `locked` is the subject of section 4.

`states.py`: remove the comment saying the state is not produced yet.

## 4. The mux: getting launch_seq's turn commands to the robot

Today the pause lock in `twist_mux.yaml` has priority 255, above every source. If LAUNCH_ALIGN keeps the lock set, launch_seq can never turn the robot. If it clears the lock and `/launch_seq/cmd_vel` is a plain twist_mux source, launch_seq could drive the robot in any state. SPEC 7.3 rules that out: "in every other state the mux ignores that input".

Proposed:

1. **`locked` is False in LAUNCH_ALIGN.** Nav2 has no goal and no behaviour runs, so the only live source is the launch input below.
2. **A gate in the locomotion manager or mission control, not in twist_mux.** It subscribes to `/launch_seq/cmd_vel` and republishes on a new mux input, `/cmd_vel/launch`, only while the mission state is LAUNCH_ALIGN. It keeps only `angular.z`, clamps it to 0.3 rad/s, and zeroes every other field (SPEC 7.3 "Launch commands").
3. **The twist_mux source**: `launch: {topic: /cmd_vel/launch, timeout: 0.5, priority: 20}`. That is below `teleop` (100) and `behaviour` (50) and above `nav` (10). The 0.5 s timeout stops the robot if launch_seq stops publishing (SPEC 7.3).
4. **Locomotion manager**: in LAUNCH_ALIGN it keeps the gait and heartbeat as in FINISHING. It is not in `NAV_STATES`, so the unstick step stays off, which is what we want for a turn on the spot.

Without items 1 to 3, the Launch-align button still changes the state and launch_seq still reports, but the robot never turns. That is safe but useless.

## 5. Contract additions (`docs/SPEC.md` 7.3)

These two are new beyond what is agreed today, so all owners must agree them. Anton applies the shared edit with `ALLOW_SHARED=1` once agreed.

- **New row "Operator finish".** Mission_nav provides an operator command that stops the robot where it is and enters STATE_FINISHING with the run ended (lock set), from EXPLORING, APPROACHING, FINISHING, MANUAL or PAUSED, but not during a stairs, terrain or curtain crossing. It is for rule 3's "manually stop the robot in the final cell". The mechanism is mission_nav's choice, documented in its spec.
- **Extend "Manual entry to launch alignment".** Allow entry from STATE_FINISHING once the robot has stopped in the final cell, as well as from STATE_MANUAL and STATE_PAUSED.

No message or topic changes: both services are mission_nav-internal (`/mission_nav/...`).

## 6. `run_robot.sh`

```bash
  finish) call finish ;;
  launch-align) call launch_align ;;
```

Add both to the usage text. Running them in the stand-in tests of `test_run_robot_sh.py` should show exactly `service call /mission_nav/finish` and `/mission_nav/launch_align`.

## 7. Dashboard follow-up (perception, once 2 to 6 are merged)

- **FINISHED button** (`finish` in `lite3_dashboard/config/dashboard.yaml`): add `{rr: finish}` after `{bringup: finish}`. Perception's flush comes first, so it does not depend on mission_nav answering.
- **New LAUNCH ALIGN button**: `{rr: launch-align}`, `tier: mode`, `allowed_in_run: true`. It is marked (not blocked) when the mission state is not FINISHING, MANUAL or PAUSED, or when nothing has arrived on `/launch_seq/status`.

## 8. Suggested tests (mission_nav)

- `test_state_machine.py`: `finish()` from each allowed state gives FINISHING with `finished` and `locked`, and is refused on stairs, terrain or curtain and in LAUNCH_ALIGN. LAUNCH_ALIGN from finished FINISHING, MANUAL and PAUSED; refused from EXPLORING and from FINISHING before arrival. MANUAL and STOP from LAUNCH_ALIGN.
- Mission flow (as `test_mission_flow_p5.py`): `finish` during an exploration goal cancels it and reports no outcome; `launch_align` then publishes state 9 and releases the lock.
- Mux gate: `/launch_seq/cmd_vel` reaches `/cmd_vel/launch` only in LAUNCH_ALIGN, with `linear.*` zeroed and `angular.z` clamped to 0.3; nothing in FINISHING, EXPLORING or MANUAL; zero output 0.5 s after the input stops.

## 9. Open questions for Luke

1. Should `finish` also be accepted while a detour is queued but not yet sent? The proposal says yes: cancel and drop it.
2. Should `launch_align` be entered by itself on arrival (section 2, optional), or only by the button until the coordinators answer the SPEC 10 question?
3. Where should the gate go: in the locomotion manager (which already follows the mission state) or in mission control?

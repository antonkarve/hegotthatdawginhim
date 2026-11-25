# AGENTS.md

Onboarding for any coding agent working in this repository. Read this file in full before doing anything else. It is shared by all sections; do not edit it unless your owner tells you to in the current session.

## 1. What this repository is

ROS 2 Humble software for a DEEP Robotics Lite 3 quadruped in the SUTD 30.119 Legged Robot Challenge (27 Nov 2026): autonomous exploration of an earthquake-damaged arena, scene understanding with a course VLM server, survivor search, stairs, terrain and curtains. The repository root is the colcon workspace.

Three sections, developed in parallel by three people and their agents:

| Section | Owner | Spec | History | Phase plans | Code |
|---|---|---|---|---|---|
| perception | Anton | `docs/perception/SPEC_PERCEPTION.md` | `docs/perception/HISTORY_PERCEPTION.md` | `docs/perception/plans/` | `src/perception/` |
| mission_nav | Luke | `docs/mission_nav/SPEC_MISSION_NAV.md` | `docs/mission_nav/HISTORY_MISSION_NAV.md` | `docs/mission_nav/plans/` | `src/mission_nav/` |
| launch_seq | TODO(launch_seq): owner name | `docs/launch_seq/SPEC_LAUNCH_SEQ.md` | `docs/launch_seq/HISTORY_LAUNCH_SEQ.md` | `docs/launch_seq/plans/` | `src/launch_seq/` |

Everything else is shared: `AGENTS.md`, `CLAUDE.md`, `README.md`, `docs/SPEC.md`, `src/lite3_interfaces/`, `src/lite3_bringup/`, `.githooks/`, `.gitignore`, `.gitattributes`.

## 2. Start of every session

1. Find your section: `git config --get lite3.owner` returns `perception`, `mission_nav` or `launch_seq`. If it is unset, ask your owner and stop.
2. Read, in order:
   1. `docs/SPEC.md`: challenge, constraints, frames, the interface contract (section 7).
   2. Your section spec.
   3. Your section history: the latest entries tell you the current phase and gate status.
   4. The current phase plan in your section's `plans/` folder, if one exists.
3. `git fetch origin`. Start new work on a fresh branch from `origin/main`; continue existing work by rebasing its branch onto `origin/main` (section 8.2).
4. Tell your owner, in two or three lines, what phase you are in and what you intend to do next.

## 3. Ownership rules

- **Edit only your own section.** Never modify files in another section.
- **Shared paths need explicit permission.** Change a shared file only when your owner asks for that specific change in the current session. Otherwise write the proposed change (file, diff, reason) in your reply and stop.
- **The interface contract (`docs/SPEC.md` section 7, `src/lite3_interfaces/`) changes only by agreement of all owners.** Never change it to make your own code work; propose the change instead.
- **The pre-commit hook enforces this.** It rejects commits that touch another section, and commits that touch shared paths unless `ALLOW_SHARED=1` is set. Never use `--no-verify`, never set `ALLOW_SHARED` yourself, and never edit the hooks. If a commit is rejected, stop and report which files caused it.

## 4. Phase-gated workflow

All work is split into phases, defined with their gate tests in your section spec. A phase is done only when every gate test passes.

### 4.1 Plan

Before writing code for a phase, write a plan at `docs/<section>/plans/PLAN_P<n>_<SECTION>.md` (e.g. `PLAN_P3_PERCEPTION.md`) containing:

- Goal and scope, quoted from the spec.
- Tasks in order, each small enough to finish and test in one sitting.
- Files to create or change.
- The gate tests copied from the spec, plus any you add, each tagged AUTO or HUMAN.
- Facts to verify before relying on them (section 6).
- Risks and open questions.

Show the plan to your owner and wait for approval before implementing.

### 4.2 Implement

- Work task by task. Run the relevant AUTO tests after each task, not only at the end.
- Commit after each working task (section 8).
- If the spec is ambiguous or wrong, stop and ask. Do not resolve design questions silently.

### 4.3 Gate

Gate tests always run on your branch rebased onto the latest `main` (section 8.2), so they test your code together with everything already merged.

1. Run every AUTO gate test. Report each one: command, result, and output summary for failures. Record the commit hash tested.
2. For each HUMAN gate test, write a procedure in the phase plan:
   - Setup: hardware, network, bags, launch commands.
   - Steps.
   - Expected result and pass criterion.
   - What to record (numbers, screenshots, bag names).
   - The branch and commit hash to test.

   Then stop and ask your owner to run it and report back.
3. When all tests pass, log the gate in your section history (section 7), with the commit hash tested.
4. Report that the gate has passed and the branch is ready to merge. Do not merge until your owner tells you to (section 8.3).
5. Do not start the next phase until the gate has passed and the phase is merged, unless your owner says so; log that override.

### 4.4 Tests are fixed points

- You may add gate tests. You may not remove, weaken, skip or loosen the pass criteria of a gate test without your owner's approval, logged in your section history.
- Fix the code, not the test. If you believe a test is wrong, say why and ask.
- A skipped test (missing bag, missing hardware) is not a pass.

## 5. Environment

- Ubuntu 22.04, ROS 2 Humble, Python (`rclpy`). Use Humble APIs and documentation, not Rolling, Iron or Jazzy.
- Development machines run Ubuntu in WSL2. Keep the workspace under the Linux home directory, not `/mnt/c`.
- Robot computer: ASUS NUC 13 Pro VM, 6 GB RAM, no NVIDIA GPU. Keep memory and CPU use in mind.
- Build and test:

  ```bash
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install --packages-up-to <package>
  source install/setup.bash
  colcon test --packages-select <package>
  colcon test-result --verbose
  ```

- `ROS_DOMAIN_ID`: **9** (agreed 2026-11-17). Set it in every terminal on the robot, workstation and laptop; other teams share RI_network. For local tests, use a different value with `ROS_LOCALHOST_ONLY=1` so test runs never mix with live traffic.
- **Safety:** never run anything that commands robot motion on the real robot. All tests involving motion on the real robot are HUMAN tests run by the owner.
- **Installs:** add dependencies to `package.xml` and, for pip packages, to the package's `requirements.txt`. Ask your owner before running `sudo apt install`, a system-wide `pip install`, or anything that changes the machine outside the workspace.

## 6. Facts and verification

- Do not state Lite 3 SDK interfaces, topic names, message types, frame names or sensor specifications from memory. Check them on the robot (`ros2 topic list`, `ros2 topic info -v`, `ros2 interface show`, `ros2 run tf2_tools view_frames`), in official DEEP Robotics or ROS 2 Humble documentation, or in the project docs.
- If you cannot check a fact, mark it `UNVERIFIED` where you use it (spec, plan or a code comment) and list it in your report.
- When you verify a fact, update the place it is marked and log it in your section history.

## 7. Section history

Your section history is the chronological record of key changes, decisions and gate results. Append new entries at the bottom. Git records what changed; history records why.

Log an entry for: each completed task or set of related tasks, each design decision or deviation from the spec, each verified fact, each gate result, each owner approval needed by section 4.

Format:

```markdown
## YYYY-MM-DD | P<n> | <short title>
- By: <agent or person>
- Changed: <areas or files>
- Why: <reason, decision, alternative rejected>
- Tests: <commands and results, or "none">
- Open: <follow-ups, UNVERIFIED facts, or "none">
```

Gate entries use the title `GATE P<n> PASSED` and list every gate test with its result, including who ran each HUMAN test and when.

## 8. Git

### 8.1 Branches and commits

- Work on a short-lived branch named `<section>/<topic>` (e.g. `perception/qr-linking`), created from the latest `main`.
- Small commits, each building and passing its tests. Message format: `<section>: <imperative summary>` (e.g. `perception: add covering-view counter`).
- No AI attribution in commit messages or PR descriptions: no `Co-Authored-By` trailer naming an AI, no "Generated with" line. The `commit-msg` hook strips these, but do not add them.
- Never commit bags, `build/`, `install/` or `log/`. Model weights are committed only as exported OpenVINO models: perception's in `src/perception/lite3_perception/models/*_openvino/`, listed with checksums in `src/perception/lite3_perception/tools/models.yaml`, and launch_seq's in `src/launch_seq/lite3_launch_seq/models/*_openvino/`, listed with checksums in `src/launch_seq/lite3_launch_seq/tools/models.yaml`. Source weights (`.pt`) and training outputs are never committed.

### 8.2 Before running gate tests: update from main

```bash
git fetch origin
git rebase origin/main
```

- If the rebase conflicts in your own section's files, resolve them and continue. If it conflicts in shared files or another section's files, abort (`git rebase --abort`) and ask your owner.
- If the incoming commits touched shared paths (`src/lite3_interfaces/`, `src/lite3_bringup/`), do a clean build: remove `build/`, `install/` and `log/`, then build. Otherwise an incremental build is enough.
- Then build and run the gate tests (section 4.3).

### 8.3 Merging to main

Merge only when your owner explicitly tells you to in the current session, after the gate has passed. Then:

```bash
git fetch origin
git rebase origin/main                 # no-op if main has not moved
# if main moved: rebuild and re-run all AUTO gate tests; stop if any fail
git checkout main
git pull --ff-only origin main
git merge --ff-only <section>/<topic>
git push origin main
git branch -d <section>/<topic>
git push origin --delete <section>/<topic>   # only if the branch was pushed
```

- Fast-forward only, so `main` stays linear. If `--ff-only` or the push fails because `main` moved, go back to the rebase step.
- If `main` moved after HUMAN gate tests were run and the incoming changes touch anything those tests depend on (shared paths, the interface contract), tell your owner before merging; they decide whether to re-run them.
- Log the merge in your section history: branch, final commit hash, and whether AUTO tests were re-run.
- Never force-push `main`. Never rewrite history that has been pushed to `main`.

## 9. Code standards (all sections)

- PEP 8, type hints on public functions, short docstrings. Keep the default `ament_python` lint tests (flake8, pep257) passing.
- Comments explain intent and non-obvious reasoning, briefly. No emojis in comments or log messages. No planning notes or thought process in comments.
- All thresholds, rates, paths and topic names are ROS parameters in the package's `config/` YAML (`docs/SPEC.md` section 8).
- Keep logic testable without ROS where practical: pure-Python modules for algorithms, thin node wrappers for ROS I/O.
- Every network call or external dependency has a timeout and a defined fallback. Never block a node's executor on I/O.
- Prefer standard message types and existing ROS 2 packages over custom code when they fit.

### Section-specific conventions

- perception: see `docs/perception/SPEC_PERCEPTION.md` section 3.
- mission_nav: TODO(mission_nav).
- launch_seq: TODO(launch_seq): see `docs/launch_seq/SPEC_LAUNCH_SEQ.md` once written.

## 10. When to stop and ask your owner

- A plan is ready for approval, or a HUMAN gate test needs running.
- A gate has passed and the branch is ready to merge.
- A rebase conflicts outside your own section.
- The spec is ambiguous, contradicts itself, or looks wrong.
- You need a change in a shared path or in another section.
- A gate test looks wrong.
- A fact you need cannot be verified.
- You need to install something outside the workspace.
- Anything would command motion on the real robot.

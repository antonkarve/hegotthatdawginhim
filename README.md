# Lite 3 Search-and-Rescue (SUTD 30.119)

ROS 2 Humble software for a DEEP Robotics Lite 3 quadruped in the 30.119 Legged Robot Challenge (27 Nov 2026). The robot explores an earthquake-damaged arena autonomously, finds survivors, rooms and hazards, and crosses stairs, terrain and curtains to the drone launch area.

The repository root is the colcon workspace.

## Sections and documents

| Section | Owner | Spec | History | Code |
|---|---|---|---|---|
| perception | Anton | `docs/perception/SPEC_PERCEPTION.md` | `docs/perception/HISTORY_PERCEPTION.md` | `src/perception/` |
| mission_nav | Luke | `docs/mission_nav/SPEC_MISSION_NAV.md` | `docs/mission_nav/HISTORY_MISSION_NAV.md` | `src/mission_nav/` |
| launch_seq | WS | `docs/launch_seq/SPEC_LAUNCH_SEQ.md` | `docs/launch_seq/HISTORY_LAUNCH_SEQ.md` | `src/launch_seq/` |

- `docs/SPEC.md`: system specification and the interface contract between the sections.
- `AGENTS.md`: rules and workflow for coding agents.
- Everything outside the section folders is shared.

## Architecture

![ROS 2 architecture: perception, mission_nav and launch_seq stacks and the topics between them](docs/perception/final/media/architecture_overview.png)

The three stacks run independently and meet only at the topics of the interface contract (`docs/SPEC.md` section 7). Mission_nav is the only path to the robot's motion; perception and launch_seq never command it directly.

## Requirements

- Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop`), `git`, `python3-pip`, `python3-colcon-common-extensions`, `python3-rosdep`.
- On Windows: Ubuntu 22.04 in WSL2. Clone into the Linux home directory (e.g. `~/lite3_ws`), not under `/mnt/c`; builds are much slower there and file permissions are unreliable, which can disable the git hook.

## One-time setup per clone

```bash
git clone <repo-url> ~/lite3_ws
cd ~/lite3_ws

# Enable the ownership hook and declare your section
git config core.hooksPath .githooks
git config lite3.owner perception          # or: mission_nav, launch_seq

# The hooks must be executable
ls -l .githooks/                           # expect -rwxr-xr-x on both
```

Check that the hook works: stage any file in another section and try to commit. The commit should be rejected with a message from `pre-commit`. Then unstage it with `git restore --staged <file>`.

Install dependencies:

```bash
source /opt/ros/humble/setup.bash
sudo rosdep init                           # skip if already initialised
rosdep update
rosdep install --from-paths src --ignore-src -y

# perception pip dependencies
pip install --user -r src/perception/lite3_perception/requirements.txt
# mission_nav pip dependencies: TODO(mission_nav)
# launch_seq pip dependencies: TODO(launch_seq)
```

Set the ROS domain in `~/.bashrc` (other teams share RI_network):

```bash
export ROS_DOMAIN_ID=9
```

## Build and test

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

colcon test
colcon test-result --verbose
```

Build or test one package and its dependencies with `--packages-up-to <package>` or `--packages-select <package>`.

After pulling changes to `src/lite3_interfaces/` or `src/lite3_bringup/`, do a clean build:

```bash
rm -rf build install log && colcon build --symlink-install
```

## Running

```bash
# Full system: TODO(both)
ros2 launch lite3_bringup <TODO>.launch.py

# Perception only
ros2 launch lite3_perception perception.launch.py

# Launch alignment only: TODO(launch_seq)

# Perception on a recorded bag
ros2 launch lite3_perception perception_bag.launch.py
ros2 bag play <bag> --clock
```

## Commits and the ownership hook

The pre-commit hook enforces the section split:

| Staged files | Result |
|---|---|
| Your own section only | Accepted |
| Any file in another section | Rejected |
| Shared files | Rejected unless `ALLOW_SHARED=1` is set |
| Shared files mixed with section files | Rejected; commit shared files on their own |

To commit shared files:

```bash
ALLOW_SHARED=1 git commit -m "shared: <summary>"
```

Rebases and fast-forward merges do not run the hook; the commits they bring in were checked when they were made.

A second hook, `.githooks/commit-msg`, removes AI attribution from every commit message (`Co-Authored-By` trailers naming Claude or an anthropic.com address, and "Generated with Claude Code" lines). Human co-author trailers are kept. It runs automatically once `core.hooksPath` is set.

## Working with coding agents

- Start Claude Code (or another agent) from the repository root. It reads `CLAUDE.md`, which imports `AGENTS.md`, then finds its section from `git config lite3.owner`.
- Agents work in phases defined in the section spec. Each phase needs your approval of its plan, and ends with a gate of AUTO tests (run by the agent) and HUMAN tests (run by you). See `AGENTS.md` section 4.
- Agents test on their branch rebased onto the latest `main`, and merge to `main` only when you tell them to.
- Agents never command motion on the real robot. Motion tests are yours.

## Not in git

Bags, model weights and build outputs are not committed. Storage location for bags and weights: TODO(both).

## Troubleshooting

| Problem | Fix |
|---|---|
| Hooks do not run | Check `git config core.hooksPath` returns `.githooks`; check the files are executable (`chmod +x .githooks/*`) |
| Hook fails with `bad interpreter` or `\r` errors | The file has CRLF line endings: `sed -i 's/\r$//' .githooks/*` (`.gitattributes` prevents this for new checkouts) |
| `lite3.owner is not set` | `git config lite3.owner <perception|mission_nav|launch_seq>` |
| Messages from `lite3_interfaces` missing or outdated after a pull | Clean build (above), then `source install/setup.bash` |
| Topics from the robot not visible | Same `ROS_DOMAIN_ID` on every machine; all on RI_network |

## Repository bootstrap (done once by Anton)

Recorded for reference if the repository is ever recreated.

1. Create the structure, then make the initial commit **before** enabling the hook (it contains files from both sections and shared files):

   ```bash
   git add -A
   git add --chmod=+x .githooks/pre-commit .githooks/commit-msg
   git commit -m "Initial structure"
   git push -u origin main
   ```

2. Then run the one-time setup above.

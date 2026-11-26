#!/bin/bash
# Update the robot computer's workspace (~/hegotthatdawginhim, a clone of the
# repository; both sections run from it since 2026-11-25) to a branch, build
# every package and run the checks. Run on the laptop, from the repository
# root. Needs the ssh key for the robot computer.
#
#   deploy_robot.sh              main
#   BRANCH=<branch> deploy_robot.sh
#   DASHBOARD=0 deploy_robot.sh  without step 6
#
# Step 6 (owner, 2026-11-26): after ALL PASS, the operator dashboard
# (perception's lite3_dashboard) is opened on the laptop, connected to the
# robot at the address deployed to, unless one is already running.
#
# The robot pulls from GitHub when it can (it has internet on RI_network);
# otherwise the laptop sends a git bundle of the branch over ssh (a few MB),
# so a cable to the laptop is enough. The robot's clone must have no
# uncommitted changes to tracked files: the script stops and lists them.
# Nothing here commands the robot.
set -euo pipefail
ROBOT=${ROBOT:-user@192.168.10.79}
ROBOT_WS=${ROBOT_WS:-hegotthatdawginhim}    # under the robot user's home
BRANCH=${BRANCH:-main}
SSH="ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=5"
PACKAGES="lite3_mission lite3_locomotion lite3_perception lite3_launch_seq"

[ -d src/mission_nav ] || { echo "run from the repository root"; exit 2; }
git fetch -q origin "$BRANCH"
C=$(git rev-parse --short "origin/$BRANCH")
echo "1/5 deploying origin/$BRANCH at $C to $ROBOT:~/$ROBOT_WS"

$SSH "$ROBOT" "test -d ~/$ROBOT_WS/.git" || {
  echo "no clone at ~/$ROBOT_WS on the robot. Once, with internet on the robot:"
  echo "  git clone https://github.com/antonkarve/hegotthatdawginhim.git ~/$ROBOT_WS"
  exit 1; }
DIRTY=$($SSH "$ROBOT" "cd ~/$ROBOT_WS && git status --porcelain --untracked-files=no")
if [ -n "$DIRTY" ]; then
  echo "STOP: tracked files changed on the robot (not touched; tell the owner):"
  echo "$DIRTY"; exit 1
fi

if $SSH "$ROBOT" "cd ~/$ROBOT_WS && timeout 20 git fetch -q origin $BRANCH"; then
  echo "2/5 the robot fetched from GitHub"
else
  echo "2/5 the robot has no route to GitHub: sending a bundle"
  B=$(mktemp -d)/lite3.bundle
  git bundle create "$B" "origin/$BRANCH" -q 2>/dev/null || git bundle create "$B" "origin/$BRANCH"
  for try in 1 2 3 4 5; do
    if scp -o BatchMode=yes -o ConnectTimeout=10 -C "$B" "$ROBOT:~/lite3.bundle"; then sent=1; break; fi
    echo "copy failed (try $try of 5); retrying in 5 s"; sleep 5
  done
  [ "${sent:-0}" = 1 ] || { echo "COPY FAILED: check the route to the robot"; exit 1; }
  $SSH "$ROBOT" "cd ~/$ROBOT_WS && git fetch -q ~/lite3.bundle origin/$BRANCH:refs/remotes/origin/$BRANCH"
fi

$SSH "$ROBOT" "set -e; cd ~/$ROBOT_WS; git checkout -q $BRANCH 2>/dev/null || git checkout -q -b $BRANCH origin/$BRANCH; \
  git merge -q --ff-only origin/$BRANCH; echo \"3/5 robot at \$(git rev-parse --short HEAD) on \$(git rev-parse --abbrev-ref HEAD)\""
$SSH "$ROBOT" "cd ~/$ROBOT_WS && [ \"\$(git rev-parse --short HEAD)\" = $C ]" || {
  echo "STOP: the robot is not at $C (its branch has commits of its own?)"; exit 1; }

$SSH "$ROBOT" "set -e; source /opt/ros/humble/setup.bash; cd ~/$ROBOT_WS; \
  colcon build --symlink-install --packages-up-to $PACKAGES 2>&1 | tail -3"
echo "4/5 built on the robot"

CHECKS=$($SSH "$ROBOT" "bash -ic 'cd ~/$ROBOT_WS && source install/setup.bash && \
  python3 src/mission_nav/tools/session_checks.py --out ~/session_\$(date +%Y%m%d)/checks' 2>&1 | tail -25")
echo "$CHECKS"
echo "5/5 checks done: expect ALL PASS above"
echo "$CHECKS" | grep -q "Result: ALL PASS" || { echo "6/6 dashboard not opened: the checks did not pass"; exit 1; }

# 6. The operator dashboard on this laptop, connected to the robot.
if [ "${DASHBOARD:-1}" = 0 ]; then
  echo "6/6 dashboard skipped (DASHBOARD=0)"; exit 0; fi
if pgrep -f "lite3_dashboard/dashboard" > /dev/null; then
  echo "6/6 dashboard already running"; exit 0; fi
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash; source install/setup.bash
set -u
if ! ros2 pkg prefix lite3_dashboard > /dev/null 2>&1; then
  echo "6/6 dashboard not built on this laptop:"
  echo "  colcon build --symlink-install --packages-up-to lite3_dashboard"
  exit 0
fi
if [ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
  echo "6/6 no display: start it by hand (ros2 run lite3_dashboard dashboard)"; exit 0; fi
USER_PART=${ROBOT%@*}; ADDR=${ROBOT#*@}
CFG=$(mktemp --suffix=.yaml)
python3 - "$(ros2 pkg prefix lite3_dashboard)/share/lite3_dashboard/config/dashboard.yaml" \
  "$CFG" "$USER_PART" "$ADDR" <<'PY'
import sys, yaml
src, dst, user, addr = sys.argv[1:5]
cfg = yaml.safe_load(open(src))
cfg['hosts']['nuc']['user'], cfg['hosts']['nuc']['address'] = user, addr
yaml.safe_dump(cfg, open(dst, 'w'), sort_keys=False)
PY
LOG=$HOME/robot_logs/$(date +%Y%m%d)
mkdir -p "$LOG"
# Over Wi-Fi the robot is on another subnet: discovery needs unicast peers.
PEERS=""
case "$ADDR" in
  192.168.10.*) PEERS="$PWD/src/mission_nav/tools/fastdds_wifi_peers.xml" ;;
esac
env ROS_DOMAIN_ID=9 ROS_LOCALHOST_ONLY=0 ${PEERS:+FASTRTPS_DEFAULT_PROFILES_FILE=$PEERS} \
  setsid nohup ros2 run lite3_dashboard dashboard \
  --config "$CFG" > "$LOG/dashboard_launch_$(date +%H%M%S).log" 2>&1 < /dev/null &
echo "6/6 dashboard opened, connected to $ROBOT${PEERS:+ (Wi-Fi peers profile)} (log $LOG/dashboard_launch_*.log)"

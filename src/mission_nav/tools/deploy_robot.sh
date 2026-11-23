#!/bin/bash
# Build the robot archive from the current commit and deploy it to the robot
# computer. Run on the laptop, from the repository root, on the branch to
# test. Needs the ssh key for the robot computer (session plan, section 1).
#
#   deploy_robot.sh            archive, copy, build on the robot, run the checks
#   deploy_robot.sh archive    only write ~/robot_transfer/lite3_session_<commit>.tar.gz
#
# The copy is one compressed file of a few MB and is retried, so it gets
# through on a slow link. Nothing here commands the robot.
set -euo pipefail
ROBOT=${ROBOT:-user@192.168.10.79}
ROBOT_WS=${ROBOT_WS:-mn_ws_p3}          # under the robot user's home
OUT=${OUT:-$HOME/robot_transfer}
SSH="ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=5"
PACKAGES="lite3_bringup lite3_mission lite3_locomotion lite3_tof lite3_mission_nav_interfaces lite3_mission_nav_common transfer_interfaces"

[ -d src/mission_nav ] || { echo "run from the repository root"; exit 2; }
if [ -n "$(git status --porcelain -- src docs)" ]; then
  echo "uncommitted changes in src or docs: commit first (the archive is built from HEAD)"; exit 2
fi
C=$(git rev-parse --short HEAD)
TAR=$OUT/lite3_session_$C.tar.gz
mkdir -p "$OUT"
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
git archive HEAD src/mission_nav src/lite3_interfaces src/lite3_bringup docs/mission_nav/plans | tar -x -C "$TMP"
# Perception's contract samples (for tools/play_contract.py), if main has them.
git archive origin/main src/perception/lite3_perception/samples/contract 2>/dev/null | tar -x -C "$TMP" 2>/dev/null || true
echo "$C $(git rev-parse --abbrev-ref HEAD) $(date -Is)" > "$TMP/SESSION_COMMIT"
tar -czf "$TAR" -C "$TMP" .
echo "1/4 archive: $TAR ($(du -h "$TAR" | cut -f1)), commit $C"
[ "${1:-}" = archive ] && exit 0

for try in 1 2 3 4 5; do
  if scp -o BatchMode=yes -o ConnectTimeout=10 -C "$TAR" "$ROBOT:~/"; then copied=1; break; fi
  echo "copy failed (try $try of 5); retrying in 5 s"; sleep 5
done
[ "${copied:-0}" = 1 ] || { echo "COPY FAILED: check the route to the robot (session plan, section 1)"; exit 1; }
echo "2/4 copied to $ROBOT"

$SSH "$ROBOT" "set -e; source /opt/ros/humble/setup.bash; mkdir -p ~/$ROBOT_WS; cd ~/$ROBOT_WS; \
  rm -rf ~/${ROBOT_WS}_new; mkdir ~/${ROBOT_WS}_new; tar xzf ~/lite3_session_$C.tar.gz -C ~/${ROBOT_WS}_new; \
  rm -rf src docs; mv ~/${ROBOT_WS}_new/src ~/${ROBOT_WS}_new/docs ~/${ROBOT_WS}_new/SESSION_COMMIT .; rm -rf ~/${ROBOT_WS}_new; \
  colcon build --symlink-install --packages-up-to $PACKAGES 2>&1 | tail -3; cat SESSION_COMMIT"
echo "3/4 built on the robot"

$SSH "$ROBOT" "bash -ic 'cd ~/$ROBOT_WS && source install/setup.bash && \
  python3 src/mission_nav/tools/session_checks.py --out ~/session_\$(date +%Y%m%d)/checks' 2>&1 | tail -25"
echo "4/4 checks done: expect ALL PASS above"

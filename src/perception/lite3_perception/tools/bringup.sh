#!/bin/bash
# Full bring-up of both stacks on the robot computer (NUC), in the order of
# mission_nav's ROBOT_GUIDE_INTEGRATED.md: navigation first (it publishes
# /map and the arena frame from where the robot stands), then perception.
# A wrapper around mission_nav's run_robot.sh ("rr"), adding the perception
# checks: side-camera device permissions, the cloud VLM key, the course
# servers, and that perception produces output.
#
# Run from the workspace root (~/hegotthatdawginhim), robot standing still on
# the start cell. Nothing here starts the run: after "up", the operator sets
# auto mode and types "rr go" (guide, Part 7).
#
#   bringup.sh up [--no-side-cameras] [--workstation] [nav args] [-- perception args]
#       e.g. bringup.sh up                  (perception in dry run)
#            bringup.sh up -- dry_run:=false   (scores for real)
#            bringup.sh up --no-side-cameras   (front camera only: missing
#                side cameras are a warning, their drivers are not started,
#                their frames are; perception's lost-camera fallback, spec
#                6.1 and 10.7, takes over)
#            bringup.sh up --workstation   (detector on the workstation,
#                spec 6.8: start "bringup.sh workstation" there first; this
#                checks it is reachable and on the same commit, then starts
#                perception with compute:=workstation)
#   bringup.sh workstation [launch args]   on the workstation, same commit:
#                the detector for "up --workstation", in the foreground
#   bringup.sh down       stop perception, then navigation
#   bringup.sh status     both stacks, then perception's output rates
#   bringup.sh check [--no-side-cameras]   the perception checks only (stacks up)
#   bringup.sh finish     final submissions now (/perception/finish), e.g. when
#                the robot is in the final cell and FINISHING has not come
set -u
WS=$PWD
RR="bash $WS/src/mission_nav/tools/run_robot.sh"
KEYFILE=${LITE3_VLM_KEYFILE:-$HOME/.config/lite3/cloud_vlm.env}
# run_robot.sh's log folder and pid files: perception started here with
# --no-side-cameras uses them, so "rr perception status|down" still work.
LOGS=${MN_LOGS:-$HOME/mn_logs}
NO_SIDE=0
WORKSTATION=0
VLM_URL=${LITE3_VLM_URL:-http://192.168.10.141:8000}
SCORING_URL=${LITE3_SCORING_URL:-http://192.168.10.141:8001}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-9}

[ -f "$WS/install/setup.bash" ] && [ -f "$WS/src/mission_nav/tools/run_robot.sh" ] || {
  echo "run from the workspace root (~/hegotthatdawginhim), after the build"; exit 2; }
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

ok() { echo "  PASS  $*"; }
bad() { echo "  FAIL  $*"; FAILS=$((FAILS + 1)); }
warn() { echo "  WARN  $*"; }
FAILS=0

preflight() {
  echo "== preflight"
  [ "$ROS_DOMAIN_ID" = 9 ] && ok "ROS_DOMAIN_ID 9" || bad "ROS_DOMAIN_ID is $ROS_DOMAIN_ID, not 9"
  # A stale overlay (the old ~/mn_ws_p3 or ~/install) would supply old packages.
  if echo "${AMENT_PREFIX_PATH:-}" | tr ':' '\n' | grep -v "^$WS/install" | grep -q "mn_ws_p3\|$HOME/install"; then
    bad "an old workspace is sourced (AMENT_PREFIX_PATH has mn_ws_p3 or ~/install): fix ~/.bashrc, open a new terminal"
  else
    ok "only this workspace sourced"
  fi
  python3 -c "from lite3_interfaces.msg import Hint; assert Hint.KIND_FINAL_BOUNDARY == 5" 2>/dev/null \
    && ok "Hint has the slots and final-boundary kinds" \
    || bad "Hint lacks KIND_FINAL_BOUNDARY: clean build (rm -rf build install log, then build)"
  # Side cameras: both device nodes must be read-write. If one is c---------,
  # power-cycle the whole robot, not just the NUC (perception note
  # 2026-11-17_side_camera_integration.md, section 2).
  for c in 1 2; do
    if python3 -c "import os; os.close(os.open('/dev/camera$c', os.O_RDWR))" 2>/dev/null; then
      ok "/dev/camera$c opens read-write"
    elif [ "$NO_SIDE" = 1 ]; then
      warn "/dev/camera$c does not open read-write ($(ls -l /dev/camera$c 2>&1 | cut -c1-60)): running without side cameras"
    else
      bad "/dev/camera$c does not open read-write ($(ls -l /dev/camera$c 2>&1 | cut -c1-60)): power-cycle the whole robot, or bringup.sh up --no-side-cameras"
    fi
  done
}

servers() {
  echo "== course servers (5 s each)"
  local h
  h=$(curl -s -m 5 "$VLM_URL/health")
  [ -n "$h" ] && ok "course VLM $VLM_URL: $h" \
    || warn "course VLM $VLM_URL not reachable: scene queries fail over to the cloud VLM or go without scenes (expected on the cable alone)"
  h=$(curl -s -m 5 "$SCORING_URL/health")
  [ -n "$h" ] && ok "scoring server $SCORING_URL: $h" \
    || warn "scoring server $SCORING_URL not reachable: submissions are only logged"
  if [ -n "${CLOUD_VLM_API_KEY:-}" ]; then ok "cloud VLM key loaded"; else warn "no cloud VLM key ($KEYFILE missing): no cloud fallback"; fi
}

outputs() {
  echo "== perception output (about 15 s)"
  local r
  r=$(timeout 8 ros2 topic hz /perception/located 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
  [ -n "$r" ] && ok "/perception/located at $r Hz" \
    || bad "/perception/located silent: rr perception status, log in ~/mn_logs/perception_*.log"
  if timeout 6 ros2 run tf2_ros tf2_echo arena base_link 2>/dev/null | grep -q "Translation"; then
    ok "arena -> base_link available"
  else
    bad "no arena -> base_link: navigation's arena frame is missing (rr status)"
  fi
  ros2 topic info /perception/hints 2>/dev/null | grep -q "Subscription count: [1-9]" \
    && ok "/perception/hints has a subscriber (mission_nav)" \
    || bad "/perception/hints has no subscriber: navigation is not listening"
  # compute:=workstation runs image_relay here instead of the detector.
  if ros2 node list 2>/dev/null | grep -qx "/image_relay"; then
    r=$(timeout 8 ros2 topic hz /perception/detections/front 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
    [ -n "$r" ] && ok "workstation detector: /perception/detections/front at $r Hz" \
      || bad "no detections from the workstation detector: is \"bringup.sh workstation\" still running there, on RI_network?"
  fi
}

# The detector of compute:=workstation (spec 6.8) must be up before
# perception starts here, on this machine's commit (image_relay checks it
# again at start-up and alerts on a mismatch).
workstation_detector() {
  echo "== workstation detector (up to 20 s)"
  local mine theirs i
  mine=$(git -C "$WS" rev-parse --short HEAD 2>/dev/null)
  for i in 1 2 3 4; do
    theirs=$(timeout 5 ros2 param get /detector build_commit 2>/dev/null | awk '{print $NF}')
    [ -n "$theirs" ] && break
  done
  if [ -z "$theirs" ]; then
    bad "no /detector on the network: on the workstation run \"bash src/perception/lite3_perception/tools/bringup.sh workstation\" (ROS_DOMAIN_ID 9, RI_network)"
  elif [ "$theirs" != "$mine" ]; then
    bad "workstation detector on commit $theirs, this machine on $mine: check out and build the same commit there"
  else
    ok "workstation detector up, commit $theirs"
  fi
}

# On the workstation: the detector alone, in the foreground (Ctrl-C stops it).
workstation() {
  echo "== workstation detector, commit $(git -C "$WS" rev-parse --short HEAD 2>/dev/null)"
  [ "$ROS_DOMAIN_ID" = 9 ] && ok "ROS_DOMAIN_ID 9" || warn "ROS_DOMAIN_ID is $ROS_DOMAIN_ID, not 9: the robot will not see this detector"
  [ "${ROS_LOCALHOST_ONLY:-0}" = 1 ] && warn "ROS_LOCALHOST_ONLY=1: the robot will not see this detector"
  echo "then on the robot: bringup.sh up --workstation (with --no-side-cameras if needed)"
  exec ros2 launch lite3_perception perception_workstation.launch.py "$@"
}

# Perception without the side-camera drivers, as run_robot.sh's
# "perception up" but with side_cameras.launch.py drivers:=false.
perception_front_only() {
  mkdir -p "$LOGS"
  if [ -f "$LOGS/perception.pid" ] && kill -0 "$(cat "$LOGS/perception.pid")" 2>/dev/null; then
    echo "perception already running"; return 1
  fi
  local stamp; stamp=$(date +%Y%m%d_%H%M%S)
  setsid nohup ros2 launch lite3_perception side_cameras.launch.py drivers:=false \
    > "$LOGS/side_cameras_$stamp.log" 2>&1 < /dev/null &
  echo $! > "$LOGS/side_cameras.pid"
  sleep 5
  setsid nohup ros2 launch lite3_perception perception.launch.py dry_run:=true "$@" \
    > "$LOGS/perception_$stamp.log" 2>&1 < /dev/null &
  echo $! > "$LOGS/perception.pid"
  echo "perception started without side cameras (pids $(cat "$LOGS/side_cameras.pid") $(cat "$LOGS/perception.pid")), logs $LOGS/side_cameras_$stamp.log $LOGS/perception_$stamp.log"
  # The detector counts a side camera lost after camera_startup_s (20 s).
  sleep 25
  $RR perception status
}

up() {
  local nav=() per=()
  while [ $# -gt 0 ]; do
    case "$1" in
      --no-side-cameras) NO_SIDE=1; shift ;;
      --workstation) WORKSTATION=1; shift ;;
      *) break ;;
    esac
  done
  while [ $# -gt 0 ] && [ "$1" != "--" ]; do nav+=("$1"); shift; done
  [ "${1:-}" = "--" ] && shift
  per=("$@")
  [ "$WORKSTATION" = 1 ] && per=(compute:=workstation "${per[@]}")
  preflight
  if [ "$FAILS" -gt 0 ]; then echo "STOP: $FAILS preflight check(s) failed; nothing started"; return 1; fi
  # The key must be in the environment of rr, which starts perception.
  if [ -f "$KEYFILE" ]; then
    # shellcheck disable=SC1090
    . "$KEYFILE"
  fi
  servers
  if [ "$WORKSTATION" = 1 ]; then
    workstation_detector
    if [ "$FAILS" -gt 0 ]; then echo "STOP: workstation detector not ready; nothing started"; return 1; fi
  fi
  echo "== navigation (rr up): robot standing still on the start cell"
  $RR up "${nav[@]}" || { echo "STOP: navigation not ready; perception not started"; return 1; }
  if [ "$NO_SIDE" = 1 ]; then
    echo "== perception, front camera only (${per[*]})"
    perception_front_only "${per[@]}" || { echo "STOP: perception did not start"; return 1; }
  else
    echo "== perception (rr perception up ${per[*]})"
    $RR perception up "${per[@]}" || { echo "STOP: perception did not start"; return 1; }
  fi
  outputs
  echo
  if [ "$FAILS" -gt 0 ]; then
    echo "UP WITH $FAILS FAILURE(S): see above before the run"
  else
    echo "ALL UP. Next (guide Part 7, by the operator): auto mode, rr rec <name>, rr go"
  fi
  [ "$NO_SIDE" = 1 ] && echo "NOTE: front camera only; expect fewer scenes and survivors resolved"
  [ "$WORKSTATION" = 1 ] && echo "NOTE: detector on the workstation; keep \"bringup.sh workstation\" running there for the whole run"
  [ "$FAILS" -eq 0 ]
}

# Ask the reporter for its final submissions; true only on success=True.
finish() {
  local out
  out=$(timeout 10 ros2 service call /perception/finish std_srvs/srv/Trigger "{}" 2>&1)
  if [ $? -eq 124 ]; then
    echo "FAIL  no answer from /perception/finish in 10 s (is perception running?)"
    return 1
  fi
  echo "$out" | tail -1
  echo "$out" | grep -q 'success=True'
}

case "${1:-}" in
  up) shift; up "$@" ;;
  down) $RR perception down; $RR down ;;
  status) $RR status; $RR perception status; outputs ;;
  check)
    shift
    # As "up --no-side-cameras": missing side cameras are a warning, not a failure.
    [ "${1:-}" = "--no-side-cameras" ] && NO_SIDE=1
    preflight; servers; outputs; [ "$FAILS" -eq 0 ] ;;
  workstation) shift; workstation "$@" ;;
  finish) finish ;;
  *) sed -n '2,30p' "$0"; exit 2 ;;
esac

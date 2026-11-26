#!/bin/bash
# Predefined start, restart and stop procedure for a robot run (booklet v6.3,
# section H: "teams may execute predefined startup/restart procedures").
# Runs on the robot computer, from the workspace root (~/hegotthatdawginhim,
# the one workspace for both sections since 2026-11-25).
# The stack runs detached from the terminal, so a dropped ssh session does
# not stop the run; "down" stops it (zero velocity is sent first).
#
#   run_robot.sh up [launch args]   start the stack and wait until it is ready
#                                   (robot standing up and still: a low body
#                                   maps the floor as walls)
#   run_robot.sh go                 start (or resume) the autonomous run
#   run_robot.sh hi-step on|off|status   walk the whole run in the high-step
#                                   gait (the stairs keep the AI gait): kept
#                                   for the next up and restart, and switched
#                                   in a running stack at its next goal or go
#   run_robot.sh manual             manual intervention: our output off, remote drives
#   run_robot.sh manual-mode        robot to manual mode: our output off (manual),
#                                   the 2 Hz pub line with the manual code, then
#                                   the lite3_manual alias; then drive with the remote
#   run_robot.sh auto-mode          robot to auto mode: the pub line with the
#                                   auto code, then the lite3_auto alias (before rr go)
#                                   Both refuse until our stack has started since
#                                   the robot booted (domain bridge QoS, guide Part 2).
#   run_robot.sh stop               pause: robot held still by our stack
#   run_robot.sh launch-seq up|down|status   launch_seq (the yaw alignment
#                                   at the launch box): started by up once the
#                                   stack is ready and stopped by down; by hand
#                                   here. Never started in LAUNCH_ALIGN.
#                                   MN_LAUNCH_SEQ=0: up does not start it
#   run_robot.sh finish             end the run where the robot stands (in the
#                                   final cell, rule 3): stopped, lock set
#   run_robot.sh launch-align       hand over to launch_seq from manual, pause or
#                                   finish (after teleop: auto-mode first)
#   run_robot.sh restart [args]     new attempt: down, then up (map and state cleared;
#                                   where the robot stands becomes the start cell:
#                                   after a run has begun, warns and waits 10 s
#                                   at a terminal; mid-run use stop and go instead)
#   run_robot.sh down               stop the stack
#   run_robot.sh status             mission state and the last log lines
#   run_robot.sh perception up [args]   start perception: side cameras (with
#                                   their static frames) and perception.launch.py
#                                   (default dry_run:=true: nothing is sent to the
#                                   scoring server; pass dry_run:=false to score)
#   run_robot.sh perception down    stop perception
#   run_robot.sh perception status  running or not, and its last log lines
#   run_robot.sh rec <name>         record a bag of the run into the log folder
#   run_robot.sh recstop            stop the recording
#   run_robot.sh cpu                CPU and memory load now (10 s average), saved
#                                   to the log folder
#   run_robot.sh stairs <i> <j>     PRACTICE ONLY: mark cell (i, j) as stairs, as a
#                                   perception hint would. The robot keeps out of
#                                   it and may try to cross it. Entering a layout
#                                   by hand is not allowed in competition.
#   run_robot.sh terrain <i> <j>    PRACTICE ONLY: mark cell (i, j) as uneven
#                                   terrain. The robot keeps out of it and
#                                   crosses it by script in the high-step gait.
#   run_robot.sh curtain <i> <j> <k> <l> [seconds]
#                                   PRACTICE ONLY: say there is a curtain between
#                                   cells (i, j) and (k, l), repeated for the
#                                   given time (default 180 s), since a curtain
#                                   hint counts only for 1 s. Stops by itself.
#
# Launch args are passed to mission_nav.launch.py after robot_output:=true,
# e.g.  run_robot.sh up stairs_gait:=false
set -u
WS=${MN_WS:-$PWD}
LOGS=${MN_LOGS:-$HOME/mn_logs}
PIDFILE=$LOGS/stack.pid
RECPID=$LOGS/rec.pid
PERCPID=$LOGS/perception.pid
CAMPID=$LOGS/side_cameras.pid
LSPID=$LOGS/launch_seq.pid
# AI state as last commanded, kept across restarts of the stack. In /tmp: a
# power cycle of the robot clears it (the robot then starts outside AI,
# UNVERIFIED).
AISTATE=${MN_AI_STATE:-/tmp/mn_ai_state}
# The operator's choice to walk the whole run in the high-step gait (rr
# hi-step on). In /tmp: a power cycle of the robot clears it.
HISTEP=${MN_HI_STEP:-/tmp/mn_hi_step_run}
READY_TIMEOUT_S=${MN_READY_TIMEOUT_S:-120}
# Fast DDS profile for the stacks started here (up, perception up, rec): a
# slow remote reader (the laptop dashboard over Wi-Fi) must not block our
# writers (fastdds_robot.xml; run6/run7, 26 Nov). An operator's own
# FASTRTPS_DEFAULT_PROFILES_FILE is kept. ROBOT_DDS_PROFILE=none: no profile.
ROBOT_DDS_PROFILE=${ROBOT_DDS_PROFILE:-$WS/src/mission_nav/tools/fastdds_robot.xml}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-9}

[ -f "$WS/install/setup.bash" ] || { echo "run from the workspace root (no install/setup.bash in $WS)"; exit 2; }
# The ROS setup files read variables that may be unset (AMENT_TRACE_SETUP_FILES).
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u
mkdir -p "$LOGS"

running() { [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null; }
in_ai() { [ "$(cat "$AISTATE" 2>/dev/null)" = 1 ]; }
call() { timeout 10 ros2 service call "/mission_nav/$1" std_srvs/srv/Trigger "{}" 2>&1 | tail -1; }
log() { ls -t "$LOGS"/launch_*.log 2>/dev/null | head -1; }
# Robot mode codes (cmd_code of transfer_interfaces/MotionSimpleCMD on
# /simple_cmd), as in the robot's lite3_manual and lite3_auto aliases
# (~/.bashrc, 25 Nov): manual 0x21010C02, auto 0x21010C03.
MANUAL_CODE=553716738
AUTO_CODE=553716739
robot_profile() {
  if [ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
    echo "Fast DDS profile: $FASTRTPS_DEFAULT_PROFILES_FILE (already set, kept)"
  elif [ "$ROBOT_DDS_PROFILE" != none ] && [ -f "$ROBOT_DDS_PROFILE" ]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE=$ROBOT_DDS_PROFILE
    echo "Fast DDS profile: $ROBOT_DDS_PROFILE"
  else
    echo "Fast DDS profile: none (Fast DDS defaults)"
  fi
}

up() {
  if running "$PIDFILE"; then echo "already running (pid $(cat "$PIDFILE")); use restart"; return 1; fi
  local out="$LOGS/launch_$(date +%Y%m%d_%H%M%S).log"
  robot_profile
  in_ai && echo "NOTE: the robot was left in the AI state; the next rr go sends exit AI before the normal gait"
  # A launch argument given by hand comes later and wins.
  local hs=()
  if [ -f "$HISTEP" ]; then
    hs=(hi_step_run:=true)
    echo "NOTE: the whole run will be walked in the high-step gait (rr hi-step off to change)"
  fi
  setsid nohup ros2 launch lite3_mission mission_nav.launch.py robot_output:=true \
    "ai_state_file:=$AISTATE" "${hs[@]}" "$@" \
    > "$out" 2>&1 < /dev/null &
  echo $! > "$PIDFILE"
  echo "started (pid $!), log $out; waiting for the stack (up to ${READY_TIMEOUT_S} s)"
  local t=0
  while [ $t -lt "$READY_TIMEOUT_S" ]; do
    if ! running "$PIDFILE"; then echo "FAILED: the launch exited"; tail -15 "$out"; return 1; fi
    if grep -q "Nav2 active" "$out" && grep -q "arena frame published" "$out"; then
      echo "READY after ${t} s"
      grep -E "robot output|heartbeat|lab_ai_gait|lab only|keepout mask|arena frame published|Nav2 active" "$out" | sed 's/^.*\]: //' | sort -u
      [ "${MN_LAUNCH_SEQ:-1}" = 0 ] || launch_seq up
      return 0
    fi
    sleep 2; t=$((t + 2))
  done
  echo "NOT READY after ${READY_TIMEOUT_S} s (robot must stand still for the arena frame). Last lines:"
  grep -E "arena_frame|Nav2|ERROR|WARN" "$out" | tail -8
  return 1
}

# launch_seq (WS's section) turns the robot to the ball in LAUNCH_ALIGN.
# With launch_align_on_arrival the robot enters that state by itself, so
# launch_seq must be running before the run: up starts it once the stack is
# ready (the mission is PAUSED then) and down stops it. It idles, reading no
# camera, until LAUNCH_ALIGN. Started in LAUNCH_ALIGN it would begin to turn
# the robot at once: refused there (launch_seq's notes of 26 and 27 Nov).
launch_seq() {
  local sub=${1:-status}
  case "$sub" in
    up)
      if running "$LSPID"; then echo "launch_seq already running (pid $(cat "$LSPID"))"; return 0; fi
      local f; f=$(log)
      if [ -n "$f" ] && [ "$(grep -o 'mission state: [A-Z_]*' "$f" | tail -1 | cut -d' ' -f3)" = LAUNCH_ALIGN ]; then
        echo "launch_seq NOT started: the mission is in LAUNCH_ALIGN and it would turn the robot at once (rr stop first)"
        return 1
      fi
      if ! ros2 pkg prefix lite3_launch_seq > /dev/null 2>&1; then
        echo "WARNING: lite3_launch_seq is not built here: launch alignment would turn nothing"
        return 1
      fi
      robot_profile > /dev/null       # as the stack (already set inside up)
      # Not launch_*.log: that name is the stack's log (log(), bringup.sh).
      local out="$LOGS/lseq_$(date +%Y%m%d_%H%M%S).log"
      setsid nohup ros2 launch lite3_launch_seq launch_seq.launch.py \
        > "$out" 2>&1 < /dev/null &
      echo $! > "$LSPID"
      echo "launch_seq started (pid $!), log $out" ;;
    down) stop_group "$LSPID"; echo "launch_seq stopped" ;;
    status)
      if running "$LSPID"; then echo "launch_seq running (pid $(cat "$LSPID"))"; else echo "launch_seq NOT running"; fi ;;
    *) echo "usage: run_robot.sh launch-seq up|down|status"; return 2 ;;
  esac
}

down() {
  recstop >/dev/null 2>&1
  stop_group "$LSPID"
  if ! running "$PIDFILE"; then echo "not running"; rm -f "$PIDFILE"; return 0; fi
  local pid; pid=$(cat "$PIDFILE")
  kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid"
  for _ in $(seq 1 20); do running "$PIDFILE" || break; sleep 0.5; done
  if running "$PIDFILE"; then kill -TERM -- "-$pid" 2>/dev/null; sleep 2; fi
  if running "$PIDFILE"; then kill -KILL -- "-$pid" 2>/dev/null; fi
  rm -f "$PIDFILE"
  echo "stopped"
  in_ai && echo "WARNING: the robot is still in the AI state (remembered for the next rr up)"
  return 0
}

# Has our stack started since the robot booted? The lab's domain bridge takes
# its QoS from the first publisher after boot; a pub line or an alias before
# our stack cuts our /simple_cmd off until the next power cycle (guide Part 2).
# Yes if the running stack's process started after boot, or the newest launch
# log (named by the time rr up began) is from after boot.
since_boot() {
  local boot b st; boot=$(uptime -s 2>/dev/null) || return 1
  b=$(date -d "$boot" +%s 2>/dev/null) || return 1
  if running "$PIDFILE"; then
    st=$(date -d "$(ps -o lstart= -p "$(cat "$PIDFILE")" 2>/dev/null)" +%s 2>/dev/null)
    [ -n "$st" ] && [ "$st" -ge "$b" ] && return 0
  fi
  local f t; f=$(log); [ -n "$f" ] || return 1
  t=$(basename "$f" .log); t=${t#launch_}
  t=$(date -d "${t:0:8} ${t:9:2}:${t:11:2}:${t:13:2}" +%s 2>/dev/null) || return 1
  [ "$t" -ge "$b" ]
}

# Robot mode: the 2 Hz pub line (6 messages, as in the guide), then the alias
# in an interactive bash (aliases are not expanded otherwise).
mode() {
  local which=$1 code alias
  case "$which" in
    manual) code=$MANUAL_CODE; alias=lite3_manual ;;
    auto) code=$AUTO_CODE; alias=lite3_auto ;;
    *) echo "mode manual|auto"; return 2 ;;
  esac
  if ! since_boot; then
    echo "REFUSED: our stack has not started since the robot booted (uptime -s: $(uptime -s 2>/dev/null))."
    echo "Start it first (bringup.sh up or rr up); a pub line or $alias before it cuts our commands off until the next power cycle."
    return 1
  fi
  if [ "$which" = manual ]; then
    echo "our output off (rr manual): $(call manual)"
  fi
  echo "pub line: cmd_code $code (6 messages at 2 Hz)"
  timeout 15 ros2 topic pub -r 2 -t 6 /simple_cmd transfer_interfaces/msg/MotionSimpleCMD \
    "{cmd_code: $code, size: 0, type: 0}" > /dev/null 2>&1 \
    || echo "WARNING: the pub line did not finish (exit $?)"
  echo "alias: $alias"
  # In a terminal the alias's interactive bash was stopped by job control
  # and timeout's SIGTERM never acted: rr hung here every time (launch_seq's
  # notes of 26 and 27 Nov; with stdin from /dev/null it completed 4 of 4 on
  # the robot). The alias is "ros2 topic pub --once", which waits for a
  # subscriber with no limit: killed hard after the time, and any left over.
  timeout -k 3 15 bash -ic "$alias" < /dev/null 2>&1 \
    | grep -v "no job control\|cannot set terminal process group" | tail -5
  pkill -f "topic pub /simple_cmd.*--once" 2>/dev/null || true
  echo "Check that the App shows $which mode."
}

# rr restart takes the pose where the robot stands as the new start cell
# (0, 0) and drops the map (run3, 25 Nov). Once a run has begun that is
# almost always wrong mid-run: say so, and at a terminal give 10 s to cancel.
restart_warning() {
  local f; f=$(log)
  [ -n "$f" ] && grep -q "mission start announced" "$f" || return 0
  echo "WARNING: a run has begun in this stack. rr restart drops the map and makes"
  echo "  the pose where the robot stands now the start cell (0, 0). Mid-run, after a"
  echo "  stop or manual driving, use rr go instead (CONTINGENCIES.md). Only restart"
  echo "  with the robot back on the start cell, standing still."
  if [ -t 0 ]; then
    echo "Ctrl-C within 10 s to cancel."
    sleep 10
  fi
}

rec() {
  local name=${1:?name the recording, e.g. run_1}
  if running "$RECPID"; then echo "already recording"; return 1; fi
  robot_profile
  setsid nohup ros2 bag record -o "$LOGS/${name}_$(date +%H%M%S)" \
    --compression-mode file --compression-format zstd \
    /mission/state /mission/start /mission_nav/exploration/markers /map /tf /tf_static \
    /mission_nav/odom /mission_nav/scan /mission_nav/tof /mission_nav/stairs_cells \
    /mission_nav/terrain_cells /mission_nav/curtain_sides /mission_nav/lidar_covered \
    /mission_nav/keepout_mask /mission_nav/pause /cmd_vel /cmd_vel/nav /cmd_vel/mux \
    /cmd_vel/behaviour /simple_cmd /plan /rosout /livox/points /imu/data /leg_odom2 \
    /joint_states /perception/hints /perception/attention /reports \
    /mission_nav/final_boundary /perception/task_submissions /perception/task_status \
    /perception/alerts /perception/scene_results /perception/qr \
    /local_costmap/costmap /local_costmap/published_footprint /global_costmap/costmap \
    /local_plan \
    > "$LOGS/rec_${name}.log" 2>&1 < /dev/null &
  echo $! > "$RECPID"
  echo "recording to $LOGS/${name}_* (pid $!)"
}

recstop() {
  running "$RECPID" || { echo "not recording"; rm -f "$RECPID"; return 0; }
  kill -INT -- "-$(cat "$RECPID")" 2>/dev/null || kill -INT "$(cat "$RECPID")"
  sleep 2; rm -f "$RECPID"; echo "recording stopped"
}

cpu() {
  # Two top samples 10 s apart: the second is the average over that time.
  local out="$LOGS/cpu_$(date +%Y%m%d_%H%M%S).txt"
  { echo "state: $(grep -o 'mission state: [A-Z_]*' "$(log)" 2>/dev/null | tail -1 | cut -d' ' -f3)"
    top -b -d 10 -n 2 -w 160 | awk '/^top -/{n++} n==2' | head -24
    free -m | head -2
  } > "$out" 2>&1
  cat "$out"
  echo "saved to $out"
}

stairs() {
  local i=${1:?cell i (cells from the start cell (0, 0): +i forward, +j left)} j=${2:?cell j}
  echo "PRACTICE ONLY (not allowed in competition): stairs hint for cell ($i, $j)"
  timeout 15 ros2 topic pub -r 2 -t 6 /perception/hints lite3_interfaces/msg/Hint \
    "{header: {frame_id: arena}, hint_id: 9001, kind: 2, near_cell_x: $i, near_cell_y: $j, far_cell_x: $i, far_cell_y: $j, confidence: 0.9}" \
    > /dev/null 2>&1
  local f; f=$(log)
  grep -E "stairs in cell|stairs cells|keepout mask published" "$f" | tail -3 | sed 's/^.*\]: //'
}

terrain() {
  local i=${1:?cell i (cells from the start cell (0, 0): +i forward, +j left)} j=${2:?cell j}
  echo "PRACTICE ONLY (not allowed in competition): terrain hint for cell ($i, $j)"
  timeout 15 ros2 topic pub -r 2 -t 6 /perception/hints lite3_interfaces/msg/Hint \
    "{header: {stamp: now, frame_id: arena}, hint_id: $((9200 + (i + 20) * 40 + j + 20)), kind: 3, near_cell_x: $i, near_cell_y: $j, far_cell_x: $i, far_cell_y: $j, confidence: 0.9}" \
    > /dev/null 2>&1
  local f; f=$(log)
  grep -E "terrain in cell|terrain hint for cell|terrain cells|keepout mask published" "$f" | tail -3 | sed 's/^.*\]: //'
}

curtain() {
  local i=${1:?near cell i} j=${2:?near cell j} k=${3:?far cell i} l=${4:?far cell j} secs=${5:-180}
  echo "PRACTICE ONLY (not allowed in competition): curtain hint between ($i, $j) and ($k, $l) for $secs s"
  # Stamped with the time of each message: the robot pushes only on a hint under 1 s old.
  setsid nohup timeout "$secs" ros2 topic pub -r 2 /perception/hints lite3_interfaces/msg/Hint \
    "{header: {stamp: now, frame_id: arena}, hint_id: $((9600 + (i + k + 40) * 80 + j + l + 40)), kind: 1, near_cell_x: $i, near_cell_y: $j, far_cell_x: $k, far_cell_y: $l, confidence: 0.9}" \
    > /dev/null 2>&1 < /dev/null &
  sleep 3
  local f; f=$(log)
  grep -E "curtain between cells|curtains at" "$f" | tail -2 | sed 's/^.*\]: //'
}

stop_group() {
  local f=$1
  running "$f" || { rm -f "$f"; return 0; }
  local pid; pid=$(cat "$f")
  kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid"
  for _ in $(seq 1 20); do running "$f" || break; sleep 0.5; done
  running "$f" && kill -TERM -- "-$pid" 2>/dev/null && sleep 2
  running "$f" && kill -KILL -- "-$pid" 2>/dev/null
  rm -f "$f"
}

perception() {
  local sub=${1:-status}; shift || true
  case "$sub" in
    up)
      if running "$PERCPID"; then echo "perception already running"; return 1; fi
      robot_profile
      local stamp; stamp=$(date +%Y%m%d_%H%M%S)
      # Side cameras and their frames (perception's static_frames, the only
      # source of the cam_* frames, docs/SPEC.md 6.3).
      setsid nohup ros2 launch lite3_perception side_cameras.launch.py \
        > "$LOGS/side_cameras_$stamp.log" 2>&1 < /dev/null &
      echo $! > "$CAMPID"
      sleep 5
      # Default dry run: nothing is sent to the scoring server. Not started:
      # the robot's own SLAM (lite3_launcher slam:=True) and perception's
      # tools/arena_frame.py, which our stack replaces (slam_toolbox,
      # arena_frame): two of either would fight over /map and map -> arena.
      setsid nohup ros2 launch lite3_perception perception.launch.py \
        dry_run:=true "$@" > "$LOGS/perception_$stamp.log" 2>&1 < /dev/null &
      echo $! > "$PERCPID"
      echo "perception started (pids $(cat "$CAMPID") $(cat "$PERCPID")), logs $LOGS/side_cameras_$stamp.log $LOGS/perception_$stamp.log"
      sleep 20
      perception status
      ;;
    down)
      stop_group "$PERCPID"; stop_group "$CAMPID"; echo "perception stopped" ;;
    status)
      if running "$PERCPID"; then echo "perception running (pid $(cat "$PERCPID"))"; else echo "perception NOT running"; fi
      running "$CAMPID" && echo "side cameras running (pid $(cat "$CAMPID"))"
      local f; f=$(ls -t "$LOGS"/perception_*.log 2>/dev/null | head -1)
      [ -n "$f" ] && grep -E "ERROR|died|static_frames|scoring|dry run|detector|reporter" "$f" | tail -6 | sed 's/^\[[a-z_0-9-]*\] //' | cut -c1-200
      local c; c=$(ls -t "$LOGS"/side_cameras_*.log 2>/dev/null | head -1)
      [ -n "$c" ] && grep -E "static_frames|ERROR|Unable" "$c" | tail -3 | cut -c1-200
      return 0
      ;;
    *) echo "perception up|down|status"; return 2 ;;
  esac
}

status() {
  if running "$PIDFILE"; then echo "stack running (pid $(cat "$PIDFILE"))"; else echo "stack NOT running"; fi
  running "$PERCPID" && echo "perception running (pid $(cat "$PERCPID"))"
  running "$RECPID" && echo "recording (pid $(cat "$RECPID"))"
  if running "$PIDFILE" || running "$LSPID"; then launch_seq status; fi
  in_ai && echo "AI state: ON (as last commanded)"
  local f; f=$(log)
  [ -n "$f" ] || return 0
  echo "state: $(grep -o 'mission state: [A-Z_]*' "$f" | tail -1 | cut -d' ' -f3)"
  grep -E "mission_control\]|exploration\]|stairs_behaviour\]|curtain_behaviour\]|locomotion_manager\]" "$f" | tail -8 | sed 's/^\[[a-z_0-9-]*\] //' | cut -c1-200
}

hi_step() {
  local what=${1:-status}
  case "$what" in
    on) echo 1 > "$HISTEP" ;;
    off) rm -f "$HISTEP" ;;
    status) ;;
    *) echo "usage: run_robot.sh hi-step on|off|status"; return 2 ;;
  esac
  local want=false; [ -f "$HISTEP" ] && want=true
  echo "whole run in the high-step gait: $want (kept for the next rr up and restart)"
  [ "$what" = status ] && return 0
  if running "$PIDFILE"; then
    echo "running stack: $(timeout 10 ros2 service call /mission_nav/hi_step_run std_srvs/srv/SetBool "{data: $want}" 2>&1 | tail -1)"
  else
    echo "stack not running: applies at the next rr up"
  fi
}

cmd=${1:-status}; shift || true
case "$cmd" in
  up) up "$@" ;;
  go) call start ;;
  hi-step) hi_step "$@" ;;
  launch-seq) launch_seq "$@" ;;
  manual) call manual ;;
  manual-mode) mode manual ;;
  auto-mode) mode auto ;;
  stop) call stop ;;
  finish) call finish ;;
  launch-align) call launch_align ;;
  restart) restart_warning; down; up "$@" ;;
  down) down ;;
  status) status ;;
  rec) rec "$@" ;;
  recstop) recstop ;;
  stairs) stairs "$@" ;;
  terrain) terrain "$@" ;;
  curtain) curtain "$@" ;;
  cpu) cpu ;;
  perception) perception "$@" ;;
  *) sed -n '2,65p' "$0"; exit 2 ;;
esac

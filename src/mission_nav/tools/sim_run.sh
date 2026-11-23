#!/bin/bash
# Closed-loop simulation of an autonomous run on the dev laptop (no robot).
#
#   src/mission_nav/tools/sim_run.sh [arena] [final_i final_j]
#
# arena: arena_a (default), arena_b, arena_c, arena_contract
# (src/mission_nav/lite3_mission/test/arenas.py). Starts the fake robot and mission_nav with output to the
# fake robot, on an isolated ROS domain (88, localhost only), then calls
# /mission_nav/start. Watch in RViz in another terminal:
#
#   export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88; rviz2
#
# CONTRACT=1 also replays perception's contract samples (hints, attention
# requests, reports, alerts) with tools/play_contract.py --follow-robot: each
# step is sent when the robot reaches the step's cell. Use it with
# arena_contract, the samples' mock layout:
#
#   CONTRACT=1 src/mission_nav/tools/sim_run.sh arena_contract
#
# Known-layout lab options: ALLOWED="i j i j ..." limits goals to those cells
# (exploration allowed_cells); KEEPOUT="i j ..." keeps Nav2 out of those cells
# (stairs_registry lab keepout), e.g. for the lab mock arena:
#
#   ALLOWED="0 0 1 0 1 1 0 1 1 2" KEEPOUT="0 2" \
#     src/mission_nav/tools/sim_run.sh arena_lab
#
# Ctrl-C stops everything. Logs: /tmp/sim_run_<arena>/ (contract.log for
# the player).

ARENA=${1:-arena_a}
cd "$(dirname "$0")/../../.."                   # workspace root
WS=$PWD
T=$WS/src/mission_nav/lite3_mission/test
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88
OUT=/tmp/sim_run_$ARENA
mkdir -p "$OUT"
if [ $# -ge 3 ]; then FI=$2; FJ=$3; else
  read FI FJ < <(cd "$T" && python3 -c \
    "import arenas; print(*getattr(arenas, '$ARENA')().final_cell())")
fi
cat > "$OUT/mission_overrides.yaml" <<EOF
exploration:
  ros__parameters:
    final_cell_set: true
    final_cell: [$FI, $FJ]
    arena_block_short_cells: 0
EOF
if [ -n "${ALLOWED:-}" ]; then
  cat >> "$OUT/mission_overrides.yaml" <<EOF
    allowed_cells_set: true
    allowed_cells: [$(echo $ALLOWED | tr ' ' ',')]
EOF
fi
if [ -n "${KEEPOUT:-}" ]; then
  cat >> "$OUT/mission_overrides.yaml" <<EOF
stairs_registry:
  ros__parameters:
    lab_keepout_set: true
    lab_keepout_cells: [$(echo $KEEPOUT | tr ' ' ',')]
EOF
fi
echo "arena $ARENA, final cell [$FI, $FJ], allowed [${ALLOWED:-all}]," \
  "keepout [${KEEPOUT:-none}], domain 88, logs in $OUT"
FAKE_ROBOT_HEARTBEAT=1 python3 "$T/fake_robot.py" "$ARENA" > "$OUT/fake_robot.log" 2>&1 &
FAKE=$!
ros2 launch lite3_mission mission_nav.launch.py robot_output:=true \
  slice:=false locomotion_overrides:="$T/sim_locomotion.yaml" \
  mission_overrides:="$OUT/mission_overrides.yaml" > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
TAIL=
PLAYER=
trap 'kill -INT $PLAYER $LAUNCH 2>/dev/null; sleep 5; kill $FAKE $TAIL 2>/dev/null; exit 0' INT TERM
for i in $(seq 1 30); do
  sleep 2
  if ros2 service call /mission_nav/start std_srvs/srv/Trigger "{}" 2>/dev/null \
      | grep -q "success=True"; then
    echo "started after $((i * 2)) s; following the log (Ctrl-C to stop)"
    if [ "${CONTRACT:-0}" = 1 ]; then
      python3 "$WS/src/mission_nav/tools/play_contract.py" --follow-robot \
        > "$OUT/contract.log" 2>&1 &
      PLAYER=$!
      echo "contract samples: replaying, log in $OUT/contract.log"
    fi
    break
  fi
done
tail -f "$OUT/launch.log" | grep --line-buffered -E \
  "mission state|next goal|passed|opening|complete|failed|refused|hint|attention" &
TAIL="$! $(pgrep -f "tail -f $OUT/launch.log")"
wait $LAUNCH
kill $PLAYER $FAKE $TAIL 2>/dev/null

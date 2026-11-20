#!/bin/bash
# Closed-loop simulation of an autonomous run on the dev laptop (no robot).
#
#   src/mission_nav/tools/sim_run.sh [arena] [final_i final_j]
#
# arena: arena_a (default), arena_b, arena_c (src/mission_nav/lite3_mission/
# test/arenas.py). Starts the fake robot and mission_nav with output to the
# fake robot, on an isolated ROS domain (88, localhost only), then calls
# /mission_nav/start. Watch in RViz in another terminal:
#
#   export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88; rviz2
#
# Ctrl-C stops everything. Logs: /tmp/sim_run_<arena>/.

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
EOF
echo "arena $ARENA, final cell [$FI, $FJ], domain 88, logs in $OUT"
python3 "$T/fake_robot.py" "$ARENA" > "$OUT/fake_robot.log" 2>&1 &
FAKE=$!
ros2 launch lite3_mission mission_nav.launch.py robot_output:=true \
  slice:=false locomotion_overrides:="$T/sim_locomotion.yaml" \
  mission_overrides:="$OUT/mission_overrides.yaml" > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
TAIL=
trap 'kill -INT $LAUNCH 2>/dev/null; sleep 5; kill $FAKE $TAIL 2>/dev/null; exit 0' INT TERM
for i in $(seq 1 30); do
  sleep 2
  if ros2 service call /mission_nav/start std_srvs/srv/Trigger "{}" 2>/dev/null \
      | grep -q "success=True"; then
    echo "started after $((i * 2)) s; following the log (Ctrl-C to stop)"
    break
  fi
done
tail -f "$OUT/launch.log" | grep --line-buffered -E \
  "mission state|next goal|passed|opening|complete|failed|refused" &
TAIL="$! $(pgrep -f "tail -f $OUT/launch.log")"
wait $LAUNCH
kill $FAKE $TAIL 2>/dev/null

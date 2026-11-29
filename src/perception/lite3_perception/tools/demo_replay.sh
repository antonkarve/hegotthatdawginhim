#!/usr/bin/env bash
# Demo replay of walk B: the R5 mission replay with the live VLM, with every
# perception output recorded to a bag (for tools/demo_video.py) and the
# dashboard captured offscreen (lite3_dashboard/tools/capture_replay.py).
#
# Usage (from the workspace root, built):
#   src/perception/lite3_perception/tools/demo_replay.sh OUT_DIR [BAG]
# Needs CLOUD_VLM_API_KEY. Runs on a private domain, localhost only.
# REPLIES=<replies.jsonl> replays recorded VLM answers instead (no cloud
# calls; about 15% of scene-box frames then find no reply).
set -euo pipefail

OUT=$(realpath -m "${1:?usage: demo_replay.sh OUT_DIR [BAG]}")
WS=$(cd "$(dirname "$0")/../../../.." && pwd)
BAG=$(realpath "${2:-$WS/bags/walk_cells_B_2026-11-23}")
TRUTH=$WS/docs/perception/truth/$(basename "$BAG")
mkdir -p "$OUT"

set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1

ros2 bag record -o "$OUT/outputs" \
    -e '^/(perception|reports|mission|clock|tf_static|launch_seq)(/.*)?$' \
    -x '^/perception/(relay|debug/[a-z]+/image).*' \
    >"$OUT/record.log" 2>&1 &
REC=$!
python3 "$WS/src/perception/lite3_dashboard/tools/capture_replay.py" \
    "$OUT/dashboard" >"$OUT/capture.log" 2>&1 &
CAP=$!
trap 'kill -INT $REC 2>/dev/null || true; kill $CAP 2>/dev/null || true' EXIT
sleep 3

if [ -n "${REPLIES:-}" ]; then
    MODE=replay REPLAY=$(realpath "$REPLIES") RECORD=''
else
    MODE=live REPLAY='' RECORD=$OUT/replies.jsonl
fi
cd "$WS/src/perception/lite3_perception"
LITE3_BAG_WALK_CELLS=$BAG \
LITE3_TRUTH=$TRUTH/truth.yaml \
LITE3_COMPETITION=$TRUTH/competition.yaml \
LITE3_VLM_MODE=$MODE \
LITE3_VLM_REPLAY=$REPLAY \
LITE3_VLM_RECORD=$RECORD \
LITE3_LAUNCH_ARGS='publish_debug_image:=true' \
LITE3_REPLAY_CACHE=$OUT/run \
python3 -m pytest -s -q test/test_bag_mission.py 2>&1 | tee "$OUT/test.txt" || true

wait $CAP || true
kill -INT $REC 2>/dev/null || true
wait $REC || true
trap - EXIT
echo "demo replay done: $OUT"

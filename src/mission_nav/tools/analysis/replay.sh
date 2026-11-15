#!/bin/bash
# usage: replay.sh <name> <true|false use_imu_tilt> <domain>
set -m  # job control so background jobs keep SIGINT
NAME=$1; TILT=$2; export ROS_DOMAIN_ID=$3 ROS_LOCALHOST_ONLY=1
S=${OUT_DIR:-/tmp/lite3_replays}
WS=${WS:-$HOME/lite3_ws}; CFG=$WS/install/lite3_mission/share/lite3_mission/config
source /opt/ros/humble/setup.bash; source $WS/install/setup.bash
OUT=$S/replays/$NAME; rm -rf $OUT; mkdir -p $(dirname $OUT)
printf "odom_bridge:\n  ros__parameters:\n    use_imu_tilt: %s\n    use_sim_time: true\n" $TILT > $S/replays/$NAME.params.yaml
PIDS=()
ros2 run lite3_mission odom_bridge_node --ros-args --params-file $CFG/mission_nav.yaml --params-file $S/replays/$NAME.params.yaml > $S/replays/$NAME.bridge.log 2>&1 & PIDS+=($!)
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args -r __node:=pointcloud_to_laserscan --params-file $CFG/slice.yaml -p use_sim_time:=true -r cloud_in:=/livox/points -r scan:=/mission_nav/scan > $S/replays/$NAME.slice.log 2>&1 & PIDS+=($!)
ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file $CFG/slam.yaml -p use_sim_time:=true > $S/replays/$NAME.slam.log 2>&1 & PIDS+=($!)
ros2 bag record -o $OUT /tf /mission_nav/odom /mission_nav/scan /map > $S/replays/$NAME.rec.log 2>&1 & REC=$!
sleep 4
ros2 bag play ${LITE3_LAB_WALK_BAG:-$HOME/bags/lite3_20261111_113315} --clock --topics /livox/points /leg_odom2 /imu/data /tf_static > $S/replays/$NAME.play.log 2>&1
sleep 3
kill -INT $REC; sleep 2
kill -INT ${PIDS[@]}; sleep 4; kill -9 ${PIDS[@]} 2>/dev/null
grep -c "no IMU sample" $S/replays/$NAME.bridge.log
echo "$NAME done"

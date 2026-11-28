#!/usr/bin/env bash
# Replay a bag in real time into the online cartographer_node (as on the car), on an isolated ROS
# domain so the car's live sensors are not mixed in. Records /tracked_pose to <out>/<name>_poses.npy.
#   run_carto_live.sh <lua_dir> <lua_basename> <original_bag> <out_dir> <name> [load_pbstream] [start_offset_s]
# Mapping (no load_pbstream): also saves <name>.pbstream + .pgm/.yaml.
CFG="$1"; LUA="$2"; BAG="$3"; OUT="$4"; NAME="$5"; LOAD="${6:-}"; OFFSET="${7:-0}"
source ~/unicorn_ws/unicorn.sh >/dev/null; set -u
export ROS_DOMAIN_ID=77
mkdir -p "$OUT"
HERE="$(dirname "$(readlink -f "$0")")"
EXTRA=()
[ -n "$LOAD" ] && EXTRA=(-load_state_filename "$LOAD")
ros2 run cartographer_ros cartographer_node -configuration_directory "$CFG" -configuration_basename "$LUA" "${EXTRA[@]}" \
  --ros-args -p use_sim_time:=true -r scan:=/scan -r imu:=/microstrain/imu/data_raw -r odom:=/vesc/odom \
  -r points2:=/livox/lidar > "$OUT/$NAME.log" 2>&1 &
python3 "$HERE/pose_rec.py" "$OUT/${NAME}_poses.npy" > "$OUT/$NAME.rec.log" 2>&1 &
RP=$!
sleep 4
ros2 bag play "$BAG" --clock 100 --start-offset "$OFFSET" --topics /scan /microstrain/imu/data_raw /vesc/odom /livox/lidar /tf_static \
  > "$OUT/$NAME.play.log" 2>&1
sleep 2
kill -TERM $RP; wait $RP 2>/dev/null
if [ -z "$LOAD" ]; then
  ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" >/dev/null
  ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '$OUT/$NAME.pbstream', include_unfinished_submaps: true}" >/dev/null
fi
pkill -TERM -f "cartographer_node -configuration_directory $CFG -configuration_basename $LUA"
sleep 2
if [ -z "$LOAD" ]; then
  ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename "$OUT/$NAME.pbstream" \
    -map_filestem "$OUT/$NAME" -resolution 0.05 >/dev/null 2>&1
fi
echo "$NAME: $(cat "$OUT/$NAME.rec.log")"

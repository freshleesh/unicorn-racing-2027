#!/usr/bin/env bash
# Offline Cartographer 2D map from a bag on this laptop. Usage: run_carto.sh <map_name>
N=${1:?map name}; B=~/bags/mapping/$N; OUT=~/unicorn_maps/$N; D="$(cd "$(dirname "$0")" && pwd)"
source ~/miniforge3/etc/profile.d/conda.sh; conda activate unicorn
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=77; unset CYCLONEDDS_URI
mkdir -p $OUT
ros2 run cartographer_ros cartographer_node -configuration_directory $D -configuration_basename mapping_2d.lua --ros-args -p use_sim_time:=true -r scan:=/scan -r imu:=/microstrain/imu/data_raw > $OUT/carto.log 2>&1 &
sleep 4
ros2 bag play $B --clock 100 --topics /scan /microstrain/imu/data_raw /tf_static
sleep 3
timeout 120 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
timeout 120 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$OUT/$N.pbstream', include_unfinished_submaps: true}"
pkill -f '[c]artographer_node -configuration_directory'; sleep 1
ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename $OUT/$N.pbstream -map_filestem $OUT/$N -resolution 0.05
ls -la $OUT; cat $OUT/$N.yaml; grep -E 'F[0-9]{4}|Check failed' $OUT/carto.log | tail; tail -3 $OUT/carto.log | cut -c1-200
echo CARTO_RUN_DONE

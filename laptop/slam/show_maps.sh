#!/usr/bin/env bash
# Show the aligned Cartographer and GLIM maps in RViz. Usage: show_maps.sh <map_name>
D="$(cd "$(dirname "$0")" && pwd)"
source ~/miniforge3/etc/profile.d/conda.sh; conda activate unicorn
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=78; unset CYCLONEDDS_URI
python3 "$D/show_maps.py" "${1:?map name}" &
P=$!; trap 'kill $P' EXIT
sleep 3; rviz2 -d "$D/maps.rviz"

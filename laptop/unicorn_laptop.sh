#!/usr/bin/env bash
# Laptop ROS 2 env for watching the car (nuc4: car-internal domain 14 is localhost-only; the laptop joins its WiFi side, domain 15, via unicorn_bridge).
#   source laptop/unicorn_laptop.sh
#   rviz2 -d laptop/low_level.rviz
_UL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate unicorn
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$_UL_DIR/cyclonedds_laptop.xml"
# Domain 15 = the car's WiFi side (unicorn_bridge on the car relays to its internal domain 14, 2026-11-23).
export ROS_DOMAIN_ID=${UNICORN_LAPTOP_DOMAIN:-15}
unset ROS_AUTOMATIC_DISCOVERY_RANGE
echo "[unicorn laptop] RMW=$RMW_IMPLEMENTATION ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
# Custom RViz panels (YawRate, ServoTune), built in laptop/rviz_panels/install.
if [ -d "$_UL_DIR/rviz_panels/install" ]; then
  export AMENT_PREFIX_PATH="$_UL_DIR/rviz_panels/install:$AMENT_PREFIX_PATH"
  export LD_LIBRARY_PATH="$_UL_DIR/rviz_panels/install/lib:$LD_LIBRARY_PATH"
fi
# Message packages built on the laptop (vesc_msgs from f1tenth/vesc ros2), laptop/ros_deps/install.
if [ -d "$_UL_DIR/ros_deps/install" ]; then
  export AMENT_PREFIX_PATH="$_UL_DIR/ros_deps/install:$AMENT_PREFIX_PATH"
  export CMAKE_PREFIX_PATH="$_UL_DIR/ros_deps/install:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$_UL_DIR/ros_deps/install/lib:$LD_LIBRARY_PATH"
  for _p in "$_UL_DIR"/ros_deps/install/lib/python3*/site-packages; do
    [ -d "$_p" ] && export PYTHONPATH="$_p:${PYTHONPATH:-}"
  done
fi

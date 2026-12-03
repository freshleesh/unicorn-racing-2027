#!/usr/bin/env bash
# Source (do not execute) on the laptop: watch a simulator that runs with remote_view:=true on domain 68.
# Uses the team laptop/cyclonedds_laptop.xml unless UNICORN_NUC_IP (and optionally UNICORN_LAPTOP_IF) is set.
_LV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_LV_WS="$(cd "$_LV_DIR/../.." && pwd)"
source "$(conda info --base 2>/dev/null || echo "$HOME/miniforge3")/etc/profile.d/conda.sh"
# Drop a system ROS or another workspace that ~/.bashrc may have sourced.
unset AMENT_PREFIX_PATH AMENT_CURRENT_PREFIX CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_PACKAGE_PATH
for _v in PATH PYTHONPATH LD_LIBRARY_PATH; do
  export "$_v=$(printf '%s' "${!_v}" | tr ':' '\n' | grep -v -e '^/opt/ros/' -e '/dist-packages$' -e '^$' | paste -sd:)"
done
conda activate "${UNICORN_ENV:-unicorn27}"
export PYTHONNOUSERSITE=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=68
unset ROS_AUTOMATIC_DISCOVERY_RANGE
export UNICORN_WS="$_LV_WS"
[ -f "$_LV_WS/install/setup.bash" ] && source "$_LV_WS/install/setup.bash" \
  || echo "[laptop view] $_LV_WS/install is missing: build first, otherwise the unicorn_mppi_msgs topics cannot be shown"

if [ -n "${UNICORN_NUC_IP:-}" ]; then
  if [ -z "${UNICORN_LAPTOP_IF:-}" ]; then
    UNICORN_LAPTOP_IF="$(ip -o route get "$UNICORN_NUC_IP" | sed -n 's/.* dev \([^ ]*\).*/\1/p')"
  fi
  export UNICORN_NUC_IP UNICORN_LAPTOP_IF
  export CYCLONEDDS_URI="file://$_LV_DIR/cyclonedds_laptop_view.xml"
  echo "[laptop view] ROS_DOMAIN_ID=68, interface $UNICORN_LAPTOP_IF, sim machine $UNICORN_NUC_IP"
else
  export CYCLONEDDS_URI="file://$_LV_WS/laptop/cyclonedds_laptop.xml"
  _lv_if="$(sed -n 's/.*<NetworkInterface name="\([^"]*\)".*/\1/p' "$_LV_WS/laptop/cyclonedds_laptop.xml" | head -1)"
  echo "[laptop view] ROS_DOMAIN_ID=68, team laptop config (interface $_lv_if)"
  [ -e "/sys/class/net/$_lv_if" ] \
    || echo "[laptop view] WARNING: this machine has no interface $_lv_if, so no node will start. Source again with UNICORN_NUC_IP=<sim machine IP>."
  unset _lv_if
fi
sim_rviz() { rviz2 -d "$_LV_DIR/unicorn_gz_bringup/rviz/sim.rviz" --ros-args -p use_sim_time:=true "$@"; }
export _LV_DIR
echo "[laptop view] sim_rviz opens RViz with the simulator config"
unset _LV_WS _v

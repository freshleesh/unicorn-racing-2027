#!/usr/bin/env bash
# Source (do not execute) after unicorn.sh: an isolated loopback ROS domain for the simulator.
# 67 keeps it apart from the team's mock simulator (66) and from the car network.
_SIM_GZ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID=67
export CYCLONEDDS_URI="file://$_SIM_GZ_DIR/cyclonedds_sim.xml"
export GZ_IP=127.0.0.1
export GZ_PARTITION="${GZ_PARTITION:-unicorn_sim}"
echo "[sim-gazebo] ROS_DOMAIN_ID=67, loopback only, GZ_PARTITION=$GZ_PARTITION"

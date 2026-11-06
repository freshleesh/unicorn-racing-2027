#!/usr/bin/env bash
# Source (do not execute):  source ~/unicorn_ws/unicorn.sh
# conda 'unicorn' env (RoboStack ROS 2 Jazzy) + CycloneDDS + this workspace.
# Based on unicorn_ws_backup/src/unicorn-racing-stack/unicorn.sh.

UNICORN_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export UNICORN_WS

source "$(conda info --base 2>/dev/null || echo "$HOME/miniforge3")/etc/profile.d/conda.sh"

# Drop any system ROS / other workspace that ~/.bashrc may have sourced.
unset AMENT_PREFIX_PATH AMENT_CURRENT_PREFIX CMAKE_PREFIX_PATH COLCON_PREFIX_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_PACKAGE_PATH 2>/dev/null
conda activate unicorn
export PYTHONNOUSERSITE=1

_unicorn_filter_path() {
    local out="" p
    local IFS=:
    for p in $1; do
        case "$p" in /opt/ros/*|*/lib/python*/dist-packages|"") continue ;; esac
        out="${out:+$out:}$p"
    done
    printf '%s' "$out"
}
[ -n "${PYTHONPATH:-}" ]      && export PYTHONPATH="$(_unicorn_filter_path "$PYTHONPATH")"
[ -n "${LD_LIBRARY_PATH:-}" ] && export LD_LIBRARY_PATH="$(_unicorn_filter_path "$LD_LIBRARY_PATH")"
export PATH="$(_unicorn_filter_path "$PATH")"

# conda activate clears RMW_IMPLEMENTATION, so set it after activation.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$UNICORN_WS/cyclonedds.xml"
export ROS_DOMAIN_ID="${UNICORN_DOMAIN_ID:-14}"
unset ROS_AUTOMATIC_DISCOVERY_RANGE

[ -f "$UNICORN_WS/install/setup.bash" ] && source "$UNICORN_WS/install/setup.bash"

# Build (Release). No args = whole workspace; args = selected packages.
cbuild() {
    local sel=()
    [ $# -gt 0 ] && sel=(--packages-up-to "$@")
    ( cd "$UNICORN_WS" && colcon build "${sel[@]}" --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF ) \
      && source "$UNICORN_WS/install/setup.bash"
}

alias low_level='ros2 launch unicorn_bringup low_level.launch.py'

echo "[unicorn] ws=$UNICORN_WS  RMW=$RMW_IMPLEMENTATION  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  | cbuild, low_level"

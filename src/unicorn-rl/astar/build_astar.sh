#!/usr/bin/env bash
# Builds the team's A* local planner and obstacle map (freshleesh/ur-racestack, branch nuc14, Rust nodes on r2r)
# for Gazebo on this PC, in the conda env of unicorn.sh:
#   1. ur_msgs with colcon into <ur-racestack>/ros/.msgs_unicorn (C and Python bindings; unicorn_rl reads
#      /behavior_strategy with them),
#   2. astar_planner and obstacle_map with cargo into <ur-racestack>/ros/target/release.
# Only ur_msgs is built: the stack's own vesc_msgs (src/drivers/vesc) stays the only one in the environment.
#
#   source unicorn.sh
#   src/unicorn-rl/astar/build_astar.sh [ur-racestack checkout]     # default $UR_RACESTACK, else ~/ur-racestack
#
# Needs cargo (rustup) and libclang (r2r generates the message bindings with bindgen). Run it again after pulling
# ur-racestack; it rebuilds what changed.
set -eo pipefail
UR=${1:-${UR_RACESTACK:-$HOME/ur-racestack}}
if [ -z "$CONDA_PREFIX" ] || ! command -v colcon > /dev/null; then
  echo "Source unicorn.sh first (conda env with ROS 2 and colcon)." >&2
  exit 1
fi
if ! command -v cargo > /dev/null; then
  [ -f "$HOME/.cargo/env" ] && source "$HOME/.cargo/env"
fi
if ! command -v cargo > /dev/null; then
  echo "cargo not found. Install Rust once, then open a new terminal:" >&2
  echo "  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal" >&2
  exit 1
fi
if [ ! -e "$UR/.git" ]; then
  git clone -b nuc14 --depth 1 https://github.com/freshleesh/ur-racestack "$UR"
fi
# the node crate also needs the two submodules (crates/unicorn-slam, pitwall), both public
git -C "$UR" submodule update --init --depth 1
echo "ur-racestack: $UR at $(git -C "$UR" log --oneline -1)"

# libclang: the conda env's if it has one, else a system one (bindgen finds /usr/lib/llvm-*/ by itself)
if ls "$CONDA_PREFIX"/lib/libclang.so* > /dev/null 2>&1; then
  export LIBCLANG_PATH="$CONDA_PREFIX/lib"
elif ! ls /usr/lib/llvm-*/lib/libclang*.so* /usr/lib/x86_64-linux-gnu/libclang*.so* > /dev/null 2>&1; then
  echo "libclang not found. Install one of:" >&2
  echo "  sudo apt install libclang-dev" >&2
  echo "  conda install -n $(basename "$CONDA_PREFIX") -c conda-forge libclang   # check with --dry-run first" >&2
  exit 1
fi
# bindgen's libclang also needs clang's own headers (stdbool.h, stddef.h). conda-forge's libclang13 and a system
# libclang without libclang-common-*-dev come without them ("'stdbool.h' file not found"): use the C compiler's.
if [ -z "$BINDGEN_EXTRA_CLANG_ARGS" ] && \
    ! ls "$CONDA_PREFIX"/lib/clang/*/include/stdbool.h /usr/lib/llvm-*/lib/clang/*/include/stdbool.h > /dev/null 2>&1; then
  inc="$(${CC:-cc} -print-file-name=include)"
  if [ -f "$inc/stdbool.h" ]; then
    export BINDGEN_EXTRA_CLANG_ARGS="-isystem $inc"
    echo "clang builtin headers not found: bindgen uses $inc"
  fi
fi

MSGS="$UR/ros/.msgs_unicorn"
mkdir -p "$MSGS/src"
ln -sfn "$UR/ros/msgs/ur_msgs" "$MSGS/src/ur_msgs"
(cd "$MSGS" && colcon build --symlink-install --event-handlers console_direct- --cmake-args -DBUILD_TESTING=OFF 2>&1 | tail -3)
source "$MSGS/install/local_setup.bash"

# the message packages r2r generates bindings for: what the node library and the two nodes use
export IDL_PACKAGE_FILTER="std_msgs;geometry_msgs;nav_msgs;sensor_msgs;ackermann_msgs;ur_msgs;builtin_interfaces;visualization_msgs;tf2_msgs;rcl_interfaces;action_msgs;unique_identifier_msgs;lifecycle_msgs;service_msgs;type_description_interfaces"
(cd "$UR/ros" && cargo build --release --bin astar_planner --bin obstacle_map)
ls -l "$UR/ros/target/release/astar_planner" "$UR/ros/target/release/obstacle_map"
echo "Done. In each terminal, after unicorn.sh: source $MSGS/install/local_setup.bash"

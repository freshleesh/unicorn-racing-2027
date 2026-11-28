#!/usr/bin/env bash
# Run Cartographer offline on a bag with a given lua, write <out>/<name>.{pbstream,pgm,yaml,log}.
#   run_carto.sh <lua_dir> <lua_basename> <bag> <out_dir> <name> [extra ros remaps...]

CFG="$1"; LUA="$2"; BAG="$3"; OUT="$4"; NAME="$5"; shift 5
source ~/unicorn_ws/unicorn.sh >/dev/null; set -u
mkdir -p "$OUT"
t0=$(date +%s)
timeout 900 ros2 run cartographer_ros cartographer_offline_node \
  -configuration_directory "$CFG" -configuration_basenames "$LUA" -bag_filenames "$BAG" \
  -save_state_filename "$OUT/$NAME.pbstream" \
  --ros-args "$@" > "$OUT/$NAME.log" 2>&1
rc=$?
t1=$(date +%s)
if [ ! -f "$OUT/$NAME.pbstream" ]; then echo "$NAME: FAILED rc=$rc"; tail -5 "$OUT/$NAME.log"; exit 1; fi
ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename "$OUT/$NAME.pbstream" \
  -map_filestem "$OUT/$NAME" -resolution 0.05 >/dev/null 2>&1
echo "$NAME: ok in $((t1 - t0)) s"

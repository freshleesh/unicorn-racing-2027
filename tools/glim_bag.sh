#!/usr/bin/env bash
# GLIM 3D map from a recorded bag (System panel profile "glim_bag").
#   tools/glim_bag.sh <bag_dir_or_mcap> <map_name>
# Runs glim_map_pipeline.py (GLIM in Docker, CPU config) and leaves
#   ~/unicorn_ws/maps/<map_name>/glim/<map_name>.pcd        (3D map for KISS-ICP localization)
#   ~/unicorn_ws/maps/<map_name>/glim/<map_name>.pgm/.yaml   (2D track grid)
# Record the bag with the "Bag record" profile (needs /livox/lidar + /livox/imu).
set -u
BAG="${1%/}"
NAME="$2"
WS="${UNICORN_WS:-$HOME/unicorn_ws}"
TOOL="$WS/tools/glim_mapping"
D="$WS/maps/$NAME"
STAGE="$D/$NAME"                 # pipeline writes <out_root>/<map_name>/ -> renamed to glim/ at the end

if [ -e "$D/glim" ]; then echo "ERROR: $D/glim already exists"; exit 1; fi
if [ ! -e "$BAG" ]; then echo "ERROR: bag not found: $BAG"; exit 1; fi
if [ -d "$BAG" ] && ! ls "$BAG" | grep -q -E '\.(mcap|db3)$'; then
  echo "ERROR: $BAG is not a rosbag2 folder (no .mcap/.db3 inside)"; exit 1
fi
mkdir -p "$D"
cat > "$D/glim_bag.yaml" <<YAML
map_name: $NAME
bag_path: $BAG
out_root: $D
use_gpu: false
YAML
echo "[glim_bag] $BAG -> $D/glim"
python3 "$TOOL/glim_map_pipeline.py" "$D/glim_bag.yaml" || { echo "ERROR: GLIM pipeline failed (intermediates in $STAGE/.work)"; exit 3; }
mv "$STAGE" "$D/glim"
echo "[glim_bag] DONE: $(ls "$D/glim" | tr '\n' ' ')"

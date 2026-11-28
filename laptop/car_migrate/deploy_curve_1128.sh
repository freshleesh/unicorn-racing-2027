#!/usr/bin/env bash
# Put the curve-map locest on the car (2026-11-28). Run from the laptop:  bash car_migrate/deploy_curve_1128.sh
# Copies car_mirror files, backs up the car's versions as *.bak_1128curve, rebuilds locest_ros + unicorn_bringup.
# Does NOT restart anything: running locest / manager keep the old code until restarted.
set -eu
L="$(cd "$(dirname "$0")/.." && pwd)"; M="$L/car_mirror"; W='~/unicorn_ws'
F=(src/slam/locest_ros/locest_ros/node.py src/slam/locest_ros/locest_ros/curvefield.py src/slam/locest_ros/locest_ros/curve_est.py
   src/slam/locest_ros/launch/locest.launch.py src/slam/locest_ros/package.xml
   src/unicorn_bringup/config/manager.yaml maps/map_1127_1959/locest/curves.npz)
ssh -o ConnectTimeout=5 unicorn-car true
ssh unicorn-car "cd $W && for f in ${F[*]}; do [ -f \$f ] && [ ! -f \$f.bak_1128curve ] && cp -a \$f \$f.bak_1128curve; done; echo backups ok"
for f in "${F[@]}"; do scp -q "$M/$f" "unicorn-car:unicorn_ws/$f"; done; echo "copied ${#F[@]} files"
ssh unicorn-car "source ~/miniforge3/etc/profile.d/conda.sh && conda activate unicorn && cd $W && \
  colcon build --symlink-install --packages-select locest_ros unicorn_bringup 2>&1 | grep -E 'Finished|Failed|error' ; \
  source install/setup.bash && python3 -c 'from locest_ros.curve_est import CurveEstimator; from locest_ros.curvefield import CurveField; \
  F = CurveField.load(\"maps/map_1127_1959/locest/curves.npz\"); print(\"curve map ok on car:\", len(F.curves), \"curves\", F.W, \"x\", F.H)'"

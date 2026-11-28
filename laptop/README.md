# laptop/ — tools that run on the team laptop (not on the car)

| folder / file | what |
|---|---|
| `rviz_panels/unicorn_rviz_panels` | RViz2 panels: System (start/stop car profiles via unicorn_manager), DriveCmd, Longitudinal, servo / motor overrides. Build: `colcon build --packages-select unicorn_rviz_panels` |
| `unicorn_laptop.sh`, `unicorn_rviz.sh`, `unicorn.rviz`, `low_level.rviz`, `steer_tune.rviz` | laptop ROS 2 env (domain 15 = car WiFi side via unicorn_bridge) and RViz configs (`/locest/grid`, `/locest/curves`, ...) |
| `set_car_ip.sh`, `car_ip`, `cyclonedds_laptop.xml` | point the laptop at the car (DDS peers, ssh unicorn-car); the xml is generated |
| `car_migrate/` | nuc14 setup (root script, car WiFi on the iptime AP 192.168.70.x), deploy scripts |
| `loc_data/locest/` | offline locest: bag loader, estimator, 2D mapper, map tools |
| `loc_data/curvemap/` | track boundaries as two closed curves: extract, refine on scans, signed field, curve matcher, replay / compare / video, see its README |
| `calib/`, `calib_1121/` | GL-5 / IMU calibration scripts |
| `sim/` | mock car + manager for testing the panels without the car |
| `slam/`, `carto_ds/`, `loc2d3d/`, `glim_cfg_new/`, `nuc2/` | older experiments (Cartographer, 2D vs 3D localization, GLIM config, base car nuc2) |

Data (bags, caches, eval runs, figures) is not in git; bags live in `~/bags/2026_11` and on the T7.

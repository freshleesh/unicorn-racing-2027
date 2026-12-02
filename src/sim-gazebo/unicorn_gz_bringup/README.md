# unicorn_gz_bringup

| File | Purpose |
|---|---|
| `launch/bringup.launch.py` | The simulator; arguments in `../README.md`. |
| `scripts/localization_emulator.py`, `localization_model.py` | Error model for `/locest/odometry` and TF `map -> base_link`: correlated bias (AR(1)), noise, delay, optional dropouts and jumps. Presets `none`, `moderate`, `bad`. |
| `scripts/relocate.py` | `/initialpose` to simulated car, then resets of the estimators and MPPI. |
| `scripts/sim_markers.py`, `rviz/sim.rviz` | Raceline, footprints; RViz with map, scan, raceline, truth and estimated odometry (red and green), obstacles, TF, MPPI path, markers and candidates. |
| `scripts/gt_obstacles.py` | Publishes the world's boxes as `PoseArray` (ground truth for tests; the detection test uses the team `obstacle_node`). |
| `scripts/run_scenario.py`, `run_recorder.py`, `eval_geometry.py` | Closed-loop run and its evaluation. |
| `scripts/run_identification.py` | Record on the flat world with `SIM_IDTEST`, then fit. |
| `scripts/plant_residual_check.py` | Checks that the vehicle moves only by the forces the plugin applies. |
| `config/` | `bridge.yaml`, `obstacles_example.yaml`, `perturbations/*.yaml`. |

The localization presets: `moderate` is a 2 cm longitudinal and lateral bias, 0.3 deg yaw bias with a 2 s time constant, 2 cm / 0.2 deg white noise, 12 ms plus an exponential delay (mean 4 ms, cap 60 ms) at 40 Hz.

# sim-gazebo

Gazebo Harmonic (gz-sim 8) simulator of the UNICORN car on the team's interfaces. The world is generated from a team map, the car is driven at VESC command level
so the team's `ackermann_to_vesc`, `vesc_to_odom` and `cmd_gate` run unchanged, and the localization is either an error-model emulator or the real locest.
This directory depends on `src/unicorn-mppi`; `src/unicorn-mppi` never depends on it. The car (nuc14) has no Gazebo: every package here skips itself when Gazebo is absent, so `cbuild` still works there.

| Package | Role |
|---|---|
| `unicorn_gz_plugins` | System plugin: tyre and actuator forces from `vehicle_dynamics`, VESC/IMU/odometry outputs, relocation. |
| `unicorn_gz_description` | Car model (xacro) generated from `config/<vehicle>/` and the team files; `gen_model.py`. |
| `unicorn_gz_worlds` | Worlds and `map_to_world.py` (walls from `maps/<map>/grid/<map>.yaml`, optional box obstacles). |
| `unicorn_gz_bringup` | Launch files, localization emulator, relocation node, RViz config, closed-loop and identification drivers. |

## Run

```bash
source unicorn.sh
source src/sim-gazebo/sim_env.sh          # ROS_DOMAIN_ID 67, loopback only, own Gazebo partition (the team mock simulator uses 66)
ros2 launch unicorn_gz_bringup bringup.launch.py map:=map_1127_1959 rviz:=true
ros2 launch unicorn_mppi mppi.launch.py map:=map_1127_1959 vehicle:=SIM use_sim_time:=true state_source:=estimate
```

`bringup.launch.py` starts Gazebo (headless; `gzgui:=true` for the client), the car on the first raceline point, the `/scan` bridge, `map_server`, the team VESC chain
(`ackermann_to_vesc_node`, `vesc_to_odom_node` with `vesc.yaml`) and `cmd_gate` (mode `auto`), the static TFs of `sensors_tf.yaml`, the localization and the relocation node.
Commands go to `/drive`, exactly as on the car; any controller that publishes there works (the team `ff_controller`, MPPI, the identification runner).

| Argument | Default | Meaning |
|---|---|---|
| `map` | `map_1127_1959` | Folder in `$UNICORN_WS/maps`; the raceline gives the start pose (`start_s`, `start_d`, or `spawn_x/y/yaw`). |
| `vehicle`, `surface` | `SIM`, `default` | Simulated car: `config/<vehicle>/`, `tires/<surface>.yaml`. |
| `localization` | `emulator` | `emulator`: error model on the true pose; `locest`: the real locest node on `/scan`, IMU and wheel; `none`. |
| `preset`, `seed` | `moderate`, 3 | Emulator error: `none`, `moderate` (bias 2 cm / 2 cm / 0.3 deg, tau 2 s, noise, delay), `bad`. |
| `obstacles` | | Yaml of static boxes (`config/obstacles_example.yaml`); also published as `/sim/gt_obstacles/poses`. |
| `command_delay` | 0.01 | [s] Link delay behind the `cmd_gate` tick (gate hold about 10 ms + 10 ms = MPPI `apply_delay` 0.02). |
| `perturbation`, `mu_scale`, `mass_scale`, ... | | Model perturbations (`config/perturbations/`), applied when the model is generated. |
| `world` | `auto` | Generated from the map and cached in `~/.cache/unicorn_gz`; or the path of an sdf (the flat `sensors_1ms.sdf`). |
| `rviz`, `gzgui` | false | RViz with `rviz/sim.rviz`; Gazebo client. **Gazebo GUI and RViz together lower the real-time factor a lot on the laptop.** |

Gazebo's `gz` launcher needs the conda `libprotobuf` preloaded, otherwise it crashes in transport discovery; the launch file sets `LD_PRELOAD` for that one process only.

## Interfaces

| Topic | Type | Notes |
|---|---|---|
| `/scan` | `LaserScan` | GL-5 geometry, frame `gl5_laser`, 40 Hz. |
| `/microstrain/imu/data`, `/microstrain/imu/data_raw` | `Imu` | Frame `imu_link`, mounted as in `sensors_tf.yaml`, 100 Hz with noise, bias and delay. |
| `/vesc/sensors/core`, `/vesc/sensors/servo_position_command` | `VescStateStamped`, `Float64` | 50 Hz; what the VESC driver publishes. |
| `/vesc/odom` | `Odometry` | From the team `vesc_to_odom_node`. |
| `/locest/odometry`, TF `map -> base_link` | `Odometry` | Emulator (or locest with `child_frame:=base_link`). |
| `/sim/odom_truth` | `Odometry` | 80 Hz true pose; `base_link` is the rear axle at floor level. |
| `/sim/gt_state` | `unicorn_mppi_msgs/GtState` | True slips, forces, accelerations. |
| `/clock` | `Clock` | Everything runs on simulation time (`use_sim_time`). |
| `/sim/relocate` (in), `/sim/relocated` (out) | `PoseStamped`, `Empty` | Used by the relocation node. |
| `/sim/coast`, `/sim/tire_scale` (in) | `Bool`, `Float32MultiArray` | Release the motor; scale grip and cornering stiffness at run time. |
| `/sim/raceline`, `/sim/footprint_truth`, `/sim/footprint_estimate` | `Path`, `PolygonStamped` | RViz helpers. |

Old stack topic to new: `/car_state/odom` -> `/sim/odom_truth` (truth) and `/state_estimator/odom` (estimate); `/state_estimate/*` -> `/state_estimator/*`;
`/sim/localization/odom` -> `/locest/odometry`; `/vesc/high_level/ackermann_cmd` -> `/drive`; `/vesc/sensors/imu/raw` -> `/microstrain/imu/data`; the plugin takes
`/vesc/commands/motor/speed` (ERPM) and `/vesc/commands/servo/position` instead of Ackermann commands.

## Relocating

RViz "2D Pose Estimate" publishes `/initialpose`. `relocate.py` moves the simulated car there with zero velocity and, 0.3 s later, resets `/state_estimator/reset`,
`/friction_estimator/reset`, `/mppi/reset` and the emulator. The real locest also listens to `/initialpose`, so with `localization:=locest` it restarts at the same pose.
Do not run the real car's RViz against this domain.

## Closed-loop runs and identification

```bash
ros2 run unicorn_gz_bringup run_scenario.py --out /tmp/run1 --controller mppi --duration-sim 100 --ctrl-arg speed_scale:=0.5 -- preset:=moderate seed:=3
ros2 run unicorn_gz_bringup run_scenario.py --out /tmp/run2 --controller ff --duration-sim 100
ros2 run unicorn_gz_bringup run_identification.py --action record_and_fit --bag ~/ident/sim1
```

`run_scenario.py` starts the simulator and the controller on domain 67, records `/sim/odom_truth` (lap times, distance to walls from the map grid, obstacle contacts, stalls, estimate error against the truth, MPPI diagnostics),
writes `<out>.json` and `<out>.npz`, and stops everything. `--controller ff` starts the team `ff_controller` with its own `ff_controller.yaml`; `--detect` also starts the team `obstacle_node`.
`run_identification.py` records on the flat world with the test car `SIM_IDTEST` (the estimator and the fit start from `SIM`) and fits afterwards; see `src/unicorn-mppi/unicorn_identification/README.md`.

Tests: `colcon build --packages-select unicorn_gz_bringup --cmake-args -DBUILD_TESTING=ON && colcon test --packages-select unicorn_gz_bringup`.

## Dependencies

Gazebo Harmonic via `ros-jazzy-gz-sim-vendor`, `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-nav2-map-server`, `ros-jazzy-xacro`, `py-opencv`, `scipy`.
They are in the laptop envs; the car does not have them and does not need them. Third-party notice: `THIRD_PARTY.md`.

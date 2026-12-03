# sim-gazebo

Gazebo Harmonic (gz-sim 8) simulator of the UNICORN car on the team's interfaces. The world is generated from a team map, the car is driven at VESC command level
so the team's `ackermann_to_vesc`, `vesc_to_odom` and `cmd_gate` run unchanged, and the localization is either an error-model emulator or the real locest.
This directory depends on `src/unicorn-mppi`; `src/unicorn-mppi` never depends on it. The car (nuc14) has no Gazebo: every package here skips itself when Gazebo is absent, so `cbuild` still works there.

| Package | Role |
|---|---|
| `unicorn_gz_plugins` | System plugin: tyre and actuator forces from `vehicle_dynamics`, VESC/IMU/odometry outputs, relocation. |
| `unicorn_gz_description` | Car model (xacro) generated from `config/<vehicle>/` and the team files; `gen_model.py`. |
| `unicorn_gz_worlds` | Worlds and `map_to_world.py` (walls from `maps/<map>/grid/<map>.yaml`). |
| `unicorn_gz_bringup` | Launch files, localization emulator, relocation node, obstacle node, RViz config, closed-loop and identification drivers. |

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
| `obstacles` | | Yaml of obstacles placed at start (`config/obstacles_example.yaml`: `diameter` for a cylinder, `size` for a box, per obstacle). |
| `detect` | `true` | Start the team `obstacle_node` as `/obstacles`. MPPI sees obstacles only through it; see [Detection](#detection). |
| `detect_margin`, `detect_confirm` | 0.30, 3 | `obstacle_node` `margin` [m] and `confirm` [scans]; the team defaults. |
| `obstacle_diameter`, `obstacle_height` | 0.30, 0.50 | [m] Cylinders added with the RViz Publish Point tool; see [Obstacles](#obstacles). |
| `command_delay` | 0.01 | [s] Link delay behind the `cmd_gate` tick (gate hold about 10 ms + 10 ms = MPPI `apply_delay` 0.02). |
| `perturbation`, `mu_scale`, `mass_scale`, ... | | Model perturbations (`config/perturbations/`), applied when the model is generated. |
| `remote_view` | `false` | Relay the sim topics to domain 68 on WiFi, see Remote viewing. |
| `walls` | `auto` | Walls of the generated world: `grid` from the map image, `curves` from the locest curve map `maps/<map>/locest/curves.npz` (the surfaces locest matches the scan against); `auto` is `curves` with `localization:=locest` and `grid` otherwise. The two differ by 3.5 cm on average (up to 13 cm); with the real locest, `grid` walls give a lateral RMS error of about 20 cm and `curves` walls 1.6 cm. |
| `world` | `auto` | Generated from the map and cached in `~/.cache/unicorn_gz`; or the path of an sdf (the flat `sensors_1ms.sdf`). |
| `rviz`, `gzgui` | false | RViz with `rviz/sim.rviz`; Gazebo client. **Gazebo GUI and RViz together lower the real-time factor a lot on the laptop.** |

Gazebo's `gz` launcher needs the conda `libprotobuf` preloaded, otherwise it crashes in transport discovery; the launch file sets `LD_PRELOAD` for that one process only.

## RViz

```bash
source unicorn.sh && source src/sim-gazebo/sim_env.sh           # the same two lines in every terminal that talks to the simulator
rviz2 -d src/sim-gazebo/unicorn_gz_bringup/rviz/sim.rviz
```

`rviz:=true` on the bringup does the same. When RViz is started by hand (`rviz:=false`), its terminal must have both files sourced: without `sim_env.sh` it is on ROS domain 0 and shows nothing.
The configuration has Fixed Frame `map`, `/map` with durability Transient Local, `/scan`, the raceline, the truth footprint (red, `/sim/footprint_truth`) and the estimate footprint (blue, `/sim/footprint_estimate`),
the simulated obstacles (`/sim/obstacles/markers`), the detected ones (`/obstacles/markers`), `/mppi/optimal_path`, `/mppi/markers` and `/mppi/candidates`; the 2D Pose Estimate and Publish Point tools are in the toolbar.
Candidates are published only when MPPI runs with `candidates:=true` (`ros2 param set /mppi publish_candidates true` switches them on while driving).

## Obstacles

`sim_obstacles.py` creates and removes Gazebo models through the world services (`/world/<world>/create` and `/remove`, called with the gz-transport Python binding; the `gz` command line is not needed).

| Action | How |
|---|---|
| Add | RViz **Publish Point**, click on the map: a cylinder of `diameter` m and `height` m appears there (`/clicked_point`, frame `map`). |
| Remove one | Click inside an obstacle (within its radius plus `remove_margin`, 5 cm). |
| Remove all | `ros2 service call /sim/obstacles/clear std_srvs/srv/Empty` |
| Diameter | `ros2 param set /sim_obstacles diameter 0.4`; applies from the next click. `height` works the same; it must stay well above the lidar plane (0.14 m). |
| Save | `ros2 service call /sim/obstacles/save std_srvs/srv/Trigger`: writes `~/.cache/unicorn_gz/obstacles/obstacles_<time>.yaml` (the path is in the reply); start with `obstacles:=<file>` to get the same layout again. |

Obstacle yaml: `{s, d}` (raceline arc length and offset to its left) or `{x, y}` in the map frame; `diameter` makes a cylinder, `size: [l, w, h]` a box (optional `yaw`).
The ground truth is published as `/sim/gt_obstacles/poses` and `/sim/obstacles/markers`; the run recorder uses the markers for obstacle gaps.

### Detection

**MPPI never sees the simulated obstacles themselves, only what is detected.** With `detect:=true` (default) the bringup starts the team `obstacle_node`, which finds them in `/scan` and publishes the centres on `/obstacles/poses` (markers: `/obstacles/markers`).
MPPI treats each centre as a circle of `obstacle_radius` (`mppi.yaml`, 0.15 m), so a cylinder of diameter 0.30 m matches what it assumes; a thicker one is under-estimated and the car can hit it.
With `detect:=false` the car drives into them. `mppi.launch.py` does not start the detector: on the car the `obstacles` profile of `unicorn_manager` runs the same node.

The node needs `/locest/odometry` and `maps/<map>/locest/curves.npz`. With `localization:=none` or a map without that file the bringup warns and does not start it.

**Obstacles that are not there.** The node places each scan with the newest pose it has, and in the simulator that pose is older than the scan (about 37 ms with the emulator, 90 ms with locest).
In corners the walls then shift into the track and are reported as obstacles. Measured on `map_1127_1959` with no obstacle placed, `speed_scale:=0.5`:

| Localization | Detector messages with a false obstacle | Lap, `detect:=false` | Lap, `detect:=true` |
|---|---|---|---|
| `emulator` | 15 % | 12.67 s | 14.03 s |
| `locest` | 31 % | 12.66 s | 16.28 s |

Use `detect:=false` for runs without obstacles (lap times, tracking error). A larger `detect_margin` reduces false obstacles but does not remove them and finds real ones later: replaying recorded scans, 0.30 / 0.40 m gave false obstacles in 22 / 9 % of the scans and the first detection of a 0.30 m cylinder at about 3.8 / 1.7 m.

## Starting, stopping, leftovers

MPPI publishes nothing until the first odometry message arrives: `/state_estimator/odom` for `state_source:=estimate` (`mppi.launch.py` starts the state estimator then), `/sim/odom_truth` for `truth`.
The estimator publishes after it has `/locest/odometry` and IMU data and has calibrated the gyro bias at standstill, so keep the car still for the first seconds. Odometry older than `odom_timeout` makes MPPI brake (`reason: stale_odom` in `/mppi/diagnostics`).
If the car does not move, check in this order: `ros2 topic hz /locest/odometry /state_estimator/odom`, `ros2 topic echo --once /mppi/diagnostics`, the `cmd_gate` log (`/drive active`), and that every terminal has domain 67.

Ctrl-C on `bringup.launch.py`, `run_scenario.py` and `run_identification.py` stops Gazebo and every node they started (`SIGTERM` does the same).
If a run was killed hard (`kill -9`, closed terminal), leftover nodes cause "node name already exists" warnings and mixed results; discard such a run and clean up:

```bash
src/sim-gazebo/sim_kill.sh --dry-run    # list: every ROS or gz process on domain 67 (shells and rviz2 are kept)
src/sim-gazebo/sim_kill.sh              # stop them (--rviz includes rviz2)
```

## Remote viewing

Run the simulator on one machine and RViz on a laptop, with the same split as on the car:

```
sim machine: sim nodes (domain 67, lo only) -> tools/unicorn_bridge.py -> domain 68 (WiFi) -> laptop: rviz2, ros2 CLI
```

The sim nodes and Gazebo stay on loopback. Only the bridge process, the unmodified team script started with `--car 67 --wifi 68`, gets `cyclonedds_sim_remote.xml` and touches WiFi. The domains 14 and 15 of the car are not involved.

Sim machine (both machines need this branch built, so that the `unicorn_mppi_msgs` types exist):

```bash
source unicorn.sh && source src/sim-gazebo/sim_env.sh
ros2 launch unicorn_gz_bringup bringup.launch.py map:=map_1127_1959 remote_view:=true
# second terminal, same two source lines
ros2 launch unicorn_mppi mppi.launch.py map:=map_1127_1959 vehicle:=SIM use_sim_time:=true
```

`run_scenario.py ... -- remote_view:=true` works too. Ctrl-C of the launch and `sim_kill.sh` stop the bridge.

Laptop:

```bash
source src/sim-gazebo/laptop_view.sh                                  # team laptop/cyclonedds_laptop.xml
UNICORN_NUC_IP=<sim machine IP> source src/sim-gazebo/laptop_view.sh  # when that file does not fit the network
sim_rviz                                                              # rviz2 -d .../sim.rviz with use_sim_time
```

| Variable | Where | Meaning |
|---|---|---|
| `UNICORN_SIM_WIFI_IF` | sim machine | WiFi interface of the bridge, default `wlo1`. The bridge does not start if it is missing. |
| `UNICORN_NUC_IP` | laptop | Address of the sim machine; selects `cyclonedds_laptop_view.xml`, which uses it as a unicast peer. |
| `UNICORN_LAPTOP_IF` | laptop | Interface to use with it, default the route to `UNICORN_NUC_IP`. |
| `UNICORN_ENV` | laptop | Conda environment, default `unicorn27`. |

What works from the laptop: all sim topics, 2D Pose Estimate, Publish Point, `ros2 param` and `ros2 service call`.

- A topic is relayed only while something on domain 68 subscribes to it, so `ros2 topic list` on the laptop does not show the others. `ros2 node list` shows all sim nodes.
- The bridge creates a relay up to about a second after an endpoint appears. RViz tools are not affected; a one-shot `ros2 topic pub` right at start-up can be.
- A service or parameter call that the sim does not answer within 3 s returns an empty response, not an error. Check the bridge lines in the bringup output.
- The sim machine needs `net.core.rmem_max` and `net.core.wmem_max` of at least 26214400, as on the car.
- On shutdown the team bridge prints `terminate called without an active exception` and exits with an abort. Nothing is left running.
- Do not run the car stack on the sim machine at the same time: the simulator takes the CPU the car software needs.
- Nothing is shown: check that the laptop printed no interface warning, that both machines are on the same network, the bridge status line (`car->wifi N topics`, `dropped`) in the bringup output, and run `ros2 daemon stop` on the laptop after changing the settings.

## Parameters you will change

| What | Where | Notes |
|---|---|---|
| Speed factor on the raceline speed | MPPI node parameter `reference_speed_scale`; launch argument `speed_scale` of `mppi.launch.py`; `--ctrl-arg speed_scale:=0.7` of `run_scenario.py` | The launch argument and `--ctrl-arg` set the parameter at start; `ros2 param set /mppi reference_speed_scale 0.8` changes it while driving. |
| Candidate trajectories | `candidates:=true` (launch); `publish_candidates`, `candidate_count`, `candidate_rate` (node) | Off by default; about 50 trajectories at most 10 Hz. |
| Obstacle diameter and height | `obstacle_diameter`, `obstacle_height` (bringup); `diameter`, `height` of `/sim_obstacles` | See above. |
| MPPI obstacle size | `obstacle_radius` in `mppi.yaml` | Radius, not diameter. |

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
| `/clicked_point` (in), `/sim/gt_obstacles/poses`, `/sim/obstacles/markers` (out) | `PointStamped`, `PoseArray`, `MarkerArray` | Obstacle node. |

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

`run_scenario.py` starts the simulator and the controller on domain 67 (own Gazebo partition), records `/sim/odom_truth` (lap times, distance to walls from the map grid, obstacle contacts, stalls, estimate error against the truth, MPPI diagnostics),
writes `<out>.json` and `<out>.npz`, and stops everything. `estimate_error` is the state estimator and `localization_error` the `/locest/odometry` input, both against the truth while the car is faster than 1 m/s. `--controller ff` starts the team `ff_controller` with its own `ff_controller.yaml`. The runners start the bringup with `detect:=false`; `run_scenario.py --detect` sets `detect:=true` and copies the detector's lines to `<out>.detect.log`.
`run_identification.py` records on the flat world with the test car `SIM_IDTEST` (the estimator and the fit start from `SIM`) and fits afterwards; see `src/unicorn-mppi/unicorn_identification/README.md`.

Tests: `colcon build --packages-select unicorn_gz_bringup --cmake-args -DBUILD_TESTING=ON && colcon test --packages-select unicorn_gz_bringup`.

## Dependencies

Gazebo Harmonic via `ros-jazzy-gz-sim-vendor`, `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-nav2-map-server`, `ros-jazzy-xacro`, `py-opencv`, `scipy`.
They are in the laptop envs; the car does not have them and does not need them. Third-party notice: `THIRD_PARTY.md`.

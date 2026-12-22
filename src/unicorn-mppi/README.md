# unicorn-mppi

MPPI controller stack for the UNICORN car: a single-track vehicle model with Magic Formula tyres, a delayed-measurement
state estimator, an online grip estimator, and a tool that identifies actuator and tyre parameters from recorded bags.
Everything here builds and runs without Gazebo. The simulator lives in `src/sim-gazebo` and depends on this directory, never the other way round.

## Packages

| Package | Role |
|---|---|
| `vehicle_dynamics` | Header-only model (tyres, actuators, vehicle files reader `files.hpp`). |
| `unicorn_mppi_core` | MPPI optimizer, critics, track, latency compensation (parts derived from Nav2, see `THIRD_PARTY.md`). |
| `unicorn_mppi` | ROS node `mppi_node`; `mppi.launch.py` (publishes `/drive`) and `racestack.launch.py` (ur-racestack). |
| `unicorn_mppi_msgs` | `MppiDiagnostics`, `GtState`, `ObstacleCircles`, `ReferenceLine`, `LaneState`. |
| `unicorn_lane_changer` | Parallel lanes around the raceline (offline IQP) and the state machine that changes between them; keyboard input for now. |
| `unicorn_speed_fit` | Learns the acceleration limits while driving and fits the speed profiles of the raceline and the lanes to them. |
| `unicorn_obstacle_adapter` | racestack's obstacle map to `ObstacleCircles`; empty without `ur_msgs`. |
| `unicorn_state_estimation` | EKF fusing IMU, wheel speed, commands and delayed localization poses; `/state_estimator/odom`. |
| `unicorn_friction_estimation` | Online grip and cornering scales, `/friction_estimator/scales`. |
| `unicorn_identification` | Maneuver runner and offline fit of actuators and tyres. |
| `unicorn_vehicle_params` | Python reader of the vehicle files and the `vehicle_params` check/set tool. |
| `config/<vehicle>/` | Vehicle files (`SIM`, `CAR`, `SIM_IDTEST`). Not a package. |

## Interfaces

| Topic | Type | From | To |
|---|---|---|---|
| `/drive` | `ackermann_msgs/AckermannDriveStamped` | `mppi_node` | team `cmd_gate` |
| `/vesc/ackermann_cmd` | same | `cmd_gate` | VESC chain; the estimators and MPPI read it as the command echo |
| `/locest/odometry` | `nav_msgs/Odometry` | locest (or the simulator's emulator) | `state_estimator` |
| `/microstrain/imu/data` | `sensor_msgs/Imu` | IMU | `state_estimator`, `friction_estimator` |
| `/vesc/sensors/core`, `/vesc/odom` | `vesc_msgs/VescStateStamped`, `nav_msgs/Odometry` | VESC chain | estimators, MPPI |
| `/state_estimator/odom`, `/state_estimator/diagnostics` | `nav_msgs/Odometry`, `std_msgs/Float64MultiArray` | `state_estimator` | MPPI, `friction_estimator` |
| `/friction_estimator/scales` | `std_msgs/Float32MultiArray` | `friction_estimator` | MPPI |
| `/obstacles/poses` | `geometry_msgs/PoseArray` | team `obstacle_node` | MPPI |
| `/mppi/diagnostics`, `/mppi/optimal_path`, `/mppi/markers`, `/mppi/candidates` | see `unicorn_mppi` | MPPI | RViz, recorders |
| `/lane_changer/request` | `std_msgs/Int8` | `lane_keyboard` (later the obstacle decision) | `lane_changer` |
| `/lane_changer/reference` | `unicorn_mppi_msgs/ReferenceLine` | `lane_changer` | MPPI, only with `reference_topic` set |
| `/mppi/reset`, `/state_estimator/reset`, `/friction_estimator/reset` | `std_msgs/Empty` | anyone | the node named in the topic |
| `/cmd_gate/mode` | `std_msgs/String` (transient local) | RViz panel | `cmd_gate`; MPPI restarts its sequence on `auto` |

Manual driving, stop and the command timeout are `cmd_gate`'s job; there is no separate mux or safety layer here.

## Failure handling and command smoothing

A cycle fails when every sampled trajectory leaves the bounds or touches an obstacle within `fail_steps` steps. With `keep_plan: true` (default) the plan is never reset:

| Stage | Behaviour |
|---|---|
| Retry (`retry_limit`) | Samples again around the same plan with the noise scaled by `retry_noise`. |
| Hold (`hold_time`, 0.25 s) | The command follows the last plan. Its speed is not above the command in flight or 1 m/s above the measured speed, so a stalled car is not driven on at plan speed. |
| Decel | After `hold_time` the speed command falls by `fail_decel` (2 m/s^2) per second from the lower of the last command and the measured speed, never below 0. Steering keeps following the plan. |
| Recovery | The next valid solve starts from the ramp; `speed_slew_up` (3 m/s^2) bounds the rise. |

`keep_plan: false` restores the old behaviour: a retry restarts from half the current speed and a failure commands speed 0 (`reason: no_solution`).
All of these are live ROS parameters of `/mppi` (`ros2 param set /mppi hold_time 0.1`).

`/mppi/diagnostics`: `valid` is true only for a command from this cycle's solution. `reason` is `hold_plan` or `fail_decel` while a plan is held or ramped down, `held_s` is the time since the first failed cycle and `failures` the number of consecutive failed cycles.
With stale odometry the node (`stale_decel`, 4 m/s^2; 0 = speed 0 at once) ramps the speed command down from the lower of its last command and the wheel speed and holds the steering; the state is unknown, so the ramp is steeper than for a failed solve.

`speed_slew_up` (default 3 m/s^2) and `speed_slew_down` (default 0 = off, so braking is never capped) bound the change of the speed command per second. They apply to solved cycles only.

## Run

Simulator (loopback domain 67, see `src/sim-gazebo/README.md`):

```bash
source unicorn.sh && source src/sim-gazebo/sim_env.sh
ros2 launch unicorn_gz_bringup bringup.launch.py map:=map_1127_1959
ros2 launch unicorn_mppi mppi.launch.py map:=map_1127_1959 vehicle:=SIM use_sim_time:=true
```

Real car (not run yet; do the checks below first):

```bash
source unicorn.sh
ros2 launch unicorn_bringup low_level.launch.py     # drivers, cmd_gate
# a localization publishing /locest/odometry (manager profile or locest.launch.py)
ros2 launch unicorn_mppi mppi.launch.py map:=map_1127_1959 vehicle:=CAR speed_scale:=0.3
```

The manager profile `mppi` in `src/unicorn_bringup/config/manager.yaml` starts the same nodes (group `ff`; it needs the `low_level` profile and a locest profile).

Before MPPI runs on the real car: measure mass, `cg_to_front`, `cg_to_rear` (their sum must equal the `vesc.yaml` wheelbase, 0.33 m), the acceleration limit and the wheelbase, and put them into `config/CAR/`.
Localization must meet lateral RMS <= 2.8 cm and p95 <= 5.6 cm and yaw RMS <= 0.39 deg and p95 <= 0.77 deg (`unicorn_state_estimation/tools/localization_acceptance.py`).
The real drivetrain is 4WD without a centre differential (slipper clutch).

## ur-racestack (nuc14)

MPPI is also the "MPPI (UNICORN)" block in the Controller slot of ur-pit (`cars/nuc14/ur-pit.yaml` of ur-racestack).
`racestack.launch.py` with `unicorn_mppi/config/racestack.yaml` starts the obstacle adapter, the state estimator and `mppi_node`.
`build_ours.sh` builds these packages in `unicorn-car:jazzy` from the car's checkout `~/unicorn_2027`, which `ur_pit.sh` mounts read-only at `/unicorn_2027` (`UNICORN_WS`).

| Signal | Old stack | racestack |
|---|---|---|
| Command out | `/drive` | `/vesc/high_level/ackermann_cmd` |
| Command echo | `/vesc/ackermann_cmd` (cmd_gate) | `/vesc/ackermann_cmd` (drive gate; zeros while it blocks) |
| Localization | `/locest/odometry` | `/car_state/odom` |
| IMU | `/microstrain/imu/data` | `/imu/data` (`imu_link`) |
| Wheel speed | `/vesc/sensors/core` (ERPM, team gain) | `/vesc/odom` (m/s, racestack's gain) |
| Sensor mounts | `sensors_tf.yaml` | the running `/tf_static` |
| Obstacles | `/obstacles/poses` | `/obstacle_map/obstacles` through the adapter |
| Gate state | `/cmd_gate/mode` | `/drive_gate/state` (friction estimator only) |
| Raceline | `$UNICORN_WS/maps/<map>` | `cars/nuc14/maps/<map>` (`maps_root`) |

Steering and speed limits and the wheelbase check still come from this repository's team files (`cmd_gate.yaml`, `vesc.yaml`).
`speed_max` is the board's `max_auto_speed`; restart the block after changing it.

`racestack.yaml` also sets `steering.right_gain` (the nuc14 linkage turns 0.83 of a right command at the single VESC servo gain; MPPI divides its right commands by it) and `steering.max_left/right`, the wheel-angle limits used instead of `cmd_gate.yaml`. Both hold only for the servo gain and offset they were measured with.

### Car test procedure

Not run on the car yet.

**Update** (on the car; none of these discards local changes, and `--ff-only` stops instead of merging):

1. `cd ~/racestack/unicorn-rs && git status`. The owner of the uncommitted changes decides what happens to them before the pull.
2. `git -c fetch.recurseSubmodules=false -c submodule.recurse=false pull --ff-only fork nuc14` (`fork` is `freshleesh/ur-racestack`; the block must be on that branch). Leave pitwall alone.
3. `bin/ur build` (racestack's nodes, including `obstacle_map`).
4. `git -C ~/unicorn_2027 pull --ff-only` (branch `mppi-stack`).
5. `cars/nuc14/build_ours.sh`
6. `cars/nuc14/ur_pit.sh up` (restarts the board with the new mount; every module stops).

**Check the mounts first**, car level and still: `ros2 run tf2_ros tf2_echo base_link imu_link` must show the mount that is physically on the car
(after the 2026-12-07 remount: roll 0, pitch 0, yaw 180 deg), and `/imu/data` must read about +9.8 on the axis that points up.
The estimator uses whatever `/tf_static` says, so a stale static TF gives a wrong state without an error.

**Start on the board:** 2D lidar, VESC, IMU, Static TF; Localization: locest, then Initial Pose; Track & Frenet and Obstacle map (the map needs `/global_waypoints`; without it MPPI sees no obstacles);
Controller: MPPI (UNICORN), keeping the car still for 2 s; Drive gate.

**On a stand** (wheels free; put the stand on the track, localized, facing the driving direction, or MPPI finds no solution):

1. Transmitter in MANUAL. `/mppi/diagnostics` shows `valid: true` and a small `d`.
2. Switch to AUTO. The wheels turn forward at once (the command is not ramped; about 0.7 m/s in simulation).
3. Turn the car about 20 deg left of the track direction: the front wheels steer right, and the reverse for the other side.
4. Switch to MANUAL, then ESTOP: the computer's command stops reaching the motor each time.

**Low speed on the ground:** `max_auto_speed` 1.0, `mppi_speed_scale` 0.3, empty track first, one person holding the transmitter.

**Stop:** transmitter MANUAL or ESTOP (immediate, independent of the computer); the board's Stop on the Controller block (the gate then sees a stale command and sends zero).

**Topics to watch** (board terminal, or `docker exec -it ur-pit-car bash` after sourcing `/opt/ros/jazzy`, `ros/.msgs/install` and `/work/ur27/install`):

| Topic | Expected |
|---|---|
| `/mppi/diagnostics` | 50 Hz, `valid: true` for a fresh solution; `reason` is `stale_odom`, `no_solution` (`keep_plan: false`), `hold_plan` or `fail_decel`; `solve_ms` below 20 |
| `/state_estimator/odom` | follows `/car_state/odom`; near-zero speed when still |
| `/vesc/high_level/ackermann_cmd`, `/vesc/ackermann_cmd` | the second equals the first in AUTO (clipped to `max_auto_speed`), zero otherwise |
| `/drive_gate/state` | `Autonomous None` in AUTO, otherwise the reason |
| `/obstacle_map/obstacles`, `/obstacles/circles` | empty on an empty track |

## Vehicle parameters

One loader reads them: `vehicle_dynamics/files.hpp` in C++, `unicorn_vehicle_params.files` in Python. Files are read from the source tree at
`$UNICORN_WS/src/unicorn-mppi/config/<vehicle>/` (no install path), so a value change needs no rebuild; a node fails with a clear message when `UNICORN_WS` is unset.

| Quantity | Source |
|---|---|
| Servo gain/offset and limits, ERPM gain, wheelbase | `src/unicorn_bringup/config/vesc.yaml` |
| Steering and speed limits | `src/unicorn_bringup/config/cmd_gate.yaml` |
| Sensor mounts | `src/unicorn_bringup/config/sensors_tf.yaml` |
| Mass, inertia, CoG, geometry | `config/<vehicle>/vehicle.yaml` |
| Delays, time constants, accel limits, steering link | `config/<vehicle>/actuators.yaml` |
| Tyre curves | `config/<vehicle>/tires/<surface>.yaml` |

Every file has a `meta` block (`status`: unmeasured, unverified, measured, fitted). To change one value and keep the comments:

```bash
ros2 run unicorn_vehicle_params vehicle_params check --vehicle SIM
ros2 run unicorn_vehicle_params vehicle_params set src/unicorn-mppi/config/SIM/tires/default.yaml tire.rear.B 4.25
```

`CAR` is unverified: mass and CoG position come from scales, the yaw inertia is estimated, the CoG height and the actuator values are not measured. The Gazebo model of `CAR` is refused while its inertia is not physical.

## Identification

`unicorn_identification` records a bag while a maneuver runner drives `/drive`, then fits actuators and tyres offline. See its README.
`write` goes to `config/<vehicle>/` only; `vesc.yaml` is touched only with the separate `--write-vesc`, otherwise the steering mapping is stored as `steering.link_*` in `actuators.yaml`. The default output is a proposal folder.

## Build

```bash
source unicorn.sh
cbuild                                   # whole workspace, Release, no tests
colcon build --packages-select vehicle_dynamics unicorn_mppi_core --cmake-args -DBUILD_TESTING=ON && colcon test
```

Dependencies beyond the team packages: `yaml-cpp`, `eigen`, `pybind11` (identification), `rosbag2_cpp` and `rosbag2_py` (estimator tools, identification),
`scipy`, `matplotlib` (identification plots, laptop only). They are in the laptop envs `unicorn` and `unicorn27`; the car's env has not been checked.
If one is missing on the car: `mamba install -n unicorn yaml-cpp eigen pybind11 ros-jazzy-rosbag2-cpp ros-jazzy-rosbag2-py` (RoboStack package names as in the laptop env).

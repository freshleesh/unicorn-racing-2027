# unicorn-mppi

MPPI controller stack for the UNICORN car: a single-track vehicle model with Magic Formula tyres, a delayed-measurement
state estimator, an online grip estimator, and a tool that identifies actuator and tyre parameters from recorded bags.
Everything here builds and runs without Gazebo. The simulator lives in `src/sim-gazebo` and depends on this directory, never the other way round.

## Packages

| Package | Role |
|---|---|
| `vehicle_dynamics` | Header-only model (tyres, actuators, vehicle files reader `files.hpp`). |
| `unicorn_mppi_core` | MPPI optimizer, critics, track, latency compensation (parts derived from Nav2, see `THIRD_PARTY.md`). |
| `unicorn_mppi` | ROS node `mppi_node` and `mppi.launch.py`; publishes `/drive`. |
| `unicorn_mppi_msgs` | `MppiDiagnostics`, `GtState`. |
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
| `/mppi/reset`, `/state_estimator/reset`, `/friction_estimator/reset` | `std_msgs/Empty` | anyone | the node named in the topic |
| `/cmd_gate/mode` | `std_msgs/String` (transient local) | RViz panel | `cmd_gate`; MPPI restarts its sequence on `auto` |

Manual driving, stop and the command timeout are `cmd_gate`'s job; there is no separate mux or safety layer here.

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

`CAR` is unverified; its values are placeholders until measured. The Gazebo model of `CAR` is refused while its inertia is not physical.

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

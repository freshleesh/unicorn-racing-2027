# unicorn_state_estimation

EKF for position, heading, body velocities and yaw rate. Inputs: IMU (`/microstrain/imu/data`, rotated into `base_link` by the mount calibration),
wheel speed (`/vesc/sensors/core`), the commands (`/vesc/ackermann_cmd`) and localization poses (`/locest/odometry`). Delayed poses are folded in by replaying the stored history.

```bash
ros2 launch unicorn_state_estimation state_estimator.launch.py vehicle:=CAR     # args: surface apply_delay use_tyre_model output_topic use_sim_time
```

With `mount.source: tf` the IMU and pose-point mounts are the transforms `mount.base_frame` -> frame on `mount.tf_topic` (`/tf_static`) instead of `sensors_tf.yaml`.
Until they arrive every input is dropped, nothing is published and a warning repeats every 2 s. A later change needs a restart.
The launch argument `overrides` is a params file applied on top of the config.

Hold the car still for `init.static_seconds` (2 s) at start: the node calibrates the IMU mount tilt, gyro bias and gravity.
locest publishes at IMU rate but only about one output in three follows a scan; poses are therefore thinned by `pose.min_interval` (0.025 s).

| Topic | Direction |
|---|---|
| `/state_estimator/odom` (`Odometry`), `/state_estimator/diagnostics` (`Float64MultiArray`) | out |
| `/state_estimator/reset` (`Empty`) | in: rebuilds the filter and calibrates again |

Parameters: `config/state_estimator.yaml`. Tools in `tools/`: `evaluate_sim.py` (error against the simulator truth from a bag) and `localization_acceptance.py`
(lateral RMS <= 2.8 cm, p95 <= 5.6 cm and yaw RMS <= 0.39 deg, p95 <= 0.77 deg against a reference).

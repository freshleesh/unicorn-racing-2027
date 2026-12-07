# unicorn_friction_estimation

Estimates a grip scale and a cornering-stiffness scale online from the IMU, the state estimate and the steering command echo; publishes them on `/friction_estimator/scales`
(`Float32MultiArray`) at 10 Hz and the raw values on `/friction_estimator/raw`. MPPI applies them only with `use_dynamics_estimate:=true` (`mppi.launch.py friction:=true`).

```bash
ros2 launch unicorn_friction_estimation friction_estimator.launch.py vehicle:=CAR
```

Inputs: `/state_estimator/odom`, `/microstrain/imu/data`, `/vesc/ackermann_cmd`, `/vesc/odom`. `/friction_estimator/reset` (`Empty`) returns both scales to 1.
The estimate is used as is; a conservative use of it is not implemented.

`mount.source: tf` takes the IMU mount from `/tf_static` (as in `unicorn_state_estimation`). With `gate_state_topic` set to a drive gate's state (`std_msgs/String`),
the estimator learns only while that state starts with `Autonomous`, because otherwise the command echo is zero while a driver may be steering.
The state is published only on changes, so a node started while the gate already passes commands waits for the next change.

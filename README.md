# unicorn_ws

UNICORN autonomous racing stack (ROS 2 Jazzy, RoboStack conda env `unicorn`) on nuc4.
The previous workspace is kept in `~/unicorn_ws_backup`.

## Use

```bash
source ~/unicorn_ws/unicorn.sh   # conda env + CycloneDDS + ROS_DOMAIN_ID 14 + this workspace
cbuild                           # colcon build (Release); cbuild <pkg> builds up to <pkg>
ros2 launch unicorn_bringup low_level.launch.py
```

## Low level (`src/unicorn_bringup`)

| Topic | Source | Frame |
|---|---|---|
| `/drive` (AckermannDriveStamped) | **input**: any controller / teleop | |
| `/vesc/ackermann_cmd` | `cmd_gate`: limits + 0.25 s timeout -> stop | |
| `/vesc/odom`, `/vesc/sensors/core`, `/vesc/sensors/imu/raw` | VESC | `vesc_imu` |
| `/scan` | SOSLAB GL-5 (10.110.1.2 via USB-C LAN, PC 10.110.1.3) | `gl5_laser` |
| `/livox/lidar`, `/livox/imu` | Livox Mid-360 (192.168.1.120, PC 192.168.1.5) | `livox_frame` |
| `/microstrain/imu/data`, `/microstrain/imu/data_raw` | MicroStrain IMU | `imu_link` |

Static TFs: `src/unicorn_bringup/config/sensors_tf.yaml` (calibration notes inside).
Launch args: `use_vesc`, `use_gl5`, `use_mid360`, `use_microstrain` (all default true).

Third-party sources under `src/drivers`: see `src/drivers/VENDORED.md`.

## RL controller (`src/unicorn-rl`, branch `rl-stack`)

Residual RL policy from `nhg0209/rl-racing` on the raceline (Pure Pursuit base + SAC residual), output `/drive`.
Manager profile `rl`, or `ros2 launch unicorn_rl rl.launch.py map:=<map> policy:=e0_0.33 speed_max:=1.0`
(`policy:=e0_0.33` more accurate, `e0_0.6` faster). Needs the rl-racing checkout and torch in the env, and the exported
policies in `src/unicorn-rl/policy/`: see `src/unicorn-rl/README.md`.

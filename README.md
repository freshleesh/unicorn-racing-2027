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

## State estimation (`src/slam/locest_ros`) — see its [README](src/slam/locest_ros/README.md)

| Topic | Type | What |
|---|---|---|
| `/locest/odometry` (+ TF `map -> base_link`) | nav_msgs/Odometry | car pose in the raceline `map` frame (~100 Hz), speed from lidar odometry |
| `/obstacles/tracks` | std_msgs/Float32MultiArray | obstacles on the track, rows `[id, x, y, vx, vy, radius, hits, missed]` |
| `/locest/submap`, `/locest/path_current`, `/locest/path_previous`, `/obstacles/markers` | | RViz / debug |

Manager profiles: `locest_curve` (localization), `obstacles` (needs a localization). Live tuning: RViz System panel sliders.

Third-party sources under `src/drivers`: see `src/drivers/VENDORED.md`.

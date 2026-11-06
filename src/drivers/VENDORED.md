# Vendored third-party sources

Copied into this repository without their `.git` directories (2026-11-06).
To update one, replace its folder with a fresh checkout of the new version, re-apply the
local changes listed here, and update this file.

| Folder | Upstream | Version | Commit |
|---|---|---|---|
| `soslab_sdk` | https://github.com/SOSLAB-github/SOSLAB_SDK | v1.1.0 | 9a1f4c46f0842a8a23e62cab7e8f39da9c09f9ef |
| `microstrain_inertial` | https://github.com/LORD-MicroStrain/microstrain_inertial | ros2-4.9.0 | 1c624b138c86bb76ab95fb20452ad7614761cb12 |
| ↳ `microstrain_inertial_driver/microstrain_inertial_driver_common` | (submodule) | | 4c04698ff31d8ea2f99300dcbb3f87657c023fd5 |
| ↳ `.../microstrain_inertial_driver_common/mip_sdk` | (submodule) | v4.0.0-251-gc4031dbb | c4031dbbbbf509fbb8973bf070d3214ff6ffbc8a |
| ↳ `microstrain_inertial_msgs/microstrain_inertial_msgs_common` | (submodule) | | ed9cb178b1be0ff110e41548ca2165b593976146 |
| ↳ `microstrain_inertial_rqt/microstrain_inertial_rqt_common` | (submodule) | | 2d1affd5df90555b17e52c7b1622090f96141e4f |
| `msgs/nmea_msgs` | https://github.com/ros-drivers/nmea_msgs | 2.1.0 | 3cc2a72b49d32518489bee523390a16f35f9e7b6 |
| `msgs/rtcm_msgs` | https://github.com/tilk/rtcm_msgs | 1.1.6 | 8d27ab5f4d4a581e1bb9c87d572994c25197f6d4 |
| `vesc` | from `unicorn_ws_backup/src/unicorn-racing-stack/sensor/vesc` (old UNICORN stack, ForzaETH-based) | – | – |
| `transport_drivers` (`asio_cmake_module`, `io_context`, `serial_driver`, `udp_msgs`) | from `unicorn_ws_backup/src/unicorn-racing-stack/sensor/transport_drivers` | – | – |

## Local changes

- `soslab_sdk/COLCON_IGNORE`: the SDK is built by `soslab_gl5_driver` (its `soslab_api` library only),
  not by colcon directly. `soslab_api/include/version.h` is generated at build time (git-ignored).
- `microstrain_inertial/microstrain_inertial_driver/CMakeLists.txt`: the line forcing a static
  `libGeographicLib.a` is commented out (marked `[unicorn]`); the conda env ships only the `.so`.
- `microstrain_inertial/COLCON_IGNORE` in `microstrain_inertial_examples` and `microstrain_inertial_rqt`:
  not built.
- `microstrain_inertial` ros2-4.10.0 was NOT used: it links `std_msgs::std_msgs`-style targets that the
  RoboStack Jazzy message packages do not export.

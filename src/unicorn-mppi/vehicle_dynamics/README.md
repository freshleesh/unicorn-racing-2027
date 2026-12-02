# vehicle_dynamics

Header-only C++ model shared by MPPI, the estimators, identification and the Gazebo plugin: single-track dynamics with Magic Formula tyres,
first-order actuators with delay, speed-dependent low-speed blending, and the one reader of the vehicle files (`files.hpp`).

| Header | Content |
|---|---|
| `params.hpp`, `actuators.hpp` | Parameter structs, steering and speed actuator models, `wheelAngleTarget` (servo command to wheel angle through `ServoMap` and `SteeringLink`). |
| `files.hpp` | `loadVehicle(name, surface)`: reads `config/<vehicle>/` and the team files `vesc.yaml`, `cmd_gate.yaml`, `sensors_tf.yaml`; checks that `cg_to_front + cg_to_rear` equals the `vesc.yaml` wheelbase. |

Files are read from `$UNICORN_WS/src/unicorn-mppi/config/<vehicle>/` at run time. Tests: `colcon test --packages-select vehicle_dynamics` (needs `-DBUILD_TESTING=ON`).

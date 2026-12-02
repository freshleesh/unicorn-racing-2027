# unicorn_vehicle_params

Python counterpart of `vehicle_dynamics/files.hpp`: `files.load_vehicle(name, surface)` returns the vehicle, actuator, tyre files and the team values
(`vesc.yaml`, `cmd_gate.yaml`, `sensors_tf.yaml` mounts) with the same wheelbase check. `$UNICORN_WS` must be set.

```bash
ros2 run unicorn_vehicle_params vehicle_params check [--vehicle SIM]
ros2 run unicorn_vehicle_params vehicle_params set <file> <key.path> <value> [--comment TEXT]
```

`check` verifies the `meta` blocks, the wheelbase and the track width. `set` changes one value in place and keeps every comment (used by the identification write step).
Tests: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest src/unicorn-mppi/unicorn_vehicle_params/test`.

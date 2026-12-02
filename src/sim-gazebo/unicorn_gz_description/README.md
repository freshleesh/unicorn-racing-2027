# unicorn_gz_description

`xacro/unicorn_f110.sdf.xacro` is the car: `base_link` at the rear axle on the floor, body, four wheels with steering knuckles, the GL-5 lidar (`gl5_laser`) and the IMU (`imu_link`) at the mounts of `sensors_tf.yaml`.
Masses, inertia, CoG and track come from `config/<vehicle>/vehicle.yaml`; steering limits from `cmd_gate.yaml`. Nothing is duplicated in the xacro.

`scripts/gen_model.py --vehicle SIM [--surface default] [--perturbation file.yaml] [key:=value ...]` expands it into `~/.cache/unicorn_gz/models/` and prints the path; it refuses a model
whose inertia is not physical (the unmeasured `CAR` files currently are not). The result is cached by a hash of all inputs.
The package is skipped, with a warning, when `xacro` is missing.

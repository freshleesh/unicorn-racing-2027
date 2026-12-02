# unicorn_gz_worlds

Worlds with 1 ms physics. `sensors_1ms.sdf` (flat ground, sensor system; the base of the generated worlds and the world of the identification runs),
`empty_1ms.sdf`, `tilted_gravity_1ms.sdf`.

`scripts/map_to_world.py <map>.yaml --base-world sensors_1ms.sdf [--downsample 2] [--obstacles file.yaml]` turns the occupied cells of a team map (`maps/<map>/grid/<map>.yaml`) into walls:
a full-resolution mesh for the lidar and pooled collision boxes. It prints the path of the world, cached in `~/.cache/unicorn_gz/worlds`.
Obstacles are boxes given by raceline `s`, lateral offset `d` and size (`unicorn_gz_bringup/config/obstacles_example.yaml`).

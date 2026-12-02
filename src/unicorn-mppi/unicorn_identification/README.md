# unicorn_identification

Records maneuvers (steering and speed steps, coasting, steering ramps, circles with acceleration, slalom, flicks past the peak) and fits actuator delays and time constants,
the steering mapping, acceleration limits, resistance and the tyre curves offline. Not run on the real car yet; verified only against the simulator's known test car `config/SIM_IDTEST/`,
which is optimistic (same tyre model as the fit, only localization and IMU noise as disturbance).

Record (`launch/identification.launch.py`: state estimator, `maneuver_runner.py`, optional `ros2 bag record`; it exits when the maneuvers end):

```bash
ros2 launch unicorn_identification identification.launch.py mode:=car vehicle:=CAR bag:=/data/ident_1   # low_level and a localization must run
ros2 topic pub --once /ident/start std_msgs/msg/Bool "data: true"                                       # car: you give the start signal
ros2 run unicorn_gz_bringup run_identification.py --action record_and_fit --bag ~/ident/sim1             # simulator, both steps
```

Fit (proposal only unless `--write`):

```bash
ros2 run unicorn_identification ident_fit.py --bag /data/ident_1 /data/ident_2 --vehicle CAR --out /data/fit1
ros2 run unicorn_identification ident_plot.py /data/fit1 --plot          # figures again, without refitting
```

| Option | Meaning |
|---|---|
| `--write` | Write the values into `config/<vehicle>/` (comments kept, `meta` set to `fitted`). |
| `--write-vesc` | With `--write`: put the steering mapping into `src/unicorn_bringup/config/vesc.yaml` (link reset to 1/0) instead of `steering.link_*` in `actuators.yaml`. Without it `vesc.yaml` is never touched. |
| `--mode full|track` | Whole tyre curve, or only stiffness and peak scales. |
| `--drive-force`, `--perturb` | Axle drive-force model; fit with wrong vehicle values to see the sensitivity. |

Output folder: `report`, `results.json`, figures, and `proposed/` with the new yaml files. The runner commands `/drive` only; limits per mode and the stop rules are in `unicorn_identification/safety.py`
(no estimate for 0.15 s, outside the geofence, or `cmd_gate` not in `auto` stops the run for good). Coasting needs `/sim/coast`; on the car the `coast` maneuvers are skipped.
Maneuver definitions: `config/maneuvers.yaml`. A real-car procedure and safety layer are not defined.

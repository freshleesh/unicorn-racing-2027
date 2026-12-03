# unicorn_mppi

`mppi_node`: runs MPPI at `rate` Hz on the estimated (or true, in the simulator) state and publishes the command on `/drive`.

```bash
ros2 launch unicorn_mppi mppi.launch.py map:=map_1127_1959 vehicle:=CAR speed_scale:=0.3
```

| Launch argument | Default | Meaning |
|---|---|---|
| `map` | required | Folder in `$UNICORN_WS/maps` with `raceline/raceline.csv`. |
| `vehicle`, `surface` | `CAR`, `default` | `config/<vehicle>/`, `tires/<surface>.yaml`. |
| `speed_scale` | 0.3 | Factor on the raceline speed. |
| `apply_delay` | 0.02 | [s] From the MPPI cycle to the command acting on the car. It includes the `cmd_gate` tick (about half of `gate_period`, 20 ms) plus the VESC link. |
| `state_source` | `estimate` | `estimate` starts the state estimator; `truth` reads `/sim/odom_truth` (simulator only). |
| `use_obstacles`, `obstacle_topic` | true, `/obstacles/poses` | Static obstacles as circles of `obstacle_radius` (0.15 m in `mppi.yaml`): the topic carries centres only, so the real size is not known to MPPI. |
| `friction` | false | Also run the friction estimator and use its scales. |
| `candidates` | false | Publish about 50 sampled trajectories on `/mppi/candidates` at most 10 Hz, colored by weight; the braking and fallback candidates are marked. |
| `use_sim_time` | false | |

| Topic | Direction | Notes |
|---|---|---|
| `/state_estimator/odom` | in | State; stale after `odom_timeout` (0.1 s) the node brakes. |
| `/vesc/odom`, `/vesc/ackermann_cmd` | in | Wheel speed; the command echo measures the real gate and link delay. |
| `/obstacles/poses`, `/friction_estimator/scales` | in | |
| `/mppi/reset` (`Empty`), `/cmd_gate/mode` | in | Restart the sequence; the gate returning to `auto` restarts it as well. |
| `/drive` | out | |
| `/mppi/diagnostics`, `/mppi/optimal_path`, `/mppi/markers`, `/mppi/candidates` | out | |

Weights and limits change while driving: `ros2 param set /mppi line 3.0`. Defaults are in `unicorn_mppi_core/parameters.hpp`; `config/mppi.yaml` holds only deliberate settings.
Opponent handling exists in the core but is disabled by default and not wired to any topic.

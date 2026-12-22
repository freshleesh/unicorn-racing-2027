# unicorn_lane_changer

Lanes parallel to the track centerline, made offline, and the state machine that moves the car between them while driving.
It goes around static obstacles by itself, or stops for them. Lines can also be requested on a topic, for which there is a keyboard node.

## Run

```bash
ros2 run unicorn_lane_changer make_lanes map_1127_1959          # once per map, and again after every raceline change
ros2 launch unicorn_lane_changer lane_ff.launch.py map:=map_1127_1959 use_sim_time:=true speed_scale:=0.4   # lane changer + team ff controller
ros2 run unicorn_lane_changer lane_keyboard                     # in a terminal of its own
```

Keys: `1`..`5` lane (1 = leftmost in driving direction), `r` back to the raceline, `q` quit.
`lane_ff.launch.py` runs the lane changer and `ff_lane_controller`: the team `ff_controller` node (`unicorn_control`, not modified, same `ff_controller.yaml`, in the simulator with `config/SIM/ff_controller.yaml` on top, node name and `/ff/*` topics) that follows `/lane_changer/reference`. `/ff/raceline` keeps showing the raceline.

MPPI instead of ff, never both on `/drive`: `lane_changer.launch.py map:=...` and `ros2 launch unicorn_mppi mppi.launch.py map:=... vehicle:=SIM use_sim_time:=true reference_topic:=/lane_changer/reference`. Without `reference_topic` MPPI drives the raceline.
`/lane_changer/lanes` (MarkerArray) and `/lane_changer/active` (Marker) are in `sim.rviz` and are repeated every second, so any RViz durability setting shows them.

## States

| State | Reference | Left when |
|---|---|---|
| `GB_TRACK` | raceline | a lane is requested |
| `TRANSITION` | blend from the present reference to the lane | the blend is over and the car is within `arrive_error` (0.15 m) of the lane: `LANE_n` |
| `LANE_n` | lane n | another line is requested; otherwise it is held for any number of laps |
| `STOP` | the present line with speed 0 in front of the obstacle | a line is free again |
| `RECOVERY` | blend back to the raceline | same condition: `GB_TRACK` |

A request is accepted in every state, also during a blend: the new one starts from the present reference.
A request for the present target, for an unknown line, or without fresh odometry is ignored with a warning.
`current_lane` is the lane the car is closest to and is computed in every state, `GB_TRACK` included.

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/lane_changer/request` | `std_msgs/Int8` | in: 0 raceline, 1..N lane |
| `/obstacles/poses` (`obstacle_topic`) | `geometry_msgs/PoseArray` | in: obstacle centres, frame `map` |
| `/lane_changer/maneuver` | `std_msgs/String` | out, latched: `GENTLE`, `BRAKE`, `SWERVE`, `STOP`, or empty |
| `/state_estimator/odom` (`odom_topic`) | `nav_msgs/Odometry` | in |
| `/lane_changer/state` | `unicorn_mppi_msgs/LaneState` | out, 50 Hz |
| `/lane_changer/reference` | `unicorn_mppi_msgs/ReferenceLine` | out, latched, only when the line changes |
| `/lane_changer/lanes`, `/lane_changer/active` | markers | out, latched |

`state_machine.py` has no ROS dependency; `request`, `update`, `set_obstacles` and `avoid` are its whole interface.

## How the lanes are made

Only the global raceline is optimized. The lanes share out the track:

1. The centerline is the one `tools/raceline/make_raceline.py` stored in `global_waypoints.json`. It is lane 3 of 5.
2. The way from it to each wall is divided into three equal parts; the two dividing lines are lanes 2 and 1 on the left, 4 and 5 on the right. With `--count N` the way is divided into (N + 1) / 2 parts.
3. A lane leaves that line only where the car could not drive it: `|kappa| <= kappa_max` (0.9 1/m; the centerline itself reaches 2.7, the steering gives 1.2), the rear axle centre at least `clearance` (0.29 m) from the drivable area's edge (grid and `track_mask.png`), and no crossing of the previous lane. This is an iterative QP, `min sum(weight (d - parallel line)^2 + kappa^2) ds`, with `weight` 100 so high that the curvature term only smooths bends shorter than 0.3 m. `make_lanes` prints on how much of its length a lane is more than 5 cm off the parallel line.
4. The speed is that of `tools/raceline/speed_profile.py` with the settings in the map's `speed_profile.yaml`.

All lines are stored as offsets `d` along the normals of the raceline, so changing between them is a blend of two offsets.

Files in `maps/<map>/raceline/lanes/`: `lane_<n>.csv` (columns of `raceline.csv` plus `d_m`), `corridor.csv`, `lanes.yaml`, `lanes.png`. The node refuses lanes made for another version of `raceline.csv`.

The spacing follows the track width. Where the track is narrower than about 1.7 m, `clearance` moves lanes 1 and 5 inwards. Lanes follow the corners of the track, so they are slower than the raceline.

## Transitions

`d = target + (old - target)(1 - q(u)) + car offset (1 - q(u'))` with a quintic `q`, on the same normals as the lanes, so a blend of two lines in the corridor stays in the corridor. The car's distance to the old line fades out over `offset_length` (3 m) at most and is not clipped: clipping it at the corridor edge puts a kink into the line.

Changing to a lane has to be short, going back to the raceline does not:

- `TRANSITION`: fixed `transition.length` (2.5 m). It is made longer, up to `max_length`, only where the curvature would exceed `kappa_max` (1.0 1/m; the steering limit gives 1.2). 
- `RECOVERY`: the shortest length between `recovery_min_length` (4 m) and `recovery_max_length` (8 m) that keeps the curvature limit of the lanes and loses at most `recovery_speed_loss` of the speed; if none does, the best trade.

Both start `lead_time` x speed ahead of the car, because the steering answers late, and both finish braking before the turn: a car that is too fast stays on its old line for up to `max_braking` first, and the speed never falls inside the turn. Braking and turning together made the rear slide. They use `grip_share` (0.8) of the raceline's a_y and a_dec.
The controller multiplies the speeds of a line with its speed scale. The node takes that scale from `/ff/state`, or from the parameter `speed_scale` for other controllers.

All of them can be set while driving, for the next request: `ros2 param set /lane_changer transition.length 2.0`.

## Static obstacles

On with `avoid:=true`, the default of `lane_ff.launch.py`; off in `lane_changer.launch.py`, because MPPI avoids obstacles itself. Goals, test scenarios and results: [docs/obstacle_avoidance_goals.md](docs/obstacle_avoidance_goals.md).

When an obstacle blocks the present reference, the first stage that is possible is used:

| Stage | What it does |
|---|---|
| `GENTLE` | the longest lane change (2.5 to 6 m) that clears the obstacle without extra braking, at 0.6 of a_y |
| `BRAKE` | brakes on the present line, then turns within 1.5 to 6 m |
| `SWERVE` | keeps its speed and turns at the limit of steering or tyres, then back the other way onto the lane; only when stopping is impossible or needs more room |
| `STOP` | stands still 0.35 m in front of the obstacle (planned) and goes on when a line is free |

Every plan is checked with the car's outline against the obstacles and walls (`avoidance.py`). Once the obstacle is passed the car returns to the raceline, or to the lane that was requested last. A request for a blocked line is refused.

Smallest gap in m from the front bumper to a 0.30 m wide obstacle, on a straight, lanes 0.4 m apart, a_y 5.0 and braking 4.0 m/s^2, without the time for detection:

| | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s |
|---|---|---|---|---|---|
| `GENTLE` | 0.9 | 1.1 | 1.6 | 2.4 | 3.0 |
| `BRAKE` | - | - | 1.4 | - | - |
| `SWERVE` | - | 0.7 | 1.2 | 1.7 | 2.3 |

`obstacle_node` gives centres only: every obstacle is a circle of `obstacle_radius` (0.15 m). It reports the visible surface, so `obstacle_surface_offset` (0.12 m) is added away from the car. An obstacle counts after `obstacle_confirm` (4) messages.
It needs `maps/<map>/locest/curves.npz`. On a map without it use the simulator's ground truth: `obstacle_topic:=/sim/gt_obstacles/poses`. In the simulator, place obstacles with RViz *Publish Point* and start the bringup with `detect:=true`.

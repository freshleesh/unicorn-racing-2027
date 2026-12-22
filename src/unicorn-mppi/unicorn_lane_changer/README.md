# unicorn_lane_changer

Parallel lanes around the global raceline, made offline, and the state machine that moves the car between them while driving.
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

1. Along every normal of the raceline, the car centre may move left and right as long as it keeps `clearance` (0.27 m, for the rear axle centre: half the car width, the front corner in bends and the tracking error) to the drivable area (grid and `track_mask.png`). That gives the corridor `[lower, upper]`; it always contains the raceline.
2. The corridor is divided evenly: lane 1 on the left edge, lane N on the right edge.
3. Every lane is an iterative QP over its offsets `d`: minimum `sum(kappa^2 + weight (d - even spacing)^2) ds` inside the corridor, with `|kappa| <= kappa_max` and no crossing of the previous lane. The curvature is linearized again after each solution.
4. The speed is that of `tools/raceline/speed_profile.py` with the settings in the map's `speed_profile.yaml`.

Files in `maps/<map>/raceline/lanes/`: `lane_<n>.csv` (columns of `raceline.csv` plus `d_m`), `corridor.csv`, `lanes.yaml`, `lanes.png`. The node refuses lanes made for another version of `raceline.csv`.

The spacing follows the track width. Where the track is narrow, or a bend needs the whole width to stay below `kappa_max`, lanes come together and changing lane there moves the car little or not at all.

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
| `BRAKE` | brakes on the present line, then turns within 1.5 to 2.5 m |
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

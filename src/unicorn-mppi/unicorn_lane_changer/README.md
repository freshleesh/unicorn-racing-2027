# unicorn_lane_changer

Parallel lanes of minimum curvature between the walls, made offline, and the state machine that moves the car between them while driving.
It goes around static obstacles by itself, on a lane or beside the lanes; it never stops for them. Lines can also be requested on a topic, for which there is a keyboard node.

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

## On ur-racestack

```bash
ros2 run unicorn_lane_changer make_lanes map_1215_1631 --maps-root ~/racestack/unicorn-rs/cars/nuc14/maps
ros2 launch unicorn_lane_changer racestack.launch.py map:=map_1215_1631 maps_root:=/work/unicorn-rs/cars/nuc14/maps
```

There the lane changer is a planner and nothing else: `racestack.launch.py` starts only the lane changer, which publishes the present reference as a local path on `/behavior_strategy` (`ur_msgs/BehaviorStrategy`, 15 m from the car on, 50 Hz). Any controller that follows this topic drives it: the stack's `ff_controller` (Rust or Python) or L1. Only one planner may run at a time.

With `unicorn_speed_fit` running, the speeds of all lines and the limits used for lane changes and avoidance come from `/speed_fit/profiles`; the last ones stay when it is stopped.
The path has the speeds of the lanes. ff multiplies them with its own `speed_scale`, which the lane changer reads from `/ff/state`; for other controllers it plans with 1.0 (parameter `speed_scale`).
It reads the points of the Obstacle map module (`/obstacle_map/static` and `/obstacle_map/dynamic`), not its circles: the circle around a long object at a wall also covers free lanes. That map confirms and remembers obstacles by itself, so `obstacle_confirm` does not apply. An object that looks smaller than `obstacle_min_radius` (0.17 m) counts as a circle of that radius around its visible points, because the lidar sees only part of a far object; points within 0.1 m of a wall are not widened. Without the map nothing is avoided (a warning says so); if it goes silent, its last obstacles are kept. Obstacles count from 8 m ahead of the rear axle (`avoidance.horizon`).
 If the planner stops, ff goes back to the raceline after 0.3 s and drives on without avoidance; L1 stops after 0.2 s.
Limit the speed to what the car can stop from within the distance at which obstacles are seen: known 6 m ahead, 4.7 m/s was fine and 9 m/s was not.
The map keeps an obstacle that was taken away until the lidar sees through its place, which can be a lap later. So points of `kept_cloud_topic` (`/obstacle_map/static`) only count when an obstacle of `visible_topic` (`/obstacle_map/obstacles`, `is_visible`) was there within the last half lap. An obstacle behind a bend is therefore avoided only once it is in sight. Without `visible_topic` all points count.
`own_messages` is false there: `/lane_changer/state` and `/lane_changer/reference` are not published, because a rosbag2 recorder without `unicorn_mppi_msgs` stops looking for topics when it meets them. `/lane_changer/status` has the same values as text.
`make_lanes` needs quadprog and matplotlib, which the car image may not have, so lanes are made on a laptop and copied to the car.

## States

| State | Reference | Left when |
|---|---|---|
| `GB_TRACK` | raceline | a lane is requested |
| `TRANSITION` | blend from the present reference to the lane | the blend is over and the car is within `arrive_error` (0.15 m) of the lane: `LANE_n` |
| `LANE_n` | lane n | another line is requested; otherwise it is held for any number of laps |
| `SLOW` | the present line, braking to `avoidance.slow_speed` (2.5 m/s) | a line is free again |
| `RECOVERY` | blend back to the raceline | same condition: `GB_TRACK` |

A request is accepted in every state, also during a blend: the new one starts from the present reference.
A request for the present target, for an unknown line, or without fresh odometry is ignored with a warning.
`current_lane` is the lane the car is closest to and is computed in every state, `GB_TRACK` included.

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/lane_changer/request` | `std_msgs/Int8` | in: 0 raceline, 1..N lane |
| `/obstacles/poses` (`obstacle_topic`) | `geometry_msgs/PoseArray` | in: obstacle centres, frame `map` |
| `obstacle_circles_topic` (off by default) | `unicorn_mppi_msgs/ObstacleCircles` | in, instead of `obstacle_topic`: centres and diameters, frame `map` |
| `obstacle_cloud_topics` (off by default) | `sensor_msgs/PointCloud2` | in, instead of both: occupied points of an obstacle map, frame `map`, x and y as float32 |
| `/lane_changer/maneuver` | `std_msgs/String` | out, latched: `GENTLE`, `BRAKE`, `SWERVE`, `FREE`, `SLOW`, or empty |
| `/state_estimator/odom` (`odom_topic`) | `nav_msgs/Odometry` | in |
| `/lane_changer/status` | `std_msgs/String` | out, 50 Hz: state, lane, target, position and maneuver as JSON |
| `/lane_changer/state` | `unicorn_mppi_msgs/LaneState` | out, 50 Hz; off with `own_messages:=false` |
| `/lane_changer/reference` | `unicorn_mppi_msgs/ReferenceLine` | out, latched, only when the line changes; off with `own_messages:=false` |
| `path_topic` (off by default) | `ur_msgs/BehaviorStrategy` | out, 50 Hz while odometry is fresh: the next `path_length` (15 m) of the reference |
| `/lane_changer/lanes`, `/lane_changer/active` | markers | out, latched |

`state_machine.py` has no ROS dependency; `request`, `update`, `set_obstacles` and `avoid` are its whole interface.

## How the lanes are made

Every lane is a racing line of its own, inside the part of the track that the raceline can be shifted in:

1. The corridor is how far the rear axle can move left and right of the raceline with `--clearance` (0.27 m) to the edge of the drivable area (grid and `track_mask.png`), which leaves 0.15 m beside the car, less at its corners in bends. It widens by at most `--slope` (0.3 m per m).
2. The lanes are spread evenly over the corridor, lane 1 leftmost.
3. Every lane is an iterative QP over its offsets `d`: minimum `sum(kappa^2 + weight (d - even spacing)^2) ds` inside the corridor, with `|kappa| <= kappa_max` (0.9 1/m; the steering limit gives 1.2) and no crossing of the previous lane. The curvature is linearized again after each solution. `make_lanes` says so where no line fits and the limit had to be raised.
4. The speed is that of `tools/raceline/speed_profile.py` with the settings in the map's `speed_profile.yaml`.

All lines are stored as offsets `d` along the normals of the raceline, so changing between them is a blend of two offsets.

Files in `maps/<map>/raceline/lanes/`: `lane_<n>.csv` (columns of `raceline.csv` plus `d_m`), `corridor.csv`, `drivable.npz` (the drivable cells, for the wall check of the avoidance), `lanes.yaml`, `lanes.png`. The node refuses lanes made for another version of `raceline.csv`; it does not notice a changed `track_mask.png`.

The spacing follows the track width. Where the track is narrow, or a bend needs the whole width to stay below `kappa_max`, lanes come together and changing lane there moves the car little or not at all. On such maps (`map_1127_1959`) more obstacles are passed beside the lanes (`FREE`).

## Transitions

`d = target + (old - target)(1 - q(u)) + car offset (1 - q(u'))` with a quintic `q`, on the same normals as the lanes, so a blend of two lines in the corridor stays in the corridor. The car's distance to the old line fades out over `offset_length` (3 m) at most and is not clipped: clipping it at the corridor edge puts a kink into the line.

Changing to a lane has to be short, going back to the raceline does not:

- `TRANSITION`: fixed `transition.length` (2.5 m). It is made longer, up to `max_length`, only where the curvature would exceed `kappa_max` (1.0 1/m; the steering limit gives 1.2) and that of the two lines there. 
- `RECOVERY`: the shortest length between `recovery_min_length` (4 m) and `recovery_max_length` (8 m) that keeps the curvature limit of the lanes and loses at most `recovery_speed_loss` of the speed; if none does, the best trade.

Both start `lead_time` x speed ahead of the car, because the steering answers late, and both finish braking before the turn: a car that is too fast stays on its old line for up to `max_braking` first, and the speed never falls inside the turn. Braking and turning together made the rear slide. They use `grip_share` (0.95) of the raceline's a_y and a_dec.
The controller multiplies the speeds of a line with its speed scale. The node takes that scale from `/ff/state`, or from the parameter `speed_scale` for other controllers.

`steering_use` (1.2) is the share of 0.38 rad (1.21 1/m) that `BRAKE` and `SWERVE` plan with, and it sets their shortest turn. Above 1.0 it assumes that the car turns tighter than the calculation; `cmd_gate` still cuts the command at 0.38 rad, so otherwise the car runs wide. It matters below about 1.9 m/s; faster than that the tyres are the limit. Gentle changes, keyboard changes and the way back to the raceline do not use it.

All of them can be set while driving, for the next request: `ros2 param set /lane_changer transition.length 2.0`.

## Static obstacles

On with `avoid:=true`, the default of `lane_ff.launch.py`; off in `lane_changer.launch.py`, because MPPI avoids obstacles itself. Goals, test scenarios and results: [docs/obstacle_avoidance_goals.md](docs/obstacle_avoidance_goals.md).

When an obstacle blocks the present reference, the first stage that is possible is used:

| Stage | What it does |
|---|---|
| `GENTLE` | the longest lane change (2.5 to 6 m) that clears the obstacle without extra braking, at 0.6 of a_y |
| `BRAKE` | brakes on the present line, then turns within 1.5 to 6 m |
| `SWERVE` | keeps its speed and turns at the limit of steering or tyres, then back the other way onto the lane; only when stopping is impossible or needs more room |
| `FREE` | leaves the lanes: the widest way through the free space beside the obstacle, back onto a line 2.5 m behind it; brakes first as far as the turn needs (down to about 1.4 m/s) |
| `SLOW` | brakes to 2.5 m/s on the present line while there is still room to brake, and keeps looking |

`FREE` is a search over arcs up to the steering limit (`free_path.py`) with 0.7 of a_y and of a_dec, because it brakes and turns at once; if that leaves less than `free_margin` (0.08 m), also one that keeps its speed at 1.1 of a_y. It is replaced while driving only by a way with at least 3 cm more room.
**There is no stop.** When the car fits nowhere, `FREE` is the way with the shortest contact and the car drives into the obstacle; it never plans through a wall. The same happens on a track that is blocked completely, or with obstacles that are not there because the localization is wrong. Be ready to cut the motor by hand.

When the avoided obstacle disappears the car goes back at once, after 3 plans in a row (about 0.2 s) without it; only a `SWERVE` is finished first.

Every plan is checked with the car's outline against the obstacles and walls (`avoidance.py`). Once the obstacle is passed the car returns to the raceline, or to the lane that was requested last. A request for a blocked line is refused.

Smallest gap in m from the front bumper to a 0.30 m wide obstacle, on a straight, lanes 0.4 m apart, a_y 5.0 and braking 4.0 m/s^2, without the time for detection:

| | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s |
|---|---|---|---|---|---|
| `GENTLE` | 0.9 | 1.1 | 1.6 | 2.4 | 3.0 |
| `BRAKE` | 0.7 | 0.8 | 1.2 | 2.0 | 2.6 |
| `SWERVE` | - | 0.7 | - | 1.7 | 2.3 |

`obstacle_node` gives centres only: every obstacle is a circle of `obstacle_radius` (0.15 m). It reports the visible surface, so `obstacle_surface_offset` (0.12 m) is added away from the car. An obstacle counts after `obstacle_confirm` (2) messages. With `obstacle_circles_topic` set (`ObstacleCircles`) the diameters of the messages are used instead.
It needs `maps/<map>/locest/curves.npz`. On a map without it use the simulator's ground truth: `obstacle_topic:=/sim/gt_obstacles/poses`. In the simulator, place obstacles with RViz *Publish Point* and start the bringup with `detect:=true`.

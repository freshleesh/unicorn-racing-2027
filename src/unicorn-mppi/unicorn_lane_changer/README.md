# unicorn_lane_changer

Lanes that share out the track between its walls, made offline, and the state machine that moves the car between them while driving.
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

## On ur-racestack

```bash
ros2 run unicorn_lane_changer make_lanes map_1215_1631 --maps-root ~/racestack/unicorn-rs/cars/nuc14/maps
ros2 launch unicorn_lane_changer racestack.launch.py map:=map_1215_1631 maps_root:=/work/unicorn-rs/cars/nuc14/maps
```

There the lane changer is a planner and nothing else: `racestack.launch.py` starts only the lane changer, which publishes the present reference as a local path on `/behavior_strategy` (`ur_msgs/BehaviorStrategy`, 15 m from the car on, 50 Hz). Any controller that follows this topic drives it: the stack's `ff_controller` (Rust or Python) or L1. Only one planner may run at a time.
The path has the speeds of the lanes. ff multiplies them with its own `speed_scale`, which the lane changer reads from `/ff/state`; for other controllers it plans with 1.0 (parameter `speed_scale`).
It reads the points of the Obstacle map module (`/obstacle_map/static` and `/obstacle_map/dynamic`), not its circles: the circle around a long object at a wall also covers free lanes. That map confirms and remembers obstacles by itself, so `obstacle_confirm` does not apply. Without it nothing is avoided (a warning says so); if it goes silent, its last obstacles are kept. Obstacles count from 8 m ahead of the rear axle (`avoidance.horizon`).
 If the planner stops, ff goes back to the raceline after 0.3 s and drives on without avoidance; L1 stops after 0.2 s.
Limit the speed to what the car can stop from within the distance at which obstacles are seen: known 6 m ahead, 4.7 m/s was fine and 9 m/s was not. `make_lanes` needs contourpy and matplotlib; the car image has neither, so lanes are made on a laptop and copied to the car.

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
| `obstacle_circles_topic` (off by default) | `unicorn_mppi_msgs/ObstacleCircles` | in, instead of `obstacle_topic`: centres and diameters, frame `map` |
| `obstacle_cloud_topics` (off by default) | `sensor_msgs/PointCloud2` | in, instead of both: occupied points of an obstacle map, frame `map`, x and y as float32 |
| `/lane_changer/maneuver` | `std_msgs/String` | out, latched: `GENTLE`, `BRAKE`, `SWERVE`, `STOP`, or empty |
| `/state_estimator/odom` (`odom_topic`) | `nav_msgs/Odometry` | in |
| `/lane_changer/state` | `unicorn_mppi_msgs/LaneState` | out, 50 Hz |
| `/lane_changer/reference` | `unicorn_mppi_msgs/ReferenceLine` | out, latched, only when the line changes |
| `path_topic` (off by default) | `ur_msgs/BehaviorStrategy` | out, 50 Hz while odometry is fresh: the next `path_length` (15 m) of the reference |
| `/lane_changer/lanes`, `/lane_changer/active` | markers | out, latched |

`state_machine.py` has no ROS dependency; `request`, `update`, `set_obstacles` and `avoid` are its whole interface.

## How the lanes are made

Only the global raceline is optimized. The lanes share out the track:

1. At every point of the drivable area (grid and `track_mask.png`) the distances to the left and to the right wall are known. Lane 3 of 5 is where they are equal. Where the track is wider than 2.2 m the way from it to each wall is divided into three equal parts; the two dividing lines are lanes 2 and 1 on the left, 4 and 5 on the right. With `--count N` the way is divided into (N + 1) / 2 parts. Below 1.5 m the outer lanes keep only `--body-gap` to the walls, because every centimetre is needed to pass an obstacle there; between the two widths it changes smoothly.
2. These lines are smoothed over `--smoothing` (0.7 m). Values above 0.9 made kinks on `map_1127_1959`.
3. At the end of a thin island smoothing could move a lane through the wall; there it is done in small steps with step 4 after each.
4. Smoothing cuts corners, so a lane is pushed back where it lost more than 15 % of its distance to a wall, or where the outline of the car is closer to a wall than `--body-gap` (0.05 m). `make_lanes` prints what is left (`car to wall`).
5. The steering limit is not considered. `make_lanes` prints on how many metres a lane bends more than 1.2 1/m, which is 0.38 rad of steering; there the car runs wide.
6. The speed is that of `tools/raceline/speed_profile.py` with the settings in the map's `speed_profile.yaml`.

All lines are stored as offsets `d` along the normals of the raceline, so changing between them is a blend of two offsets.

Files in `maps/<map>/raceline/lanes/`: `lane_<n>.csv` (columns of `raceline.csv` plus `d_m`), `corridor.csv`, `drivable.npz` (the drivable cells, for the wall check of the avoidance), `lanes.yaml`, `lanes.png`. The node refuses lanes made for another version of `raceline.csv`; it does not notice a changed `track_mask.png`.

The spacing follows the track width. Lanes follow the corners of the track, so they are slower than the raceline.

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
| `STOP` | stands still 0.35 m in front of the obstacle (planned) and goes on when a line is free |

Every plan is checked with the car's outline against the obstacles and walls (`avoidance.py`). Once the obstacle is passed the car returns to the raceline, or to the lane that was requested last. A request for a blocked line is refused.

Smallest gap in m from the front bumper to a 0.30 m wide obstacle, on a straight, lanes 0.4 m apart, a_y 5.0 and braking 4.0 m/s^2, without the time for detection:

| | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s |
|---|---|---|---|---|---|
| `GENTLE` | 0.9 | 1.1 | 1.6 | 2.4 | 3.0 |
| `BRAKE` | 0.7 | 0.8 | 1.2 | 2.0 | 2.6 |
| `SWERVE` | - | 0.7 | - | 1.7 | 2.3 |

`obstacle_node` gives centres only: every obstacle is a circle of `obstacle_radius` (0.15 m). It reports the visible surface, so `obstacle_surface_offset` (0.12 m) is added away from the car. An obstacle counts after `obstacle_confirm` (2) messages. With `obstacle_circles_topic` set (`ObstacleCircles`) the diameters of the messages are used instead.
It needs `maps/<map>/locest/curves.npz`. On a map without it use the simulator's ground truth: `obstacle_topic:=/sim/gt_obstacles/poses`. In the simulator, place obstacles with RViz *Publish Point* and start the bringup with `detect:=true`.

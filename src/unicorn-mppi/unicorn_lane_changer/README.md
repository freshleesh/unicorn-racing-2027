# unicorn_lane_changer

Parallel lanes around the global raceline, made offline, and the state machine that moves the car between them while driving.
There is no obstacle logic yet: a request topic stands in for it, and a keyboard node publishes on that topic.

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
| `RECOVERY` | blend back to the raceline | same condition: `GB_TRACK` |

A request is accepted in every state, also during a blend: the new one starts from the present reference.
A request for the present target, for an unknown line, or without fresh odometry is ignored with a warning.
`current_lane` is the lane the car is closest to and is computed in every state, `GB_TRACK` included.

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/lane_changer/request` | `std_msgs/Int8` | in: 0 raceline, 1..N lane. The obstacle decision node will publish here instead of the keyboard. |
| `/state_estimator/odom` (`odom_topic`) | `nav_msgs/Odometry` | in |
| `/lane_changer/state` | `unicorn_mppi_msgs/LaneState` | out, 50 Hz |
| `/lane_changer/reference` | `unicorn_mppi_msgs/ReferenceLine` | out, latched, only when the line changes |
| `/lane_changer/lanes`, `/lane_changer/active` | markers | out, latched |

`state_machine.py` has no ROS dependency; `request(line)` and `update(s, d)` are its whole interface.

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

### Smallest gap to an obstacle

Gap in m from the front bumper to the near edge of a 0.30 m wide obstacle in the middle of the present line, on a straight, with 0.10 m left between car and obstacle, a_y 4.0 and braking 4.5 m/s^2. Computed from the planned line, without reaction time: add speed x delay of detection and decision.

| `transition.length` | 1 m/s | 2 m/s | 3 m/s | 4 m/s | 5 m/s | 6 m/s |
|---|---|---|---|---|---|---|
| 1.5 m | 0.9 | 1.0 | 1.6 | 2.5 | 3.8 | 5.5 |
| 2.0 m | 1.3 | 1.4 | 1.5 | 2.6 | 4.0 | 5.4 |
| 2.5 m | 1.7 | 1.8 | 1.9 | 2.6 | 3.9 | 5.3 |
| 3.0 m | 2.1 | 2.2 | 2.4 | 2.5 | 3.9 | 5.2 |
| 4.0 m | 3.0 | 3.1 | 3.2 | 3.3 | 3.4 | 4.6 |
| full stop | 0.1 | 0.4 | 1.0 | 1.8 | 2.8 | 4.0 |

It assumes a lane at least 0.38 m beside the obstacle's centre. Where the lanes are closer together, no gap is enough.
The distance to an obstacle is not an input of the planner.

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
`lane_ff.launch.py` runs the lane changer and `ff_lane_controller`: the team `ff_controller` node (`unicorn_control`, not modified, same `ff_controller.yaml`, node name and `/ff/*` topics) that follows `/lane_changer/reference`. `/ff/raceline` keeps showing the raceline.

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

1. Along every normal of the raceline, the car centre may move left and right as long as it keeps `clearance` to the drivable area (grid and `track_mask.png`). That gives the corridor `[lower, upper]`; it always contains the raceline.
2. The corridor is divided evenly: lane 1 on the left edge, lane N on the right edge.
3. Every lane is an iterative QP over its offsets `d`: minimum `sum(kappa^2 + weight (d - even spacing)^2) ds` inside the corridor, with `|kappa| <= kappa_max` and no crossing of the previous lane. The curvature is linearized again after each solution.
4. The speed is that of `tools/raceline/speed_profile.py` with the settings in the map's `speed_profile.yaml`.

Files in `maps/<map>/raceline/lanes/`: `lane_<n>.csv` (columns of `raceline.csv` plus `d_m`), `corridor.csv`, `lanes.yaml`, `lanes.png`. The node refuses lanes made for another version of `raceline.csv`.

The spacing follows the track width. Where the track is narrow, or a bend needs the whole width to stay below `kappa_max`, lanes come together and changing lane there moves the car little or not at all.

## Transitions

`d = target + (old - target)(1 - q(u)) + car offset (1 - q(u'))` with a quintic `q`, on the same normals as the lanes, so a blend of two lines in the corridor stays in the corridor. The car's distance to the old line fades out over `offset_length` (3 m) at most and is not clipped: clipping it at the corridor edge puts a kink into the line.
The length is the shortest between `transition.min_length` and `transition.max_length` that keeps the curvature limit (`curvature_margin` above it) and loses at most `speed_loss` of the speed; if none does, the best trade using `length_cost`.
The distance to an obstacle is not an input, so a blend can be longer than the room ahead.

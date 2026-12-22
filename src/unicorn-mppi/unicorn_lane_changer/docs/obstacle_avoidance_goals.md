# Static obstacle avoidance: goals

Written before the implementation; the results were added afterwards and the goals were not changed. Simulator only.

## Scope

In: static obstacles from the team `obstacle_node` (`/obstacles/poses`, centres only) or the simulator's ground truth, the team `ff_controller` as the driver, simulator only.
Out: moving obstacles, following and overtaking, changes to team code, the real car.

## Behaviour

When the present reference is blocked, the first stage that is possible is used:

| Stage | Name | What it does |
|---|---|---|
| 1 | `GENTLE` | the longest lane change that clears the obstacle, without extra braking |
| 2 | `BRAKE` | brake on the present line first, then a short lane change |
| 3 | `SWERVE` | no braking, steering at the tyre limit for the speed, then back the other way onto the lane |
| 4 | `STOP` | stand still in front of the obstacle |

- B1. Every planned path is checked with the car's outline against all known obstacles, and against the walls.
- B2. A lane is only chosen when it is free beyond the obstacle as well. Among free lanes the smallest sideways movement wins.
- B3. `SWERVE` only when 1 and 2 fail and stopping is not possible in the room left, or stopping needs more room than swerving; at the last moment also without the usual margins.
- B4. After `STOP` the car goes on by itself when a lane or the present line becomes free.
- B5. The car goes back to the raceline by itself once its rear has passed the obstacle and the way back is free.
- B6. The keyboard still works. A line that was chosen by hand is held, but an obstacle on it is avoided. A request for a blocked line is refused.
- B7. The reference keeps going through the controller; nothing but the controller publishes `/drive`.
- B8. `avoid:=false` gives the behaviour from before.

## Numbers

| | Goal | Why this value | Result |
|---|---|---|---|
| N1 | No contact with an obstacle or a wall in any acceptance run | | met |
| N2 | At least 0.05 m between car outline and obstacle in stages 1 and 2, more than 0 in 3 | plan leaves 0.10 m, tracking error p95 is 0.08 m | met: 0.07 m in stages 1 and 2, 0.03 m in 3 |
| N3 | Smallest gap on a straight that stage 3 clears (plan): 0.9 m at 1 m/s, 1.1 at 2, 1.6 at 3, 2.3 at 4 | theory with constant steering: 0.55, 0.75, 1.3, 1.9 | met: 0.9, 0.7 to 0.8, 1.2 to 1.4, 1.7 to 1.9 |
| N4 | `STOP`: at rest 0.2 to 0.6 m in front of the obstacle | | met: 0.25 m |
| N5 | No reaction on an empty track in 60 s with the detector on | 16 % of its messages hold a false obstacle, all beyond 4.5 m and outside the lanes | **not met**: one reaction in 120 s |
| N6 | Decision at most 0.10 s after the obstacle is confirmed, planning at most 0.05 s | 0.1 s is 0.3 m at 3 m/s | **partly**: decision 0.05 to 0.13 s after the obstacle appears, confirmation included; planning up to 0.05 s alone, up to 0.08 s with three simulators on the machine |
| N7 | No braking above 2 m/s^2 together with cornering above 2 m/s^2 in stages 2 and 3, slip angle below 15 deg | that combination made the car spin | **partly**: both together for 0.03 to 0.23 s, at most 3.2 and 2.6 m/s^2; slip angle at most 10 deg |
| N8 | Tracking error p95 at most 0.10 m in stages 1 and 2 | | **not met**: 0.08 to 0.12 m |

## Acceptance runs (Gazebo, speed scale 0.7 unless noted)

| | Scenario | Expected | Result |
|---|---|---|---|
| A1 | wide map, obstacle on the raceline, seen early | stage 1, then back on the raceline | met: `GENTLE`, 0.42 m, back on the raceline |
| A2 | wide map, obstacle appears about 2.5 m ahead at 3 m/s or more | stage 2 or 3, no contact | met: 4 of 4 runs at 4.2 m/s, `SWERVE` three times and `BRAKE` once, 0.07 to 0.20 m. An earlier version hit it in 3 of 4 |
| A3 | wide map, obstacle appears about 1.5 m ahead at 3 m/s or more | stage 3, no contact | met: 2 of 2 at 3.2 m/s, `SWERVE`, 0.03 and 0.07 m |
| A4 | narrow part, no lane is free | stage 4, N4 | met: at rest 0.25 m in front |
| A5 | A4, then the obstacle is removed | the car goes on | met |
| A6 | two obstacles one after the other on different sides | both avoided | met: `GENTLE`, then `BRAKE`, 0.53 and 0.10 m |
| A7 | empty track with the detector, 60 s | N5 | **not met**: one unneeded `GENTLE` change in 60 s, none in the run before it |
| A8 | `map_1127_1959` with the real detector, obstacle at s 17.5 | avoided or stopped, no contact | met: `GENTLE`, 0.36 m |
| A9 | keyboard: request for a blocked line; lane held by hand with an obstacle on it | refused; avoided | met: refused; avoided with 0.17 m, then back on the lane |

## Known limits before starting

- The detector gives no size: every obstacle is a circle of 0.15 m radius. It reports the visible surface, about 0.19 m nearer than the centre.
- It ignores everything closer than 0.30 m to a wall and sees a 0.30 m cylinder first about 4.1 m ahead of the bumper.
- `map_1123_1442` has no `curves.npz`, so the wide map runs use the ground truth topic.

## Differences from the behaviour above

- B2: a lane with at least 0.16 m of room is preferred to a nearer one with less, because tracking errors reach 0.14 m. `SWERVE` takes the widest pass, however far aside the lane is.
- When neither stopping nor a swerve with 0.10 m is possible, a swerve with 0.04 m is used rather than a collision.
- A `SWERVE` is not changed to `STOP` in its last metre.
- Obstacles farther than 5 m are ignored with the detector (8 m with the ground truth), because it reports false ones out there.

## Repeated with lanes parallel to the centerline

The results above are from the first lanes (low curvature, evenly spaced). With the present ones, same goals:

| | Result |
|---|---|
| A1, A5, A9 | met: 0.33 m; goes on; refused, then avoided with 0.34 m |
| A2 | met: 4 of 4, 0.06 to 0.13 m |
| A3 | **not met**: 1 of 3 (0.12 m); once 0.03 m and once 0.01 m of contact. 1.5 m at 3.2 m/s is the limit |
| A4 | met: at rest 0.25 m in front |
| A6 | met: 0.53 and 0.14 m |
| A7 | not repeated |
| A8 | met: 0.30 m |

A1, A4, A6, A8 and A9 ran with `clearance` 0.27, before it was raised to 0.29.

Obstacles on the raceline, one every 0.5 m, that end in `STOP` (computed at 0.7 of the raceline speed):

| Known this far ahead | Map | First lanes | Present lanes |
|---|---|---|---|
| 3.8 m | `map_1127_1959` | 26 of 52 | 23 of 52 |
| 3.8 m | `map_1123_1442` | 0 of 59 | 2 of 59 |
| 2.0 m | `map_1127_1959` | 35 of 52 | 36 of 52 |
| 2.0 m | `map_1123_1442` | 7 of 59 | 13 of 59 |

## Repeated with lanes that share out the track between its walls

No steering limit in the lanes, outer lanes at the wall where the track is narrow, plans checked against the true wall distance (`wall_margin` 0.03).

Obstacles that end in `STOP`, computed as above:

| Known this far ahead | `map_1127_1959` | `map_1123_1442` |
|---|---|---|
| 3.8 m | 14 of 52 | 0 of 59 |
| 2.0 m | 24 of 52 | 7 of 59 |

The simulator does not reach N1 and N2 any more:

| | Result |
|---|---|
| Outer lanes of `map_1127_1959`, one lap each | lane 1 touches the wall mask by 0.02 m, lane 5 clears it by 0.01 m |
| `map_1127_1959`, obstacles at s 2.5, 8.5, 11, 14, 21.5, 24 | all avoided, 0.03 to 0.23 m; body up to 0.03 m into the wall mask |
| A2 | **not met**: 1 of 2 (0.12 m); once 0.11 m of contact |
| A3 | **not met**: 0 of 3, contact of 0.05 to 0.09 m |
| A1, A4 to A9 | not repeated |

## Repeated with `steering_use` and two confirmations

`obstacle_confirm` 2 instead of 4. Scale 0.7, ground truth positions except A7.

| | `steering_use` 0.95 | `steering_use` 1.2 (default) |
|---|---|---|
| A2, 4.2 m/s | 3 of 3, 0.03 to 0.05 m | met: 3 of 3, 0.05 to 0.11 m |
| A3, 3.2 m/s | **not met**: 2 of 3, once 0.05 m of contact | met: 3 of 3, 0.02 to 0.05 m |
| `map_1127_1959`, obstacles at s 2.5, 11, 14, 24 | all avoided, 0.05 to 0.19 m | all avoided, 0.07 to 0.19 m |
| Body over the wall mask in these runs | 0.025 m | 0.025 m (N1 **not met**) |
| A7, real detector, two runs of 60 s | not run | **not met**: one short `STOP` in 120 s, no hard braking |
| `STOP` on `map_1127_1959`, known 2.0 m ahead (computed) | 24 of 52 | about 18 of 52 |

`racestack.launch.py` as the planner of ur-racestack, with the stack's own controllers, the obstacle adapter and a kinematic car (no tyres, not Gazebo) on `map_1215_1631`; obstacles known 6 m ahead. Not run on the real car.

| Controller, top speed | One obstacle on the raceline | Track blocked |
|---|---|---|
| ff (Rust), 4.7 and 2.9 m/s | avoided, 0.23 and 0.27 m | stops 0.40 m in front |
| ff (Python), 4.7 m/s | avoided, 0.12 m | not run |
| L1 capped at 3.0 and 2.0 m/s | avoided, 0.26 and 0.17 m | stops 0.54 m in front |
| ff (Rust), full raceline speed, 9.4 m/s | avoided, 0.03 m | **hit**: cannot stop within 6 m |
| L1, full raceline speed, 9.3 and 6.8 m/s | **hit** | **hit** |

## Full speed: `grip_share`, horizon and obstacle points

At `speed_scale` 1.0 the car drove up to obstacles and stopped, at 0.5 it avoided them. The speed check rejected nearly every lane change: the raceline uses up to all of a_y, and a plan was allowed 0.8 of it, also in the bend the car was already in. Now `grip_share` is 0.95, the horizon on ur-racestack 8 m, and the obstacles are the points of the obstacle map instead of circles.

Computed on `map_1222_2036` with an ideal car (no tyres, no controller), the obstacle points of a recording and one obstacle of 0.30 m at 15 places of the raceline; known as soon as it is inside the horizon.

| | Before | Now |
|---|---|---|
| First decision at scale 0.5 and 0.75 | 28 `GENTLE`, 2 `BRAKE` | 30 `GENTLE` |
| First decision at scale 1.0 | 14 `STOP`, 1 `BRAKE` | 9 `STOP`, 6 `BRAKE` |
| Obstacle hit at scale 1.0 | 1 of 15 | 0 of 15 |
| Smallest gap at scale 1.0 (without the hit) | 0.05 m | 0.12 m |

The remaining `STOP`s last 0.1 to 1.6 s: the car brakes to about 2 m/s and then finds a lane. Accepting the speed of the present line up to the turn would leave fewer of them; `grip_share` above 1.0 would plan turns beyond the raceline's limit.

The same on the car computer with its ff controller (Rust) and a kinematic car, isolated from the car, scale 1.0, 22 s (two to three passes) at each place. Smallest gap to the obstacle:

| Obstacle at s | `grip_share` 0.8 | 0.95 (default) | 0.95, margins 0.06 to 0.08 m wider |
|---|---|---|---|
| 3.8 | 0.15 m | 0.11 m | 0.22 m |
| 9.5 | 0.18 m | 0.16 m | 0.25 m |
| 13.3 | 0.04 m | 0.03 m | 0.04 m |
| 26.6 | 0.28 m | 0.17 m | 0.26 m |

At s 13.3 the car cuts the bend by 0.12 to 0.14 m, nearly the whole planned gap. The body was up to 0.025 m over the wall mask. No run stood still in front of the obstacle, also not with the old code, so the full stops seen on the real car are not reproduced.

## Lanes of minimum curvature again

The lanes that shared out the way between the walls were made for the narrow simulator maps. On `map_1222_2036` (median width 1.78 m) lanes 1, 2 and 5 bent more than the steering allows. Computed as above, 14 obstacles:

| | Wall shares (until now) | Minimum curvature (now) |
|---|---|---|
| Highest curvature per lane | 1.0 to 1.6 1/m | 0.5 to 0.9 1/m |
| Lap time per lane | 9.4 to 11.6 s | 8.4 to 9.3 s |
| Car outline to wall, smallest | 0.04 m | 0.13 m |
| First decision at scale 1.0 | 8 `STOP`, 6 `BRAKE` | 8 `STOP`, 6 `BRAKE` |
| Smallest gap to the obstacle at scale 1.0 | 0.12 m | 0.15 m |

All results above were measured with earlier lanes.

## Slow down instead of stopping, turn at the last moment

In a race the car should hardly ever stand. Without a normal way around it now brakes only to 2.5 m/s (`SLOW`) and keeps looking; when waiting would leave less room it turns within 1.1 of a_y, also if contact is expected. `STOP` is left for a track that is blocked everywhere and for less than 2 m/s.

Simulated on the car computer with its ff controller, isolated from the car, scale 1.0, lanes of minimum curvature, one obstacle of 0.30 m at s 3.8, 9.5, 17.6 and 24.2, one to four runs per case. The tyres level off at 4.5 m/s^2; their front to rear balance is assumed, two variants. The simulation has no collision physics.

| | Before | Now |
|---|---|---|
| Known 8 m ahead | 4 of 4 places avoided | 4 of 4 places avoided |
| Known 2.5 m ahead, s 3.8, 9.5, 24.2 | avoided | avoided, except one of the runs at s 9.5 |
| Known 2.5 m ahead, s 17.6 (bend exit), speed at contact | 2.2 to 2.4 m/s, then stands | 3.3 m/s, wall touched as well, drives on |

At the bend exit the rear already slides 14 to 18 degrees in the simulation, so a turn finds no grip that is left. Turning only with 0.08 m of expected room and braking otherwise hit at 2.5 m/s there. The turn without that condition was chosen knowing this. With one tyre variant the car also crossed the wall mask by 0.025 m on the raceline, before and after the change.

## No stop: a way beside the lanes

In a recording from the car (0.8 of the raceline speed, `map_1223_0015`) it stopped twice in front of a box, both times in a bend where all lanes lie within 0.3 to 0.5 m and the box blocked all of them, although 0.7 and 1.2 m beside it were free. It also dodged boxes five times that had been taken away since the last lap. So:

- `FREE` replaces `STOP`: a way through the free space, not bound to the lanes; the shortest contact when the car does not fit.
- The car goes back to the raceline as soon as the obstacle is gone, and points that the obstacle map only remembers from the last lap wait until they are in sight.

The recording replayed through the planner, frozen at single moments:

| | Before | Now |
|---|---|---|
| First stop, 65.1 to 66.5 s | `STOP` | `FREE`, 0.15 to 0.22 m of room |
| Second stop, 113.4 and 113.6 s | `STOP` | `FREE`, 0.04 and 0.06 m of room; contact when it starts at 113.8 s |
| Five boxes that were gone | dodged | ignored at all five moments; in two of them a box came in sight there 1 to 2.5 s later |

A closed-loop simulation with the calculation of the team's ff controller (`ff_core.py`, steering limit 0.45 rad, tyres level at 4.5 m/s^2, planning time included), one box of 0.30 m at 17 stations and three offsets, 51 runs per row. Runs that touch the box:

| Speed scale | Box in sight | Before | Now | Before, slow computer | Now, slow computer |
|---|---|---|---|---|---|
| 0.8 | 8 m ahead | 3 | 1 | 7 | 2 |
| 0.8 | 3.5 m ahead | 6 | 1 | 11 | 3 |
| 1.0 | 8 m ahead | 5 | 1 | 7 | 3 |
| 1.0 | 3.5 m ahead | 17 | 7 | 28 | 14 |

Planning time counts 1.5 times that of the laptop (i5-8265U), 3 times for the slow computer. The outline touched the edge of a wall in 3 of the 204 runs (none before), by 0.03 m at most. At s 2.1 the car has 0.07 m on each side and touches in most runs. A plan takes up to about 0.1 s on the laptop, with single ones up to 0.17 s.

## Still open

- The simulated tyres held up to 8 m/s^2 in the swerves. The car's tyres level off near 4.5 m/s^2, so distances for `SWERVE` are not valid for the car until they are measured.
- `FREE`, the immediate return and the wait for a sighting have not been driven on the car, nor run with the car's own ff and obstacle map. What `is_visible` means exactly there is taken from the message, not measured.
- A box behind a bend is avoided later than before, because its memory no longer counts: 2 to 4 m ahead in the recording.
- The car drives on into a track that is blocked completely, and does not reverse.
- Only A8 used the real detector on a real simulated obstacle; the other runs gave the positions directly.

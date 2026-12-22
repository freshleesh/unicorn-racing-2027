# unicorn_speed_fit

Learns the car's acceleration limits (`a_y`, `a_acc`, `a_dec`) while it drives and calculates new speed profiles for the raceline and all lanes from them.
A helper beside the controller: it publishes speeds only, never a drive command, and does not touch `speed_scale` (speed = `speed_scale` x fitted profile).

```bash
ros2 launch unicorn_speed_fit speed_fit.launch.py map:=map_1127_1959
```

On ur-racestack it is the module `speed_fit` in the layer Tools (Start / Stop), with the action "Speed fit: back to map speeds".

## How it learns (`estimator.py`)

One bend, one braking or one acceleration gives at most one value, the highest acceleration held in it (0.2 s in bends, 0.1 s otherwise):

- **At the limit:** the wheels slip (15 % slower or 20 % faster than the car), or steering or speed command ask for at least the estimate and for 1.25 times what the car does.
  The estimate moves 30 % of the way to the median of the last three values, up and down alike.
- **95 % of the estimate reached without that:** the estimate goes up by 3 %.
- **Anything else changes nothing.** The needed acceleration goes with the square of `speed_scale`: at 0.5 the car uses a quarter of its limits and nothing can be learned.
  A clean run at 0.5 therefore says little about 1.0; go up in steps of 0.05 from 0.8.

Profiles are calculated with 1.03 times the learned limits, by the code and settings of `tools/raceline/speed_profile.py` (`speed_profile.yaml` of the map).
Until a limit is learned, the value of the map is used.

## Who applies it

| Consumer | What |
|---|---|
| Python `ff_controller` (ur-racestack, branch `speed-fit`) | speeds of the raceline |
| `lane_changer` | speeds of the raceline and the lanes, and the limits used for lane changes and avoidance; waits for the end of a manoeuvre |

New speeds start at the car's position and differ from the old ones by at most 1 m/s^2 of extra acceleration.
**Stopping the node, or a crash, keeps the last speeds.** Started again it goes on from them. Only a reset (car standing) or a restart of the consumer brings the map's speeds back.
The A* planner's paths are not changed.
The Rust `ff` on the car does not read the profiles: it follows them only through the local path of the lane changer.

## Topics

| Topic | Type | |
|---|---|---|
| `/car_state/odom`, `/vesc/odom`, `/imu/data`, `/vesc/ackermann_cmd`, `/tf_static` | | in |
| `/vesc/arbiter/state` | `std_msgs/Int16MultiArray` | in; learns only in mode 2 (AUTO). `arbiter_topic:=''` = always |
| `/speed_fit/profiles` | `std_msgs/String` (JSON), latched | out: estimate, limits, speeds of line 0 (raceline) to N |
| `/speed_fit/state` | `std_msgs/String` (JSON), 2 Hz | out: `learning`, `below the limits, nothing to learn` or `waiting`, estimates, counts, 95 % lateral error (for watching only) |
| `/speed_fit/reset` | `std_msgs/Empty` | in |

## Limits

- It cannot save a slide that has begun; it changes the next bend.
- The first fast run starts with the map's values. If they are far too high, the car can leave the track before anything is learned.
- One value for the whole track.
- Not run on the car yet.

`python3 test/closed_loop.py [--off] [--scale 0.9]` drives the team's ff controller on a car with known limits.

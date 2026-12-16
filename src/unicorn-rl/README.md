# unicorn-rl

The residual RL controller from [nhg0209/rl-racing](https://github.com/nhg0209/rl-racing) on this stack.
Pure Pursuit on the raceline is the base. A SAC policy, trained in Isaac Lab on many surfaces, adds a steering curvature
residual and chooses the longitudinal acceleration. Output `/drive` (AckermannDriveStamped: speed, steering angle,
acceleration), the same as `ff_controller` and MPPI, so `cmd_gate` and the VESC chain stay unchanged.

| Package / folder | Role |
|---|---|
| `unicorn_rl` | `rl_node` (ROS 2 Python), `rl.launch.py`, `racestack.launch.py`, `config/`; `global_waypoints` and `astar.launch.py` for the A* below. |
| `policy/` | Exported policies, `<name>.pt` (not in git): `e0_0.33` and `e0_0.6`. See `policy/README.md`. |
| `astar/` | `build_astar.sh`: builds the team's A* local planner and obstacle map (freshleesh/ur-racestack, nuc14) for [obstacle avoidance](#obstacle-avoidance-the-teams-a-as-the-target-path). |

The node keeps no copy of the observation layout, the normalisation or the action convention. It imports
`rl_racing.common.deploy` from an rl-racing checkout on the car, the same code the training environment is tested
against (`tests/test_deploy.py` there). A policy file carries the constants it was trained with (obs spec hash, `b_kappa`,
`a_max`, steering limit, wheelbase) and the node refuses one that does not match the checkout.

## Setup (laptop / PC with Gazebo)

The workspace is wherever it is cloned (`unicorn.sh` sets `UNICORN_WS` to its own folder); it needs the conda env
`unicorn` (RoboStack Jazzy, with Gazebo for `src/sim-gazebo`).

```bash
git clone -b rl-stack https://github.com/freshleesh/unicorn-racing-2027 ~/work/unicorn-racing-2027
source ~/work/unicorn-racing-2027/unicorn.sh
pip install torch --index-url https://download.pytorch.org/whl/cpu
cbuild unicorn_gz_bringup unicorn_rl
```

The rl-racing checkout (private repository) must contain `rl_racing/common/deploy.py`; give it with
`rl_racing_root:=<path>` or `$RL_RACING` (default `~/rl-racing`). The node never imports Isaac Lab or skrl:
`rl_racing.common` needs numpy, torch and PyYAML; numpy and PyYAML come with the `unicorn` env, and the CPU-only
torch wheel is enough (about 2 ms per step) and leaves numpy alone.

On the car (nuc14) the stack runs in ur-racestack's container (`cars/nuc14/ur_pit.sh`, `build_ours.sh`), which
builds only `src/unicorn-mppi` of the `~/unicorn_2027` checkout, mounts no rl-racing checkout and has no torch:
the RL block there needs changes in ur-racestack (not done).

## Policy file

Export on the GPU server, where the checkpoints are (rl-racing `scripts/tools/export_policy.py`):

```bash
cd /opt/IsaacLab     # in the Isaac container; the rl-racing checkout is /workspace
./isaaclab.sh -p /workspace/scripts/tools/export_policy.py --sweep-dir build/sweep/main --rank-only   # ranking table only
./isaaclab.sh -p /workspace/scripts/tools/export_policy.py --sweep-dir build/sweep/main --pick e0_0.6_s101 --out build/export/e0_0.6.pt
./isaaclab.sh -p /workspace/scripts/tools/export_policy.py --sweep-dir build/sweep/main --pick e0_0.33_s102 --out build/export/e0_0.33.pt
```

Relative paths are relative to the rl-racing checkout, not the current folder. A sweep name that does not exist
prints the sweeps in `build/sweep/` and how many of their configurations have validation results.
On the server host the files are in `~/rl-racing/build/export/`.

`--sweep-dir` alone picks the best configuration of a sweep that has a fixed-policy validation (`run_sweep.py --validate`).
Ranking: configurations that reached the end of the ADR curriculum first, then the finish rate on the validation
conditions (higher first), then the mean lap time over the maps every candidate finished, then the mean lateral error.
`--pick <config>` overrides it and `--run <run dir>` exports one run. The export uses the EMA weights and the expected
action (the fixed-policy convention of the rl-racing evaluation), checks itself against the skrl model on random
observations, and writes `<name>.json` next to the `.pt` (source run, checkpoint hash, git, car.yaml hash, ranking).

Copy the `.pt` and `.json` files to `src/unicorn-rl/policy/` of the workspace (`<server>` is the ssh name of the GPU
server; the container's `/workspace` is `~/rl-racing` there):

```bash
scp '<server>:rl-racing/build/export/e0_0.*' ~/work/unicorn-racing-2027/src/unicorn-rl/policy/
```

The file name is the policy name: `policy:=e0_0.6` loads `src/unicorn-rl/policy/e0_0.6.pt`; `policy:=<path>.pt` loads any file.

## Run

Old stack (`low_level` + `cmd_gate` + a localization on `/locest/odometry`). In the manager this is the `rl` profile:

```bash
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 speed_max:=1.0
```

ur-racestack (`/car_state/odom`, `/imu/data`, output `/vesc/high_level/ackermann_cmd`, gate `/drive_gate/state`):

```bash
ros2 launch unicorn_rl racestack.launch.py map:=map_1127_1959 speed_max:=1.0
```

Gazebo (`src/sim-gazebo`), each terminal after `source unicorn.sh && source src/sim-gazebo/sim_env.sh`:

```bash
ros2 launch unicorn_gz_bringup bringup.launch.py map:=map_1127_1959 rviz:=true
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 rl_racing_root:=$HOME/work/rl-racing use_sim_time:=true state_source:=truth
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 rl_racing_root:=$HOME/work/rl-racing use_sim_time:=true state_source:=estimate vehicle:=SIM
ros2 topic echo /rl/diagnostics
```

`truth` drives on the simulator's true state, `estimate` on the state estimator over the emulated localization.

| Argument | Default | Meaning |
|---|---|---|
| `map` | | Folder in `$UNICORN_WS/maps` (or `maps_root`) with `raceline/global_waypoints.json`. |
| `policy` | `e0_0.33` | `e0_0.33` (more accurate) or `e0_0.6` (faster), a file in `src/unicorn-rl/policy/`, or a `.pt` path. |
| `rl_racing_root` | `$RL_RACING`, `~/rl-racing` | rl-racing checkout. |
| `speed_max` | 1.0 | [m/s] Cap on the speed command. Start low; the policy was trained for the full speed range. |
| `state_source` | `estimate` | `estimate`: start the state estimator (`/state_estimator/odom`), `truth`: `/sim/odom_truth`, `topic`: `state_topic:=`. |
| `vehicle`, `surface`, `apply_delay` | `CAR`, `default`, 0.02 | State estimator arguments, as for MPPI. |
| `record` | | Folder for run logs: one row per tick (state, policy command, sent command) in `<policy>_<time>_NNNN.npz`, every 30 s. Data for fine-tuning (below). |
| `explore_sigma` | 0.0 | Time-correlated noise on the policy output `u` (OU, tau 0.2 s), to spread the recorded states. 0 = off. |
| `adapter` | `true` | `false`: run a fine-tuned policy file without its adapter (the base policy it was tuned from), for A/B runs. |
| `trim` | `off` | Steering-link and speed-loop correction (below): `off` (nominal commands; the estimators still run), `fixed` (values of `trim_file`), `online` (start from `trim_file` or nominal, blend in the running estimates). |
| `trim_file` | | Trim file: rl-racing `scripts/sim2real/estimate_trims.py` output, or what `trim_save` wrote. |
| `trim_parts` | `steer,speed` | Loops the trim corrects. |
| `trim_save` | | Write the estimates as a trim file here every 30 s and on shutdown (also with `trim:=off`). |
| `dref_topic` | | Follow a local planner's path (`ur_msgs/BehaviorStrategy`, e.g. `/behavior_strategy` of the A*) instead of the raceline; see [Obstacle avoidance](#obstacle-avoidance-the-teams-a-as-the-target-path). Empty: the raceline. |
| `dref_timeout` | 0.3 | [s] No plan for that long: the target is the raceline again. |
| `overrides`, `params` | | Extra parameter files for the node (and the estimator). |

Node parameters are in `config/rl.yaml` (old stack) and `config/racestack.yaml` (topics for ur-racestack).

Topics of the node:

| Topic | Type | |
|---|---|---|
| `state_topic` | `Odometry` (in) | `base_link` (rear axle) pose in the raceline frame, body twist. |
| `imu_topic` | `Imu` (in) | Rotated into `base_link` with `/tf_static`: `ax`, `ay`, yaw rate. |
| `/vesc/odom` | `Odometry` (in) | `twist.linear.x` is the wheel speed. |
| `gate_topic` | `String` (in) | Rising edge of the engaged state restarts the policy history. `gate_topic:=''` turns it off. |
| `/rl/reset` | `Empty` (in) | Restart the policy history. |
| `dref_topic` | `ur_msgs/BehaviorStrategy` (in) | Only with `dref_topic:=`: `local_wpnts` become the target path, `state` `ASTAR_BLOCKED` caps the speed. |
| `command_topic` | `AckermannDriveStamped` (out) | 50 Hz. |
| `/rl/diagnostics` | `String` (out) | JSON: residuals, `kappa_pp`, `s`, `d`, `e_psi`, stop reason, step time; `trim_*`: the plant values the trim uses, its estimates (`trim_est_*`), sample counts and blend weights; `d_ref`, `dref_active`, `speed_cap` and, with `dref_topic`, `dref_status` (`waiting`, `following`, `timeout`, `empty`, `rejected`), `dref_state`, `dref_age`, `dref_points`, `dref_received`. |

## Fine-tuning to this simulator or car

Isaac and Gazebo (and Gazebo and the car) move the car differently. rl-racing closes part of that gap in the
simulator it trains in: it fits a residual dynamics model (body accelerations, Gazebo/car minus Isaac) from run logs
of this node, injects it into Isaac, and fine-tunes a small adapter on top of the frozen policy. The procedure,
with the commands on the GPU server, is in rl-racing `docs/sim2real.md`. The parts on this side:

1. Record with the current policy, with and without exploration noise. In Gazebo use `state_source:=truth`, and a
   `speed_max` above the policy's speeds (a clipped speed command would be learned as dynamics):

   ```bash
   ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 rl_racing_root:=$HOME/work/rl-racing use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/gz/clean
   ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 rl_racing_root:=$HOME/work/rl-racing use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/gz/explore explore_sigma:=0.1
   ```

2. The fine-tuned export (`e0_0.33_gz.pt`, export version 2) holds the base policy and the adapter. It needs an
   rl-racing checkout with the matching `rl_racing/common/deploy.py` (pull rl-racing). Compare it with and without
   the adapter, same conditions, no noise:

   ```bash
   ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33_gz rl_racing_root:=$HOME/work/rl-racing use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/eval/adapter
   ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33_gz adapter:=false rl_racing_root:=$HOME/work/rl-racing use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/eval/base
   python ~/work/rl-racing/scripts/sim2real/compare_runs.py ~/rl_logs/eval --per-run
   ```

A row is written for every tick the node had all inputs: `valid` ticks with the policy command, stops (`off_track`)
with the measurement and the zero command that was sent. `/rl/diagnostics` shows `recorded_rows`.

## Trim: steering link and speed loop

The policy was trained on Isaac's car: steering angle = command, and a symmetric first-order speed loop (`tau` 0.18 s).
Gazebo's speed loop brakes four times faster than it accelerates (`config/SIM/actuators.yaml`: `tau_accel` 0.21,
`tau_decel` 0.0525), so the nominal speed command (`v_wheel + 0.18 a`) brakes 2-3x harder than the policy asked and
accelerates about 15 % softer; a real car adds a steering offset and gain, different left and right (nuc14 turns
0.83 of a right command, `steering.right_gain` in `unicorn_mppi/config/racestack.yaml`).
The trim (rl-racing `rl_racing/common/trim.py`) estimates these online by recursive least squares, from what was sent
and what the car did, and inverts them so the car responds as in training; the policy and its history are untouched.
Procedure and limits: rl-racing `docs/trim.md`. The A/B in Gazebo (same `map`, `speed_max`, `state_source` for every run,
at least three laps each):

```bash
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/trim/off trim_save:=$HOME/trims/gz_from_off.json
python ~/rl-racing/scripts/sim2real/estimate_trims.py ~/rl_logs/trim/off --out ~/trims/gazebo.json
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/trim/fixed trim:=fixed trim_file:=$HOME/trims/gazebo.json
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 use_sim_time:=true state_source:=truth speed_max:=12 record:=$HOME/rl_logs/trim/online trim:=online trim_file:=$HOME/trims/gazebo.json trim_save:=$HOME/trims/gz_online.json
python ~/rl-racing/scripts/sim2real/compare_runs.py ~/rl_logs/trim --baseline gazebo/e0_0.33:base --per-run
```

`compare_runs.py` gives the lap times (best, mean) and the lateral error to the raceline (rms, max) per group
(`...:base`, `...:base+trim:fixed`, `...:base+trim:online`) and the change against `--baseline` in percent.
Start `online` from the estimated file: started from nominal, its speed-loop estimate drifted in Gazebo (the
nominal speed-command delay is 1 step, Gazebo's is 2), and the node warns when `trim:=online` has no `trim_file`.

Result on the work PC (2026-12-15, `e0_0.33`, `map_1127_1959`, 150 s per run, first lap excluded): mean lap 9.24 s
untrimmed, 7.11 s `fixed`, 7.18 s `online` from the file (-22 to -23 %); lateral error rms 0.084 m untrimmed,
0.13 m trimmed, at a 30 % higher mean speed (2.8 to 3.7 m/s). The lap time comes from the speed loop; Gazebo's
steering link has nothing to correct. Table and reading in rl-racing `docs/trim.md`.

## Obstacle avoidance: the team's A* as the target path

In training the target path is not always the raceline: d_ref events (bumps of 0.3 to 1.5 m over 2 to 6 m, merges)
shift it sideways, and the policy follows raceline + d_ref(s): Pure Pursuit aims at it, `e_d = d - d_ref` and the
d_ref preview (31 points, 18 m) are in the observation. `dref_topic` gives it a local planner's path instead of 0. The
planner is the team's A* (freshleesh/ur-racestack nuc14, `team/crates/unicorn-astar`): a grid on the raceline's Frenet
frame 12 m ahead, around the lidar points of the team's obstacle map, smoothed by a QP; output `/behavior_strategy`
(`local_wpnts` from the car on, state `ASTAR` or `ASTAR_BLOCKED`), the topic racestack's controllers follow.

Build once. Rust with r2r; only `ur_msgs` is built as a ROS package, so the stack's own `vesc_msgs` are not duplicated:

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y   # if cargo is missing
source ~/work/unicorn-racing-2027/unicorn.sh
src/unicorn-rl/astar/build_astar.sh            # clones nuc14 into ~/ur-racestack ($UR_RACESTACK, or give a path)
cbuild unicorn_rl
```

Every terminal that runs the planner or `rl_node` with `dref_topic` needs, after `unicorn.sh`:

```bash
source ~/ur-racestack/ros/.msgs_unicorn/install/local_setup.bash
```

Gazebo (each terminal also after `source src/sim-gazebo/sim_env.sh`):

```bash
ros2 launch unicorn_gz_bringup bringup.launch.py map:=map_1127_1959 preset:=none detect:=false \
    obstacles:=$UNICORN_WS/src/sim-gazebo/unicorn_gz_bringup/config/obstacles_example.yaml
ros2 launch unicorn_rl astar.launch.py map:=map_1127_1959
ros2 launch unicorn_rl rl.launch.py map:=map_1127_1959 policy:=e0_0.33 rl_racing_root:=$HOME/work/rl-racing \
    use_sim_time:=true state_source:=truth dref_topic:=/behavior_strategy record:=~/rl_logs/astar
ros2 topic echo /astar/state                  # the planner: offset, blocked_at, ms per plan
```

`astar.launch.py` starts `global_waypoints` (this map's raceline as racestack's `/global_waypoints`), `obstacle_map`
(`/scan`, `/map`, TF `map -> gl5_laser`) and `astar_planner` with `odom_topic:=/sim/odom_truth` (arguments
`odom_topic`, `input:=scan` for the planner's own scan memory instead of the obstacle map, `astar_args` for its
parameters). The two planners are Rust binaries on wall time; they use the scan stamps only for TF, and `rl_node` times
plans by their arrival on its own clock, so sim time is no problem. `preset:=none` puts the true pose on TF: with the
emulator's error the walls move in the scan and can show up as obstacles (Detection in `src/sim-gazebo/README.md`);
`detect:=false` drops the old `obstacle_node`, which nothing here reads.

In `rl_node`:

- Each plan's map points are projected onto this raceline (rl-racing `deploy.path_on_track`); the planner's own `s` is
  only a search hint, because it measures the raceline with its own spline. The next control step uses it as d_ref:
  the plan's `d` along it, held at the last point beyond its end and at the first point up to 1 m behind it.
- No plan for `dref_timeout`, an empty plan or one that cannot be used (NaN, going backwards): the raceline again, with
  a warning in the log and `dref_status` in the diagnostics.
- `ASTAR_BLOCKED` (nothing gets through): the speed command is capped by the plan's speed at the car, which brakes to
  a stop `stop_margin` (0.3 m) before the block. Otherwise the plan's speed is not used; `speed_max` still caps.
- `max_lateral_error` is measured from the planned path (`d - d_ref`), so an avoidance far from the raceline is no stop.
- The run log (rl-racing run log v4) has `d_ref`, `dref_active`, `speed_cap`; `compare_runs.py` groups these runs as
  `+dref` and adds `e_d_rms`, the error to the path the car was told to follow.

To know before a run:

- The A* plans from the car on, starting at the car's `d`. The target at the car is where the car already is
  (`e_d` near 0 there) and the avoidance is ahead of it, in the Pure Pursuit target and the preview. In training d_ref
  was fixed to the track, so `e_d` also measured how far the car was off it; ff_controller follows the A* the same way.
- The A* keeps the car's body about 13 cm from an obstacle when there is room (soft cost; the hard core is the half
  width + `obstacle_margin`). The policies leave the raceline by 0.2 to 0.3 m to the outside after corners, so an
  obstacle at a corner exit can take that clearance. `e0_0.33` stays closer to its target than `e0_0.6`; start with
  `speed_max:=1.0` and obstacles on straights.
- `map_1127_1959` is about 0.5 m wide except s 16 to 19 m (1.2 to 1.5 m on the left). Elsewhere a 0.3 m obstacle near
  the raceline leaves no gap: `ASTAR_BLOCKED`, and the car stops in front of it.
- Until 2026-12-16 the simulated lidar saw the car's own front wheels (about 400 of 1500 beams at 6 to 20 cm): the
  obstacle map kept them as an obstacle at the car's nose and the plan jumped 10 to 60 cm between scans (21 % of
  frames over 10 cm with the car standing still). The car model now hides its own visuals from its lidar
  (`visibility_flags` / `visibility_mask` in `unicorn_f110.sdf.xacro`). On a closed-loop bench with the team's
  obstacle map and A* (pure pursuit on the plan, the map's walls ray-cast), the wheels in the scan took the plan's
  scan-to-scan change (p90, first 4 m) from 5 to 35 cm and the steering reversals from 4.5 to 15 per second; the
  emulator's TF noise alone and looser or stiffer cost settings changed little (looser: less clearance, the side
  choice near an obstacle wavered more). `/astar/state` `blocked_cells` changing a lot with the car standing still is
  the sign of such input noise. The bench is `astar/bench/run_bench.sh` (it builds against `$UR_RACESTACK`'s crates
  in `~/.cache`, conditions as environment variables, see `osc_lab.rs`), e.g.
  `astar/bench/run_bench.sh map_1127_1959 -- base "OBST=14.3,0,0.15" soft "OBST=14.3,0,0.15 P=w_soft=1.5"`.
- Not done: on the car (the racestack container has no torch and no rl-racing checkout), moving obstacles (the A* has
  no prediction).

## How the policy is mapped onto this car

- **Control period 20 ms**, the policy step in training. One timer tick = one policy step; the history of past
  observations and actions (26 samples, up to 100 steps = 2 s back) is kept in the node.
- **Acceleration to speed.** The policy outputs a longitudinal acceleration (in training, a VESC current command).
  This stack has a speed loop on the VESC, so the node sends `speed = v_wheel + tau * a` with `tau = 0.18 s`, the
  first-order speed-loop time constant measured on the car (`car.yaml` `real.drivetrain.vesc_speed_tau_s`): the
  speed loop then gives about `a`. No reverse; capped at `speed_max`. `acceleration` in the message carries `a` for logging.
- **Target path.** In training the target path is shifted sideways by d_ref events; here d_ref is 0, the raceline of
  the map, unless `dref_topic` gives a local planner's path ([above](#obstacle-avoidance-the-teams-a-as-the-target-path)).
- **State.** Pose, `vx`, `vy` from the state estimator (or the localization topic), `ax`, `ay` and the yaw rate from the
  IMU, the wheel speed from `/vesc/odom`, the slip from both, exactly as in the training observation.
- **Stops.** Speed 0 / steering 0 when an input is missing or older than `max_age` (0.1 s), a value is not finite, or the
  car is more than `max_lateral_error` (1 m) from the raceline (from the planned path with `dref_topic`). The next
  valid step starts a new episode (history refilled).
- **Gate.** The history restarts when the gate starts passing the command (`cmd_gate` `auto`, racestack `Autonomous`), so
  the actions the car did not execute are not in it. MPPI dropped its reset on the racestack gate (d96f37b) because its
  warm start made the command dip; if the RL command dips at engage too, set `gate_topic:=''` in `racestack.yaml`.

## Known gaps

- The node drives in Gazebo (`state_source:=truth`, on a laptop). It has not run on the car yet. Next: Gazebo with
  `state_source:=estimate`, then the car on stands, then `speed_max:=1.0` on the track. Recording, exploration noise and
  adapter files are tested without ROS only.
- The vehicle constants of the training (`config/car.yaml` in rl-racing) were measured on the 2026-08 car. Since then
  the VESC (`speed_to_erpm_gain` 4675), the IMU mount (backwards, upside down; the TF rotation handles the axes) and the
  servo (re-seated 2026-11-30) changed. A wrong steering offset or speed gain is a reality gap the policy was not trained
  on; `trim:=online` (or a trim file from a recorded run) is meant to take it out, not tested on the car yet.
- ur-racestack runs its nodes in a container: the rl-racing checkout and torch must be visible there (mount and image
  in ur-racestack, not done here).

## Tests

No ROS needed (numpy, torch, PyYAML, the rl-racing checkout):

```bash
RL_RACING=~/rl-racing python -m pytest src/unicorn-rl/unicorn_rl/test
```

They check the IMU mount rotation, the gate edge, the input checks and stops, the history restart, drive a lap
of `map_1127_1959` with a kinematic car through the node logic, run the online trim against a car with a
steering offset (run-log metadata, saved trim file, diagnostics), and drive around an A*-like plan: the car follows it,
a blocked plan stops it in front of the block, and without plans the target is the raceline again.

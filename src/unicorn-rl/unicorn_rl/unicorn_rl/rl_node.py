"""rl_node: the trained residual-RL policy (rl-racing) as a controller of this stack.

Every CONTROL_PERIOD_S (0.02 s, the training control rate) it builds the 455-dim observation from the state
estimate, the IMU and the wheel speed with `rl_racing.common.deploy`, runs the exported policy, composes
Pure Pursuit + residual into a steering angle and an acceleration, and turns the acceleration into a speed
command the VESC speed loop follows (v = v_wheel + tau * a). Output: AckermannDriveStamped on
`command_topic` (`/drive` -> cmd_gate, or the racestack drive gate's input).

Inputs that are missing or older than `max_age`, a car farther than `max_lateral_error` from the raceline,
or any non-finite value give speed 0 / steering 0 and a reason on /rl/diagnostics.

For fine-tuning the policy to this car (rl-racing `docs/sim2real.md`):
  record:=<dir>        one row per tick into <dir>/<policy>_<time>_NNNN.npz (rl_racing.common.runlog)
  explore_sigma:=0.05  time-correlated noise added to the policy output u while recording (0 = off)
  adapter:=false       run a fine-tuned export without its adapter (the base policy), for A/B runs

Trim (rl-racing `rl_racing.common.trim`): make this car's steering link and speed loop look like the one the
policy was trained on, the policy untouched. The estimators always run; `trim` says what is sent:
  trim:=off            the nominal commands (default; the estimates are still made and logged)
  trim:=fixed          corrected with the values in trim_file (scripts/sim2real/estimate_trims.py output)
  trim:=online         start from trim_file (or nominal) and blend in the running estimates
  trim_parts:=steer,speed   which loops to correct
  trim_save:=<path>    write the estimates as a trim file every 30 s and on shutdown (next run's trim_file)

Local planner (obstacle avoidance; ur-racestack's A*, src/unicorn-rl/astar): the plan becomes the policy's d_ref,
the target path it was trained to follow (Pure Pursuit target, e_d = d - d_ref, the d_ref preview):
  dref_topic:=/behavior_strategy   ur_msgs/BehaviorStrategy; local_wpnts are projected onto the raceline
  dref_timeout:=0.3    [s] no plan for that long: the target is the raceline again
  while the plan's state is ASTAR_BLOCKED the speed command is capped by the plan's speed at the car
  (dref_blocked_states). Needs ur_msgs in the environment (astar/build_astar.sh builds it).
"""
from __future__ import annotations

import json
import math
import os
import signal
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu as ImuMsg
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from unicorn_rl import core


class RlNode(Node):
    def __init__(self):
        super().__init__('rl')
        def p(name, default):  # declare once; the run-log meta reads some parameters before the loop does
            return self.get_parameter(name) if self.has_parameter(name) else self.declare_parameter(name, default)
        root = core.add_rl_racing_to_path(p('rl_racing_root', '').value)
        import torch

        from rl_racing.common import deploy
        from rl_racing.common.track_data import RefPath

        torch.set_num_threads(int(p('torch_threads', 1).value))
        policy_name = p('policy', '').value
        policy_path = core.resolve_policy(policy_name)
        action = p('action', '').value or None
        policy = deploy.PolicyRuntime.load(policy_path, action=action, use_adapter=bool(p('adapter', True).value))
        map_name = p('map', '').value
        folder = core.raceline_dir(map_name, p('maps_root', '').value)
        ref = RefPath.from_waypoints_json(folder)
        sigma = float(p('explore_sigma', 0.0).value)
        sigma_accel = float(p('explore_sigma_accel', -1.0).value)
        explore = deploy.ExplorationNoise(sigma=(sigma, sigma if sigma_accel < 0 else sigma_accel),
                                          tau=float(p('explore_tau', 0.2).value),
                                          seed=int(p('explore_seed', 0).value))
        trim_file = os.path.expanduser(p('trim_file', '').value)
        trim = deploy.make_trim(p('trim', 'off').value, trim_file or None, parts=p('trim_parts', 'steer,speed').value,
                                warmup=int(p('trim_warmup', 500).value), ramp=int(p('trim_ramp', 500).value))
        driver = deploy.RlDriver(policy, ref, explore=explore, trim=trim)
        self.trim = trim
        trim_save = p('trim_save', '').value
        self.trim_saver = core.TrimSaver(trim, trim_save, float(p('trim_save_period', 30.0).value)) if trim_save else None
        speed_max = float(p('speed_max', 1.0).value)
        dref_topic = p('dref_topic', '').value
        plan = None
        if dref_topic:
            try:
                from ur_msgs.msg import BehaviorStrategy
            except ImportError as e:
                raise RuntimeError(
                    f'dref_topic:={dref_topic} needs ur_msgs: build it with src/unicorn-rl/astar/build_astar.sh and '
                    'source <ur-racestack>/ros/.msgs_unicorn/install/local_setup.bash in this terminal') from e
            blocked = [x.strip() for x in p('dref_blocked_states', 'ASTAR_BLOCKED').value.split(',') if x.strip()]
            plan = core.PlanFollower(driver, ref.lap_length, timeout=float(p('dref_timeout', 0.3).value),
                                     blocked_states=blocked)
        recorder = None
        record_dir = p('record', '').value
        if record_dir:
            from rl_racing.common import runlog
            sim_time = bool(self.get_parameter('use_sim_time').value)
            meta = {'source': 'gazebo' if sim_time else 'car', 'map': map_name, 'policy': policy_name,
                    'policy_path': policy_path, 'policy_info': policy.info,
                    'adapter': {'in_file': policy.has_adapter, 'active': policy.adapter_active},
                    'action': policy.action, 'speed_max': speed_max, 'tau': driver.tau,
                    'explore': {'sigma': explore.sigma.tolist(), 'tau': explore.tau, 'seed': explore.seed},
                    'trim': core.trim_meta(trim, trim_file),
                    'yaw_rate_source': p('yaw_rate_source', 'imu').value,
                    'state_topic': p('state_topic', '/state_estimator/odom').value,
                    'dref': ({'topic': dref_topic, 'timeout': plan.timeout, 'blocked_states': list(plan.blocked_states)}
                             if plan is not None else {}),
                    'constants': deploy.deploy_constants(), 'started': time.strftime('%Y-%m-%dT%H:%M:%S')}
            stem = os.path.splitext(os.path.basename(policy_name))[0] or 'policy'  # policy:= may be a .pt path
            prefix = f'{stem}_{time.strftime("%Y%m%d_%H%M%S")}'
            chunk = max(1, round(float(p('record_chunk_s', 30.0).value) / deploy.CONTROL_PERIOD_S))
            recorder = runlog.RunLogWriter(os.path.expanduser(record_dir), prefix, meta, chunk_rows=chunk)
        self.loop = core.ControlLoop(
            driver, deploy,
            max_age=float(p('max_age', 0.1).value),
            speed_max=speed_max,
            max_lateral_error=float(p('max_lateral_error', 1.0).value),
            yaw_rate_source=p('yaw_rate_source', 'imu').value,
            recorder=recorder, plan=plan)
        self.base_frame = p('base_frame', 'base_link').value
        self.imu_mount = None

        src = policy.info or {}
        try:
            picked = json.loads(src.get('selection') or 'null') or {}
        except ValueError:
            picked = {}
        self.policy_name = policy_name
        self.get_logger().info(
            f'rl-racing {root}; policy {policy_name} = {policy_path} (sweep config '
            f'{picked.get("picked", "?")}, e0 {src.get("reward_e0_m", "?")} m, action {policy.action}, '
            f'checkpoint {str(src.get("checkpoint_sha256", "?"))[:12]}); '
            f'raceline {folder} ({ref.lap_length:.1f} m); speed_max {self.loop.speed_max} m/s')
        if policy.has_adapter:
            self.get_logger().info(f'fine-tuned policy: adapter {"ON" if policy.adapter_active else "OFF (base only)"}')
        if explore.enabled:
            self.get_logger().warn(f'exploration noise on u: sigma {explore.sigma.tolist()}, tau {explore.tau} s')
        st, sp = trim.start.steer, trim.start.speed
        self.get_logger().info(
            f'trim {trim.mode} [{",".join(trim.parts)}] from {trim_file or "nominal"}: steer gain left '
            f'{st.gain_left:.3f} right {st.gain_right:.3f} '
            f'offset {math.degrees(st.offset):+.2f} deg; speed loop tau+ {sp.tau_accel:.3f} tau- {sp.tau_decel:.3f} s '
            f'bias {sp.bias:+.2f} m/s^2' + (f'; estimates -> {self.trim_saver.path}' if self.trim_saver else ''))
        if trim.mode == 'online' and not trim_file:
            self.get_logger().warn(
                'trim:=online without trim_file: the estimators assume the nominal servo and speed-command delays '
                '(3 and 1 steps). In Gazebo the speed delay is 2 steps and the speed loop estimate drifted; '
                'drive with trim:=off record:=..., run estimate_trims.py on it and pass that file as trim_file')
        if recorder is not None:
            self.get_logger().info(f'recording to {recorder.folder}/{recorder.prefix}_NNNN.npz')
        if plan is not None:
            self.get_logger().info(
                f'd_ref from {dref_topic} (local_wpnts; raceline again after {plan.timeout} s without a plan; '
                f'speed capped by the plan while {list(plan.blocked_states)}); max_lateral_error is from that path')
        self.dref_status = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(AckermannDriveStamped, p('command_topic', '/drive').value, 10)
        self.diag_pub = self.create_publisher(String, '/rl/diagnostics', 10)
        self.create_subscription(Odometry, p('state_topic', '/state_estimator/odom').value, self.on_state,
                                 qos_profile_sensor_data)
        self.create_subscription(ImuMsg, p('imu_topic', '/microstrain/imu/data').value, self.on_imu,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, p('wheel_topic', '/vesc/odom').value, self.on_wheel,
                                 qos_profile_sensor_data)
        self.create_subscription(Empty, '/rl/reset', lambda _m: self.loop.reset(), 10)
        if plan is not None:  # best effort: matches a reliable or a best-effort publisher; only the newest plan counts
            self.create_subscription(BehaviorStrategy, dref_topic, self.on_plan,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                                durability=DurabilityPolicy.VOLATILE))
        gate_topic = p('gate_topic', '/cmd_gate/mode').value
        self.gate = core.GateEdge(p('gate_engaged_prefix', 'auto').value)
        if gate_topic:
            latched = bool(p('gate_latched', True).value)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
            self.create_subscription(String, gate_topic, self.on_gate, qos)

        self.create_timer(deploy.CONTROL_PERIOD_S, self.tick)
        self.create_timer(1.0 / float(p('diagnostics_rate', 10.0).value), self.publish_diagnostics)
        if self.trim_saver is not None:
            self.create_timer(1.0, self.save_trim_periodically)
        self.last_cmd = None

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, m: Odometry):
        q = m.pose.pose.orientation
        t = m.twist.twist
        stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.loop.set_state(core.State(m.pose.pose.position.x, m.pose.pose.position.y,
                                       core.yaw_from_quat(q.x, q.y, q.z, q.w),
                                       t.linear.x, t.linear.y, t.angular.z,
                                       stamp=stamp if stamp > 0.0 else math.nan), self.now())

    def on_imu(self, m: ImuMsg):
        if self.imu_mount is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, m.header.frame_id, Time())
            except TransformException as e:
                self.get_logger().warn(f'IMU mount {self.base_frame} <- {m.header.frame_id}: {e}',
                                       throttle_duration_sec=2.0)
                return
            r = tf.transform.rotation
            self.imu_mount = core.quat_to_matrix(r.x, r.y, r.z, r.w)
        a = core.rotate(self.imu_mount, (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
        w = core.rotate(self.imu_mount, (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
        self.loop.set_imu(core.Imu(a[0], a[1], w[2]), self.now())

    def on_wheel(self, m: Odometry):
        self.loop.set_wheel(m.twist.twist.linear.x, self.now())

    def on_plan(self, m):
        w = m.local_wpnts  # receive time on our clock: the team's nodes stamp with wall time, also in simulation
        self.loop.plan.set_plan(core.LocalPlan(x=[p.x_m for p in w], y=[p.y_m for p in w], s=[p.s_m for p in w],
                                               vx=[p.vx_mps for p in w], state=m.state), self.now())

    def on_gate(self, m: String):
        if self.gate.update(m.data):
            self.get_logger().info(f'gate engaged ({m.data!r}): policy history restarts')
            self.loop.reset()

    def tick(self):
        try:
            cmd = self.loop.tick(self.now())
        except Exception as e:  # never leave the car on the last command
            self.get_logger().error(f'control step failed: {e!r}', throttle_duration_sec=1.0)
            cmd = core.Command(*core.STOP, valid=False, reason='error')
            self.loop.last = {'reason': 'error'}
            self.loop.reset()
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.base_frame
        out.drive.speed = float(cmd.speed)
        out.drive.steering_angle = float(cmd.steer)
        out.drive.acceleration = float(cmd.accel)
        self.pub.publish(out)
        self.last_cmd = cmd
        plan = self.loop.plan
        if plan is not None and plan.status != self.dref_status:
            self.dref_status = plan.status
            msg = {'following': 'd_ref: following the local planner', 'timeout': 'd_ref: no plan for '
                   f'{plan.timeout} s, back to the raceline', 'empty': 'd_ref: empty plan, back to the raceline',
                   'rejected': f'd_ref: plan refused ({plan.error}), back to the raceline'}.get(plan.status)
            if msg:
                (self.get_logger().info if plan.status == 'following' else self.get_logger().warn)(msg)

    def publish_diagnostics(self):
        d = dict(self.loop.last)
        d.update(policy=self.policy_name, valid=bool(self.last_cmd and self.last_cmd.valid), engaged=self.gate.engaged,
                 solve_ms_max=round(self.loop.solve_ms_max, 2))
        d['trim'] = {'mode': self.trim.mode, **self.trim.last}  # also while stopped: the last estimates
        if self.loop.recorder is not None:
            d['recorded_rows'] = self.loop.recorder.total_rows
        if self.loop.plan is not None:
            d['dref'] = self.loop.plan.diagnostics(self.now())
        self.diag_pub.publish(String(data=json.dumps(core.diagnostics(d))))

    def save_trim_periodically(self):
        try:
            self.trim_saver.maybe_save(self.now())
        except Exception as e:  # a full disk must not stop the controller
            self.get_logger().error(f'saving the trim estimates failed: {e!r}', throttle_duration_sec=30.0)


def main():
    rclpy.init()
    node = RlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # SIGTERM (the launch, `timeout`) shut the context down while spinning: rclpy raises RCLError, not the above
    finally:
        # A second Ctrl-C, or the same signal sent again by the launch and by `timeout` to the process group, must not
        # interrupt writing the last run-log chunk and the trim file.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.loop.close()  # first: the run log must not depend on the context still being up
        try:  # print, not the logger: the context may already be shut down
            if node.trim_saver is not None and node.trim_saver.save():
                print(f'rl: trim estimates saved to {node.trim_saver.path}', flush=True)
        except Exception as e:  # the run log is already written; a failed trim file must not hide that
            print(f'rl: saving the trim estimates failed: {e!r}', flush=True)
        try:
            node.pub.publish(AckermannDriveStamped())  # one last zero command; the gates time out anyway
        except Exception:  # context already shut down by the launch
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

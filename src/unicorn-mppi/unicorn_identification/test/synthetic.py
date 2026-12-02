"""Synthetic identification runs: the plant (vehicle_dynamics) with known parameters."""
import numpy as np
from unicorn_identification import data, maneuvers as mv
import unicorn_identification_vd as vd

PRIOR_FRONT = {'B': 3.145333, 'C': 1.5, 'D': 1.0489, 'E': 0.0}
PRIOR_REAR = {'B': 3.637467, 'C': 1.5, 'D': 1.0489, 'E': 0.0}
TRUE_FRONT = {'B': 6.945849, 'C': 1.55, 'D': 0.95, 'E': -1.0}
TRUE_REAR = {'B': 6.293994, 'C': 1.55, 'D': 1.05, 'E': -0.5}
TRUE_SERVO = {'delay': 0.035, 'tau': 0.030, 'rate': 2.5, 'gain': 0.95, 'offset': 0.02}
PRIOR_SERVO = {'delay': 0.02, 'tau': 0.02, 'rate': 3.2, 'gain': 1.0, 'offset': 0.0}
TRUE_SPEED = {'tau_accel': 0.30, 'tau_decel': 0.10, 'accel_limit': 5.0, 'decel_limit': 7.0}
PRIOR_SPEED = {'tau_accel': 0.20, 'tau_decel': 0.15, 'accel_limit': 9.51, 'decel_limit': 9.51}
NOISE = {'vx': 0.015, 'vy': 0.02, 'r': 0.003, 'rdot': 0.15, 'ax': 0.05, 'ay': 0.05,
         'wheel': 0.01}
S_MIN, S_MAX = -0.4189, 0.4189


def vehicle():
    v = vd.VehicleParams()
    v.m, v.Iz, v.lf, v.lr, v.h = 3.47, 0.04712, 0.15875, 0.17145, 0.074
    v.s_min, v.s_max, v.sv_max, v.v_switch = S_MIN, S_MAX, TRUE_SERVO['rate'], 7.319
    return v


def tyres(front=None, rear=None, mu=1.05, kx=20.0):
    t = vd.TireParams()
    for axle, values in ((t.front, front or TRUE_FRONT), (t.rear, rear or TRUE_REAR)):
        for key, value in values.items():
            setattr(axle, key, value)
    t.mu, t.kx, t.slip_v_ref, t.load_transfer_tau = mu, kx, 0.5, 0.02
    t.blend_v_low, t.blend_v_high, t.lateral_tau = 0.2, 0.5, 0.01
    return t


def prior_tyres():
    return tyres(PRIOR_FRONT, PRIOR_REAR, mu=1.0489)


def actuators():
    a = vd.ActuatorParams()
    a.steer_delay, a.steer_tau = TRUE_SERVO['delay'], TRUE_SERVO['tau']
    a.speed_tau_accel, a.speed_tau_decel = TRUE_SPEED['tau_accel'], TRUE_SPEED['tau_decel']
    a.accel_limit, a.decel_limit = TRUE_SPEED['accel_limit'], TRUE_SPEED['decel_limit']
    a.command_timeout = 10.0
    return a


def run(specs, noise=1.0, seed=0, speed0=None):
    segments = [mv.make_segment(s, 0.3302) for s in specs]
    dt, t, times, commands, marks = 0.02, 0.0, [], [], []
    for segment in segments:
        length = segment.duration_s()
        marks.append((segment.name, segment.kind, t, t + length))
        for k in range(int(round(length / dt))):
            state = {'vx': 0.0, 'r': 0.0, 'x': 0.0, 'y': 0.0, 'yaw': 0.0}
            commands.append(segment.command(k * dt, state))
            times.append(t + k * dt)
        t += length
    times = np.array(times)
    steer = np.array([c.steer for c in commands])
    speed = np.array([c.speed for c in commands])
    mapped = TRUE_SERVO['gain'] * steer + TRUE_SERVO['offset']
    out = vd.simulate(vehicle(), tyres(), actuators(), times, mapped, speed, t, 100.0,
                      float(speed[0]) if speed0 is None else speed0)
    rng = np.random.default_rng(seed)
    signals = {k: np.asarray(v) for k, v in out.items()}
    for key, sigma in NOISE.items():
        clean = signals[key]
        signals[key] = clean + noise * sigma * rng.standard_normal(len(clean))
        signals['true_' + key] = clean
    for key in ('vx', 'vy', 'r', 'ay', 'ax', 'rdot'):
        signals['std_' + key] = np.full(len(signals['t']), NOISE[key] * max(noise, 0.2))
    return data.Run(signals=signals, cmd_t=times, cmd_steer=steer, cmd_speed=speed,
                    segments=[data.Segment(*m) for m in marks], coast=np.zeros((0, 2)),
                    name=f'synthetic{seed}')


def steer_steps(speed, name):
    return {'name': name, 'type': 'steer_steps', 'speed': speed, 'step_duration': 1.0,
            'amplitudes': [0.1, -0.1, 0.2, -0.2, 0.3, -0.3, 0.41, -0.41, 0.05, -0.05,
                           0.25, 0.0]}


def speed_steps(levels=(1.5, 3.0, 1.0, 4.5, 2.0, 5.5, 0.5, 3.0, 0.5)):
    return {'name': 'speed_steps', 'type': 'speed_steps', 'step_duration': 1.5,
            'levels': list(levels)}

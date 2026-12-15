import collections
import math

import numpy as np

Output = collections.namedtuple('Output', 'stamp publish_at x y yaw')
Faults = collections.namedtuple('Faults', 'dropouts jumps', defaults=((), ()))
# jump: (run time, dx, dy[, dyaw [rad], duration [s]; 0 = stays])

PRESETS = {
    'none': (0.0, 0.0, 0.0, 2.0),
    'moderate': (0.02, 0.02, 0.3, 2.0),
    'bad': (0.07, 0.07, 1.0, 2.0)}


def preset(name):
    if name not in PRESETS:
        raise ValueError(f'unknown localisation preset "{name}": {", ".join(PRESETS)}')
    lat, long, yaw_deg, tau = PRESETS[name]
    return {'bias_lat': lat, 'bias_long': long, 'bias_yaw': math.radians(yaw_deg),
            'bias_tau': tau}


def parse_events(text, fields, max_fields=None):
    max_fields = max_fields or fields
    out = []
    for item in filter(None, (part.strip() for part in str(text).split(','))):
        values = tuple(float(v) for v in item.split(':'))
        if not fields <= len(values) <= max_fields:
            raise ValueError(f'event "{item}" needs {fields} numbers')
        out.append(values)
    return out


class Model:
    def __init__(self, rate=10.0, delay_base=0.012, delay_exp=0.004, delay_max=0.06,
                 noise_xy=0.02, noise_yaw=math.radians(0.2), faults=Faults(), seed=1,
                 moving_speed=1.0, bias_lat=0.0, bias_long=0.0, bias_yaw=0.0, bias_tau=2.0):
        self.period = 1.0 / rate if rate > 0 else 0.0
        self.delay = (delay_base, delay_exp, delay_max)
        self.noise_xy, self.noise_yaw = noise_xy, noise_yaw
        self.faults = faults
        self.moving_speed = moving_speed
        self.rng = np.random.default_rng(seed)
        self.bias_sigma = np.array([bias_long, bias_lat, bias_yaw], dtype=float)
        self.bias_tau = bias_tau
        self.bias_rng = np.random.default_rng([seed, 0xB1A5])
        self.bias = self.bias_sigma * self.bias_rng.standard_normal(3)
        self.bias_t = None
        self.next = None
        self.moving_since = None
        self.last_publish = -1e18

    def sample(self, t, x, y, yaw, speed):
        if self.moving_since is None and abs(speed) >= self.moving_speed:
            self.moving_since = t
        if self.period:
            if self.next is None:
                self.next = t
            if t < self.next - 1e-9:
                return None
            self.next = max(self.next + self.period, t + 0.5 * self.period)
        run = None if self.moving_since is None else t - self.moving_since
        if run is not None:
            if any(a <= run < a + length for a, length in self.faults.dropouts):
                return None
            for at, dx, dy, *rest in self.faults.jumps:
                dyaw, length = (rest + [0.0, 0.0])[:2]
                if run >= at and (length <= 0.0 or run < at + length):
                    x, y, yaw = x + dx, y + dy, yaw + dyaw
        long, lat, turn = self.advance_bias(t)
        x += math.cos(yaw) * long - math.sin(yaw) * lat
        y += math.sin(yaw) * long + math.cos(yaw) * lat
        yaw += turn
        base, exp, cap = self.delay
        delay = min(base + (self.rng.exponential(exp) if exp > 0 else 0.0), cap)
        publish_at = max(t + delay, self.last_publish)
        self.last_publish = publish_at
        n = self.rng.standard_normal(3)
        return Output(t, publish_at, x + self.noise_xy * n[0], y + self.noise_xy * n[1],
                      yaw + self.noise_yaw * n[2])

    def advance_bias(self, t):
        """(longitudinal, lateral [m], yaw [rad]) at time t; exact AR(1) steps, so dropouts and uneven sampling keep the size and time constant."""
        if self.bias_t is not None:
            keep = math.exp(-max(t - self.bias_t, 0.0) / self.bias_tau) if self.bias_tau > 0 else 0.0
            self.bias = keep * self.bias + math.sqrt(1.0 - keep * keep) * (
                self.bias_sigma * self.bias_rng.standard_normal(3))
        self.bias_t = t
        return self.bias


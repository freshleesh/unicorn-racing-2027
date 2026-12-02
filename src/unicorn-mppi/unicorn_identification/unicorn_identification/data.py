"""One recording, as the fits see it: smoothed states, commands, maneuver marks."""
import collections
import csv
import dataclasses
import json

import numpy as np

Segment = collections.namedtuple('Segment', 'name kind t0 t1')

SMOOTHER_COLUMNS = {
    't': 't', 'vx': 'vx', 'vy': 'vy', 'r': 'r', 'rdot': 'rdot', 'ax': 'ax_cg', 'ay': 'ay_cg',
    'wheel': 'wheel', 'x': 'px', 'y': 'py', 'yaw': 'psi', 'std_vx': 'std_vx',
    'std_vy': 'std_vy', 'std_r': 'std_r', 'std_rdot': 'std_rdot', 'std_ax': 'std_ax',
    'std_ay': 'std_ay', 'segment_id': 'segment', 'dead_reckoning': 'dead_reckoning'}


@dataclasses.dataclass
class Run:
    signals: dict
    cmd_t: np.ndarray
    cmd_steer: np.ndarray
    cmd_speed: np.ndarray
    segments: list
    coast: np.ndarray
    name: str = ''
    meta: dict = dataclasses.field(default_factory=dict)
    gt: dict = None                   # sim only: ground truth, for reports and plots

    def window(self, t0, t1):
        """Boolean mask of the samples in [t0, t1]."""
        t = self.signals['t']
        return (t >= t0) & (t <= t1)


def segments_from_events(events):
    segments, coast, open_, released = [], [], {}, None
    for e in events:
        kind = e['event']
        if kind == 'start':
            open_[e['name']] = e
        elif kind == 'release':
            released = e['t']
        elif kind in ('end', 'abort') and e['name'] in open_:
            first = open_.pop(e['name'])
            segments.append(Segment(e['name'], first['type'], first['t'], e['t']))
            if released is not None:
                coast.append((released, e['t']))
                released = None
    return segments, np.array(coast).reshape(-1, 2)


def read_bag(path, topics):
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    out = {t: [] for t in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        out[topic].append((stamp * 1e-9, deserialize_message(raw, get_message(types[topic]))))
    return out


def stamp(message):
    return message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec


def load_smoothed(path):
    with open(path) as handle:
        rows = csv.reader(handle)
        header = next(rows)
        table = np.array([[float(v) if v != 'nan' else np.nan for v in row] for row in rows])
    columns = {name: table[:, i] for i, name in enumerate(header)}
    return {key: columns[column] for key, column in SMOOTHER_COLUMNS.items()}


def wheel_samples(messages, erpm):
    gain, offset = erpm
    rows = np.array([(stamp(m) or t, (m.state.speed - offset) / gain)
                     for t, m in messages])
    return rows[np.argsort(rows[:, 0], kind='stable')]


def load_run(bag, smoothed_csv, command_topic='/vesc/ackermann_cmd',
             wheel_topic='/vesc/sensors/core', erpm=None):
    signals = load_smoothed(smoothed_csv)
    messages = read_bag(bag, [command_topic, '/ident/segment', '/ident/meta', '/sim/gt_state',
                              wheel_topic])
    if erpm and messages[wheel_topic]:
        wheel = wheel_samples(messages[wheel_topic], erpm)
        signals['wheel'] = np.interp(signals['t'], wheel[:, 0], wheel[:, 1])
    if not messages[command_topic]:
        raise SystemExit(f'{bag}: no commands on {command_topic}')
    commands = np.array([(stamp(m) or t, m.drive.steering_angle, m.drive.speed)
                         for t, m in messages[command_topic]])
    commands = commands[np.argsort(commands[:, 0], kind='stable')]
    events = [json.loads(m.data) for _, m in messages['/ident/segment']]
    segments, coast = segments_from_events(events)
    meta = {}
    if messages['/ident/meta']:
        meta = json.loads(messages['/ident/meta'][-1][1].data)
    gt = None
    if messages['/sim/gt_state']:
        rows = np.array([(stamp(m), m.v_x, m.v_y, m.yaw_rate, m.steering_angle, m.x, m.y,
                          m.slip_angle_front, m.slip_angle_rear)
                         for _, m in messages['/sim/gt_state']])
        gt = dict(zip(('t', 'vx', 'vy', 'r', 'steer', 'x', 'y', 'alpha_front', 'alpha_rear'),
                      rows.T))
    if not segments:
        segments = [Segment('track', 'track', signals['t'][0], signals['t'][-1])]
    return Run(signals=signals, cmd_t=commands[:, 0], cmd_steer=commands[:, 1],
               cmd_speed=commands[:, 2], segments=segments, coast=coast, name=str(bag),
               meta=meta, gt=gt)

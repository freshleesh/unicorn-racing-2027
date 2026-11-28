"""Cut a bag to start <offset> s in, keeping /tf_static (re-stamped to the cut start).
    python3 cut_bag.py <in_bag> <out_bag> <offset_s>
"""
import sys

import rosbag2_py

src, dst, off = sys.argv[1], sys.argv[2], float(sys.argv[3])
KEEP = {'/scan', '/microstrain/imu/data_raw', '/vesc/odom', '/livox/lidar', '/tf_static'}
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
meta = r.get_metadata()
t_cut = meta.starting_time.nanoseconds + int(off * 1e9)
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
for t in r.get_all_topics_and_types():
    if t.name in KEEP:
        w.create_topic(rosbag2_py.TopicMetadata(id=0, name=t.name, type=t.type, serialization_format='cdr',
                                                offered_qos_profiles=t.offered_qos_profiles))
n = 0
while r.has_next():
    topic, data, ts = r.read_next()
    if topic == '/tf_static':
        w.write(topic, data, max(ts, t_cut))
    elif topic in KEEP and ts >= t_cut:
        w.write(topic, data, ts)
        n += 1
del w
print(f'{dst}: {n} msgs from +{off}s')

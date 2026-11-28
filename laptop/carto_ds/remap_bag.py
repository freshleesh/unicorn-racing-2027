"""Copy a bag with topics renamed for cartographer_offline_node (it ignores --ros-args remaps).
    python3 remap_bag.py <in_bag> <out_bag>
  /scan -> /scan, /microstrain/imu/data_raw -> /imu, /vesc/odom -> /odom,
  /livox/lidar -> /points2, /tf_static -> /tf_static
"""
import sys

import rosbag2_py

MAP = {'/scan': '/scan', '/microstrain/imu/data_raw': '/imu', '/vesc/odom': '/odom',
       '/livox/lidar': '/points2', '/tf_static': '/tf_static'}

src, dst = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
for t in r.get_all_topics_and_types():
    if t.name in MAP:
        md = rosbag2_py.TopicMetadata(id=0, name=MAP[t.name], type=t.type, serialization_format='cdr',
                                      offered_qos_profiles=t.offered_qos_profiles)
        w.create_topic(md)
n = 0
while r.has_next():
    topic, data, ts = r.read_next()
    if topic in MAP:
        w.write(MAP[topic], data, ts)
        n += 1
del w
print(f'wrote {n} messages to {dst}')

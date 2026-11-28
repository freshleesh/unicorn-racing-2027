#!/usr/bin/env python3
"""Copy /scan, /tf_static and the MicroStrain IMU (renamed /imu) to a new MCAP.
The conda cartographer_offline_node ignores topic remaps. Usage: make_carto_bag.py <in_dir> <out_dir>"""
import sys
import rosbag2_py as rb
src, dst = sys.argv[1:3]
r = rb.SequentialReader()
r.open(rb.StorageOptions(uri=src, storage_id='mcap'), rb.ConverterOptions('', ''))
ren = {'/scan': '/scan', '/tf_static': '/tf_static', '/microstrain/imu/data_raw': '/imu'}
w = rb.SequentialWriter()
w.open(rb.StorageOptions(uri=dst, storage_id='mcap'), rb.ConverterOptions('cdr', 'cdr'))
for t in r.get_all_topics_and_types():
    if t.name in ren:
        w.create_topic(rb.TopicMetadata(id=0, name=ren[t.name], type=t.type, serialization_format='cdr',
                                        offered_qos_profiles=t.offered_qos_profiles))
n = 0
while r.has_next():
    topic, data, ts = r.read_next()
    if topic in ren:
        w.write(ren[topic], data, ts); n += 1
del w
print('wrote', n)

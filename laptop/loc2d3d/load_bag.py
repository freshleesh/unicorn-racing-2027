"""Read the bag once into compact numpy data (cached as .npz) for the experiment.

  python3 load_bag.py <bag_dir> <out.npz>
"""
import sys

import numpy as np

from common import livox_points, read_bag, scan_points, stamp, tf_msg_to_T

bag, out = sys.argv[1], sys.argv[2]
rng = np.random.default_rng(0)
tf = {}
odom_t, odom_v, odom_w = [], [], []
imu_t, imu_w, imu_q = [], [], []
lid_t, lid_pts, lid_ts = [], [], []
scan_t, scan_pts, scan_beam_t = [], [], []
for topic, _, m in read_bag(bag, ['/tf_static', '/livox/lidar', '/microstrain/imu/data', '/vesc/odom', '/scan']):
    if topic == '/tf_static':
        for tr in m.transforms:
            tf[f'{tr.header.frame_id}->{tr.child_frame_id}'] = tf_msg_to_T(tr.transform)
    elif topic == '/vesc/odom':
        odom_t.append(stamp(m)); odom_v.append(m.twist.twist.linear.x); odom_w.append(m.twist.twist.angular.z)
    elif topic == '/microstrain/imu/data':
        imu_t.append(stamp(m))
        imu_w.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        imu_q.append([m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w])
    elif topic == '/livox/lidar':
        xyz, ts = livox_points(m)
        ok = np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) > 0.4)
        xyz, ts = xyz[ok], ts[ok]
        keep = rng.random(len(xyz)) < 0.35          # memory: keep ~35 % (ICP downsamples anyway)
        lid_t.append(stamp(m)); lid_pts.append(xyz[keep].astype(np.float32)); lid_ts.append(ts[keep])
    elif topic == '/scan':
        P, tb = scan_points(m)
        scan_t.append(stamp(m)); scan_pts.append(P.astype(np.float32)); scan_beam_t.append(tb)

print('tf_static:', list(tf))
print(f'lidar {len(lid_t)}, scan {len(scan_t)}, imu {len(imu_t)}, odom {len(odom_t)}')
np.savez(out, tf_keys=np.array(list(tf)), tf_vals=np.array(list(tf.values())),
         odom_t=odom_t, odom_v=odom_v, odom_w=odom_w, imu_t=imu_t, imu_w=imu_w, imu_q=imu_q,
         lid_t=lid_t, scan_t=scan_t,
         lid_pts=np.array(lid_pts, dtype=object), lid_ts=np.array(lid_ts, dtype=object),
         scan_pts=np.array(scan_pts, dtype=object), scan_beam_t=np.array(scan_beam_t, dtype=object))

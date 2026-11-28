#!/usr/bin/env python3
"""Publish /map_carto, /map_glim and /glim_cloud in one aligned 'map' frame for RViz."""
import json, os, sys
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
sys.path.insert(0, os.path.dirname(__file__))
N = sys.argv[1]; R = os.path.expanduser('~/unicorn_maps'); A = json.load(open(f'{R}/{N}/align.json'))
def pgm(p):
    d = open(p, 'rb').read(); i = 0; t = []
    while len(t) < 4:
        while d[i:i+1].isspace(): i += 1
        if d[i:i+1] == b'#':
            while d[i:i+1] != b'\n': i += 1
            continue
        s = i
        while not d[i:i+1].isspace(): i += 1
        t.append(d[s:i])
    return np.frombuffer(d, np.uint8, int(t[1])*int(t[2]), i+1).reshape(int(t[2]), int(t[1]))[::-1].copy()
def meta(y): return {l.split(':')[0]: l.split(':', 1)[1].strip() for l in open(y) if ':' in l}
def grid(arr, res, ox, oy, yaw=0.0):
    m = OccupancyGrid(); m.header.frame_id = 'map'; m.info.resolution = res
    m.info.height, m.info.width = arr.shape
    m.info.origin.position.x, m.info.origin.position.y = float(ox), float(oy)
    m.info.origin.orientation.z, m.info.origin.orientation.w = float(np.sin(yaw/2)), float(np.cos(yaw/2))
    m.data = arr.astype(np.int8).ravel().tolist(); return m
a = np.deg2rad(A['yaw_deg']); c, s = np.cos(a), np.sin(a); t = np.array([A['tx'], A['ty']]); Rm = np.array([[c, -s], [s, c]])
# Cartographer grid
y = meta(f'{R}/{N}/{N}.yaml'); im = pgm(f'{R}/{N}/{N}.pgm'); o = [float(v) for v in y['origin'].strip('[]').split(',')]
ca = np.full(im.shape, -1, np.int8); ca[im < 89] = 100; ca[im > 205] = 0
carto = grid(ca, float(y['resolution']), o[0], o[1])
# GLIM cloud + grid
d = open(f'{R}/glim/{N}/{N}.pcd', 'rb').read(); e = d.index(b'DATA binary\n')+12
pc = np.frombuffer(d, np.float32, offset=e).reshape(-1, 4).copy()
y = meta(f'{R}/glim/{N}/{N}.yaml'); res = float(y['resolution']); o = np.array([float(v) for v in y['origin'].strip('[]').split(',')][:2])
im = pgm(f'{R}/glim/{N}/{N}.pgm'); ga = np.where(im == 255, 0, -1).astype(np.int8)
gz = A['ground_z']; b = pc[(pc[:, 2] > gz+.08) & (pc[:, 2] < gz+.22), :2]
ij = np.floor((b-o)/res).astype(int); k = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < im.shape[1]) & (ij[:, 1] < im.shape[0])
ga[ij[k, 1], ij[k, 0]] = 100
glim = grid(ga, res, *(Rm@o+t), a)
xy = pc[:, :2]@Rm.T+t
out = np.c_[xy, pc[:, 2]-gz, pc[:, 3]].astype(np.float32)
cl = PointCloud2(); cl.header.frame_id = 'map'; cl.height = 1; cl.width = len(out); cl.point_step = 16; cl.row_step = 16*len(out); cl.is_dense = True
cl.fields = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
cl.data = out.tobytes()
rclpy.init(); n = Node('show_maps')
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
pa, pb, pd = n.create_publisher(OccupancyGrid, '/map_carto', q), n.create_publisher(OccupancyGrid, '/map_glim', q), n.create_publisher(PointCloud2, '/glim_cloud', q)
pa.publish(carto); pb.publish(glim); pd.publish(cl)
n.get_logger().info(f'published carto {carto.info.width}x{carto.info.height}, glim {glim.info.width}x{glim.info.height}, cloud {len(out)} pts')
rclpy.spin(n)

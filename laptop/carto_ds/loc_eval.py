"""Compare localization trajectories with the mapping reference trajectory (same map frame).
    python3 loc_eval.py out/mapref_poses.npy out/loc_*_poses.npy
Per run: lateral/position error vs reference at the same time, jumps (>0.3 m in 0.1 s), and a plot
out/<run>_traj.png over the map (mapref.pgm).
"""
import math
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw


def interp(ref, t):
    x = np.interp(t, ref[:, 0], ref[:, 1])
    y = np.interp(t, ref[:, 0], ref[:, 2])
    yaw = np.interp(t, ref[:, 0], np.unwrap(ref[:, 3]))
    return x, y, yaw


ref = np.load(sys.argv[1])
meta = yaml.safe_load(open('out/mapref.yaml'))
mp = Image.open('out/mapref.pgm').convert('RGB')
res, org, H = meta['resolution'], meta['origin'], mp.size[1]


def px(x, y):
    return ((x - org[0]) / res, H - (y - org[1]) / res)


for f in sys.argv[2:]:
    L = np.load(f)
    name = f.split('/')[-1].replace('_poses.npy', '')
    if len(L) == 0:
        print(f'{name}: no poses')
        continue
    k = (L[:, 0] >= ref[0, 0]) & (L[:, 0] <= ref[-1, 0])
    L = L[k]
    rx, ry, ryaw = interp(ref, L[:, 0])
    dx, dy = L[:, 1] - rx, L[:, 2] - ry
    e = np.hypot(dx, dy)
    lat = -np.sin(ryaw) * dx + np.cos(ryaw) * dy          # left(+)/right(-) of the reference heading
    step = np.hypot(np.diff(L[:, 1]), np.diff(L[:, 2]))
    dt = np.diff(L[:, 0])
    jumps = np.nonzero((step > 0.3) & (dt < 0.15))[0]
    t0 = ref[0, 0]
    print(f'{name}: {len(L)} poses, err median {np.median(e)*100:.1f} cm, p95 {np.percentile(e,95)*100:.1f} cm, '
          f'max {e.max()*100:.0f} cm at t={L[e.argmax(),0]-t0:.1f}s, |lateral|>0.5 m: {np.mean(np.abs(lat)>0.5)*100:.1f}%, '
          f'jumps {len(jumps)}' + (f' at t={[round(L[j,0]-t0,1) for j in jumps[:6]]}' if len(jumps) else ''))
    im = mp.copy().resize((mp.size[0] * 3, mp.size[1] * 3), Image.NEAREST)
    d = ImageDraw.Draw(im)
    d.line([tuple(3 * v for v in px(x, y)) for x, y in ref[:, 1:3]], fill=(230, 60, 60), width=3)
    d.line([tuple(3 * v for v in px(x, y)) for x, y in L[:, 1:3]], fill=(40, 90, 230), width=2)
    im.save(f'out/{name}_traj.png')

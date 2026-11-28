#!/usr/bin/env python3
"""2D-align the GLIM grid onto the Cartographer grid (ICP over a yaw sweep); write overlay PNG + JSON."""
import json, os, sys
import numpy as np
from scipy.spatial import cKDTree
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt

N = sys.argv[1]; R = os.path.expanduser('~/unicorn_maps')
def read_pgm(p):
    d = open(p, 'rb').read(); i = 0; t = []
    while len(t) < 4:
        while d[i:i+1].isspace(): i += 1
        if d[i:i+1] == b'#':
            while d[i:i+1] != b'\n': i += 1
            continue
        s = i
        while not d[i:i+1].isspace(): i += 1
        t.append(d[s:i])
    return np.frombuffer(d, np.uint8, int(t[1])*int(t[2]), i+1).reshape(int(t[2]), int(t[1]))
def load(stem):
    y = {l.split(':')[0]: l.split(':', 1)[1].strip() for l in open(stem+'.yaml') if ':' in l}
    res = float(y['resolution']); o = [float(v) for v in y['origin'].strip('[]').split(',')]
    im = read_pgm(stem+'.pgm')
    r, c = np.nonzero(im < 89)
    pts = np.c_[o[0]+(c+.5)*res, o[1]+(im.shape[0]-r-.5)*res]
    return im, res, o, pts
ci, cr, co, cp = load(f'{R}/{N}/{N}')
def read_pcd(p):
    d = open(p, 'rb').read(); e = d.index(b'DATA binary\n')+12
    return np.frombuffer(d, np.float32, offset=e).reshape(-1, 4)
gc = read_pcd(f'{R}/glim/{N}/{N}.pcd')
z = gc[:, 2]; h, b = np.histogram(z, bins=np.arange(np.percentile(z, .1), np.percentile(z, 99.9), .02))
gz = float(b[np.argmax(h)]+.01)
band = gc[(z > gz+.08) & (z < gz+.22), :2]   # around the GL-5 scan height (0.14 m)
gp = np.unique(np.floor(band/.05), axis=0)*.05+.025
print('ground z', gz, 'band pts', len(band))
print('occupied cells carto', len(cp), 'glim', len(gp))
tree = cKDTree(cp)
rng = np.random.default_rng(0)
def rot(a): return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
def icp(src, a, t, iters, gate):
    for _ in range(iters):
        p = src@rot(a).T+t
        d, j = tree.query(p)
        m = d < gate
        if m.sum() < 20: break
        q = cp[j[m]]; s = src[m]
        sc, qc = s.mean(0), q.mean(0)
        H = (s-sc).T@(q-qc)
        a = np.arctan2(H[0, 1]-H[1, 0], H[0, 0]+H[1, 1])
        t = qc-sc@rot(a).T
    return a, t
sub = gp[rng.choice(len(gp), min(2500, len(gp)), replace=False)]
best = None
for yaw in np.deg2rad(np.arange(0, 360, 3)):
    t0 = cp.mean(0)-sub.mean(0)@rot(yaw).T
    a, t = icp(sub, yaw, t0, 25, 1.0)
    a, t = icp(sub, a, t, 15, 0.3)
    d, _ = tree.query(sub@rot(a).T+t)
    score = float((d < 0.10).mean())
    if best is None or score > best[0]: best = (score, a, t)
a, t = icp(gp, best[1], best[2], 40, 0.2)
d, _ = tree.query(gp@rot(a).T+t)
d2, _ = cKDTree(gp@rot(a).T+t).query(cp)
res = dict(ground_z=gz, yaw_deg=float(np.rad2deg(a)), tx=float(t[0]), ty=float(t[1]),
           glim_to_carto_median_cm=float(np.median(d)*100), carto_to_glim_median_cm=float(np.median(d2)*100),
           glim_within_10cm=float((d < .1).mean()), carto_within_10cm=float((d2 < .1).mean()), best_sweep=best[0])
print(json.dumps(res, indent=1)); json.dump(res, open(f'{R}/{N}/align.json', 'w'), indent=1)
g = gp@rot(a).T+t
fig, ax = plt.subplots(1, 3, figsize=(18, 7), sharex=True, sharey=True)
for x, (p, c, tl) in zip(ax, [(cp, 'C3', 'Cartographer 2D'), (g, 'C0', 'GLIM wall band (aligned)')]):
    x.scatter(*p.T, s=.3, c=c); x.set_title(tl)
ax[2].scatter(*cp.T, s=.3, c='C3', label='Cartographer'); ax[2].scatter(*g.T, s=.3, c='C0', label='GLIM')
ax[2].set_title('Overlay'); ax[2].legend(markerscale=20)
for x in ax: x.set_aspect('equal'); x.grid(alpha=.3); x.set_xlabel('x (m)')
plt.tight_layout(); plt.savefig(f'{R}/{N}/overlay.png', dpi=110)

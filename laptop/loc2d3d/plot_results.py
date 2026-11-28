"""Plot the 2D->3D localization experiment.   python3 plot_results.py out/"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

out = sys.argv[1]
R = np.load(os.path.join(out, 'results.npz'))
ref_t, ref_T = R['ref_t'], R['ref_T']
t0 = ref_t[0]
C = {'REF': '#555555', 'A': '#d62728', 'B': '#1f77b4'}
LAB = {'A': 'A: 2D scan only (6DoF free)', 'B': 'B: 2D scan + IMU roll/pitch'}

fig = plt.figure(figsize=(14, 15))
gs = fig.add_gridspec(5, 2, height_ratios=[1.3, 1, 1, 1, 1])

ax = fig.add_subplot(gs[0, :])
ax.plot(ref_T[:, 0, 3], ref_T[:, 1, 3], color=C['REF'], lw=2, label='REF: Mid-360 3D')
for n in ('A', 'B'):
    T = R[f'{n}_T']
    ax.plot(T[:, 0, 3], T[:, 1, 3], color=C[n], lw=1, label=LAB[n])
ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.legend(loc='best'); ax.grid(alpha=.3)
ax.set_title('trajectory (map frame)')

names = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
for i, nm in enumerate(names):
    a = fig.add_subplot(gs[1 + i // 2, i % 2])
    scale, unit = (100, 'cm') if i < 3 else (180 / np.pi, 'deg')
    for n in ('A', 'B'):
        e = R[f'{n}_err'][:, i] * scale
        a.plot(R[f'{n}_t'] - t0, e, color=C[n], lw=.8, label=LAB[n])
    a.axhline(0, color='k', lw=.5)
    a.set_ylabel(f'{nm} error [{unit}]'); a.grid(alpha=.3)
    lim = np.nanpercentile(np.abs(R['B_err'][:, i] * scale), 99) * 3 + (2 if i < 3 else 0.5)
    a.set_ylim(-lim, lim)
    if i == 0:
        a.legend(loc='upper right', fontsize=8)

# speed + predicted std of z for A and B
a = fig.add_subplot(gs[4, 0])
v = np.linalg.norm(np.diff(ref_T[:, :3, 3], axis=0), axis=1) / np.diff(ref_t)
a.plot(ref_t[1:] - t0, v, color=C['REF']); a.set_ylabel('speed [m/s]'); a.set_xlabel('t [s]'); a.grid(alpha=.3)
a = fig.add_subplot(gs[4, 1])
sa, sb = R['A_std'], R['B_std']
for k, nm in ((5, 'z'), (0, 'roll'), (1, 'pitch')):
    unit = 100 if nm == 'z' else 180 / np.pi
    a.semilogy(R['A_t'] - t0, np.clip(sa[:, k] * unit, 1e-3, 1e5), lw=.8, label=f'A predicted std {nm} [{"cm" if nm == "z" else "deg"}]')
a.semilogy(R['B_t'] - t0, np.clip(sb[:, 3] * 100, 1e-3, 1e5), lw=1.2, color=C['B'], label='B predicted std z [cm]')
a.set_xlabel('t [s]'); a.grid(alpha=.3, which='both'); a.legend(fontsize=8)
a.set_title('information from the 2D scan (lower = observable)')
fig.tight_layout()
fig.savefig(os.path.join(out, 'report.png'), dpi=110)
print('saved', os.path.join(out, 'report.png'))

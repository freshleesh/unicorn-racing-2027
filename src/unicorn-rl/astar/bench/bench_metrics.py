"""Metrics of osc_lab runs (run_bench.sh): plan change between scans, plan wiggle, steering, clearance.

Near = car s in 11..16.5 (an obstacle at s 14.3); the plan offset counts only s outside 7.5..18 (no obstacle
within the 6 m looked at). Flicker: the largest |d| change of the plan between consecutive scans over its
first 4 m, at the same place on the track."""
import json
import sys

import numpy as np

LAP = 25.78
NEAR = (11.0, 16.5)


def metrics(path):
    R = [json.loads(line.replace(':inf,', ':1e9,')) for line in open(path)]
    R = R[40:]  # skip the first second
    near = np.array([NEAR[0] <= r['s'] <= NEAR[1] for r in R])
    out = {}
    fl = {True: [], False: []}
    for a, b in zip(R, R[1:]):
        pa, pb = np.array(a['plan']), np.array(b['plan'])
        if len(pa) < 4 or len(pb) < 4:
            continue
        sh = (b['s'] - a['s'] + LAP / 2) % LAP - LAP / 2
        ua = pa[:, 0] - sh  # a's plan in b's frame
        lo, hi = max(ua[0], pb[0, 0], 0.0), min(ua[-1], pb[-1, 0], 4.0)
        if hi - lo < 0.5:
            continue
        uu = np.linspace(lo, hi, 40)
        change = np.abs(np.interp(uu, ua, pa[:, 1]) - np.interp(uu, pb[:, 0], pb[:, 1])).max()
        fl[NEAR[0] <= b['s'] <= NEAR[1]].append(change)
    for k, name in ((True, 'near'), (False, 'free')):
        v = np.array(fl[k])
        out[f'flicker_{name}_p50_cm'] = 100 * np.median(v)
        out[f'flicker_{name}_p90_cm'] = 100 * np.percentile(v, 90)
        out[f'flicker_{name}_>10cm_%'] = 100 * np.mean(v > 0.10)
    rev = {True: [], False: []}
    for r in R:
        p = np.array(r['plan'])
        if len(p) < 4:
            continue
        g = np.diff(p[:, 1])
        sg = np.sign(g[np.abs(g) > 2e-3])
        rev[NEAR[0] <= r['s'] <= NEAR[1]].append(int((np.diff(sg) != 0).sum()))
    out['plan_reversals6m_free_mean'] = np.mean(rev[False])
    # how far the plan leaves the raceline 1..6 m ahead where nothing is in the way (s outside 7.5..18)
    offs = [np.abs(np.array(r['plan'])[:, 1][np.array(r['plan'])[:, 0] > 1.0]).max()
            for r in R if len(r['plan']) > 6 and not (7.5 <= r['s'] <= 18.0)]
    out['plan_offset_free_p90_cm'] = 100 * np.percentile(offs, 90)
    car_d = [abs(r['d']) for r in R if not (7.5 <= r['s'] <= 18.0)]
    out['car_d_free_p90_cm'] = 100 * np.percentile(car_d, 90)
    cmd = np.array([r['cmd'] for r in R])
    dt = R[-1]['t'] - R[0]['t']
    g = np.diff(cmd)
    sg = np.sign(g[np.abs(g) > 2e-3])
    out['steer_cmd_reversals_per_s'] = (np.diff(sg) != 0).sum() / dt
    hf = cmd - np.convolve(cmd, np.ones(9) / 9, mode='same')   # steering content faster than ~0.2 s
    out['steer_hf_rms_deg_free'] = np.degrees(np.sqrt(np.mean(hf[~near][5:-5] ** 2)))
    out['steer_hf_rms_deg_near'] = np.degrees(np.sqrt(np.mean(hf[near] ** 2)))
    out['clear_min_cm'] = 100 * min(r['clear'] for r in R)
    out['blocked_%'] = 100 * np.mean([r['blocked'] for r in R])
    out['v_mean'] = np.mean([r['v'] for r in R])
    out['self_beams'] = np.median([r['n_self'] for r in R])
    out['obst_points'] = np.median([r['n_obst'] for r in R])
    return out


if __name__ == '__main__':
    rows = {p.split('/')[-1].replace('.jsonl', ''): metrics(p) for p in sys.argv[1:]}
    names = list(rows)
    keys = list(rows[names[0]])
    print(f"{'':28s}" + ''.join(f'{n[:13]:>14s}' for n in names))
    for k in keys:
        print(f'{k:28s}' + ''.join(f'{rows[n][k]:>14.2f}' for n in names))

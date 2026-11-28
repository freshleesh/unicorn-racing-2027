"""Align a Cartographer map (pgm/yaml) to the GLIM reference grid and score/visualise it.
    python3 overlay.py out/ref out/<name> [out/<name>2 ...]
Occupied cells of each map -> 2D ICP (rotation search) onto the reference.
Score: % of carto wall cells within 10 cm of a reference wall (precision) and % of reference wall
cells within 10 cm of a carto wall (recall). Writes out/<name>_overlay.png
(red = reference only, blue = carto only, black = both).
"""
import math
import sys

import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree


def load(stem, occ_thresh):
    meta = yaml.safe_load(open(stem + '.yaml'))
    im = np.array(Image.open(stem + '.pgm')).astype(np.float32)
    res, org = meta['resolution'], meta['origin']
    occ = (255 - im) / 255.0 if not meta.get('negate', 0) else im / 255.0
    r, c = np.nonzero(occ > occ_thresh)
    h = im.shape[0]
    xy = np.c_[org[0] + (c + 0.5) * res, org[1] + (h - r - 0.5) * res]
    return xy, res


def rot(t):
    return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])


def icp(src, tree, dst, R, t, iters=40, trim=0.8):
    for _ in range(iters):
        cur = src @ R.T + t
        d, i = tree.query(cur)
        k = d <= np.quantile(d, trim)
        A, B = src[k], dst[i[k]]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        Rn = (U @ Vt).T
        if np.linalg.det(Rn) < 0:
            Vt[1] *= -1
            Rn = (U @ Vt).T
        R, t = Rn, cb - ca @ Rn.T
    return R, t


def main():
    ref, res = load(sys.argv[1], 0.5)
    tref = cKDTree(ref)
    for stem in sys.argv[2:]:
        car, _ = load(stem, 0.65)
        best = None
        sub = car[np.random.default_rng(0).choice(len(car), min(3000, len(car)), replace=False)]
        for th in np.radians(np.arange(0, 360, 10)):
            R0 = rot(th)
            t0 = ref.mean(0) - sub.mean(0) @ R0.T
            R, t = icp(sub, tref, ref, R0, t0, iters=25)
            d, _ = tref.query(sub @ R.T + t)
            sc = np.mean(d < 0.15)
            if best is None or sc > best[0]:
                best = (sc, R, t)
        _, R, t = best
        R, t = icp(car, tref, ref, R, t, iters=40, trim=0.9)
        al = car @ R.T + t
        d1, _ = tref.query(al)
        d2, _ = cKDTree(al).query(ref)
        prec, rec = np.mean(d1 < 0.10), np.mean(d2 < 0.10)
        print(f'{stem}: precision {prec*100:.1f}%  recall {rec*100:.1f}%  '
              f'(carto wall cells off >20 cm: {np.mean(d1 > 0.20)*100:.1f}%)')
        # render
        allp = np.vstack([ref, al])
        lo = allp.min(0) - 0.5
        W, H = ((allp.max(0) + 0.5 - lo) / res).astype(int) + 1
        img = np.full((H, W, 3), 255, np.uint8)

        def px(p):
            q = ((p - lo) / res).astype(int)
            return H - 1 - q[:, 1], q[:, 0]
        rr, cc = px(ref)
        img[rr, cc] = (230, 60, 60)
        rr2, cc2 = px(al)
        both = np.zeros((H, W), bool)
        both[rr, cc] = True
        m = both[rr2, cc2]
        img[rr2[~m], cc2[~m]] = (40, 90, 230)
        img[rr2[m], cc2[m]] = (0, 0, 0)
        Image.fromarray(img).resize((W * 2, H * 2), Image.NEAREST).save(stem + '_overlay.png')


if __name__ == '__main__':
    main()

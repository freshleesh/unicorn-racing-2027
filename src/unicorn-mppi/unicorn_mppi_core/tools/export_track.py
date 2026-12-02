#!/usr/bin/env python3
import os
import struct
import sys

import cv2
import numpy as np
import yaml


def main():
    folder, out = os.path.abspath(sys.argv[1]), sys.argv[2]
    name = os.path.basename(folder)
    line = np.genfromtxt(os.path.join(folder, 'raceline', 'raceline.csv'), delimiter=',', names=True)
    with open(out + '_line.csv', 'w') as f:
        for r in line:
            f.write(f"{r['x_m']:.5f},{r['y_m']:.5f},{r['d_left']:.5f},{r['d_right']:.5f},{r['vx_mps']:.4f}\n")
    meta = yaml.safe_load(open(os.path.join(folder, 'grid', name + '.yaml')))
    img = cv2.imread(os.path.join(folder, 'grid', meta['image']), cv2.IMREAD_UNCHANGED)
    if img.ndim == 3:
        img = img[:, :, 0]
    shade = img.astype(float) / 255.0
    if int(meta.get('negate', 0)) == 0:
        shade = 1.0 - shade
    occ = (shade > float(meta.get('occupied_thresh', 0.65)))[::-1, :].astype(np.uint8)
    with open(out + '_map.bin', 'wb') as f:
        f.write(struct.pack('<iiddd', occ.shape[1], occ.shape[0], float(meta['resolution']),
                            float(meta['origin'][0]), float(meta['origin'][1])))
        f.write(np.ascontiguousarray(occ).tobytes())
    print(f'{len(line)} waypoints, map {occ.shape[1]}x{occ.shape[0]}')


if __name__ == '__main__':
    main()

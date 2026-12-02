#!/usr/bin/env python3
"""map_to_world.py — build a Gazebo world's wall geometry from a ROS map."""
import argparse
import os
import sys
import hashlib
import struct
import xml.etree.ElementTree as ET

import numpy as np
import yaml
import cv2


def load_occupancy(map_yaml_path, downsample=1):
    with open(map_yaml_path) as f:
        meta = yaml.safe_load(f)
    map_dir = os.path.dirname(os.path.abspath(map_yaml_path))
    image_path = os.path.join(map_dir, meta['image'])
    resolution = float(meta['resolution'])
    origin = meta['origin']  # [x, y, yaw] — yaw is ignored (map_server ignores it too)
    negate = int(meta.get('negate', 0))
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))
    mode = meta.get('mode', 'trinary')
    if mode != 'trinary':
        raise NotImplementedError(f'map mode "{mode}" not handled (only trinary verified)')

    img = cv2.imread(image_path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(f'could not read map image: {image_path}')
    if img.ndim == 3:
        img = img[:, :, 0]

    shade = img.astype(np.float64) / 255.0
    if negate == 0:
        shade = 1.0 - shade
    occ = np.full(img.shape, -1, dtype=np.int8)
    occ[shade > occupied_thresh] = 100
    occ[shade < free_thresh] = 0
    occ = occ[::-1, :]

    if downsample > 1:
        h, w = occ.shape
        h2, w2 = h // downsample, w // downsample
        occ = occ[:h2*downsample, :w2*downsample].reshape(h2, downsample, w2, downsample)
        # a down-sampled cell is occupied if ANY sub-cell is -- a wall must never
        # become thinner / disappear just because it didn't fill a whole block.
        occ = np.where((occ == 100).any(axis=(1, 3)), 100, 0).astype(np.int8)
        resolution = resolution * downsample

    return occ, resolution, (float(origin[0]), float(origin[1])), map_dir, meta


def merge_rows_to_strips(occ_row):
    spans = []
    in_run = False
    start = 0
    for c, v in enumerate(occ_row):
        if v and not in_run:
            start = c
            in_run = True
        elif not v and in_run:
            spans.append((start, c))
            in_run = False
    if in_run:
        spans.append((start, len(occ_row)))
    return spans


def build_boxes(occ):
    occupied = occ == 100
    height = occ.shape[0]
    boxes = []
    open_spans = {}

    for r in range(height):
        spans = set(merge_rows_to_strips(occupied[r]))
        for key in list(open_spans.keys()):
            if key not in spans:
                r0 = open_spans.pop(key)
                boxes.append((key[0], key[1], r0, r))
        for key in spans:
            if key not in open_spans:
                open_spans[key] = r
    for key, r0 in open_spans.items():
        boxes.append((key[0], key[1], r0, height))
    return boxes


def write_stl(path, boxes, resolution, origin_xy, wall_height):
    ox, oy = origin_xy
    faces = [(0, 2, 3), (0, 3, 1),  (4, 5, 7), (4, 7, 6),
             (0, 1, 5), (0, 5, 4),  (2, 6, 7), (2, 7, 3),
             (0, 4, 6), (0, 6, 2),  (1, 3, 7), (1, 7, 5)]
    with open(path, 'wb') as f:
        f.write(b'unicorn_gz map walls'.ljust(80, b' '))
        f.write(struct.pack('<I', len(boxes) * len(faces)))
        for c0, c1, r0, r1 in boxes:
            xs = (ox + c0 * resolution, ox + c1 * resolution)
            ys = (oy + r0 * resolution, oy + r1 * resolution)
            v = np.array([(xs[i & 1], ys[(i >> 1) & 1], wall_height * ((i >> 2) & 1))
                          for i in range(8)])
            for tri in faces:
                p0, p1, p2 = v[list(tri)]
                n = np.cross(p1 - p0, p2 - p0)
                n = n / np.linalg.norm(n)
                f.write(struct.pack('<12fH', *n, *p0, *p1, *p2, 0))


def walls_to_sdf_model(mesh_path, boxes, resolution, origin_xy, wall_height, model_name='map_walls'):
    ox, oy = origin_xy
    model = ET.Element('model', name=model_name)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='walls')

    vis = ET.SubElement(link, 'visual', name='walls_mesh')
    mesh = ET.SubElement(ET.SubElement(vis, 'geometry'), 'mesh')
    ET.SubElement(mesh, 'uri').text = 'file://' + mesh_path
    mat = ET.SubElement(vis, 'material')
    ET.SubElement(mat, 'ambient').text = '0.55 0.12 0.10 1'
    ET.SubElement(mat, 'diffuse').text = '0.68 0.18 0.15 1'

    for i, (c0, c1, r0, r1) in enumerate(boxes):
        w = (c1 - c0) * resolution
        d = (r1 - r0) * resolution
        cx = ox + (c0 + c1) / 2.0 * resolution
        cy = oy + (r0 + r1) / 2.0 * resolution
        coll = ET.SubElement(link, 'collision', name=f'wall_{i}')
        ET.SubElement(coll, 'pose').text = f'{cx:.5f} {cy:.5f} {wall_height/2.0:.4f} 0 0 0'
        box = ET.SubElement(ET.SubElement(coll, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = f'{w:.5f} {d:.5f} {wall_height:.4f}'
    return model


def generate(map_yaml_path, base_world_path, wall_height, downsample, mesh_path):
    occ, resolution, origin_xy, _, _ = load_occupancy(map_yaml_path, 1)
    visual_boxes = build_boxes(occ)
    write_stl(mesh_path, visual_boxes, resolution, origin_xy, wall_height)

    c_occ, c_res, _, _, _ = load_occupancy(map_yaml_path, downsample)
    collision_boxes = build_boxes(c_occ)

    base = ET.parse(base_world_path)
    world_el = base.getroot().find('world')
    if world_el is None:
        raise RuntimeError(f'{base_world_path} has no <world> element')
    world_el.append(walls_to_sdf_model(mesh_path, collision_boxes, c_res, origin_xy, wall_height))

    n_cells = int((occ == 100).sum())
    return base, len(visual_boxes), len(collision_boxes), n_cells, occ.shape


def obstacle_models(obstacle_yaml, map_dir):
    """Static box models from {obstacles: [{x,y,yaw | s,d, size:[l,w,h]}]}; s,d are relative to maps/<map>/raceline/raceline.csv."""
    with open(obstacle_yaml) as f:
        entries = yaml.safe_load(f)['obstacles']
    line = None
    models = []
    for i, entry in enumerate(entries):
        length, width, height = map(float, entry['size'])
        if 's' in entry:
            if line is None:
                line = np.genfromtxt(os.path.join(map_dir, '..', 'raceline', 'raceline.csv'),
                                     delimiter=',', names=True)
            k = int(np.argmin(np.abs(line['s_m'] - float(entry['s']))))
            yaw, d = float(line['psi_rad'][k]), float(entry.get('d', 0.0))
            x, y = line['x_m'][k] - d * np.sin(yaw), line['y_m'][k] + d * np.cos(yaw)
        else:
            x, y, yaw = float(entry['x']), float(entry['y']), float(entry.get('yaw', 0.0))
        model = ET.Element('model', name=f'obstacle_{i}')
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = f'{x:.4f} {y:.4f} {height / 2:.4f} 0 0 {yaw:.5f}'
        link = ET.SubElement(model, 'link', name='box')
        for tag in ('collision', 'visual'):
            element = ET.SubElement(link, tag, name=tag)
            box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{length} {width} {height}'
        material = ET.SubElement(element, 'material')
        ET.SubElement(material, 'ambient').text = '0.85 0.55 0.05 1'
        ET.SubElement(material, 'diffuse').text = '0.95 0.65 0.10 1'
        models.append(model)
    return models


def cache_path(map_yaml_path, base_world_path, wall_height, downsample=1, obstacles=''):
    key = f'{os.path.abspath(map_yaml_path)}|{os.path.abspath(base_world_path)}|{wall_height}|ds{downsample}|mesh1'
    if obstacles:
        with open(obstacles) as f:
            key += '|obs:' + f.read()
    h = hashlib.sha1(key.encode()).hexdigest()[:16]
    map_name = os.path.splitext(os.path.basename(map_yaml_path))[0]
    cache_dir = os.path.expanduser('~/.cache/unicorn_gz/worlds')
    os.makedirs(cache_dir, exist_ok=True)
    return os.path.join(cache_dir, f'{map_name}_{h}.sdf')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('map_yaml', help='path to <map>.yaml')
    ap.add_argument('--base-world', required=True,
                     help='world SDF to inject the wall model into (physics/systems/light source of truth)')
    ap.add_argument('--wall-height', type=float, default=0.3,
                     help='wall box height, metres (not measured)')
    ap.add_argument('--downsample', type=int, default=2,
                     help='NxN max-pooling for the COLLISION boxes only (default 2: 0.025 m -> 0.05 m); the visual mesh is always full resolution')
    ap.add_argument('--obstacles', default='', help='yaml of static box obstacles to add (see obstacles_example.yaml)')
    ap.add_argument('--force', action='store_true', help='regenerate even if a fresh cache entry exists')
    args = ap.parse_args()

    out_path = cache_path(args.map_yaml, args.base_world, args.wall_height, args.downsample, args.obstacles)
    newest_source = max(os.path.getmtime(args.map_yaml), os.path.getmtime(args.base_world))
    if not args.force and os.path.exists(out_path) and os.path.getmtime(out_path) > newest_source:
        sys.stdout.write(out_path)
        return

    mesh_path = os.path.splitext(out_path)[0] + '.stl'
    tree, n_vis, n_col, n_cells, shape = generate(
        args.map_yaml, args.base_world, args.wall_height, args.downsample, mesh_path)
    if args.obstacles:
        extra = obstacle_models(args.obstacles, os.path.dirname(os.path.abspath(args.map_yaml)))
        world = tree.getroot().find('world')
        for model in extra:
            world.append(model)
        sys.stderr.write(f'[map_to_world] added {len(extra)} static obstacle(s) from {args.obstacles}\n')
    tree.write(out_path, xml_declaration=True, encoding='unicode')
    print(f'[map_to_world] {shape[1]}x{shape[0]} cells, {n_cells} occupied -> '
          f'visual mesh of {n_vis} boxes + {n_col} collision boxes -> {out_path}', file=sys.stderr)
    sys.stdout.write(out_path)


if __name__ == '__main__':
    main()

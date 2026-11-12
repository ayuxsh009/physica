#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Rasterise the *static* collision geometry of a Gazebo SDF world into an occupancy grid.

Output is the nav2/map_server format (PGM + YAML) so standard tools can open it, but the
Physica autonomy node loads it itself (PLAN.md decision A6: maps from SDF, no SLAM).

Supported: static models with box and cylinder collisions, model pose (x, y, yaw) and
link pose (x, y, yaw). Planes are ignored (ground). Dynamic models are skipped on purpose:
they are not part of the static map.
"""

import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np


def _pose(elem):
    p = elem.find('pose') if elem is not None else None
    if p is None or not p.text:
        return 0.0, 0.0, 0.0
    v = [float(x) for x in p.text.split()]
    v += [0.0] * (6 - len(v))
    return v[0], v[1], v[5]


def _compose(a, b):
    ax, ay, ath = a
    bx, by, bth = b
    return (ax + bx * math.cos(ath) - by * math.sin(ath),
            ay + bx * math.sin(ath) + by * math.cos(ath), ath + bth)


def extract_shapes(sdf_text):
    """Return a list of ('box', x, y, yaw, sx, sy) / ('cylinder', x, y, r) in world frame."""
    root = ET.fromstring(sdf_text)
    world = root.find('world')
    shapes = []
    for model in world.findall('model'):
        static = model.find('static')
        if static is None or static.text.strip().lower() not in ('true', '1'):
            continue
        mpose = _pose(model)
        for link in model.findall('link'):
            lpose = _compose(mpose, _pose(link))
            for col in link.findall('collision'):
                cpose = _compose(lpose, _pose(col))
                geom = col.find('geometry')
                if geom is None:
                    continue
                b = geom.find('box')
                c = geom.find('cylinder')
                if b is not None:
                    sx, sy, _ = (float(v) for v in b.find('size').text.split())
                    shapes.append(('box', cpose[0], cpose[1], cpose[2], sx, sy))
                elif c is not None:
                    shapes.append(('cylinder', cpose[0], cpose[1], float(c.find('radius').text)))
    return shapes


def shape_bounds(shape):
    if shape[0] == 'box':
        _, x, y, yaw, sx, sy = shape
        hx = abs(sx / 2 * math.cos(yaw)) + abs(sy / 2 * math.sin(yaw))
        hy = abs(sx / 2 * math.sin(yaw)) + abs(sy / 2 * math.cos(yaw))
        return x - hx, y - hy, x + hx, y + hy
    _, x, y, r = shape
    return x - r, y - r, x + r, y + r


def rasterize(shapes, resolution=0.05, margin=0.5):
    """Return (grid[int8, rows=y, cols=x], origin_x, origin_y). 100 = occupied, 0 = free."""
    if not shapes:
        raise ValueError('world contains no static box/cylinder geometry')
    b = np.array([shape_bounds(s) for s in shapes])
    ox, oy = b[:, 0].min() - margin, b[:, 1].min() - margin
    w = int(math.ceil((b[:, 2].max() + margin - ox) / resolution))
    h = int(math.ceil((b[:, 3].max() + margin - oy) / resolution))
    grid = np.zeros((h, w), dtype=np.int8)
    # Cell centres in world coordinates.
    xs = ox + (np.arange(w) + 0.5) * resolution
    ys = oy + (np.arange(h) + 0.5) * resolution
    X, Y = np.meshgrid(xs, ys)
    for s in shapes:
        if s[0] == 'box':
            _, x, y, yaw, sx, sy = s
            dx, dy = X - x, Y - y
            lx = dx * math.cos(yaw) + dy * math.sin(yaw)
            ly = -dx * math.sin(yaw) + dy * math.cos(yaw)
            # Half a cell of slack so thin walls never fall between cell centres.
            mask = (np.abs(lx) <= sx / 2 + resolution / 2) & (np.abs(ly) <= sy / 2 + resolution / 2)
        else:
            _, x, y, r = s
            mask = (X - x) ** 2 + (Y - y) ** 2 <= (r + resolution / 2) ** 2
        grid[mask] = 100
    return grid, ox, oy


def write_map(grid, ox, oy, resolution, out_prefix):
    h, w = grid.shape
    img = np.where(grid >= 50, 0, 254).astype(np.uint8)[::-1, :]  # PGM row 0 = top = max y
    with open(out_prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n# physica generate_map\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())
    with open(out_prefix + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(out_prefix)}.pgm\n'
                f'mode: trinary\nresolution: {resolution}\n'
                f'origin: [{ox:.4f}, {oy:.4f}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('world', help='SDF world file')
    ap.add_argument('out_prefix', help='output path without extension')
    ap.add_argument('--resolution', type=float, default=0.05)
    args = ap.parse_args()
    with open(args.world) as f:
        shapes = extract_shapes(f.read())
    grid, ox, oy = rasterize(shapes, args.resolution)
    write_map(grid, ox, oy, args.resolution, args.out_prefix)
    print(f'{args.out_prefix}: {grid.shape[1]}x{grid.shape[0]} cells, '
          f'{(grid == 100).mean() * 100:.1f}% occupied, {len(shapes)} shapes')


if __name__ == '__main__':
    main()

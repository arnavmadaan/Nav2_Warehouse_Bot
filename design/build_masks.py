"""Draws the zone masks Nav2 reads: src/amr_navigation/maps/keepout_mask.pgm and speed_mask.pgm

    python3 design/build_warehouse.py    # writes config/zone_areas.yaml from the layout
    python3 design/build_masks.py

A mask is a picture the same size as the map. White means no rule. In keepout_mask black is
forbidden. In speed_mask the darkness is how much speed is taken away (60% dark = 40% speed).
"""
import math
from pathlib import Path

import yaml

NAV = Path(__file__).resolve().parent.parent / 'src/amr_navigation'
# Slow zones are drawn this much bigger, so the robot has finished braking when it gets there.
BRAKING = 0.30


def draw(rects, origin, res, w, h):
    """rects: (x0, x1, y0, y1, how dark 0-100). Any cell a zone touches counts as inside it."""
    img = [bytearray(b'\xff' * w) for _ in range(h)]
    for x0, x1, y0, y1, dark in rects:
        c0, c1 = int((x0 - origin[0]) / res + 1e-6), math.ceil((x1 - origin[0]) / res - 1e-6)
        r0, r1 = int((y0 - origin[1]) / res + 1e-6), math.ceil((y1 - origin[1]) / res - 1e-6)
        for r in range(max(r0, 0), min(r1, h)):
            for c in range(max(c0, 0), min(c1, w)):
                img[h - 1 - r][c] = min(img[h - 1 - r][c], round(255 * (1 - dark / 100)))
    return b'P5\n%d %d\n255\n' % (w, h) + b''.join(img)


def masks():
    info = yaml.safe_load((NAV / 'maps/warehouse.yaml').read_text())
    with open(NAV / 'maps' / info['image'], 'rb') as f:
        f.readline()
        w, h = map(int, f.readline().split())
    zones = yaml.safe_load((NAV / 'config/zone_areas.yaml').read_text())
    keep = [(*z['x'], *z['y'], 100) for z in zones['keepout'].values()]
    slow = [(z['x'][0] - BRAKING, z['x'][1] + BRAKING, z['y'][0] - BRAKING, z['y'][1] + BRAKING, 100 - z['percent'])
            for z in zones['slow'].values()]
    grid = info['origin'], info['resolution'], w, h
    return {'keepout': draw(keep, *grid), 'speed': draw(slow, *grid)}, info


if __name__ == '__main__':
    pictures, info = masks()
    for kind, data in pictures.items():
        (NAV / f'maps/{kind}_mask.pgm').write_bytes(data)
        (NAV / f'maps/{kind}_mask.yaml').write_text(
            f'# Made by design/build_masks.py. Same grid as warehouse.yaml.\nimage: {kind}_mask.pgm\nmode: scale\n'
            f'resolution: {info["resolution"]}\norigin: {info["origin"]}\nnegate: 0\n'
            'occupied_thresh: 1.0\nfree_thresh: 0.0\n')
        print(NAV / f'maps/{kind}_mask.pgm')

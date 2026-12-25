"""No-go and slow zones: the masks match the zone list, and no zone cuts off a station."""
import os
from collections import deque

import yaml

PKG = os.path.join(os.path.dirname(__file__), '..')


def load(*path):
    with open(os.path.join(PKG, *path)) as f:
        return yaml.safe_load(f)


def picture(name):
    """A map image and a function giving the (row, column) of a point in metres."""
    info = load('maps', name)
    with open(os.path.join(PKG, 'maps', info['image']), 'rb') as f:
        head, data = f.readline(), f.read()
    assert head.strip() == b'P5'
    size, _, data = data.split(b'\n', 2)
    w, h = map(int, size.split())
    assert len(data) == w * h
    (x0, y0), res = info['origin'][:2], info['resolution']
    return [data[r * w:(r + 1) * w] for r in range(h)], lambda x, y: (h - 1 - int((y - y0) / res), int((x - x0) / res))


def test_masks_line_up_with_the_map():
    m = load('maps', 'warehouse.yaml')
    for kind in ('keepout', 'speed'):
        k = load('maps', f'{kind}_mask.yaml')
        assert k['origin'] == m['origin'] and k['resolution'] == m['resolution']
        a, b = picture(f'{kind}_mask.yaml')[0], picture('warehouse.yaml')[0]
        assert (len(a), len(a[0])) == (len(b), len(b[0]))


def test_masks_match_the_zone_list():
    zones = load('config', 'zone_areas.yaml')
    for kind, group in (('keepout', 'keepout'), ('speed', 'slow')):
        img, cell = picture(f'{kind}_mask.yaml')
        for name, z in zones[group].items():
            want = round(255 * z.get('percent', 0) / 100)
            for x in (z['x'][0] + .01, sum(z['x']) / 2, z['x'][1] - .01):
                for y in (z['y'][0] + .01, sum(z['y']) / 2, z['y'][1] - .01):
                    r, c = cell(x, y)
                    assert img[r][c] == want, f'{kind} mask is wrong inside {name}'
        r, c = cell(0, 0)
        assert img[r][c] == 255, f'{kind} mask covers the start'


def test_every_station_is_still_reachable():
    world, cell = picture('warehouse.yaml')
    keep, _ = picture('keepout_mask.yaml')
    h, w, reach = len(world), len(world[0]), 5          # 5 cells = 25 cm, just over half the robot's width
    near = [(r, c) for r in range(-reach, reach + 1) for c in range(-reach, reach + 1) if r * r + c * c <= reach * reach]
    free = [[True] * w for _ in range(h)]
    for r in range(h):
        for c in range(w):
            if world[r][c] < 100 or keep[r][c] == 0:
                for a, b in near:
                    if 0 <= r + a < h and 0 <= c + b < w:
                        free[r + a][c + b] = False
            elif world[r][c] < 250:                     # never seen by the laser
                free[r][c] = False
    start = cell(0, 0)
    seen, todo = {start}, deque([start])
    while todo:
        r, c = todo.popleft()
        for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= n[0] < h and 0 <= n[1] < w and free[n[0]][n[1]] and n not in seen:
                seen.add(n)
                todo.append(n)
    stations = load('..', 'amr_mission', 'config', 'shelves.yaml')['stations']
    lost = [k for k, s in stations.items() if cell(s['x'], s['y']) not in seen]
    assert not lost, f'zones cut off {lost}'


def test_layer_lists_agree():
    """Each options file replaces the whole layer list, so none may drop a layer by accident."""
    layers = lambda f: load('config', f)['global_costmap']['global_costmap']['ros__parameters']['plugins']  # noqa: E731
    base, memory, zones, both = (layers(f) for f in (
        'nav2_params.yaml', 'blocked_memory.yaml', 'zones.yaml', 'zones_and_memory.yaml'))
    assert set(base) < set(memory) and set(base) < set(zones)
    assert set(both) == set(memory) | set(zones)
    assert all(x[-1] == 'inflation_layer' for x in (base, memory, zones, both))


def test_costmaps_can_find_the_masks():
    """A relative topic name is looked up inside each costmap's own namespace. The mask is then
    never received, Nav2 only logs a warning, and the robot drives through the zones."""
    z = load('config', 'zones.yaml')
    for kind in ('keepout', 'speed'):
        assert z[f'{kind}_info_server']['ros__parameters']['mask_topic'] == f'/{kind}_mask'
        assert z[f'{kind}_mask_server']['ros__parameters']['topic_name'] == f'{kind}_mask'

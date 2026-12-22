"""Navigation settings: files load, the map matches the world, and the costmap
footprint really covers the robot."""
import os

import yaml

PKG = os.path.join(os.path.dirname(__file__), '..')
# The robot's collision outline from above (see tools/geometry.py).
OUTLINE = [(0.35, 0.225), (0.35, -0.225), (-0.15, -0.225), (-0.15, -0.109), (-0.496, -0.109),
           (-0.496, 0.109), (-0.15, 0.109), (-0.15, 0.225)]


def load(name):
    with open(os.path.join(PKG, 'config', name)) as f:
        return yaml.safe_load(f)


def inside(pt, poly):
    x, y, c = pt[0], pt[1], False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c = not c
    return c


def test_footprints_cover_the_robot():
    p = load('nav2_params.yaml')
    for costmap in ('local_costmap', 'global_costmap'):
        fp = yaml.safe_load(p[costmap][costmap]['ros__parameters']['footprint'])
        for u, v in OUTLINE:
            # shrink each corner a hair towards the centre so points on an edge count
            assert inside((u * 0.999, v * 0.999), fp), f'{costmap} footprint misses ({u}, {v})'


def test_every_velocity_node_publishes_stamped_commands():
    p = load('nav2_params.yaml')
    for node in ('controller_server', 'velocity_smoother', 'collision_monitor', 'behavior_server'):
        assert p[node]['ros__parameters']['enable_stamped_cmd_vel'] is True, node


def test_nav2_uses_fused_odometry():
    p = load('nav2_params.yaml')
    assert p['bt_navigator']['ros__parameters']['odom_topic'] == '/odometry/filtered'
    assert p['controller_server']['ros__parameters']['odom_topic'] == '/odometry/filtered'


def test_saved_map_covers_the_warehouse():
    with open(os.path.join(PKG, 'maps', 'warehouse.yaml')) as f:
        m = yaml.safe_load(f)
    with open(os.path.join(PKG, 'maps', m['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        w, h = (int(v) for v in f.readline().split())
    x0, y0 = m['origin'][:2]
    x1, y1 = x0 + w * m['resolution'], y0 + h * m['resolution']
    # building: x -2.3..12.7, y -5.4..4.6 (inside of the walls)
    assert x0 <= -2.3 and x1 >= 12.7 and y0 <= -5.4 and y1 >= 4.6


def test_slam_loop_search_is_smaller_than_aisle_spacing():
    s = load('slam.yaml')['slam_toolbox']['ros__parameters']
    assert s['loop_search_space_dimension'] / 2 < 1.3   # half-width < bay length

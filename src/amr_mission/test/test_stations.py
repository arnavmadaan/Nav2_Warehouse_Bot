"""Checks on shelves.yaml that need no simulator: every mission names real stations,
and every station leaves the robot's outline clear of the warehouse's shelves and walls."""
import math
import os
import sys

import yaml

HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools'))
CONFIG = os.path.join(HERE, '..', 'config')


def load(name='shelves.yaml'):
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)


def test_missions_name_real_stations():
    stations = load()['stations']
    for name, stops in load('missions.yaml')['missions'].items():
        assert stops, name
        for s in stops:
            assert s in stations, f'{name}: unknown station {s}'


def test_every_shelf_has_its_own_marker():
    shelves = {k: v for k, v in load()['stations'].items() if 'marker' in v}
    ids = [v['marker'] for v in shelves.values()]
    assert len(shelves) >= 20 and len(set(ids)) == len(ids)


def test_stations_are_clear_of_obstacles():
    from geometry import clearance, world_boxes   # plain Python, no ROS
    boxes = world_boxes(os.path.join(ROOT, 'src/amr_gazebo/worlds/warehouse.sdf'))
    for name, s in load()['stations'].items():
        gap = clearance(s['x'], s['y'], math.radians(s['yaw']), boxes)
        assert gap > 0.08, f'{name} leaves only {gap:.3f} m'


def test_robot_can_turn_round_at_every_station():
    """It leaves most stations by turning on the spot, and may have stopped a few cm off."""
    from geometry import clearance, world_boxes
    boxes = world_boxes(os.path.join(ROOT, 'src/amr_gazebo/worlds/warehouse.sdf'))
    for name, s in load()['stations'].items():
        gap = min(clearance(s['x'], s['y'], math.radians(a), boxes) for a in range(0, 360, 5))
        assert gap > 0.10, f'{name} leaves only {gap:.3f} m while turning round'

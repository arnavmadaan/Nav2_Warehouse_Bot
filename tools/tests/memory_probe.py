#!/usr/bin/env python3
"""Probe for the blocked-aisle layer, without driving: does the planner avoid a blocked
aisle that it saw earlier but that has since been cleared from the costmaps?

1. crate across aisle A1 at x=3.8; robot placed at shelf B-1N beside it for 8 s
2. robot moved to outbound bay 1 (far east, crate out of sight); costmaps cleared
3. ask the planner for a path from there back to B-1N, and read the costmap at the crate
"""
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from nav_msgs.msg import OccupancyGrid

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim_tools import spawn_box, teleport  # noqa: E402

CRATE_X, AISLE_Y = 3.8, 2.8
W = (2.85, 2.65, math.pi / 2)
EAST = (10.95, -1.0, math.pi)

rclpy.init()
nav = BasicNavigator(node_name='memory_probe')
grid = {}
nav.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: grid.update(m=m), 1)


def pose(x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(nav, timeout_sec=0.05)


def place(x, y, yaw, settle):
    teleport(x, y, yaw)
    spin(1)
    nav.setInitialPose(pose(x, y, yaw))
    spin(settle)


def report(label):
    spin(2.5)
    m = grid['m']
    info = m.info
    vals = []
    for x in [3.0, 3.55, 3.8, 4.3, 5.0]:
        i = int((x - info.origin.position.x) / info.resolution)
        j = int((AISLE_Y - info.origin.position.y) / info.resolution)
        vals.append(f'{x}:{m.data[j * info.width + i]}')
    path = nav.getPath(pose(*EAST), pose(*W), use_start=True)
    if path is None:
        print(label, 'costmap', ' '.join(vals), '| no path', flush=True)
        return
    pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    through = any(abs(y - AISLE_Y) < 0.9 and CRATE_X - 0.3 < x < CRATE_X + 0.3 for x, y in pts)
    print(label, 'costmap', ' '.join(vals), f'| path {length:.1f} m,',
          'THROUGH the crate' if through else 'goes round', flush=True)


nav.setInitialPose(pose(0.0, 0.0, 0.0))
nav.waitUntilNav2Active(localizer='amcl')
report('no crate yet:            ')
spawn_box('crate', CRATE_X, AISLE_Y, size=(0.5, 1.8, 0.8))
place(*W, settle=8)
report('robot beside crate:      ')
place(*EAST, settle=4)
nav.clearAllCostmaps()
report('far east, after clear:   ')

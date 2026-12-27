#!/usr/bin/env python3
"""Impossible or only blocked? Nav2's stock behaviour tree against AMR-0's (amr_bt_nodes).

Impossible goals: inside a no-go zone, and inside a rack. The right answer is to refuse
quickly without moving. Blocked goal: a crate stands on it and is taken away 12 s later.
The right answer is to wait and then go. Everything is measured from Gazebo's exact pose.

Needs: ros2 launch amr_navigation navigation.launch.py zones:=true
usage: refusal_test.py --tree stock|amr [--repeats 3] [--csv out.csv]
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.parameter import Parameter

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim_tools import TruthStream, angle_diff, clearance, remove, spawn_box, teleport, world_boxes  # noqa: E402

TREES = {
    'stock': ('nav2_bt_navigator', 'navigate_to_pose_w_replanning_and_recovery.xml'),
    'amr': ('amr_bt_nodes', 'amr_navigate.xml')}
CRATE_GOES_AFTER = 12.0
# name, start (x, y, yaw), goal (x, y, yaw), crate on the goal
CASES = [
    ('inside no-go zone, from A1', (6.75, 2.8, math.pi), (6.75, 1.4, math.pi / 2), False),
    ('inside no-go zone, from A2', (6.75, 0.0, 0.0), (6.75, 1.4, math.pi / 2), False),
    ('inside rack B', (4.0, 0.0, 0.0), (4.0, 1.4, 0.0), False),
    # In the southwest corner, so the robot sees both open sides of the crate. In an aisle it
    # sees only the near side and rightly drives round to try the other one.
    ('crate on the goal for 12 s', (0.0, -3.2, -2.39), (-1.65, -4.8, math.pi), True)]
CRATE = dict(x=-1.675, y=-4.775, size=(1.15, 1.15, 0.8))


def tree_file(name):
    package, xml = TREES[name]
    return str(Path(get_package_share_directory(package)) / 'behavior_trees' / xml)


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Motion:
    """How far the robot really moved and turned since reset()."""
    def __init__(self):
        self.last, self.dist, self.turn = None, 0.0, 0.0

    def reset(self):
        self.last, self.dist, self.turn = None, 0.0, 0.0

    def __call__(self, t, x, y, yaw):
        if self.last:
            step, turned = math.hypot(x - self.last[0], y - self.last[1]), abs(angle_diff(yaw, self.last[2]))
            if step < 0.002 and turned < 0.002:       # ignore the simulator's jitter
                return
            self.dist += step
            self.turn += turned
        self.last = (x, y, yaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tree', choices=list(TREES), required=True)
    ap.add_argument('--repeats', type=int, default=3)
    ap.add_argument('--csv')
    args = ap.parse_args()
    rclpy.init()
    nav = BasicNavigator(node_name='refusal_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    motion, boxes = Motion(), world_boxes()
    truth = TruthStream(on_pose=motion)
    nav.waitUntilNav2Active(localizer='robot_localization')
    now = lambda: nav.get_clock().now().nanoseconds / 1e9  # noqa: E731

    def settle(seconds):
        end = now() + seconds
        while now() < end:
            rclpy.spin_once(nav, timeout_sec=0.05)

    settle(1)
    rows = []
    for rep in range(1, args.repeats + 1):
        for name, start_pose, goal, crate in CASES:
            teleport(*start_pose)
            settle(0.5)
            nav.setInitialPose(make_pose(nav, *start_pose))
            settle(1)
            nav.clearAllCostmaps()
            if crate:
                spawn_box('crate', **CRATE)
            settle(3)
            motion.reset()
            start, gap, recoveries, there = now(), math.inf, 0, crate
            nav.goToPose(make_pose(nav, *goal), behavior_tree=tree_file(args.tree))
            while not nav.isTaskComplete():
                fb = nav.getFeedback()
                if fb:
                    recoveries = max(recoveries, fb.number_of_recoveries)
                gap = min(gap, clearance(*truth.pose, boxes))
                if there and now() - start > CRATE_GOES_AFTER:
                    remove('crate')
                    there = False
                if now() - start > 150:
                    nav.cancelTask()
            took = now() - start
            if there:
                remove('crate')
            settle(0.5)
            rows.append(dict(tree=args.tree, repeat=rep, case=name, result=nav.getResult().name,
                             time_s=round(took, 1), moved_m=round(motion.dist, 2),
                             turned_deg=round(math.degrees(motion.turn)), recoveries=recoveries,
                             min_gap_cm=round(100 * min(gap, clearance(*truth.pose, boxes)), 1)))
            print(' '.join(f'{k}={v}' for k, v in rows[-1].items()), flush=True)
    truth.close()
    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
            w.writeheader(); w.writerows(rows)
    want = [('SUCCEEDED' if 'crate' in r['case'] else 'FAILED') for r in rows]
    sys.exit(0 if all(r['result'] == w for r, w in zip(rows, want)) else 1)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Stage 4 test: 10 Nav2 goals in a row, covering every aisle.

Needs: ros2 launch amr_navigation navigation.launch.py
For each goal it records success, time, distance driven, the smallest true gap between
the robot's outline and any shelf or wall (from Gazebo's exact pose), and how far from
the goal it stopped. Writes a CSV if given a path ending in .csv.
"""
import csv
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from sim_tools import TruthStream, angle_diff, clearance, world_boxes  # noqa: E402

GOALS = [  # name, x, y, yaw (degrees)
    ('A1 west', 2.0, 2.8, 0), ('A1 east', 10.5, 2.8, 0), ('A2 via gap', 6.75, 0.0, -90),
    ('OUT bay 2', 11.3, -2.0, 0), ('A3 narrow', 6.0, -2.5, 180), ('south lane', 10.0, -4.65, 0),
    ('charger 1', -1.6, -3.2, 180), ('IN bay 2', -0.6, 2.1, 180), ('A2 east', 10.5, 0.0, 180),
    ('home', 0.0, 0.0, 0)]
MARKS = next((open(a, 'w') for a in sys.argv[1:] if a.endswith('.txt')), None)
CSV = next((a for a in sys.argv[1:] if a.endswith('.csv')), None)


def pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='nav_goals_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    truth = TruthStream()
    boxes = world_boxes()
    # AMCL only reports a pose once it has been given one or the robot has moved.
    # The robot starts at the map origin, so say so (BasicNavigator waits for this).
    nav.setInitialPose(pose(nav, 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active(localizer='amcl')
    while truth.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.1)
    now = lambda: nav.get_clock().now().nanoseconds / 1e9  # noqa: E731
    rows = []
    for i, (name, x, y, yaw) in enumerate(GOALS, 1):
        if MARKS:
            MARKS.write(f'goal{i} {time.time():.2f}\n'); MARKS.flush()
        start, last, dist, gap, recoveries = now(), truth.pose, 0.0, math.inf, 0
        nav.goToPose(pose(nav, x, y, yaw))
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                recoveries = max(recoveries, fb.number_of_recoveries)
            rclpy.spin_once(nav, timeout_sec=0.05)
            p = truth.pose
            dist += math.hypot(p[0] - last[0], p[1] - last[1])
            last = p
            gap = min(gap, clearance(*p, boxes))
            if now() - start > 240:
                nav.cancelTask()
        result = nav.getResult()
        for _ in range(20):
            rclpy.spin_once(nav, timeout_sec=0.05)
        p = truth.pose
        row = dict(goal=i, name=name, result=result.name, time_s=round(now() - start, 1),
                   distance_m=round(dist, 2), min_gap_cm=round(100 * gap, 1),
                   stop_error_cm=round(100 * math.hypot(p[0] - x, p[1] - y), 1),
                   heading_error_deg=round(math.degrees(angle_diff(p[2], math.radians(yaw))), 1),
                   recoveries=recoveries)
        rows.append(row)
        print(' '.join(f'{k}={v}' for k, v in row.items()), flush=True)
    ok = sum(r['result'] == 'SUCCEEDED' for r in rows)
    print(f'\nRESULTS: {ok}/{len(rows)} succeeded; smallest gap {min(r["min_gap_cm"] for r in rows)} cm; '
          f'total {sum(r["distance_m"] for r in rows):.1f} m in {sum(r["time_s"] for r in rows):.0f} s')
    if CSV:
        with open(CSV, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=rows[0].keys())
            w.writeheader(); w.writerows(rows)
    truth.close()


if __name__ == '__main__':
    main()

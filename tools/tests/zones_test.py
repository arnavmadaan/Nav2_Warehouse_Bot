#!/usr/bin/env python3
"""No-go and slow zones test: the 10 Stage 4 goals, two that make the robot cross rack B,
and one inside a no-go zone (which it must refuse).

Needs: ros2 launch amr_navigation navigation.launch.py zones:=true
Run it against zones:=false as well to see what the robot does without the rules.

Everything is measured from Gazebo's exact pose: the smallest gap between the robot's
outline and any no-go zone, and its real speed while its centre is inside a slow zone.
usage: zones_test.py [results.csv] [path.csv]
"""
import csv
import math
import sys
from collections import deque
from pathlib import Path

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parent.parent), str(HERE.parent)]
FILES = sys.argv[1:]
sys.argv[1:] = []
import rclpy  # noqa: E402
import yaml  # noqa: E402
from nav2_simple_commander.robot_navigator import BasicNavigator  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from nav_goals_test import GOALS, pose  # noqa: E402
from sim_tools import TruthStream, clearance, world_boxes  # noqa: E402

TOP_SPEED = 0.5
REFUSED = 'inside no-go'
EXTRA = [('A2 middle', 6.75, 0.0, 0), ('A1 middle', 6.75, 2.8, 180), (REFUSED, 6.75, 1.4, 90)]
ZONES = yaml.safe_load((HERE.parents[2] / 'src/amr_navigation/config/zone_areas.yaml').read_text())
KEEPOUT = [(*z['x'], *z['y']) for z in ZONES['keepout'].values()]


class Watch:
    """Follows the true pose and keeps the worst values seen since reset()."""
    def __init__(self):
        self.recent, self.path = deque(), []
        self.reset()

    def reset(self):
        self.keep_gap, self.entered, self.dist, self.last = math.inf, False, 0.0, None
        self.speed = {k: [] for k in ZONES['slow']}

    def __call__(self, t, x, y, yaw):
        if self.last:
            self.dist += math.hypot(x - self.last[0], y - self.last[1])
        self.last = (x, y)
        self.keep_gap = min(self.keep_gap, clearance(x, y, yaw, KEEPOUT))
        self.recent.append((t, x, y))
        while t - self.recent[0][0] > 0.25:               # speed over the last quarter second
            self.recent.popleft()
        t0, x0, y0 = self.recent[0]
        if t - t0 > 0.15:
            v = math.hypot(x - x0, y - y0) / (t - t0)
            for name, z in ZONES['slow'].items():
                if all(z['x'][0] <= a <= z['x'][1] and z['y'][0] <= b <= z['y'][1] for a, b in ((x, y), (x0, y0))):
                    self.speed[name].append(v)
            if not self.path or t - self.path[-1][0] > 0.2:
                self.path.append((round(t, 2), round(x, 3), round(y, 3), round(v, 3)))


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='zones_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    watch = Watch()
    truth = TruthStream(on_pose=watch)
    boxes = world_boxes()
    nav.setInitialPose(pose(nav, 0.0, 0.0, 0.0))
    nav.waitUntilNav2Active(localizer='amcl')
    while truth.pose is None:
        rclpy.spin_once(nav, timeout_sec=0.1)
    now = lambda: nav.get_clock().now().nanoseconds / 1e9  # noqa: E731
    rows, top = [], {k: 0.0 for k in ZONES['slow']}
    for name, x, y, yaw in GOALS + EXTRA:
        watch.reset()
        start, gap, recoveries = now(), math.inf, 0
        accepted = nav.goToPose(pose(nav, x, y, yaw))
        while accepted and not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                recoveries = max(recoveries, fb.number_of_recoveries)
            rclpy.spin_once(nav, timeout_sec=0.05)
            gap = min(gap, clearance(*truth.pose, boxes))
            if now() - start > (60 if name == REFUSED else 240):
                nav.cancelTask()
        row = dict(goal=name, result=nav.getResult().name if accepted else 'REJECTED', time_s=round(now() - start, 1),
                   distance_m=round(watch.dist, 2), min_gap_cm=round(100 * gap, 1),
                   stop_error_cm=round(100 * math.hypot(truth.pose[0] - x, truth.pose[1] - y), 1),
                   nogo_gap_cm=round(100 * watch.keep_gap, 1), recoveries=recoveries)
        for k, v in watch.speed.items():
            row[f'top speed {k}'] = round(max(v), 3) if v else ''
            top[k] = max(top[k], max(v, default=0))
        rows.append(row)
        print(' '.join(f'{k}={v}' for k, v in row.items()), flush=True)
    truth.close()
    drives = [r for r in rows if r['goal'] != REFUSED]
    checks = {'all normal goals reached': all(r['result'] == 'SUCCEEDED' for r in drives),
              'goal inside the no-go zone refused': rows[-1]['result'] != 'SUCCEEDED',
              'never over a no-go zone': all(r['nogo_gap_cm'] > 0 for r in rows),
              'never touched anything': all(r['min_gap_cm'] > 0 for r in rows)}
    for k, z in ZONES['slow'].items():
        limit = TOP_SPEED * z['percent'] / 100
        checks[f'{k}: top speed {top[k]:.3f} m/s, limit {limit:.2f}'] = 0 < top[k] <= limit * 1.05
    print(f'\n{sum(r["result"] == "SUCCEEDED" for r in drives)}/{len(drives)} normal goals reached')
    for k, ok in checks.items():
        print('PASS' if ok else 'FAIL', k)
    if FILES:
        with open(FILES[0], 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=rows[0].keys())
            w.writeheader(); w.writerows(rows)
    if len(FILES) > 1:
        with open(FILES[1], 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['time', 'x', 'y', 'speed']); w.writerows(watch.path)
    sys.exit(0 if all(checks.values()) else 1)


if __name__ == '__main__':
    main()

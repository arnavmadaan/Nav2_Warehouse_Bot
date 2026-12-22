#!/usr/bin/env python3
"""Stage 9: does the blocked-aisle memory layer help? Same scenarios, with and without it.

    ros2 launch amr_navigation navigation.launch.py memory:=true  gui:=false
    python3 tools/eval/blocked_aisle_eval.py --arm memory --seeds 0-24 --csv memory.csv
    (then the same with memory:=false and --arm stock)

Each scenario (fixed by its seed), a situation where memory should matter:
  1. a crate is put across aisle A1 or A2, blocking it fully, between the aisle's
     first shelf (bay 1, west end) and the gap in rack B
  2. home -> W, the bay-1 shelf in that aisle: the robot passes close to the crate
  3. W -> an outbound bay at the far east end
  4. the costmaps are cleared, as Nav2's recovery behaviours and many deployments do
     routinely to get rid of stale obstacles
  5. measured trip: outbound bay -> W again. From the east, the short way to W is
     straight through the blocked aisle, and the crate is out of sight round corners.
Stock Nav2 has forgotten the crate and heads into the aisle until its laser sees it;
with the memory layer the robot should go round from the start.
Measured from Gazebo's ground truth: success, time, distance, how far into the blocked
aisle the robot went, smallest gap to anything, and stopping error.
"""
import argparse
import csv
import math
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav2_simple_commander.robot_navigator import BasicNavigator  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import Empty  # noqa: E402

from sim_tools import TruthStream, angle_diff, clearance, remove, spawn_box, teleport, world_boxes  # noqa: E402

AISLES = {'A1': 2.8, 'A2': 0.0}                 # 1.8 m wide aisles that a crate can block
WEST = {'A1': {'A-1S': (2.85, 2.95, -90), 'B-1N': (2.85, 2.65, 90)},     # bay-1 shelves
        'A2': {'B-1S': (2.85, 0.15, -90), 'C-1N': (2.85, -0.15, 90)}}
CRATE_X = [3.8, 4.4, 5.0, 5.6]                  # between bay 1 and the gap in rack B (x 6.1)
EAST = {'OUT-1': (10.95, -1.0, 180), 'OUT-2': (10.95, -2.0, 180), 'OUT-3': (10.95, -3.0, 180)}
HOME = (0.0, 0.0, 0)
GAP_X = 6.1                                     # west edge of the gap in rack B
CRATE = (0.5, 1.8, 0.8)                         # spans the whole aisle


def scenario(seed):
    r = random.Random(seed)
    aisle = r.choice(sorted(AISLES))
    return dict(seed=seed, aisle=aisle, crate_x=r.choice(CRATE_X),
                west=r.choice(sorted(WEST[aisle])), east=r.choice(sorted(EAST)))


def pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


class Eval:
    def __init__(self, arm):
        rclpy.init()
        self.nav = BasicNavigator(node_name='blocked_aisle_eval')
        self.nav.set_parameters([Parameter('use_sim_time', value=True)])
        self.truth = TruthStream()
        self.arm = arm
        self.tracks = None          # file for every trip's path (ground truth), if wanted
        self.boxes = world_boxes()
        self.forget = self.nav.create_client(Empty, '/global_costmap/blocked_aisle_layer/forget')
        self.nav.setInitialPose(pose(self.nav, *HOME))
        self.nav.waitUntilNav2Active(localizer='amcl')
        while self.truth.pose is None:
            rclpy.spin_once(self.nav, timeout_sec=0.1)

    def now(self):
        return self.nav.get_clock().now().nanoseconds / 1e9

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.05)

    def reset(self):
        """Robot home, AMCL told so, costmaps and memory cleared."""
        teleport(*HOME[:2], 0.0)
        self.spin(1.0)
        self.nav.setInitialPose(pose(self.nav, *HOME))
        self.spin(2.0)
        self.nav.clearAllCostmaps()
        if self.forget.wait_for_service(timeout_sec=1.0):
            f = self.forget.call_async(Empty.Request())
            rclpy.spin_until_future_complete(self.nav, f, timeout_sec=5)

    def trip(self, goal, crate, boxes, aisle_y, timeout=300):
        x, y, yaw = goal
        start, last = self.now(), self.truth.pose
        dist, gap, near_crate, recoveries = 0.0, math.inf, math.inf, 0
        deepest = math.inf          # smallest x reached inside the blocked aisle, east of the crate
        gap_at = last
        track = [last]
        self.nav.goToPose(pose(self.nav, x, y, yaw))
        while not self.nav.isTaskComplete():
            fb = self.nav.getFeedback()
            if fb:
                recoveries = max(recoveries, fb.number_of_recoveries)
            rclpy.spin_once(self.nav, timeout_sec=0.05)
            p = self.truth.pose
            dist += math.hypot(p[0] - last[0], p[1] - last[1])
            last = p
            g = clearance(*p, boxes)
            if g < gap:
                gap, gap_at = g, p
            if math.dist(p[:2], track[-1][:2]) > 0.05:
                track.append(p)
            near_crate = min(near_crate, math.hypot(p[0] - crate[0], p[1] - crate[1]))
            if abs(p[1] - aisle_y) < 0.9 and p[0] > crate[0]:
                deepest = min(deepest, p[0])
            if self.now() - start > timeout:
                self.nav.cancelTask()
        result = self.nav.getResult().name
        self.spin(0.5)
        p = self.truth.pose
        return dict(result=result, time_s=round(self.now() - start, 1), distance_m=round(dist, 2),
                    closest_to_crate_m=round(near_crate, 2), min_gap_cm=round(100 * gap, 1),
                    # metres driven towards the crate past the gap in rack B (x 6.1): wasted, since
                    # beyond the gap the blocked aisle leads only to the crate. 0 if never.
                    toward_crate_m=round(max(0.0, GAP_X - deepest), 2) if deepest < math.inf else 0.0,
                    stop_error_cm=round(100 * math.hypot(p[0] - x, p[1] - y), 1),
                    heading_error_deg=round(math.degrees(angle_diff(p[2], math.radians(yaw))), 1),
                    recoveries=recoveries,
                    min_gap_at=f'{gap_at[0]:.2f} {gap_at[1]:.2f}'), track

    def run(self, sc, marks=None):
        self.reset()
        cy = AISLES[sc['aisle']]
        crate = (sc['crate_x'], cy)
        spawn_box('crate', *crate, size=CRATE)
        self.spin(1.0)
        hx, hy = CRATE[0] / 2, CRATE[1] / 2
        boxes = self.boxes + [(crate[0] - hx, crate[0] + hx, cy - hy, cy + hy)]
        legs = [('to_west', WEST[sc['aisle']][sc['west']]), ('to_east', EAST[sc['east']]),
                ('back_west', WEST[sc['aisle']][sc['west']])]
        rows = []
        for leg, goal in legs:
            if marks:
                marks.write(f"seed{sc['seed']}_{leg} {time.time():.2f}\n"); marks.flush()
            if leg == 'back_west':
                self.nav.clearAllCostmaps()      # the routine clear: stock Nav2 forgets the crate
                self.spin(1.0)
            result, track = self.trip(goal, crate, boxes, cy)
            row = dict(arm=self.arm, **sc, leg=leg, **result)
            if self.tracks is not None:
                self.tracks.writelines(f"{self.arm},{sc['seed']},{leg},{x:.3f},{y:.3f}\n"
                                       for x, y, _ in track)
                self.tracks.flush()
            print(' '.join(f'{k}={v}' for k, v in row.items()), flush=True)
            rows.append(row)
        remove('crate')
        self.spin(1.0)
        return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', required=True, choices=['memory', 'stock'])
    ap.add_argument('--seeds', default='0-24')
    ap.add_argument('--csv', required=True)
    ap.add_argument('--marks')
    args = ap.parse_args()
    a, _, b = args.seeds.partition('-')
    seeds = range(int(a), int(b or a) + 1)
    ev = Eval(args.arm)
    ev.tracks = open(Path(args.csv).with_suffix('.tracks.csv'), 'w')
    marks = open(args.marks, 'w') if args.marks else None
    with open(args.csv, 'w', newline='') as f:
        w = None
        for s in seeds:
            for row in ev.run(scenario(s), marks):
                if w is None:
                    w = csv.DictWriter(f, fieldnames=row.keys())
                    w.writeheader()
                w.writerow(row)
                f.flush()
    ev.truth.close()


if __name__ == '__main__':
    main()

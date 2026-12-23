#!/usr/bin/env python3
"""The blocked-aisle layer's failure mode: a remembered blockage that has gone away
where the robot can't see it.

1. crate across aisle A1, on the spot where the robot stands to serve shelf A-3S
2. robot placed 2 m west of it, then 2 m east of it, facing it, 8 s each: the layer learns
   both faces, so the remembered blockage covers the spot where the robot must stand
3. robot moved to outbound bay 1 (far east, out of sight); crate removed; costmaps cleared
4. the mission runner is sent to A-3S

    --arm old : the runner does not ask the layer to forget (behaviour before the fix)
    --arm new : on a failed attempt the runner clears the costmaps and the memory

Needs the simulation running with memory:=true. Prints one line with the stop's result.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim_tools import remove, spawn_box, teleport  # noqa: E402

from amr_mission.mission_runner import MissionRunner, load_stations  # noqa: E402

STATION = 'A-3S'
CRATE = (5.45, 2.8)
LOOKS = [(3.45, 2.8, 0.0),           # 2 m west of the crate, facing it
         (7.45, 2.8, math.pi)]       # 2 m east of it, facing it
EAST = (10.95, -1.0, math.pi)        # outbound bay 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', choices=['old', 'new'], required=True)
    ap.add_argument('--timeout', type=float, default=150.0)
    args = ap.parse_args()

    rclpy.init()
    nav = BasicNavigator(node_name='stale_memory_test')

    def spin(s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(nav, timeout_sec=0.05)

    def place(x, y, yaw, settle):
        teleport(x, y, yaw)
        spin(1)
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        nav.setInitialPose(p)
        spin(settle)

    place(*EAST, settle=0)
    nav.waitUntilNav2Active(localizer='amcl')
    stations, _ = load_stations()
    runner = MissionRunner(nav, stations, timeout=args.timeout, retries=1)
    if args.arm == 'old':
        runner.forget_memory = lambda: False
    runner.forget_memory()                       # start from an empty memory (new arm)

    spawn_box('crate', *CRATE, size=(0.5, 1.8, 0.8))
    for look in LOOKS:
        place(*look, settle=8)
    place(*EAST, settle=4)
    remove('crate')
    nav.clearAllCostmaps()
    spin(3)

    t0 = time.time()
    row = runner.visit('stale_memory', 1, STATION)
    print(f"arm={args.arm} station={STATION} result={row['result']} attempts={row['attempts']} "
          f"sim_s={row['duration_s']} wall_s={time.time() - t0:.0f} distance_m={row['distance_m']} "
          f"stop_error_cm={row['stop_error_cm']} recoveries={row['recoveries']} "
          f"note='{row['note']}'", flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

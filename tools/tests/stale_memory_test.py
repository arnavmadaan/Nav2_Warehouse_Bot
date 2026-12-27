#!/usr/bin/env python3
"""The blocked-aisle layer's failure mode: a remembered blockage that has gone away
where the robot can't see it.

1. crate across aisle A1, on the spot where the robot stands to serve shelf A-3S
2. robot placed 2 m west of it, then 2 m east of it, facing it, 8 s each: the layer learns
   both faces, so the remembered blockage covers the spot where the robot must stand
3. robot moved to outbound bay 1 (far east, out of sight); crate removed; costmaps cleared
4. a plain Nav2 goal is sent to A-3S

    --arm stock : Nav2's own behaviour tree
    --arm bt    : AMR-0's tree (amr_bt_nodes), which forgets remembered blockages when
                  clearing the costmaps hasn't helped

Needs the simulation running with memory:=true. Prints one line with the result.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.parameter import Parameter
from std_srvs.srv import Empty

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from sim_tools import remove, spawn_box, teleport, truth  # noqa: E402

from amr_mission.mission_runner import load_stations  # noqa: E402
from refusal_test import make_pose, tree_file  # noqa: E402

STATION = 'A-3S'
CRATE = (5.45, 2.8)
LOOKS = [(3.45, 2.8, 0.0),           # 2 m west of the crate, facing it
         (7.45, 2.8, math.pi)]       # 2 m east of it, facing it
EAST = (10.95, -1.0, math.pi)        # outbound bay 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', choices=['stock', 'bt'], required=True)
    ap.add_argument('--timeout', type=float, default=150.0)
    args = ap.parse_args()

    rclpy.init()
    nav = BasicNavigator(node_name='stale_memory_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])

    def spin(s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(nav, timeout_sec=0.05)

    def place(x, y, yaw, settle):
        teleport(x, y, yaw)
        spin(1)
        nav.setInitialPose(make_pose(nav, x, y, yaw))
        spin(settle)

    place(*EAST, settle=0)
    nav.waitUntilNav2Active(localizer='amcl')
    stations, _ = load_stations()
    forget = nav.create_client(Empty, '/global_costmap/blocked_aisle_layer/forget')
    if not forget.wait_for_service(timeout_sec=5):
        sys.exit('the memory layer is not running: launch with memory:=true')
    rclpy.spin_until_future_complete(nav, forget.call_async(Empty.Request()))   # start empty

    spawn_box('crate', *CRATE, size=(0.5, 1.8, 0.8))
    for look in LOOKS:
        place(*look, settle=8)
    place(*EAST, settle=4)
    remove('crate')
    nav.clearAllCostmaps()
    spin(3)

    st = stations[STATION]
    now = lambda: nav.get_clock().now().nanoseconds / 1e9  # noqa: E731
    start, recoveries = now(), 0
    nav.goToPose(make_pose(nav, st['x'], st['y'], math.radians(st['yaw'])),
                 behavior_tree=tree_file('stock' if args.arm == 'stock' else 'amr'))
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            recoveries = max(recoveries, fb.number_of_recoveries)
        if now() - start > args.timeout:
            nav.cancelTask()
    took, at = now() - start, truth()
    print(f"arm={args.arm} station={STATION} result={nav.getResult().name} sim_s={took:.1f} "
          f"true_stop_error_cm={100 * math.hypot(at[0] - st['x'], at[1] - st['y']):.1f} "
          f"recoveries={recoveries}", flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

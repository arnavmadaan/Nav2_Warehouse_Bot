"""Run warehouse missions: drive AMR-0 to a list of named stations with Nav2.

    ros2 run amr_mission mission_runner --mission restock_A
    ros2 run amr_mission mission_runner --all --csv results.csv

Stations come from config/shelves.yaml (made by design/build_warehouse.py), missions from
config/missions.yaml. For every stop it logs one CSV row:
result, attempts, time, distance driven, and how far from the station the robot stopped
(as AMCL sees it: a real robot has no ground truth).

If a stop fails, it clears the costmaps and, if the blocked-aisle memory layer is running,
asks it to forget too (a remembered blockage may have been moved where the robot can't see
it; if it is still there, the robot will see it again). Then it tries once more. If that fails too, it skips the stop and carries on with the mission.
"""
import argparse
import csv
import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from std_srvs.srv import Empty

FORGET = '/global_costmap/blocked_aisle_layer/forget'

FIELDS = ['time', 'mission', 'stop', 'station', 'result', 'attempts', 'duration_s',
          'distance_m', 'stop_error_cm', 'heading_error_deg', 'recoveries', 'note']


def load_stations(stations_file=None, missions_file=None):
    config = os.path.join(get_package_share_directory('amr_mission'), 'config')
    with open(stations_file or os.path.join(config, 'shelves.yaml')) as f:
        stations = yaml.safe_load(f)['stations']
    with open(missions_file or os.path.join(config, 'missions.yaml')) as f:
        missions = yaml.safe_load(f)['missions']
    for name, stops in missions.items():
        missing = [s for s in stops if s not in stations]
        if missing:
            raise ValueError(f'mission {name} names unknown stations: {missing}')
    return stations, missions


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionRunner:
    def __init__(self, nav, stations, timeout=180.0, retries=1, on_arrival=None):
        self.nav, self.stations = nav, stations
        self.timeout, self.retries = timeout, retries
        self.on_arrival = on_arrival          # optional check at each stop -> (ok, note)
        self.amcl = None
        self.odom = None
        self.travelled = 0.0
        nav.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl, 10)
        nav.create_subscription(Odometry, 'odometry/filtered', self._on_odom, 20)
        self.forget = nav.create_client(Empty, FORGET)

    def _on_amcl(self, msg):
        self.amcl = msg.pose.pose

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        if self.odom is not None:
            self.travelled += math.hypot(p.x - self.odom[0], p.y - self.odom[1])
        self.odom = (p.x, p.y)

    def now(self):
        return self.nav.get_clock().now().nanoseconds / 1e9

    def goal(self, station):
        s = self.stations[station]
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(s['x']), float(s['y'])
        p.pose.orientation.z = math.sin(math.radians(s['yaw']) / 2)
        p.pose.orientation.w = math.cos(math.radians(s['yaw']) / 2)
        return p

    def forget_memory(self):
        """Ask the blocked-aisle memory layer to forget. False if it isn't running."""
        if not self.forget.wait_for_service(timeout_sec=0.5):
            return False
        future = self.forget.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self.nav, future, timeout_sec=2.0)
        return future.done()

    def drive(self, station):
        """One attempt. Returns (TaskResult, recoveries)."""
        self.nav.goToPose(self.goal(station))
        start, recoveries = self.now(), 0
        while not self.nav.isTaskComplete():
            fb = self.nav.getFeedback()
            if fb:
                recoveries = max(recoveries, fb.number_of_recoveries)
            if self.now() - start > self.timeout:
                self.nav.cancelTask()
        return self.nav.getResult(), recoveries

    def visit(self, mission, index, station):
        start, dist0 = self.now(), self.travelled
        result, attempts, recoveries, note = TaskResult.UNKNOWN, 0, 0, ''
        while attempts <= self.retries:
            attempts += 1
            result, rec = self.drive(station)
            recoveries += rec
            if result == TaskResult.SUCCEEDED:
                break
            note = f'attempt {attempts} {result.name.lower()}'
            self.nav.clearAllCostmaps()
            if self.forget_memory():
                note += ', memory cleared'
        for _ in range(10):
            rclpy.spin_once(self.nav, timeout_sec=0.05)
        s, err, head = self.stations[station], '', ''
        if self.amcl is not None:
            err = round(100 * math.hypot(self.amcl.position.x - s['x'], self.amcl.position.y - s['y']), 1)
            head = round(math.degrees(math.remainder(
                yaw_of(self.amcl.orientation) - math.radians(s['yaw']), 2 * math.pi)), 1)
        result_name = result.name
        if result == TaskResult.SUCCEEDED and self.on_arrival:
            check_ok, check_note = self.on_arrival(station)
            note = '; '.join(x for x in (note, check_note) if x)
            if not check_ok:
                result_name = 'WRONG_STATION'
        row = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), mission=mission, stop=index,
                   station=station, result=result_name, attempts=attempts,
                   duration_s=round(self.now() - start, 1),
                   distance_m=round(self.travelled - dist0, 2), stop_error_cm=err,
                   heading_error_deg=head, recoveries=recoveries, note=note)
        self.nav.get_logger().info(
            f"{mission} stop {index} {station}: {row['result']} in {row['duration_s']} s, "
            f"{row['distance_m']} m, {err} cm from the station {('(' + note + ')') if note else ''}")
        return row

    def run(self, mission, stops):
        self.nav.get_logger().info(f'mission {mission}: {" -> ".join(stops)}')
        return [self.visit(mission, i, st) for i, st in enumerate(stops, 1)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--mission', action='append', help='mission name (repeatable)')
    ap.add_argument('--all', action='store_true', help='run every mission in the file')
    ap.add_argument('--stations', help='stations file (default: the installed shelves.yaml)')
    ap.add_argument('--missions', help='missions file (default: the installed missions.yaml)')
    ap.add_argument('--csv', default='mission_log.csv', help='where to append results')
    ap.add_argument('--timeout', type=float, default=180.0, help='seconds allowed per attempt')
    ap.add_argument('--retries', type=int, default=1)
    ap.add_argument('--check-labels', action='store_true',
                    help='at shelf stations, read the ArUco label with the mast camera')
    ap.add_argument('--label-images', metavar='DIR',
                    help='with --check-labels: save what the camera saw at each check')
    ap.add_argument('--clear-between', action='store_true',
                    help='clear the costmaps before each mission (forgets old obstacles)')
    ap.add_argument('--start', type=float, nargs=3, metavar=('X', 'Y', 'YAW_DEG'),
                    help='tell AMCL where the robot starts (default: it already knows)')
    args, ros_args = ap.parse_known_args(argv)

    stations, missions = load_stations(args.stations, args.missions)
    names = list(missions) if args.all else (args.mission or [])
    if not names:
        ap.error('give --mission NAME or --all')
    for n in names:
        if n not in missions:
            ap.error(f'unknown mission {n}; known: {", ".join(missions)}')

    rclpy.init(args=ros_args)
    nav = BasicNavigator(node_name='mission_runner')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    on_arrival = None
    if args.check_labels:
        from amr_mission.marker_check import MarkerCheck
        checker = MarkerCheck(nav, save_dir=args.label_images)

        def on_arrival(station):
            marker = stations[station].get('marker')
            return (True, '') if marker is None else checker.check(marker, station)
    runner = MissionRunner(nav, stations, args.timeout, args.retries, on_arrival)
    if args.start:
        x, y, yaw = args.start
        nav.setInitialPose(runner_goal_pose(nav, x, y, yaw))
        nav.waitUntilNav2Active(localizer='amcl')     # also waits for AMCL's first pose
    else:
        # AMCL already has a pose (set_initial_pose in nav2_params.yaml, or from earlier
        # driving). Only wait for the nodes to be up, not for a new initial pose.
        nav.waitUntilNav2Active(localizer='robot_localization')
        nav._waitForNodeToActivate('amcl')

    new = not os.path.exists(args.csv)
    rows = []
    with open(args.csv, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        for name in names:
            if args.clear_between:
                nav.clearAllCostmaps()
            for row in runner.run(name, missions[name]):
                w.writerow(row)
                f.flush()
                rows.append(row)
    ok = sum(r['result'] == 'SUCCEEDED' for r in rows)
    nav.get_logger().info(f'done: {ok}/{len(rows)} stops succeeded; log in {args.csv}')
    rclpy.shutdown()


def runner_goal_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


if __name__ == '__main__':
    main()

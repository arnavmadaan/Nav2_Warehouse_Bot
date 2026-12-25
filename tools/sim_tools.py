"""Shared helpers for the test and evaluation scripts in tools/.

They talk to a running simulation: drive the robot, read where it really is
(Gazebo's ground truth), read where it thinks it is (TF), and move things around.
"""
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from geometry import OUTLINE, clearance, world_boxes  # noqa: F401  (re-exported)

WORLD = os.environ.get('AMR_WORLD', 'warehouse')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.remainder(a - b, 2 * math.pi)


def gz(*args, timeout=10):
    return subprocess.run(['gz', *args], capture_output=True, text=True, timeout=timeout).stdout


def gz_service(name, reqtype, req, reptype='gz.msgs.Boolean'):
    return gz('service', '-s', f'/world/{WORLD}/{name}', '--reqtype', reqtype,
              '--reptype', reptype, '--timeout', '5000', '--req', req)


def truth(names=('amr',)):
    """Exact pose (x, y, yaw) of models, straight from the simulator."""
    out = gz('topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/dynamic_pose/info')
    poses = {}
    for block in out.split('pose {')[1:]:
        m = re.search(r'name: "(.*?)"', block)
        if not m or m[1] not in names:
            continue
        def get(section, key):
            part = block.split(section + ' {')[1].split('}')[0] if section + ' {' in block else ''
            v = re.search(rf'\b{key}: (\S+)', part)
            return float(v[1]) if v else 0.0
        qz, qw = get('orientation', 'z'), get('orientation', 'w')
        poses[m[1]] = (get('position', 'x'), get('position', 'y'), 2 * math.atan2(qz, qw))
    return poses if len(names) > 1 else poses.get(names[0])


def teleport(x, y, yaw, name='amr', z=0.02):
    """Pick a model up and put it somewhere else (the robot doesn't feel it move)."""
    return gz_service('set_pose', 'gz.msgs.Pose',
                      f'name: "{name}" position {{x: {x} y: {y} z: {z}}} '
                      f'orientation {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')


def spawn_box(name, x, y, size=(0.5, 0.5, 0.8), yaw=0.0, color='0.85 0.35 0.1'):
    sx, sy, sz = size
    geo = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
    sdf = (f"<sdf version='1.10'><model name='{name}'><static>true</static>"
           f"<pose>{x} {y} {sz / 2} 0 0 {yaw}</pose><link name='l'>"
           f"<collision name='c'>{geo}</collision><visual name='v'>{geo}"
           f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>"
           f"</visual></link></model></sdf>")
    return gz_service('create', 'gz.msgs.EntityFactory', f'sdf: "{sdf}"')


def remove(name):
    return gz_service('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')


class Robot:
    """A small ROS node for driving AMR-0 and reading its estimates."""

    def __init__(self, name='amr_test'):
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(
            name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.odom = None
        self.scan = None
        self.closest = math.inf          # nearest laser reading since last reset
        self.node.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 20)
        self.node.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.tf = Buffer()
        self._listener = TransformListener(self.tf, self.node)

    def _on_odom(self, m):
        self.odom = m

    def _on_scan(self, m):
        self.scan = m
        self.closest = min(self.closest, min(m.ranges))

    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def spin(self, seconds=0.0):
        end = time.time() + seconds
        rclpy.spin_once(self.node, timeout_sec=0.01)
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def sim_sleep(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_ready(self, need_map=False, timeout=90):
        start = time.time()
        while time.time() - start < timeout:
            self.spin(0.1)
            ok = self.odom and self.scan and (not need_map or self.map_pose())
            if ok:
                return True
        sys.exit(f'not ready after {timeout} s: odom {bool(self.odom)} scan {bool(self.scan)} '
                 f'map pose {self.map_pose()}')

    def pose_in(self, frame):
        try:
            t = self.tf.lookup_transform(frame, 'base_footprint', rclpy.time.Time()).transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation)
        except Exception:
            return None

    def map_pose(self):
        return self.pose_in('map')

    def odom_pose(self):
        p = self.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def cmd(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub.publish(m)

    def go(self, v, w, seconds):
        end = self.now() + seconds
        while self.now() < end:
            self.cmd(v, w)
            rclpy.spin_once(self.node, timeout_sec=0.01)
        self.cmd(0, 0)

    def stop(self, seconds=0.8):
        self.go(0, 0, seconds)

    def drive_to(self, x, y, pose_fn=None, vmax=0.5, tol=0.1, timeout=120):
        """Simple point-and-go driver. Steers using pose_fn (default: the map pose)."""
        pose_fn = pose_fn or self.map_pose
        end = self.now() + timeout
        while self.now() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            p = pose_fn()
            if p is None:
                continue
            dx, dy = x - p[0], y - p[1]
            d = math.hypot(dx, dy)
            if d < tol:
                break
            e = angle_diff(math.atan2(dy, dx), p[2])
            self.cmd(0 if abs(e) > 0.35 else min(vmax, 0.2 + d), max(-0.9, min(0.9, 2.0 * e)))
        self.cmd(0, 0)

    def error_to_truth(self, est):
        t = truth()
        return math.hypot(est[0] - t[0], est[1] - t[1]), math.degrees(angle_diff(est[2], t[2])), t


class TruthStream:
    """Ground-truth robot pose, streamed from Gazebo in the background (much faster than
    calling `gz topic` once per reading). `pose` is (x, y, yaw) or None. If `on_pose` is
    given it is called with (simulation time, x, y, yaw) for every reading.

    Reads `gz topic -e` text output: the ROS bridge's TFMessage conversion drops model
    names, so the robot can't be picked out of it."""

    def __init__(self, node=None, model='amr', on_pose=None):
        import threading
        self.model, self.pose, self.on_pose = model, None, on_pose
        self.proc = subprocess.Popen(
            ['gz', 'topic', '-e', '-t', f'/world/{WORLD}/dynamic_pose/info'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
            start_new_session=True)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        mine, section, v, stamp = False, None, {}, {}
        for line in self.proc.stdout:
            line = line.strip()
            if line.startswith('name:'):
                mine, v = line == f'name: "{self.model}"', {}
            elif line.startswith(('sec:', 'nsec:')):
                k, val = line.split(':', 1)
                stamp[k] = int(val)
            elif line == 'header {':
                stamp = {}
            elif not mine:
                continue
            elif line in ('position {', 'orientation {'):
                section = line[0]
            elif line == '}':
                if section == 'o':
                    qz, qw = v.get('oz', 0.0), v.get('ow', 1.0)
                    self.pose = (v.get('px', 0.0), v.get('py', 0.0), 2 * math.atan2(qz, qw))
                    mine = False
                    if self.on_pose:
                        self.on_pose(stamp.get('sec', 0) + stamp.get('nsec', 0) * 1e-9, *self.pose)
                section = None
            elif section and ':' in line:
                k, val = line.split(':', 1)
                v[section + k.strip()] = float(val)

    def close(self):
        import signal
        os.killpg(self.proc.pid, signal.SIGTERM)

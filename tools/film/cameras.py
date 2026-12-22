#!/usr/bin/env python3
"""Film the simulation from fixed cameras placed in the Gazebo world.

    python3 tools/film/cameras.py OUT_DIR top [angle] [--hz 15]

Each camera's frames are saved as OUT_DIR/<camera>/00000.jpg ... until the
program is stopped (Ctrl+C or SIGTERM). Frames are taken in simulation time,
so the video plays at true speed even if the computer ran slower than real time.
Turn the frames into a video with tools/film/encode.sh.

Cameras:
    top    straight down over the whole warehouse
    angle  high corner view of the whole warehouse
"""
import math
import os
import signal
import subprocess
import sys
import threading

import rclpy
from PIL import Image as Picture
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

WORLD = os.environ.get('AMR_WORLD', 'warehouse')
VIEWS = {  # eye (x, y, z), target (x, y, z), field of view in degrees
    'top':   ((5.2, -0.4, 40.0), (5.2, -0.3999, 0.0), 26.5),
    'angle': ((-5.4, -9.2, 9.6), (4.7, -0.7, 0.0), 60),
}
SIZE = (1280, 720)


def gz_service(name, reqtype, req):
    return subprocess.run(
        ['gz', 'service', '-s', f'/world/{WORLD}/{name}', '--reqtype', reqtype,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
        capture_output=True, text=True).stdout


def camera_sdf(name, eye, target, fov, hz):
    d = [b - a for a, b in zip(eye, target)]
    yaw = math.atan2(d[1], d[0])
    pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    return (f"<sdf version='1.10'><model name='{name}'><static>true</static>"
            f"<pose>{eye[0]} {eye[1]} {eye[2]} 0 {pitch} {yaw}</pose><link name='l'>"
            f"<sensor name='c' type='camera'><topic>film/{name}</topic>"
            f"<update_rate>{hz}</update_rate><always_on>true</always_on><camera>"
            f"<horizontal_fov>{math.radians(fov)}</horizontal_fov>"
            f"<image><width>{SIZE[0]}</width><height>{SIZE[1]}</height><format>R8G8B8</format>"
            f"<anti_aliasing>4</anti_aliasing></image><clip><near>0.05</near><far>80</far></clip>"
            f"</camera></sensor></link></model></sdf>")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    hz = int(sys.argv[sys.argv.index('--hz') + 1]) if '--hz' in sys.argv else 15
    out, names = args[0], [a for a in args[1:] if not a.isdigit()]
    rclpy.init()
    node = rclpy.create_node('film_cameras',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    count, bridges = {}, []
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())

    def saver(name):
        os.makedirs(os.path.join(out, name), exist_ok=True)
        count[name] = 0

        def save(msg):
            Picture.frombytes('RGB', (msg.width, msg.height), bytes(msg.data)).save(
                os.path.join(out, name, '%05d.jpg' % count[name]), quality=92)
            count[name] += 1
        return save

    for name in names:
        eye, target, fov = VIEWS[name]
        gz_service('create', 'gz.msgs.EntityFactory',
                   f'sdf: "{camera_sdf(name, eye, target, fov, hz)}"')
        bridges.append(subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
             f'/film/{name}@sensor_msgs/msg/Image[gz.msgs.Image',
             '--ros-args', '-p', 'lazy:=false'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True))
        node.create_subscription(Image, f'/film/{name}', saver(name), 30)

    print('filming', names, flush=True)
    while not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.05)
    for b in bridges:
        os.killpg(b.pid, signal.SIGTERM)
    for name in names:
        gz_service('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')
    print('frames', count, flush=True)


if __name__ == '__main__':
    main()

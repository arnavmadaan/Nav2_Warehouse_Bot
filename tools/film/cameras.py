#!/usr/bin/env python3
"""Film the simulation from fixed cameras placed in the Gazebo world.

    python3 tools/film/cameras.py OUT_DIR top [angle] [--hz 15]

Each camera's frames are saved as OUT_DIR/<camera>/00000.jpg ... until the
program is stopped (Ctrl+C or SIGTERM). Frames are taken in simulation time,
so the video plays at true speed even if the computer ran slower than real time.
Turn the frames into a video with tools/film/encode.sh.

Cameras placed in the world:
    top       straight down over the whole warehouse
    angle     high corner view of the whole warehouse
    aisle_a1  low, at the east end of aisle A1, looking down it
    aisle_a3  low, at the west end of narrow aisle A3, looking down it
    charge    low, beside the charging bays
    in_bays   above the inbound bays
    hero_low  ground level, in the open area by the start
Cameras that ride along with the robot (only exist when the sim was started with
AMR_FILM=true, see amr_sim.urdf.xacro): chase, lead, crane, profile, pov (the robot's
camera, at film resolution).

--hd records the world cameras at 1920x1080 instead of 1280x720.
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
    'aisle_a1': ((11.3, 2.8, 0.45), (3.0, 2.8, 0.6), 38),
    'aisle_a3': ((1.2, -2.5, 0.45), (9.0, -2.5, 0.5), 40),
    'charge':   ((0.8, -3.2, 0.7), (-1.6, -4.4, 0.3), 50),
    'in_bays':  ((1.2, 0.2, 1.4), (-1.7, 2.6, 0.2), 55),
    'hero_low': ((2.0, -1.6, 0.25), (0.0, 0.0, 0.4), 45),
}
ROBOT_CAMS = ('chase', 'lead', 'crane', 'profile', 'pov')
SIZE = (1920, 1080) if '--hd' in sys.argv else (1280, 720)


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
    world_cams = [n for n in names if n not in ROBOT_CAMS]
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

        stamps = open(os.path.join(out, name, 'stamps.txt'), 'w')

        def save(msg):
            Picture.frombytes('RGB', (msg.width, msg.height), bytes(msg.data)).save(
                os.path.join(out, name, '%05d.jpg' % count[name]), quality=92)
            s = msg.header.stamp
            stamps.write(f'{count[name]} {s.sec + s.nanosec * 1e-9:.3f}\n')
            stamps.flush()
            count[name] += 1
        return save

    for name in names:
        if name not in ROBOT_CAMS:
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
    for name in world_cams:
        gz_service('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')
    print('frames', count, flush=True)


if __name__ == '__main__':
    main()

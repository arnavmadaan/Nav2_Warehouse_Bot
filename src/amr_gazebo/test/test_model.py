"""The simulated robot must agree with its controller settings and sensor design.
Runs xacro on the real files, so a typo in either breaks this test, not the robot."""
import os
import subprocess
import xml.etree.ElementTree as ET

import yaml

PKG = os.path.join(os.path.dirname(__file__), '..')
SRC = os.path.join(PKG, '..')


def expand():
    # The model uses $(find amr_description); point xacro at the source tree.
    env = dict(os.environ)
    out = subprocess.run(['xacro', os.path.join(PKG, 'urdf', 'amr_sim.urdf.xacro')],
                         capture_output=True, text=True, env=env, check=True).stdout
    return ET.fromstring(out)


def controllers():
    with open(os.path.join(PKG, 'config', 'controllers.yaml')) as f:
        return yaml.safe_load(f)['diff_drive_controller']['ros__parameters']


def test_wheels_match_controller():
    robot, ctrl = expand(), controllers()
    joints = {j.get('name'): j for j in robot.findall('joint')}   # robot joints, not ros2_control's
    left = [float(v) for v in joints['left_wheel_joint'].find('origin').get('xyz').split()]
    right = [float(v) for v in joints['right_wheel_joint'].find('origin').get('xyz').split()]
    assert abs((left[1] - right[1]) - ctrl['wheel_separation']) < 1e-6
    link = next(l for l in robot.iter('link') if l.get('name') == 'left_wheel_link')
    radius = float(link.find('collision/geometry/cylinder').get('radius'))
    assert abs(radius - ctrl['wheel_radius']) < 1e-6


def test_both_wheels_have_motors():
    robot = expand()
    control = robot.find('ros2_control')
    names = {j.get('name') for j in control.iter('joint')}
    assert names == {'left_wheel_joint', 'right_wheel_joint'}


def test_lidar_reads_every_half_degree():
    robot = expand()
    lidar = next(s for s in robot.iter('sensor') if s.get('type') == 'gpu_lidar')
    h = lidar.find('lidar/scan/horizontal')
    span = float(h.findtext('max_angle')) - float(h.findtext('min_angle'))
    samples = int(h.findtext('samples'))
    assert abs(span / (samples - 1) - 0.5 * 3.141592653589793 / 180) < 1e-9


def test_ekf_publishes_the_odom_link_not_the_controller():
    assert controllers()['enable_odom_tf'] is False
    with open(os.path.join(PKG, 'config', 'ekf.yaml')) as f:
        ekf = yaml.safe_load(f)['ekf_filter_node']['ros__parameters']
    assert ekf['publish_tf'] is True and ekf['world_frame'] == 'odom'

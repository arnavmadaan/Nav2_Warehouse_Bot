"""Everything: simulator, localization on the saved map, and Nav2 driving to goals.

    ros2 launch amr_navigation navigation.launch.py

Then click "Nav2 Goal" in RViz and pick a spot, or run a mission (amr_mission).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The Nav2 servers used here, in start-up order. Same as nav2_bringup, minus the route
# and docking servers, which this project doesn't use.
NAV_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    params = LaunchConfiguration('params')
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def nav2(package, executable, remappings=()):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=[params], remappings=tf + list(remappings))

    # Velocity commands pass through three nodes before reaching the wheels:
    # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
    #            -> collision_monitor -> cmd_vel -> diff_drive_controller
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'warehouse.yaml')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                              'params': params, 'map': LaunchConfiguration('map')}.items()),

        nav2('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_smoother', 'smoother_server'),
        nav2('nav2_planner', 'planner_server'),
        nav2('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_collision_monitor', 'collision_monitor'),
        nav2('nav2_bt_navigator', 'bt_navigator'),
        nav2('nav2_waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': NAV_NODES}]),
    ])

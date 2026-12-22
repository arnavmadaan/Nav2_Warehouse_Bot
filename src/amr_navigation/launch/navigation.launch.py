"""Everything: simulator, localization on the saved map, and Nav2 driving to goals.

    ros2 launch amr_navigation navigation.launch.py

    ros2 launch amr_navigation navigation.launch.py memory:=false   # stock Nav2 costmaps

Then click "Nav2 Goal" in RViz and pick a spot, or run a mission (amr_mission).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The Nav2 servers used here, in start-up order. Same as nav2_bringup, minus the route
# and docking servers, which this project doesn't use.
NAV_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']


def nav_nodes(context):
    share = get_package_share_directory('amr_navigation')
    params = [LaunchConfiguration('params').perform(context)]
    planner_params = list(params)
    if LaunchConfiguration('memory').perform(context).lower() in ('true', '1'):
        # The blocked-aisle memory layer lives in the global costmap (planner_server).
        planner_params.append(os.path.join(share, 'config', 'blocked_memory.yaml'))
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def nav2(package, executable, remappings=(), parameters=params):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=parameters, remappings=tf + list(remappings))

    # Velocity commands pass through three nodes before reaching the wheels:
    # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
    #            -> collision_monitor -> cmd_vel -> diff_drive_controller
    return [
        nav2('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_smoother', 'smoother_server'),
        nav2('nav2_planner', 'planner_server', parameters=planner_params),
        nav2('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_collision_monitor', 'collision_monitor'),
        nav2('nav2_bt_navigator', 'bt_navigator'),
        nav2('nav2_waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': NAV_NODES}]),
    ]


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    params = LaunchConfiguration('params')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('memory', default_value='false',
                              description='Use the blocked-aisle memory layer (amr_costmap_plugins)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                              'params': params, 'map': LaunchConfiguration('map')}.items()),

        OpaqueFunction(function=nav_nodes),
    ])

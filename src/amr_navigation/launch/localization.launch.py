"""Start the simulator and find the robot on the saved map (AMCL). No map making.

    ros2 launch amr_navigation localization.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    params = LaunchConfiguration('params')
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('sim', default_value='true', description='Start the simulator too'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('amr_gazebo'), 'launch', 'sim.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('sim'))),

        # Serves the saved map on /map.
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[params, {'yaml_filename': LaunchConfiguration('map')}],
             remappings=remap_tf, output='screen'),
        # Compares each laser scan with the map to work out where the robot is,
        # and publishes the map -> odom correction.
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[params], remappings=remap_tf, output='screen'),
        # Nav2 nodes start "unconfigured"; this brings them up in order.
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

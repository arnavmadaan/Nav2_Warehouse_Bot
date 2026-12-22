"""Start the simulator and draw a map while you drive the robot around.

Save the finished map with:
    ros2 run nav2_map_server map_saver_cli -f src/amr_navigation/maps/warehouse
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, file, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', file)),
        launch_arguments=arguments.items())


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('map_view', default_value='true', description='Open RViz with the map'),
        include('amr_gazebo', 'sim.launch.py', gui=LaunchConfiguration('gui'), rviz='false'),
        include('slam_toolbox', 'online_async_launch.py', use_sim_time='true',
                slam_params_file=os.path.join(share, 'config', 'slam.yaml')),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'mapping.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('map_view'))),
    ])

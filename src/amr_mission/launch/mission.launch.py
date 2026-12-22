"""One command for everything: simulator, localization, Nav2 and a mission.

    ros2 launch amr_mission mission.launch.py mission:=restock_A
    ros2 launch amr_mission mission.launch.py mission:=all gui:=false
    ros2 launch amr_mission mission.launch.py mission:=restock_A gui:=false rviz:=false stop_when_done:=true

The mission runner starts once Nav2 is up, runs the mission and writes mission_log.csv
in the current folder. Leave mission empty to start everything but send no mission.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def runner(context):
    mission = LaunchConfiguration('mission').perform(context)
    if not mission:
        return []
    args = ['--all'] if mission == 'all' else ['--mission', mission]
    args += ['--csv', LaunchConfiguration('csv').perform(context)]
    stop = LaunchConfiguration('stop_when_done').perform(context).lower() in ('true', '1')
    return [Node(package='amr_mission', executable='mission_runner', name='mission_runner',
                 output='screen', arguments=args, parameters=[{'use_sim_time': True}],
                 on_exit=Shutdown(reason='mission finished') if stop else None)]


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('amr_navigation'), 'launch', 'navigation.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='', description='mission name, "all", or empty'),
        DeclareLaunchArgument('csv', default_value='mission_log.csv'),
        DeclareLaunchArgument('stop_when_done', default_value='false',
                              description='close everything when the mission ends (for headless runs)'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav),
                                 launch_arguments={'gui': LaunchConfiguration('gui'),
                                                   'rviz': LaunchConfiguration('rviz')}.items()),
        OpaqueFunction(function=runner),
    ])

"""Everything: simulator, localization on the saved map, and Nav2 driving to goals.

    ros2 launch amr_navigation navigation.launch.py

    ros2 launch amr_navigation navigation.launch.py memory:=true   # remember blocked aisles
    ros2 launch amr_navigation navigation.launch.py zones:=true    # obey no-go and slow zones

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


# Serve the zone masks. Started before the rest, so the costmaps never run without them.
ZONE_NODES = ['keepout_mask_server', 'keepout_info_server', 'speed_mask_server', 'speed_info_server']


def is_on(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def nav_nodes(context):
    share = get_package_share_directory('amr_navigation')
    params = [LaunchConfiguration('params').perform(context)]
    config = lambda name: os.path.join(share, 'config', name)  # noqa: E731
    memory, zones = is_on(context, 'memory'), is_on(context, 'zones')
    # Later files win. The global costmap lives in planner_server, the local one in controller_server.
    controller_params, planner_params = list(params), list(params)
    if memory:
        planner_params.append(config('blocked_memory.yaml'))
    if zones:
        controller_params.append(config('zones.yaml'))
        planner_params.append(config('zones.yaml'))
    if memory and zones:
        planner_params.append(config('zones_and_memory.yaml'))
    # AMR-0's own behaviour tree and the nodes it uses (added to Nav2's built-in ones).
    tree = os.path.join(get_package_share_directory('amr_bt_nodes'), 'behavior_trees', 'amr_navigate.xml')
    bt_params = params + [{'default_nav_to_pose_bt_xml': tree, 'plugin_lib_names': ['amr_bt_nodes']}]
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def nav2(package, executable, remappings=(), parameters=params):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=parameters, remappings=tf + list(remappings))

    # Velocity commands pass through three nodes before reaching the wheels:
    # controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
    #            -> collision_monitor -> cmd_vel -> diff_drive_controller
    zone_nodes = []
    for kind in ('keepout', 'speed') if zones else ():
        mask = os.path.join(share, 'maps', f'{kind}_mask.yaml')
        zone_nodes += [
            Node(package='nav2_map_server', executable='map_server', name=f'{kind}_mask_server', output='screen',
                 parameters=[config('zones.yaml'), {'yaml_filename': mask}], remappings=tf),
            Node(package='nav2_map_server', executable='costmap_filter_info_server', name=f'{kind}_info_server',
                 output='screen', parameters=[config('zones.yaml')], remappings=tf)]

    return zone_nodes + [
        nav2('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')], controller_params),
        nav2('nav2_smoother', 'smoother_server'),
        nav2('nav2_planner', 'planner_server', parameters=planner_params),
        nav2('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        nav2('nav2_collision_monitor', 'collision_monitor'),
        nav2('nav2_bt_navigator', 'bt_navigator', parameters=bt_params),
        nav2('nav2_waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': (ZONE_NODES if zones else []) + NAV_NODES}]),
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
        DeclareLaunchArgument('zones', default_value='false',
                              description='Obey the no-go and slow zones (config/zone_areas.yaml)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                              'params': params, 'map': LaunchConfiguration('map')}.items()),

        OpaqueFunction(function=nav_nodes),
    ])

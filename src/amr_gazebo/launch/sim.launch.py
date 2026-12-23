"""Start Gazebo, put the robot in it, and switch its motors on."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('amr_gazebo')
    model = os.path.join(share, 'urdf', 'amr_sim.urdf.xacro')
    world = PathJoinSubstitution([share, 'worlds', [LaunchConfiguration('world'), '.sdf']])
    controllers = os.path.join(share, 'config', 'controllers.yaml')
    # AMR_FILM=true adds ride-along cameras for filming (see tools/film/cameras.py).
    description = ParameterValue(
        Command(['xacro ', model, ' film:=', EnvironmentVariable('AMR_FILM', default_value='false')]),
        value_type=str)

    # 1. The simulator (physics only) and its window, as two separate programs.
    server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-s -r --headless-rendering -v1 ', world],
                          'on_exit_shutdown': 'true'}.items())
    window = ExecuteProcess(cmd=['gz', 'sim', '-g', '-v1'],
                            condition=IfCondition(LaunchConfiguration('gui')))

    # 2. Share Gazebo's clock and sensor readings with ROS.
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                             '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                             '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'])

    # The camera gets its own "lazy" bridge: Gazebo only renders it while a ROS node listens.
    camera_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
                         arguments=['/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'],
                         parameters=[{'lazy': True}])

    # 3. Publish the robot model, then drop the robot into the world.
    state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher',
                           parameters=[{'robot_description': description, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'amr', '-z', '0.02'])

    # 4. Once the robot is in, start its controllers.
    joint_states = Node(package='controller_manager', executable='spawner',
                        arguments=['joint_state_broadcaster'])
    drive = Node(package='controller_manager', executable='spawner',
                 arguments=['diff_drive_controller', '--param-file', controllers,
                            '--controller-ros-args',
                            '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
                            '-r /diff_drive_controller/odom:=/odom'])

    # 5. Blend the wheels and the motion sensor into one position estimate.
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
               parameters=[os.path.join(share, 'config', 'ekf.yaml')])

    # 6. RViz: what the robot itself knows, next to Gazebo's "real" world.
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(share, 'rviz', 'sim.rviz')],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        # Gazebo's programs find each other over the network. With Docker or a VPN running,
        # they can pick different network cards and never meet; keep them on this computer.
        SetEnvironmentVariable('GZ_IP', os.environ.get('GZ_IP', '127.0.0.1')),
        DeclareLaunchArgument('world', default_value='warehouse',
                              description='World to load: warehouse or empty'),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open the RViz window'),
        server, window, bridge, camera_bridge, state_publisher, spawn, ekf,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joint_states])),
        RegisterEventHandler(OnProcessExit(target_action=joint_states, on_exit=[drive])),
        RegisterEventHandler(OnProcessExit(target_action=drive, on_exit=[rviz])),
    ])

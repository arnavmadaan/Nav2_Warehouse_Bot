"""Show the robot model in RViz, with sliders to spin the wheels. No simulator."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('amr_description')
    model = os.path.join(share, 'urdf', 'amr.urdf.xacro')
    rviz_config = os.path.join(share, 'rviz', 'display.rviz')
    description = ParameterValue(Command(['xacro ', model]), value_type=str)

    return LaunchDescription([
        # Reads the model and publishes where each part is.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        # The slider window: pretends to be the wheel motors.
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        # The 3D view.
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
    ])

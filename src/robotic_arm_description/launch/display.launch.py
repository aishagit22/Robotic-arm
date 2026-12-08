from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_path
import os


def generate_launch_description():

    package_path = get_package_share_path('robotic_arm_description')
    urdf_file = os.path.join(package_path, 'urdf', 'robotic_arm.urdf')

    robot_description = ParameterValue(
        Command(['cat ', urdf_file]),
        value_type=str
    )

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        )
    ])

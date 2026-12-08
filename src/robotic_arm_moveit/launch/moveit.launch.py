import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf = os.path.join(
        get_package_share_directory('robotic_arm_description'),
        'urdf', 'robotic_arm.urdf')

    config = (
        MoveItConfigsBuilder('robotic_arm', package_name='robotic_arm_moveit')
        .robot_description(file_path=urdf)
        .robot_description_semantic(file_path='config/robotic_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    sim = {'use_sim_time': True}
    rviz_file = os.path.join(
        get_package_share_directory('robotic_arm_moveit'),
        'config', 'moveit.rviz')

    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group',
             output='screen', parameters=[config.to_dict(), sim]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', rviz_file],
             parameters=[config.robot_description,
                         config.robot_description_semantic,
                         config.robot_description_kinematics,
                         config.planning_pipelines,
                         config.joint_limits, sim]),
    ])

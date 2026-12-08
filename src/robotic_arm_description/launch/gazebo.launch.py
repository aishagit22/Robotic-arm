from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_path
import os


def generate_launch_description():

    package_path = get_package_share_path('robotic_arm_description')
    urdf_file = os.path.join(package_path, 'urdf', 'robotic_arm.urdf')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            '/opt/ros/humble/share/ros_gz_sim/launch/gz_sim.launch.py'
        ),
        launch_arguments={
            'gz_args': '-r shapes.sdf'
        }.items()
    )

    with open(urdf_file) as f:
        urdf = f.read().replace(
            'CONTROLLERS_YAML',
            os.path.join(package_path, 'config', 'controllers.yaml'))
    robot_description = ParameterValue(urdf, value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-topic', '/robot_description',
                    '-name', 'robotic_arm',
                    '-x', '2',
                    '-y', '0',
                    '-z', '0.0355',
                    '-world', 'shapes'
                ],
                output='screen'
            )
        ]
    )

    spawn_joint_state_broadcaster = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    '--controller-manager',
                    '/controller_manager'
                ],
                output='screen'
            )
        ]
    )

    spawn_arm_controller = TimerAction(
        period=16.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'arm_controller',
                    '--controller-manager',
                    '/controller_manager'
                ],
                output='screen'
            )
        ]
    )

    spawn_gripper_controller = TimerAction(
        period=20.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            arguments=['gripper_controller',
                       '--controller-manager', '/controller_manager'],
            output='screen')]
    )

    return LaunchDescription([
        gazebo_launch,
        robot_state_publisher,
        spawn_robot,
        spawn_joint_state_broadcaster,
        spawn_arm_controller,
        spawn_gripper_controller
    ])

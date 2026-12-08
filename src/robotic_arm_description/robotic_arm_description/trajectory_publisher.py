#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class TrajectoryPublisher(Node):

    def __init__(self):
        super().__init__('trajectory_publisher')

        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.get_logger().info('Trajectory Publisher is ready!')

    def move_arm(self, positions):

        msg = JointTrajectory()

        msg.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 3

        msg.points.append(point)

        self.publisher.publish(msg)
        self.get_logger().info(f'Movement command sent: {positions}')


def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryPublisher()

    node.move_arm([0.0, 0.5, -0.5, 0.0])

    rclpy.spin_once(node, timeout_sec=1.0)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

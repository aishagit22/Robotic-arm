#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory


class HardwareBridge(Node):

    def __init__(self):
        super().__init__('hardware_bridge')

        self.subscription = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10
        )

        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        self.get_logger().info('Hardware Bridge is ready!')

    def trajectory_callback(self, msg):

        if not msg.points:
            return

        positions = msg.points[-1].positions

        for name, angle in zip(msg.joint_names, positions):

            if name in self.joint_names:

                degrees = angle * 180.0 / 3.14159265359

                servo_angle = max(0, min(180, degrees + 90))

                self.get_logger().info(
                    f'{name}: {angle:.2f} rad -> {servo_angle:.1f} degrees'
                )


def main(args=None):

    rclpy.init(args=args)

    node = HardwareBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Send joint trajectories to a microcontroller over USB serial.

Without a board it still runs and only prints the lines it would send.
"""
import math

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
FINGER = 'left_finger_joint'
CLOSED_M = 0.018                 # finger position when closed
GRIP_OPEN, GRIP_CLOSED = 90, 40  # servo degrees, tune on the real gripper


def clamp(value):
    return int(round(max(0, min(180, value))))


class HardwareBridge(Node):

    def __init__(self):
        super().__init__('hardware_bridge')
        port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.angles = {name: 90 for name in ARM}
        self.serial = None
        try:
            import serial
            self.serial = serial.Serial(port, 115200, timeout=0,
                                        write_timeout=1)
            self.get_logger().info(f'Connected to {port}')
        except Exception as error:
            self.get_logger().warn(f'No board, print-only mode ({error})')
        self.create_subscription(
            JointTrajectory, '/arm_controller/joint_trajectory',
            self.on_arm, 10)
        self.create_subscription(
            JointTrajectory, '/gripper_controller/joint_trajectory',
            self.on_gripper, 10)

    def duration_ms(self, point):
        t = point.time_from_start
        return int(t.sec * 1000 + t.nanosec / 1e6)

    def send(self, line):
        self.get_logger().info(f'Send: {line}')
        if self.serial:
            try:
                self.serial.reset_input_buffer()
                self.serial.write((line + '\n').encode())
            except Exception as error:
                self.get_logger().error(f'Serial write failed: {error}')

    def on_arm(self, msg):
        if not msg.points:
            return
        point = msg.points[-1]
        for name, rad in zip(msg.joint_names, point.positions):
            if name in self.angles:
                self.angles[name] = clamp(math.degrees(rad) + 90)
        values = ','.join(str(self.angles[n]) for n in ARM)
        self.send(f'A,{values},{self.duration_ms(point)}')

    def on_gripper(self, msg):
        if not msg.points or FINGER not in msg.joint_names:
            return
        point = msg.points[-1]
        fraction = point.positions[list(msg.joint_names).index(FINGER)] / CLOSED_M
        degrees = clamp(GRIP_OPEN + fraction * (GRIP_CLOSED - GRIP_OPEN))
        self.send(f'G,{degrees},{self.duration_ms(point)}')


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

#!/usr/bin/env python3

import tkinter as tk
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmGUI(Node):

    def __init__(self):
        super().__init__('arm_gui')

        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.root = tk.Tk()
        self.root.title("Robotic Arm Control")

        self.joint_limits = [
            (-1.57, 1.57),
            (-1.57, 1.57),
            (-1.57, 1.57),
            (-1.57, 1.57)
        ]

        self.sliders = []

        for i, (lower, upper) in enumerate(self.joint_limits):

            tk.Label(
                self.root,
                text=f"Joint {i+1}"
            ).pack()

            slider = tk.Scale(
                self.root,
                from_=lower,
                to=upper,
                resolution=0.01,
                orient=tk.HORIZONTAL,
                length=350
            )

            slider.pack()
            self.sliders.append(slider)

        tk.Button(
            self.root,
            text="Move Arm",
            command=self.send_command
        ).pack()

        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def send_command(self):

        msg = JointTrajectory()

        msg.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        point = JointTrajectoryPoint()

        point.positions = [
            slider.get() for slider in self.sliders
        ]

        point.time_from_start.sec = 3

        msg.points.append(point)

        self.publisher.publish(msg)

        self.get_logger().info(
            f"Command sent: {point.positions}"
        )

    def close(self):
        self.root.destroy()
        rclpy.shutdown()


def main(args=None):

    rclpy.init(args=args)

    node = ArmGUI()

    try:
        node.root.mainloop()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()

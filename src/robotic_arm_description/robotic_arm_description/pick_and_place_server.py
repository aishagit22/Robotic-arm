#!/usr/bin/env python3
import math
import threading
import time

import rclpy
from arm_interfaces.action import PickAndPlace
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from kinematics import forward, inverse

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
FINGERS = ['left_finger_joint', 'right_finger_joint']
OPEN, CLOSED = 0.0, 0.018


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__('pick_and_place_server')
        group = ReentrantCallbackGroup()
        self.joints = {}
        self.busy = False
        self.lock = threading.Lock()
        self.arm_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.create_subscription(
            JointState, '/joint_states', self.on_joints, 10,
            callback_group=group)
        self.server = ActionServer(
            self, PickAndPlace, '/pick_and_place', self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        self.get_logger().info('Pick-and-place server ready')

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_goal(self, _):
        with self.lock:
            if self.busy or not all(j in self.joints for j in ARM + FINGERS):
                self.get_logger().warn('Rejected: busy or no /joint_states')
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def send(self, publisher, names, positions, seconds):
        point = JointTrajectoryPoint(positions=[float(p) for p in positions])
        point.time_from_start.sec = seconds
        publisher.publish(JointTrajectory(joint_names=names, points=[point]))

    def feedback(self, handle, status, distance):
        handle.publish_feedback(PickAndPlace.Feedback(
            status=status, distance=int(round(distance))))

    def distance_mm(self, target):
        current = forward([self.joints[j] for j in ARM])
        return 1000.0 * math.dist(current, target)

    def move(self, handle, status, target, q):
        self.send(self.arm_pub, ARM, q, 3)
        end = time.monotonic() + 20.0
        while rclpy.ok() and time.monotonic() < end:
            if handle.is_cancel_requested:
                self.send(self.arm_pub, ARM,
                          [self.joints[j] for j in ARM], 1)
                return False
            distance = self.distance_mm(target)
            self.feedback(handle, status, distance)
            if distance < 10.0:
                return True
            time.sleep(0.2)
        self.get_logger().error('Arm did not reach the target in time')
        return False

    def grip(self, handle, status, position):
        self.send(self.grip_pub, FINGERS, [position, position], 1)
        end = time.monotonic() + 4.0
        while rclpy.ok() and time.monotonic() < end:
            if handle.is_cancel_requested:
                return False
            self.feedback(handle, status, 0)
            if all(abs(self.joints[f] - position) < 0.002 for f in FINGERS):
                break
            time.sleep(0.2)
        return True

    def execute(self, handle):
        try:
            p = handle.request.pick_pose.position
            d = handle.request.drop_pose.position
            pick, drop = (p.x, p.y, p.z), (d.x, d.y, d.z)
            q_pick, q_drop = inverse(*pick), inverse(*drop)
            if q_pick is None or q_drop is None:
                self.get_logger().error('Target is unreachable')
                handle.abort()
                return PickAndPlace.Result(success=False)

            ok = (self.grip(handle, 0, OPEN)
                  and self.move(handle, 0, pick, q_pick)
                  and self.grip(handle, 1, CLOSED)
                  and self.move(handle, 2, drop, q_drop)
                  and self.grip(handle, 3, OPEN))

            if ok:
                handle.succeed()
            elif handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return PickAndPlace.Result(success=ok)
        finally:
            self.busy = False


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

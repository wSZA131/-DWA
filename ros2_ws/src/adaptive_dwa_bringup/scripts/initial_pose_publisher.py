#!/usr/bin/env python3
"""Publish a coarse /initialpose so that AMCL starts at the scenario spawn pose."""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPosePublisher(Node):

    def __init__(self):
        super().__init__('initial_pose_publisher')
        self.declare_parameter('x', 0.9)
        self.declare_parameter('y', 0.9)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('repetitions', 5)
        self.declare_parameter('period', 1.0)

        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.yaw = float(self.get_parameter('yaw').value)
        self.remaining = int(self.get_parameter('repetitions').value)
        period = float(self.get_parameter('period').value)

        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.timer = self.create_timer(period, self.timer_callback)

    def timer_callback(self) -> None:
        if self.remaining <= 0:
            self.timer.cancel()
            return
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.06
        self.publisher.publish(message)
        self.remaining -= 1


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

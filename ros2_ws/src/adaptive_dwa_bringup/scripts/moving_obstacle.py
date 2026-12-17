#!/usr/bin/env python3
"""Drive the Gazebo dynamic obstacle along a patrolling line.

The obstacle model uses the gz VelocityControl system, so a constant world
frame velocity is commanded on /dynamic_obstacle/cmd_vel. The scenario JSON
produced by tools/generate_assets.py defines the patrol segment and speed,
which keeps the simulated encounter reproducible and identical to the offline
benchmark.
"""

import json
import os

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist


class MovingObstacle(Node):

    def __init__(self):
        super().__init__('moving_obstacle')
        self.declare_parameter('scenario_file', '')
        self.declare_parameter('pose_topic', '/dynamic_obstacle/pose')
        self.declare_parameter('cmd_topic', '/dynamic_obstacle/cmd_vel')
        self.declare_parameter('speed', 0.4)
        self.declare_parameter('y_min', 2.2)
        self.declare_parameter('y_max', 7.8)

        self.speed = float(self.get_parameter('speed').value)
        self.y_min = float(self.get_parameter('y_min').value)
        self.y_max = float(self.get_parameter('y_max').value)
        self.enabled = self.load_scenario(self.get_parameter('scenario_file').value)
        if not self.enabled:
            self.get_logger().info(
                'scenario has no dynamic obstacle, the driver stays idle')

        self.direction = 1.0
        self.position = None

        self.publisher = self.create_publisher(
            Twist, self.get_parameter('cmd_topic').value, 10)
        self.subscription = self.create_subscription(
            PoseStamped, self.get_parameter('pose_topic').value, self.pose_callback, 10)
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info(
            f'patrolling y in [{self.y_min:.2f}, {self.y_max:.2f}] at {self.speed:.2f} m/s')

    def load_scenario(self, path: str) -> bool:
        if not path or not os.path.isfile(path):
            return True
        with open(path, 'r', encoding='utf-8') as handle:
            scenario = json.load(handle)
        obstacle = scenario.get('obstacle')
        if not obstacle:
            return False
        self.speed = float(obstacle.get('speed', self.speed))
        self.y_min = float(obstacle.get('y_min', self.y_min))
        self.y_max = float(obstacle.get('y_max', self.y_max))
        return True

    def pose_callback(self, msg: PoseStamped) -> None:
        self.position = msg.pose.position

    def timer_callback(self) -> None:
        if not self.enabled:
            return
        command = Twist()
        if self.position is not None:
            y = self.position.y
            if y >= self.y_max:
                self.direction = -1.0
            elif y <= self.y_min:
                self.direction = 1.0
        command.linear.y = self.speed * self.direction
        self.publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = MovingObstacle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Publish a monotonic /clock for the simulation.

Gazebo publishes /clock at the physics rate; after bridging, samples arrive
slightly out of order (we measured ~15 % of them going back by 1 ms). tf2's
Buffer clears its whole cache whenever it sees the node clock move backwards,
which in practice destroys map->odom lookups and makes Nav2 fail at random.

This node re-publishes the bridged clock at a fixed rate and clamps it to be
non-decreasing, which is all that ``use_sim_time`` requires.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from rosgraph_msgs.msg import Clock


class ClockFilter(Node):

    def __init__(self):
        super().__init__('clock_filter')
        self.declare_parameter('input_topic', '/clock_gz')
        self.declare_parameter('output_topic', '/clock')
        self.declare_parameter('publish_rate', 50.0)

        best_effort = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        clock_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT)

        self.latest = None
        self.last_published_ns = 0
        self.subscription = self.create_subscription(
            Clock, self.get_parameter('input_topic').value, self.callback, best_effort)
        self.publisher = self.create_publisher(
            Clock, self.get_parameter('output_topic').value, clock_qos)

        rate = float(self.get_parameter('publish_rate').value)
        self.timer = self.create_timer(1.0 / rate, self.publish)

    def callback(self, msg: Clock) -> None:
        self.latest = msg

    def publish(self) -> None:
        if self.latest is None:
            return
        stamp_ns = self.latest.clock.sec * 1_000_000_000 + self.latest.clock.nanosec
        if stamp_ns < self.last_published_ns:
            stamp_ns = self.last_published_ns
        self.last_published_ns = stamp_ns

        message = Clock()
        message.clock.sec = stamp_ns // 1_000_000_000
        message.clock.nanosec = stamp_ns % 1_000_000_000
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ClockFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

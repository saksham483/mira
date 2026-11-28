#!/usr/bin/env python3
"""
Controls Docker Frame Echo Node (Domain 20)
Receives camera frames from Zenoh bridge on Domain 20, records the reception timestamp,
and echoes the frame back to Perception docker on /camera/latency_echo across Zenoh.
"""

import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy


class ControlsEchoNode(Node):
    def __init__(self, topic, echo_topic, mode='raw'):
        super().__init__('controls_echo_node')
        self.topic = topic
        self.echo_topic = echo_topic
        self.mode = mode

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        msg_type = CompressedImage if mode == 'compressed' else Image
        self.pub = self.create_publisher(msg_type, self.echo_topic, qos)
        self.sub = self.create_subscription(msg_type, self.topic, self.on_frame, qos)

        self.count = 0
        self.get_logger().info(f"Controls Echo Node active: {self.topic} -> {self.echo_topic} (Domain 20)")

    def on_frame(self, msg):
        recv_ctrl_ns = time.time_ns()
        self.count += 1

        # Append controls receive timestamp to frame_id
        meta = msg.header.frame_id
        msg.header.frame_id = f"{meta}:{recv_ctrl_ns}"

        self.pub.publish(msg)
        if self.count % 60 == 0:
            self.get_logger().info(f"Controls received & echoed {self.count} frames across Zenoh")


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/camera/image_raw')
    parser.add_argument('--echo-topic', default='/camera/latency_echo')
    parser.add_argument('--mode', choices=['raw', 'compressed'], default='raw')
    args = parser.parse_args()

    rclpy.init()
    node = ControlsEchoNode(args.topic, args.echo_topic, args.mode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

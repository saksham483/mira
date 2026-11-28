#!/usr/bin/env python3
"""
Camera Frame Subscriber (Controls Docker - Domain 20)
Receives camera frames from perception docker across Zenoh bridge
and calculates detailed transmission latency, jitter, throughput, and packet loss statistics.
"""

import argparse
import csv
import json
import os
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage


class CameraSubscriber(Node):
    def __init__(self, topic, mode, expected_count, timeout, csv_path, json_path):
        super().__init__('camera_latency_subscriber')
        self.topic_name = topic
        self.mode = mode
        self.expected_count = expected_count
        self.timeout = timeout
        self.csv_path = csv_path
        self.json_path = json_path

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        msg_type = CompressedImage if self.mode == 'compressed' else Image
        self.subscription = self.create_subscription(
            msg_type,
            self.topic_name,
            self.listener_callback,
            qos
        )

        self.records = []
        self.last_seq = -1
        self.dropped_frames = 0
        self.out_of_order = 0
        self.total_bytes = 0
        self.start_recv_time = None
        self.last_recv_time = None
        self.last_msg_monotonic = None

        self.get_logger().info(
            f"Listening on '{self.topic_name}' (Domain 20). "
            f"Expecting up to {self.expected_count} frames (timeout={self.timeout}s)..."
        )

        # Timeout checker timer
        self.check_timer = self.create_timer(1.0, self.check_timeout)

    def listener_callback(self, msg):
        recv_ns = time.time_ns()
        recv_mono = time.monotonic()
        self.last_msg_monotonic = recv_mono

        if self.start_recv_time is None:
            self.start_recv_time = recv_mono
            self.get_logger().info("First frame received across Zenoh bridge!")

        # Parse seq and send_ns from frame_id
        meta = msg.header.frame_id
        seq = None
        send_ns = None
        if ':' in meta:
            try:
                parts = meta.split(':')
                seq = int(parts[0])
                send_ns = int(parts[1])
            except (ValueError, IndexError):
                pass

        # Also parse ROS header stamp
        ros_stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

        # Primary latency using kernel wall-clock time
        if send_ns is not None:
            latency_ms = (recv_ns - send_ns) / 1_000_000.0
        else:
            latency_ms = (recv_ns - ros_stamp_ns) / 1_000_000.0

        ros_latency_ms = (recv_ns - ros_stamp_ns) / 1_000_000.0

        # Payload size
        payload_size = len(msg.data)
        self.total_bytes += payload_size

        # Sequence and loss tracking
        if seq is not None:
            if self.last_seq >= 0:
                diff = seq - self.last_seq
                if diff > 1:
                    self.dropped_frames += (diff - 1)
                elif diff <= 0:
                    self.out_of_order += 1
            self.last_seq = seq
        else:
            seq = len(self.records)

        # Inter-frame arrival time (jitter)
        inter_arrival_ms = 0.0
        if self.last_recv_time is not None:
            inter_arrival_ms = (recv_mono - self.last_recv_time) * 1000.0
        self.last_recv_time = recv_mono

        record = {
            'seq': seq,
            'send_ns': send_ns if send_ns else ros_stamp_ns,
            'recv_ns': recv_ns,
            'latency_ms': latency_ms,
            'ros_latency_ms': ros_latency_ms,
            'inter_arrival_ms': inter_arrival_ms,
            'payload_bytes': payload_size
        }
        self.records.append(record)

        count = len(self.records)
        if count % 30 == 0 or count == 1:
            recent = self.records[-30:] if count >= 30 else self.records
            avg_recent_lat = sum(r['latency_ms'] for r in recent) / len(recent)
            elapsed = recv_mono - self.start_recv_time
            current_fps = count / elapsed if elapsed > 0 else 0
            self.get_logger().info(
                f"Frames: {count:4d} | Latency: {latency_ms:6.2f} ms (avg 30: {avg_recent_lat:6.2f} ms) | "
                f"Rate: {current_fps:5.1f} FPS | Dropped: {self.dropped_frames}"
            )

        if self.expected_count > 0 and count >= self.expected_count:
            self.finish()

    def check_timeout(self):
        if self.last_msg_monotonic is not None:
            silence = time.monotonic() - self.last_msg_monotonic
            if silence >= self.timeout:
                self.get_logger().info(f"No message received for {silence:.1f}s (timeout). Finalizing...")
                self.finish()

    def finish(self):
        self.check_timer.cancel()
        count = len(self.records)
        if count == 0:
            self.get_logger().warn("No frames received before shutdown.")
            sys.exit(1)

        latencies = [r['latency_ms'] for r in self.records]
        ros_latencies = [r['ros_latency_ms'] for r in self.records]
        # Skip the first inter_arrival since it's 0.0
        inter_arrivals = [r['inter_arrival_ms'] for r in self.records[1:]] if count > 1 else [0.0]

        elapsed_sec = self.last_recv_time - self.start_recv_time if count > 1 else 0.001
        fps = count / elapsed_sec if elapsed_sec > 0 else 0.0
        mb_total = self.total_bytes / (1024 * 1024)
        throughput_mbps = (self.total_bytes * 8) / (elapsed_sec * 1_000_000) if elapsed_sec > 0 else 0.0
        throughput_mbs = self.total_bytes / (elapsed_sec * 1024 * 1024) if elapsed_sec > 0 else 0.0

        total_sent = self.last_seq + 1 if self.last_seq >= 0 else count
        delivery_rate = (count / total_sent * 100.0) if total_sent > 0 else 100.0

        summary = {
            'topic': self.topic_name,
            'mode': self.mode,
            'frames_received': count,
            'frames_expected': self.expected_count,
            'frames_sent_detected': total_sent,
            'dropped_frames': self.dropped_frames,
            'out_of_order_frames': self.out_of_order,
            'delivery_rate_percent': round(delivery_rate, 2),
            'duration_sec': round(elapsed_sec, 3),
            'actual_fps': round(fps, 2),
            'total_mbytes': round(mb_total, 2),
            'payload_per_frame_kb': round(self.records[0]['payload_bytes'] / 1024, 2),
            'throughput_mb_s': round(throughput_mbs, 2),
            'throughput_mbps': round(throughput_mbps, 2),
            'latency_ms': {
                'min': round(float(np.min(latencies)), 3),
                'max': round(float(np.max(latencies)), 3),
                'mean': round(float(np.mean(latencies)), 3),
                'median': round(float(np.median(latencies)), 3),
                'std_dev': round(float(np.std(latencies)), 3),
                'p90': round(float(np.percentile(latencies, 90)), 3),
                'p95': round(float(np.percentile(latencies, 95)), 3),
                'p99': round(float(np.percentile(latencies, 99)), 3)
            },
            'inter_arrival_ms': {
                'min': round(float(np.min(inter_arrivals)), 3),
                'max': round(float(np.max(inter_arrivals)), 3),
                'mean': round(float(np.mean(inter_arrivals)), 3),
                'median': round(float(np.median(inter_arrivals)), 3),
                'std_dev': round(float(np.std(inter_arrivals)), 3)
            }
        }

        # Print report
        print("\n" + "=" * 60)
        print("     ZENOH BRIDGE CAMERA TRANSMISSION LATENCY REPORT      ")
        print("=" * 60)
        print(f"Topic:                 {summary['topic']}")
        print(f"Frame Payload Size:    {summary['payload_per_frame_kb']:.1f} KB")
        print(f"Frames Received:       {summary['frames_received']} / {summary['frames_sent_detected']} ({summary['delivery_rate_percent']}%)")
        print(f"Dropped Frames:        {summary['dropped_frames']}")
        print(f"Transmission Duration: {summary['duration_sec']:.2f} s")
        print(f"Effective Frame Rate:  {summary['actual_fps']:.2f} FPS")
        print(f"Throughput:            {summary['throughput_mb_s']:.2f} MB/s ({summary['throughput_mbps']:.2f} Mbps)")
        print("-" * 60)
        print("ONE-WAY LATENCY (ms):")
        print(f"  Min:                 {summary['latency_ms']['min']:.3f} ms")
        print(f"  Mean (Average):      {summary['latency_ms']['mean']:.3f} ms")
        print(f"  Median (P50):        {summary['latency_ms']['median']:.3f} ms")
        print(f"  90th Percentile:     {summary['latency_ms']['p90']:.3f} ms")
        print(f"  95th Percentile:     {summary['latency_ms']['p95']:.3f} ms")
        print(f"  99th Percentile:     {summary['latency_ms']['p99']:.3f} ms")
        print(f"  Max:                 {summary['latency_ms']['max']:.3f} ms")
        print(f"  Jitter (StdDev):     {summary['latency_ms']['std_dev']:.3f} ms")
        print("-" * 60)
        print("INTER-ARRIVAL JITTER (ms):")
        print(f"  Mean Interval:       {summary['inter_arrival_ms']['mean']:.3f} ms")
        print(f"  Interval StdDev:     {summary['inter_arrival_ms']['std_dev']:.3f} ms")
        print("=" * 60 + "\n")

        # Save CSV
        if self.csv_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)), exist_ok=True)
            with open(self.csv_path, 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=['seq', 'send_ns', 'recv_ns', 'latency_ms', 'ros_latency_ms', 'inter_arrival_ms', 'payload_bytes'])
                writer.writeheader()
                writer.writerows(self.records)
            self.get_logger().info(f"Detailed CSV saved to {self.csv_path}")

        # Save JSON
        if self.json_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.json_path)), exist_ok=True)
            with open(self.json_path, 'w') as f:
                json.dump(summary, f, indent=2)
            self.get_logger().info(f"Summary JSON saved to {self.json_path}")

        sys.exit(0)


def main():
    parser = argparse.ArgumentParser(description="Zenoh Camera Latency Subscriber")
    parser.add_argument('--topic', default='/camera/image_raw')
    parser.add_argument('--mode', choices=['raw', 'compressed'], default='raw')
    parser.add_argument('--count', type=int, default=300)
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument('--csv', default='')
    parser.add_argument('--json', default='')
    args = parser.parse_args()

    rclpy.init()
    node = CameraSubscriber(
        topic=args.topic,
        mode=args.mode,
        expected_count=args.count,
        timeout=args.timeout,
        csv_path=args.csv,
        json_path=args.json
    )
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        node.get_logger().info("Subscriber stopped by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

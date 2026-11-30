#!/usr/bin/env python3
"""
Camera Frame Publisher (Perception Docker - Domain 10)
Publishes real or synthetic camera frames over ROS 2 topic.
"""

import argparse
import array
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage


class CameraPublisher(Node):
    def __init__(self, mode, topic, width, height, fps, count, device_id, quality=80):
        super().__init__('camera_latency_publisher')
        self.mode = mode
        self.topic_name = topic
        self.width = width
        self.height = height
        self.fps = fps
        self.max_count = count
        self.device_id = device_id
        self.quality = quality

        # Use RELIABLE QoS matching zenoh-bridge-ros2dds default
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        if self.mode == 'compressed':
            self.publisher_ = self.create_publisher(CompressedImage, self.topic_name, qos)
        else:
            self.publisher_ = self.create_publisher(Image, self.topic_name, qos)

        self.cap = None
        if self.mode == 'webcam':
            import cv2
            self.cv2 = cv2
            self.cap = cv2.VideoCapture(self.device_id)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap.set(cv2.CAP_PROP_FPS, self.fps)
            if not self.cap.isOpened():
                self.get_logger().error(f"Cannot open webcam /dev/video{self.device_id}")
                sys.exit(1)
            actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            self.width, self.height = actual_w, actual_h
            self.get_logger().info(f"Opened webcam /dev/video{self.device_id} at {self.width}x{self.height}")
        elif self.mode == 'compressed':
            import cv2
            self.cv2 = cv2
            # Create synthetic test pattern
            self.synth_frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
            cv2.rectangle(self.synth_frame, (10, 10), (self.width - 10, self.height - 10), (0, 255, 0), 3)
            _, encoded = cv2.imencode('.jpg', self.synth_frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
            self.compressed_bytes = encoded.tobytes()
        else:
            # Synthetic animated test pattern
            import cv2
            self.cv2 = cv2
            self.ball_x = 50
            self.ball_y = 50
            self.ball_dx = 8
            self.ball_dy = 6

        self.seq = 0
        self.sent_bytes = 0
        self.start_time = None
        self.target_interval = 1.0 / self.fps

        time.sleep(1.0)
        self.get_logger().info(
            f"Starting publication: mode={self.mode}, topic={self.topic_name}, "
            f"res={self.width}x{self.height}, fps={self.fps}, max_frames={self.max_count}"
        )

    def run(self):
        self.start_time = time.time()
        next_time = self.start_time

        while rclpy.ok():
            if self.max_count > 0 and self.seq >= self.max_count:
                break

            t_now_ns = time.time_ns()
            ros_stamp = self.get_clock().now().to_msg()
            frame_id_meta = f"{self.seq}:{t_now_ns}"

            if self.mode == 'webcam':
                ret, frame = self.cap.read()
                if not ret:
                    self.get_logger().warn("Webcam read failed")
                    continue
                msg = Image()
                msg.header.stamp = ros_stamp
                msg.header.frame_id = frame_id_meta
                msg.height = frame.shape[0]
                msg.width = frame.shape[1]
                msg.encoding = "bgr8"
                msg.is_bigendian = 0
                msg.step = frame.shape[1] * 3
                arr = array.array('B')
                arr.frombytes(frame.tobytes())
                msg.data = arr
                payload_size = len(msg.data)
            elif self.mode == 'compressed':
                msg = CompressedImage()
                msg.header.stamp = ros_stamp
                msg.header.frame_id = frame_id_meta
                msg.format = "jpeg"
                msg.data = self.compressed_bytes
                payload_size = len(msg.data)
            else:
                # Render animated test frame with high-precision timecode and moving graphics
                frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
                # Draw subtle grid
                for gx in range(0, self.width, 80):
                    self.cv2.line(frame, (gx, 0), (gx, self.height), (35, 35, 35), 1)
                for gy in range(0, self.height, 80):
                    self.cv2.line(frame, (0, gy), (self.width, gy), (35, 35, 35), 1)

                # Update bouncing ball
                self.ball_x += self.ball_dx
                self.ball_y += self.ball_dy
                if self.ball_x <= 25 or self.ball_x >= self.width - 25:
                    self.ball_dx = -self.ball_dx
                if self.ball_y <= 25 or self.ball_y >= self.height - 25:
                    self.ball_dy = -self.ball_dy

                self.cv2.circle(frame, (self.ball_x, self.ball_y), 24, (0, 230, 255), -1)
                self.cv2.circle(frame, (self.ball_x, self.ball_y), 26, (255, 255, 255), 2)

                # Draw timecode and sequence
                t_str = time.strftime("%H:%M:%S", time.localtime(t_now_ns / 1e9))
                millis = int((t_now_ns % 1_000_000_000) / 1_000_000)
                timecode = f"{t_str}.{millis:03d}"
                self.cv2.putText(frame, "PERCEPTION TEST FEED (D10)", (20, 45), self.cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 120), 2)
                self.cv2.putText(frame, f"TIMECODE: {timecode}", (20, 85), self.cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                self.cv2.putText(frame, f"FRAME SEQ: #{self.seq}", (20, 125), self.cv2.FONT_HERSHEY_SIMPLEX, 0.8, (180, 220, 255), 2)

                msg = Image()
                msg.header.stamp = ros_stamp
                msg.header.frame_id = frame_id_meta
                msg.height = self.height
                msg.width = self.width
                msg.encoding = "bgr8"
                msg.is_bigendian = 0
                msg.step = self.width * 3
                arr = array.array('B')
                arr.frombytes(frame.tobytes())
                msg.data = arr
                payload_size = len(msg.data)

            self.publisher_.publish(msg)
            self.seq += 1
            self.sent_bytes += payload_size

            if self.seq % 30 == 0:
                elapsed = time.time() - self.start_time
                actual_fps = self.seq / elapsed if elapsed > 0 else 0
                mb_sent = self.sent_bytes / (1024 * 1024)
                self.get_logger().info(
                    f"Published frame {self.seq}/{self.max_count} ({payload_size / 1024:.1f} KB/frame) | "
                    f"Rate: {actual_fps:.2f} FPS | Total: {mb_sent:.2f} MB"
                )

            # Accurate rate throttling
            next_time += self.target_interval
            sleep_duration = next_time - time.time()
            if sleep_duration > 0:
                time.sleep(sleep_duration)

        self.finish()

    def finish(self):
        elapsed = time.time() - self.start_time if self.start_time else 0.001
        fps = self.seq / elapsed
        mb = self.sent_bytes / (1024 * 1024)
        mbps = (self.sent_bytes * 8) / (elapsed * 1_000_000)
        self.get_logger().info(
            f"=== PUBLISHER COMPLETED ===\n"
            f"Total Frames Sent: {self.seq}\n"
            f"Total Bytes Sent: {mb:.2f} MB\n"
            f"Elapsed Time: {elapsed:.2f} s\n"
            f"Average Send Rate: {fps:.2f} FPS\n"
            f"Average Throughput: {mbps:.2f} Mbps ({mb / elapsed:.2f} MB/s)"
        )
        if self.cap is not None:
            self.cap.release()
        time.sleep(0.5)
        sys.exit(0)


def main():
    parser = argparse.ArgumentParser(description="Zenoh Camera Latency Publisher")
    parser.add_argument('--mode', choices=['synthetic', 'webcam', 'compressed'], default='synthetic')
    parser.add_argument('--topic', default='/camera/image_raw')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=30.0)
    parser.add_argument('--count', type=int, default=300)
    parser.add_argument('--device', type=int, default=0)
    parser.add_argument('--quality', type=int, default=80)
    args = parser.parse_args()

    rclpy.init()
    node = CameraPublisher(
        mode=args.mode,
        topic=args.topic,
        width=args.width,
        height=args.height,
        fps=args.fps,
        count=args.count,
        device_id=args.device,
        quality=args.quality
    )
    try:
        node.run()
    except SystemExit:
        pass
    except KeyboardInterrupt:
        node.get_logger().info("Publisher stopped by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
Live Side-by-Side Camera Viewer (Perception Docker - Domain 10)
Captures camera frames, transmits them to Controls Docker (Domain 20) via Zenoh bridge,
receives the echoed frame back from Controls Docker, and displays both feeds side-by-side
with real-time one-way latency, round-trip time, and synchronization HUD.
Also hosts an HTTP MJPEG stream on port 8088.
"""

import argparse
import array
import collections
import http.server
import os
import socketserver
import sys
import threading
import time
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage


class SideBySideCameraNode(Node):
    def __init__(self, mode, topic, echo_topic, width, height, fps, device_id, web_port=8088, enable_gui=True):
        super().__init__('side_by_side_camera_node')
        self.mode = mode
        self.topic = topic
        self.echo_topic = echo_topic
        self.width = width
        self.height = height
        self.fps = fps
        self.device_id = device_id
        self.web_port = web_port
        self.enable_gui = enable_gui

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        msg_type = CompressedImage if mode == 'compressed' else Image
        self.pub = self.create_publisher(msg_type, self.topic, qos)
        self.sub = self.create_subscription(msg_type, self.echo_topic, self.on_echo_frame, qos)

        # Thread synchronization
        self.lock = threading.Lock()
        self.latest_source_frame = None
        self.latest_echo_frame = None

        self.seq = 0
        self.last_echo_seq = -1
        self.dropped_count = 0
        self.recent_one_way = collections.deque(maxlen=60)
        self.recent_rtt = collections.deque(maxlen=60)
        self.cur_one_way_ms = 0.0
        self.cur_rtt_ms = 0.0

        self.fps_source_counter = collections.deque(maxlen=30)
        self.fps_echo_counter = collections.deque(maxlen=30)

        self.paused = False
        self.running = True
        self.latest_jpeg = None

        # Camera setup
        self.cap = None
        if self.mode == 'webcam':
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
            self.get_logger().info(f"Webcam opened at {self.width}x{self.height}")
        elif self.mode == 'synthetic':
            self.ball_x, self.ball_y = 50, 50
            self.ball_dx, self.ball_dy = 8, 6

        # Start web streamer
        if self.web_port > 0:
            self.web_thread = threading.Thread(target=self.start_web_server, daemon=True)
            self.web_thread.start()

    def on_echo_frame(self, msg):
        now_ns = time.time_ns()
        meta = msg.header.frame_id.split(':')
        seq = int(meta[0])
        send_ns = int(meta[1])
        recv_ctrl_ns = int(meta[2]) if len(meta) > 2 else send_ns

        one_way_ms = (recv_ctrl_ns - send_ns) / 1e6
        rtt_ms = (now_ns - send_ns) / 1e6

        # Unpack image
        if self.mode == 'compressed':
            np_arr = np.frombuffer(msg.data, np.uint8)
            img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        else:
            h, w = msg.height, msg.width
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            img = raw.reshape((h, w, 3))
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            img = img.copy()

        now_mono = time.monotonic()
        with self.lock:
            self.latest_echo_frame = img
            self.fps_echo_counter.append(now_mono)
            self.cur_one_way_ms = one_way_ms
            self.cur_rtt_ms = rtt_ms
            self.recent_one_way.append(one_way_ms)
            self.recent_rtt.append(rtt_ms)

            if self.last_echo_seq >= 0 and seq > self.last_echo_seq + 1:
                self.dropped_count += (seq - self.last_echo_seq - 1)
            self.last_echo_seq = seq

    def capture_frame(self):
        t_now_ns = time.time_ns()

        if self.mode == 'webcam':
            ret, frame = self.cap.read()
            if not ret:
                return None, t_now_ns
            return frame, t_now_ns
        else:
            # Synthetic animated pattern
            frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
            for gx in range(0, self.width, 80):
                cv2.line(frame, (gx, 0), (gx, self.height), (35, 35, 35), 1)
            for gy in range(0, self.height, 80):
                cv2.line(frame, (0, gy), (self.width, gy), (35, 35, 35), 1)

            self.ball_x += self.ball_dx
            self.ball_y += self.ball_dy
            if self.ball_x <= 25 or self.ball_x >= self.width - 25:
                self.ball_dx = -self.ball_dx
            if self.ball_y <= 25 or self.ball_y >= self.height - 25:
                self.ball_dy = -self.ball_dy

            cv2.circle(frame, (self.ball_x, self.ball_y), 24, (0, 230, 255), -1)
            cv2.circle(frame, (self.ball_x, self.ball_y), 26, (255, 255, 255), 2)

            t_str = time.strftime("%H:%M:%S", time.localtime(t_now_ns / 1e9))
            millis = int((t_now_ns % 1_000_000_000) / 1_000_000)
            cv2.putText(frame, "PERCEPTION TEST FEED", (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 120), 2)
            cv2.putText(frame, f"TIMECODE: {t_str}.{millis:03d}", (20, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            cv2.putText(frame, f"FRAME SEQ: #{self.seq}", (20, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (180, 220, 255), 2)
            return frame, t_now_ns

    def publish_frame(self, frame, t_send_ns):
        meta = f"{self.seq}:{t_send_ns}"
        ros_stamp = self.get_clock().now().to_msg()

        if self.mode == 'compressed':
            _, encoded = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            msg = CompressedImage()
            msg.header.stamp = ros_stamp
            msg.header.frame_id = meta
            msg.format = 'jpeg'
            msg.data = encoded.tobytes()
        else:
            msg = Image()
            msg.header.stamp = ros_stamp
            msg.header.frame_id = meta
            msg.height = frame.shape[0]
            msg.width = frame.shape[1]
            msg.encoding = 'bgr8'
            msg.step = frame.shape[1] * 3
            arr = array.array('B')
            arr.frombytes(frame.tobytes())
            msg.data = arr

        self.pub.publish(msg)
        self.seq += 1

    def get_fps(self, counter_deque):
        if len(counter_deque) < 2:
            return 0.0
        duration = counter_deque[-1] - counter_deque[0]
        return (len(counter_deque) - 1) / duration if duration > 0 else 0.0

    def render_side_by_side(self):
        with self.lock:
            src_frame = None if self.latest_source_frame is None else self.latest_source_frame.copy()
            echo_frame = None if self.latest_echo_frame is None else self.latest_echo_frame.copy()
            one_way = self.cur_one_way_ms
            rtt = self.cur_rtt_ms
            recent_ow = list(self.recent_one_way)
            fps_src = self.get_fps(self.fps_source_counter)
            fps_echo = self.get_fps(self.fps_echo_counter)
            echo_seq = self.last_echo_seq
            drops = self.dropped_count

        target_h, target_w = 480, 640
        placeholder = np.zeros((target_h, target_w, 3), dtype=np.uint8)
        cv2.putText(placeholder, "WAITING FOR ZENOH ECHO...", (100, target_h // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 80, 80), 2)

        panel_left = cv2.resize(src_frame, (target_w, target_h)) if src_frame is not None else placeholder.copy()
        panel_right = cv2.resize(echo_frame, (target_w, target_h)) if echo_frame is not None else placeholder.copy()

        # Left Header (Perception Source)
        cv2.rectangle(panel_left, (0, 0), (target_w, 42), (40, 25, 10), -1)
        cv2.putText(panel_left, "PERCEPTION DOCKER (Domain 10: Source)", (15, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2)
        cv2.putText(panel_left, f"Seq: #{self.seq} | {fps_src:.1f} FPS", (target_w - 210, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

        # Right Header (Controls Received)
        cv2.rectangle(panel_right, (0, 0), (target_w, 42), (10, 40, 20), -1)
        cv2.putText(panel_right, "CONTROLS DOCKER (Domain 20: via Zenoh)", (15, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (50, 255, 100), 2)
        cv2.putText(panel_right, f"Seq: #{echo_seq} | {fps_echo:.1f} FPS", (target_w - 210, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

        # Divider line
        divider = np.full((target_h, 4, 3), (80, 80, 80), dtype=np.uint8)
        combined = np.hstack([panel_left, divider, panel_right])

        # Bottom HUD
        total_w = combined.shape[1]
        bar_h = 75
        dash = np.zeros((bar_h, total_w, 3), dtype=np.uint8)
        cv2.rectangle(dash, (0, 0), (total_w, bar_h), (20, 20, 20), -1)
        cv2.line(dash, (0, 0), (total_w, 0), (70, 70, 70), 2)

        avg_ow = sum(recent_ow) / len(recent_ow) if recent_ow else 0.0
        p95_ow = float(np.percentile(recent_ow, 95)) if recent_ow else 0.0

        if one_way > 0:
            if one_way < 25.0:
                lat_color = (0, 255, 0)
                status_text = "STATUS: REAL-TIME (EXCELLENT)"
            elif one_way < 50.0:
                lat_color = (0, 220, 255)
                status_text = "STATUS: ACCEPTABLE (<50ms)"
            else:
                lat_color = (0, 50, 255)
                status_text = "STATUS: HIGH LATENCY"
        else:
            lat_color = (120, 120, 120)
            status_text = "STATUS: CONNECTING..."

        cv2.putText(dash, f"ONE-WAY LATENCY: {one_way:5.2f} ms", (20, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, lat_color, 2)
        cv2.putText(dash, f"Avg: {avg_ow:5.2f} ms | P95: {p95_ow:5.2f} ms | RTT: {rtt:5.2f} ms",
                    (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 180, 180), 1)

        cv2.putText(dash, status_text, (total_w // 2 - 120, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, lat_color, 2)
        cv2.putText(dash, "Zenoh Bridge: Domain 10 <-> Domain 20 (TCP 7447)", (total_w // 2 - 120, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (160, 160, 160), 1)

        cv2.putText(dash, f"Dropped: {drops} frames", (total_w - 280, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0) if drops == 0 else (0, 50, 255), 2)
        cv2.putText(dash, "[Q] Quit  [S] Save Frame  [Space] Pause", (total_w - 380, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (130, 130, 130), 1)

        final_frame = np.vstack([combined, dash])

        # Cache JPEG for web streamer
        ret, buf = cv2.imencode('.jpg', final_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ret:
            self.latest_jpeg = buf.tobytes()

        return final_frame

    def start_web_server(self):
        node_self = self

        class StreamingHandler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == '/':
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html')
                    self.end_headers()
                    html = """<!DOCTYPE html>
<html>
<head>
    <title>MIRA Live Zenoh Camera Stream</title>
    <style>
        body { background: #121212; color: #fff; font-family: sans-serif; text-align: center; margin: 0; padding: 20px; }
        h1 { color: #00d2ff; margin-bottom: 5px; }
        p { color: #aaa; margin-top: 0; }
        .box { max-width: 1284px; margin: 0 auto; border: 2px solid #333; border-radius: 8px; overflow: hidden; }
        img { width: 100%; display: block; }
    </style>
</head>
<body>
    <h1>MIRA Dual-Docker Live Camera Comparison</h1>
    <p>Left: <b>Perception (Domain 10 Source)</b> &nbsp;|&nbsp; Right: <b>Controls (Domain 20 via Zenoh Bridge)</b></p>
    <div class="box"><img src="/stream.mjpg" alt="Live Stream" /></div>
</body>
</html>"""
                    self.wfile.write(html.encode('utf-8'))
                elif self.path == '/stream.mjpg':
                    self.send_response(200)
                    self.send_header('Age', '0')
                    self.send_header('Cache-Control', 'no-cache, private')
                    self.send_header('Pragma', 'no-cache')
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                    self.end_headers()
                    try:
                        while node_self.running:
                            frame = node_self.latest_jpeg
                            if frame is not None:
                                self.wfile.write(b'--FRAME\r\n')
                                self.send_header('Content-Type', 'image/jpeg')
                                self.send_header('Content-Length', str(len(frame)))
                                self.end_headers()
                                self.wfile.write(frame)
                                self.wfile.write(b'\r\n')
                            time.sleep(0.033)
                    except Exception:
                        pass
                else:
                    self.send_error(404)

            def log_message(self, format, *args):
                pass

        class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
            daemon_threads = True

        try:
            server = ThreadedHTTPServer(('0.0.0.0', self.web_port), StreamingHandler)
            print(f"[Web Streamer] Live web stream at: http://localhost:{self.web_port}")
            server.serve_forever()
        except Exception as e:
            print(f"[Web Streamer] Could not bind to port {self.web_port}: {e}")

    def run(self):
        window_name = "MIRA - Live Zenoh Camera Bridge (Perception D10 vs Controls D20)"
        if self.enable_gui:
            cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)

        target_interval = 1.0 / self.fps
        next_frame_time = time.time()

        print("\n" + "=" * 70)
        print("   MIRA DUAL-DOCKER LIVE CAMERA VIEWER (PERCEPTION D10 <-> CONTROLS D20)")
        print("=" * 70)
        print(f"Source:                {self.mode.upper()}")
        print(f"Resolution:            {self.width}x{self.height} @ {self.fps} FPS")
        print(f"Perception -> Controls: {self.topic} (Domain 10 -> Domain 20)")
        print(f"Controls -> Perception: {self.echo_topic} (Domain 20 -> Domain 10)")
        if self.web_port > 0:
            print(f"Web Browser Stream:    http://localhost:{self.web_port}")
        print("Controls:              [Q]/[ESC] Exit  |  [S] Save Snapshot  |  [Space] Pause")
        print("=" * 70 + "\n")

        try:
            while self.running and rclpy.ok():
                # Spin incoming ROS messages
                rclpy.spin_once(self, timeout_sec=0.001)

                now = time.time()
                if now >= next_frame_time:
                    if not self.paused:
                        frame, t_send_ns = self.capture_frame()
                        if frame is not None:
                            with self.lock:
                                self.latest_source_frame = frame
                                self.fps_source_counter.append(time.monotonic())
                            self.publish_frame(frame, t_send_ns)

                    next_frame_time += target_interval

                combined_frame = self.render_side_by_side()

                if self.enable_gui:
                    cv2.imshow(window_name, combined_frame)
                    key = cv2.waitKey(1) & 0xFF
                    if key in [ord('q'), 27]:
                        break
                    elif key == ord('s'):
                        fname = f"zenoh_live_snapshot_{int(time.time())}.png"
                        cv2.imwrite(fname, combined_frame)
                        print(f"Saved snapshot to {fname}")
                    elif key == 32:
                        self.paused = not self.paused
                        print("Paused" if self.paused else "Resumed")
                else:
                    time.sleep(0.01)

        finally:
            self.running = False
            if self.cap is not None:
                self.cap.release()
            if self.enable_gui:
                cv2.destroyAllWindows()
            self.destroy_node()
            rclpy.shutdown()
            print("Live viewer closed cleanly.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['webcam', 'synthetic', 'compressed'], default='webcam')
    parser.add_argument('--topic', default='/camera/image_raw')
    parser.add_argument('--echo-topic', default='/camera/latency_echo')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--device', type=int, default=0)
    parser.add_argument('--web-port', type=int, default=8088)
    parser.add_argument('--no-gui', action='store_true')
    args = parser.parse_args()

    rclpy.init()
    node = SideBySideCameraNode(
        mode=args.mode,
        topic=args.topic,
        echo_topic=args.echo_topic,
        width=args.width,
        height=args.height,
        fps=args.fps,
        device_id=args.device,
        web_port=args.web_port,
        enable_gui=not args.no_gui
    )
    node.run()


if __name__ == '__main__':
    main()

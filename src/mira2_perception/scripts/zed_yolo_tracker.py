#!/usr/bin/env python3
"""
ZED 2i Underwater 3D Object Tracker + YOLOv11 TensorRT/ONNX (SAUVC, 60 FPS).

Coordinate frame (ROS 2 REP-103 FLU — matches 'zed_left_camera_frame'):
  +X = forward (depth ahead of left lens, metres)
  +Y = left    (metres)
  +Z = up      (metres)

Publishes (RELIABLE, KEEP_LAST=1 — freshest frame, compatible with QoS(10) subscribers):
  - /vision/detections     (vision_msgs/Detection2DArray) : Normalized [0..1] 2D boxes (for BT)
  - /vision/detections_3d  (vision_msgs/Detection3DArray) : 3D FLU centroids, sizes, track IDs
  - /vision/target_pose    (geometry_msgs/PoseStamped)    : Closest active (OK) target 3D pose
  - /zed/pose              (geometry_msgs/PoseStamped)    : Gravity-aligned VIO pose in 'odom'
  - /zed/velocity          (geometry_msgs/TwistStamped)   : Body-frame linear vel [m/s] & gyro [rad/s]
  - /zed/imu               (sensor_msgs/Imu)              : ZED 2i FLU IMU (accel [m/s^2], gyro [rad/s])
  - /zed/floor_altitude    (std_msgs/Float32)             : True vertical height above pool floor [m]
  - /zed/odom              (nav_msgs/Odometry)            : Optional (--publish-odom)

Subscribes (optional, used only when --surface-pressure-hpa is set):
  - /master/telemetry      (custom_msgs/Telemetry)        : Live water depth for reflection rejection

Debug & Pool-Testing Tools:
  - --debug-view rgb|rgbd  : Non-blocking TCP H.264 preview (rgbd = Left RGB | TURBO Depth Map)
  - --log-csv <path>       : Per-frame latency, VIO, depth, and detection CSV flight log
  - --roi-mask / --roi-crop-margins : Mask static chassis/bolts out of ZED depth & VIO
  - --class-vote-window N  : Per-track majority voting to prevent orange/red flare flicker
  - --enhance none|clahe|uw_wb : Optional YOLO-only underwater contrast/WB preprocessing
  - --record <file|dir/>   : Hardware SVO2 flight recorder with disk-space safety guard
"""

import argparse
from collections import Counter, deque
import csv
import datetime
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import pyzed.sl as sl
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from ultralytics import YOLO

from custom_msgs.msg import Telemetry
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    Detection3D,
    Detection3DArray,
    ObjectHypothesisWithPose,
)

try:
    from ament_index_python.packages import get_package_share_directory
    _PKG_SHARE = get_package_share_directory("mira2_perception")
except Exception:
    _PKG_SHARE = None


# ---------------------------------------------------------------------------
# Math, Color & Underwater YOLO Preprocessing Utilities
# ---------------------------------------------------------------------------

def get_color(class_id: int) -> Tuple[int, int, int]:
    """Deterministic BGR color per class ID without mutating global RNG."""
    rng = np.random.default_rng(int(class_id) + 42)
    c = rng.integers(60, 255, size=3)
    return int(c[0]), int(c[1]), int(c[2])


def quat_to_rot_matrix(q: np.ndarray) -> np.ndarray:
    """Convert unit quaternion [x, y, z, w] (body -> world) to 3x3 rotation matrix."""
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-9:
        return np.eye(3, dtype=np.float64)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
            [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def box_iou_xyxy(a: Tuple[int, int, int, int], b: Tuple[float, float, float, float]) -> float:
    ix1 = max(float(a[0]), float(b[0]))
    iy1 = max(float(a[1]), float(b[1]))
    ix2 = min(float(a[2]), float(b[2]))
    iy2 = min(float(a[3]), float(b[3]))
    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, float(a[2] - a[0])) * max(0.0, float(a[3] - a[1]))
    area_b = max(0.0, float(b[2] - b[0])) * max(0.0, float(b[3] - b[1]))
    denom = area_a + area_b - inter
    return inter / denom if denom > 0.0 else 0.0


def apply_underwater_enhance(img_bgr: np.ndarray, mode: str, clahe) -> np.ndarray:
    """
    Optional lightweight enhancement applied ONLY to YOLO input (never to ZED stereo/VIO).
    - clahe : mild CLAHE on LAB L-channel (boosts murky low-contrast edges)
    - uw_wb : clamped Gray-World white balance + mild CLAHE (recovers attenuated red channel)
    """
    if mode == "none":
        return img_bgr

    work = img_bgr
    if mode == "uw_wb":
        means = work.mean(axis=(0, 1))
        gray_mean = float(means.mean())
        gains = np.clip(gray_mean / np.maximum(means, 1.0), 0.6, 2.2).astype(np.float32)
        work = np.clip(work.astype(np.float32) * gains, 0, 255).astype(np.uint8)

    if mode in ("clahe", "uw_wb") and clahe is not None:
        lab = cv2.cvtColor(work, cv2.COLOR_BGR2LAB)
        l_ch, a_ch, b_ch = cv2.split(lab)
        l_ch = clahe.apply(l_ch)
        work = cv2.cvtColor(cv2.merge((l_ch, a_ch, b_ch)), cv2.COLOR_LAB2BGR)
    return work


# ---------------------------------------------------------------------------
# Non-Blocking, Deadlock-Free GStreamer TCP Preview Streamer (RGB or RGB+D)
# ---------------------------------------------------------------------------

class AsyncTcpStreamer:
    """
    Decouples H.264 preview encoding + overlay + depth colorization from the 60 FPS loop.
    - Single-slot drop-oldest buffer: submit() never stalls ZED/YOLO/ROS.
    - stderr=DEVNULL: prevents the 64 KB pipe buffer deadlock.
    - Supports 'rgb' (640x360) and 'rgbd' (1280x360 side-by-side RGB + TURBO Depth).
    """

    def __init__(
        self,
        port: int = 5000,
        stream_fps: int = 15,
        panel_width: int = 640,
        panel_height: int = 360,
        debug_view: str = "rgb",
        bitrate_kbps: Optional[int] = None,
        encoder: str = "x264",
        roi_margins: Optional[Tuple[float, float, float, float]] = None,
        logger=None,
    ):
        self.port = port
        self.stream_fps = max(1, int(stream_fps))
        self.panel_width = panel_width
        self.panel_height = panel_height
        self.debug_view = debug_view
        self.width = panel_width * 2 if debug_view == "rgbd" else panel_width
        self.height = panel_height
        self.bitrate_kbps = bitrate_kbps or (1800 if debug_view == "rgbd" else 1200)
        self.encoder = self._select_encoder(encoder)
        self.roi_margins = roi_margins  # (left, right, top, bottom) fractions
        self.logger = logger

        self._min_interval = 1.0 / float(self.stream_fps)
        self._last_submit_t = 0.0

        self._lock = threading.Lock()
        self._event = threading.Event()
        self._stop = threading.Event()
        self._pending = None

        self._proc: Optional[subprocess.Popen] = None
        self._thread = threading.Thread(
            target=self._worker_loop, name="tcp_streamer", daemon=True
        )
        self._thread.start()

    def ready_for_frame(self, now_mono: float) -> bool:
        """Check before retrieving optional depth preview so we only copy depth at stream_fps."""
        return (now_mono - self._last_submit_t) >= self._min_interval

    @staticmethod
    def _gst_element_exists(name: str) -> bool:
        if shutil.which("gst-inspect-1.0") is None:
            return False
        res = subprocess.run(
            ["gst-inspect-1.0", name],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        return res.returncode == 0

    def _select_encoder(self, requested: str) -> str:
        if requested == "nvenc":
            if self._gst_element_exists("nvv4l2h264enc") and self._gst_element_exists("nvvidconv"):
                return "nvenc"
            if self.logger:
                self.logger.warn("nvv4l2h264enc not available in container; falling back to x264enc")
        return "x264"

    def _build_cmd(self) -> List[str]:
        base = [
            "gst-launch-1.0", "-q",
            "fdsrc", "!",
            "rawvideoparse",
            f"width={self.width}",
            f"height={self.height}",
            "format=bgr",
            f"framerate={self.stream_fps}/1", "!",
        ]
        if self.encoder == "nvenc":
            enc = [
                "videoconvert", "!",
                "nvvidconv", "!",
                "video/x-raw(memory:NVMM),format=NV12", "!",
                "nvv4l2h264enc",
                f"bitrate={self.bitrate_kbps * 1000}",
                f"iframeinterval={self.stream_fps}",
                "insert-sps-pps=true",
                "preset-level=1", "!",
            ]
        else:
            enc = [
                "videoconvert", "!",
                "video/x-raw,format=I420", "!",
                "x264enc",
                "tune=zerolatency",
                "speed-preset=ultrafast",
                "threads=2",
                f"key-int-max={self.stream_fps}",
                f"bitrate={self.bitrate_kbps}", "!",
            ]
        tail = [
            "h264parse", "config-interval=-1", "!",
            "mpegtsmux", "!",
            "tcpserversink", "host=0.0.0.0", f"port={self.port}", "sync=false",
        ]
        return base + enc + tail

    def _start_proc(self) -> bool:
        self._stop_proc()
        try:
            self._proc = subprocess.Popen(
                self._build_cmd(),
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return True
        except Exception as exc:
            if self.logger:
                self.logger.error(f"Failed to start GStreamer pipeline: {exc}")
            self._proc = None
            return False

    def _stop_proc(self):
        if self._proc is None:
            return
        proc = self._proc
        self._proc = None
        try:
            proc.terminate()
            proc.wait(timeout=1.5)
        except subprocess.TimeoutExpired:
            proc.kill()
            try:
                proc.wait(timeout=1.0)
            except Exception:
                pass
        except Exception:
            pass
        try:
            if proc.stdin and not proc.stdin.closed:
                proc.stdin.close()
        except Exception:
            pass

    def submit(
        self,
        frame_bgr: np.ndarray,
        depth_gray: Optional[np.ndarray],
        overlays_3d: list,
        raw_2d_overlays: list,
        hud_top: str,
        hud_bot: str,
        vio_ok: bool,
        now_mono: Optional[float] = None,
    ):
        """Non-blocking frame submission (decimated to stream_fps)."""
        now = now_mono if now_mono is not None else time.monotonic()
        if not self.ready_for_frame(now):
            return
        self._last_submit_t = now

        src_h, src_w = frame_bgr.shape[:2]
        rgb_panel = cv2.resize(
            frame_bgr, (self.panel_width, self.panel_height), interpolation=cv2.INTER_NEAREST
        )
        depth_small = None
        if self.debug_view == "rgbd" and depth_gray is not None:
            if depth_gray.shape[:2] != (self.panel_height, self.panel_width):
                depth_small = cv2.resize(
                    depth_gray,
                    (self.panel_width, self.panel_height),
                    interpolation=cv2.INTER_NEAREST,
                )
            else:
                depth_small = depth_gray.copy()

        sx = self.panel_width / float(src_w)
        sy = self.panel_height / float(src_h)

        with self._lock:
            self._pending = (
                rgb_panel, depth_small, overlays_3d, raw_2d_overlays,
                hud_top, hud_bot, vio_ok, sx, sy,
            )
        self._event.set()

    def _draw_panel_boxes(
        self, panel: np.ndarray, overlays_3d: list, raw_2d_overlays: list,
        sx: float, sy: float, draw_labels: bool = True
    ):
        pw, ph = self.panel_width, self.panel_height

        # Optional ROI crop border lines (shows masked static chassis area)
        if self.roi_margins is not None:
            ml, mr, mt, mb = self.roi_margins
            if ml > 0:
                x = int(ml * pw)
                cv2.line(panel, (x, 0), (x, ph), (0, 0, 180), 1)
            if mr > 0:
                x = pw - int(mr * pw)
                cv2.line(panel, (x, 0), (x, ph), (0, 0, 180), 1)
            if mt > 0:
                y = int(mt * ph)
                cv2.line(panel, (0, y), (pw, y), (0, 0, 180), 1)
            if mb > 0:
                y = ph - int(mb * ph)
                cv2.line(panel, (0, y), (pw, y), (0, 0, 180), 1)

        # Layer 1: Thin white raw YOLO 2D boxes (immediately exposes ZED depth holes vs YOLO misses)
        for (x1, y1, x2, y2, cls_name, conf) in raw_2d_overlays:
            px1 = max(0, min(pw - 1, int(x1 * sx)))
            py1 = max(0, min(ph - 1, int(y1 * sy)))
            px2 = max(0, min(pw - 1, int(x2 * sx)))
            py2 = max(0, min(ph - 1, int(y2 * sy)))
            cv2.rectangle(panel, (px1, py1), (px2, py2), (220, 220, 220), 1)
            if draw_labels:
                tag = f"2D:{cls_name} {conf:.2f}"
                cv2.putText(
                    panel, tag, (px1, min(ph - 26, py2 + 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.36, (220, 220, 220), 1,
                )

        # Layer 2: Thick colored confirmed 3D tracks & [REFLECT] badges
        for (x1, y1, x2, y2, label, color) in overlays_3d:
            px1 = max(0, min(pw - 1, int(x1 * sx)))
            py1 = max(0, min(ph - 1, int(y1 * sy)))
            px2 = max(0, min(pw - 1, int(x2 * sx)))
            py2 = max(0, min(ph - 1, int(y2 * sy)))
            cv2.rectangle(panel, (px1, py1), (px2, py2), color, 2)
            if draw_labels:
                ty = max(34, py1 - 5)
                cv2.putText(panel, label, (px1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3)
                cv2.putText(panel, label, (px1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

    def _compose_frame(
        self, rgb_panel, depth_small, overlays_3d, raw_2d_overlays,
        hud_top, hud_bot, vio_ok, sx, sy,
    ) -> np.ndarray:
        self._draw_panel_boxes(rgb_panel, overlays_3d, raw_2d_overlays, sx, sy, draw_labels=True)

        if self.debug_view == "rgbd":
            if depth_small is not None:
                depth_panel = cv2.applyColorMap(depth_small, cv2.COLORMAP_TURBO)
                # Force zero/invalid depth pixels pure black so depth holes stand out unmistakably
                depth_panel[depth_small == 0] = (0, 0, 0)
            else:
                depth_panel = np.zeros((self.panel_height, self.panel_width, 3), dtype=np.uint8)
                cv2.putText(
                    depth_panel, "NO DEPTH VIEW", (200, self.panel_height // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (80, 80, 255), 2,
                )
            # Draw box outlines on depth panel too so depth-holes inside bboxes are obvious
            self._draw_panel_boxes(depth_panel, overlays_3d, raw_2d_overlays, sx, sy, draw_labels=False)
            cv2.putText(
                depth_panel, "DEPTH (BLACK = HOLE / INVALID)", (8, 38),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1,
            )
            canvas = np.hstack([rgb_panel, depth_panel])
        else:
            canvas = rgb_panel

        # Top HUD + VIO OK/LOST Status Pill
        cv2.rectangle(canvas, (0, 0), (self.width, 22), (0, 0, 0), -1)
        if hud_top:
            cv2.putText(
                canvas, hud_top, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 255, 255), 1
            )
        pill_txt = "VIO:OK" if vio_ok else "VIO:LOST"
        pill_col = (0, 170, 0) if vio_ok else (0, 0, 210)
        cv2.rectangle(canvas, (self.width - 82, 2), (self.width - 4, 20), pill_col, -1)
        cv2.putText(
            canvas, pill_txt, (self.width - 76, 15),
            cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 255, 255), 1,
        )

        # Bottom HUD
        if hud_bot:
            cv2.rectangle(canvas, (0, self.height - 22), (self.width, self.height), (0, 0, 0), -1)
            cv2.putText(
                canvas, hud_bot, (6, self.height - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 255), 1
            )

        return canvas

    def _worker_loop(self):
        while not self._stop.is_set():
            if not self._event.wait(timeout=0.2):
                continue
            self._event.clear()

            with self._lock:
                item = self._pending
                self._pending = None
            if item is None:
                continue

            canvas = self._compose_frame(*item)

            if self._proc is None or self._proc.poll() is not None:
                if not self._start_proc():
                    time.sleep(1.0)
                    continue

            try:
                assert self._proc is not None and self._proc.stdin is not None
                self._proc.stdin.write(canvas.tobytes())
                self._proc.stdin.flush()
            except (BrokenPipeError, OSError):
                self._stop_proc()
                time.sleep(0.2)

        self._stop_proc()

    def close(self):
        self._stop.set()
        self._event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=0.5)
        self._stop_proc()
        if self._thread.is_alive():
            self._thread.join(timeout=1.5)


# ---------------------------------------------------------------------------
# Argument Parsing & SDK Discovery Helpers
# ---------------------------------------------------------------------------

def _available_depth_modes() -> dict:
    modes = {}
    for name in ("PERFORMANCE", "QUALITY", "ULTRA", "NEURAL_LIGHT", "NEURAL"):
        if hasattr(sl.DEPTH_MODE, name):
            modes[name] = getattr(sl.DEPTH_MODE, name)
    return modes


def _resolve_default_model() -> str:
    candidates = [
        "/workspace/src/mira2_perception/models/weights/yolo11n.engine",
        "/workspace/src/mira2_perception/models/valve_v1/weights/best.engine",
        "/workspace/src/mira2_perception/models/valve_v1/weights/best.onnx",
    ]
    if _PKG_SHARE:
        candidates.append(
            os.path.join(_PKG_SHARE, "models", "valve_v1", "weights", "best.onnx")
        )
    for path in candidates:
        if os.path.exists(path):
            return path
    return candidates[0]


def _parse_margins(spec: str) -> Optional[Tuple[float, float, float, float]]:
    if not spec:
        return None
    parts = [float(x.strip()) for x in spec.split(",")]
    if len(parts) != 4:
        raise ValueError("--roi-crop-margins must have 4 comma-separated floats: L,R,T,B (e.g. 0.12,0.05,0.0,0.0)")
    for v in parts:
        if not (0.0 <= v < 0.45):
            raise ValueError(f"ROI margin {v} out of valid range [0.0, 0.45)")
    return parts[0], parts[1], parts[2], parts[3]


def parse_args(cli_args: List[str]):
    depth_modes = list(_available_depth_modes().keys())
    default_depth = "PERFORMANCE" if "PERFORMANCE" in depth_modes else depth_modes[0]

    p = argparse.ArgumentParser(description="ZED 2i Underwater SAUVC 3D Tracker")

    # Model & YOLO inference
    p.add_argument("--model", type=str, default=_resolve_default_model(),
                   help="Path to YOLO .engine / .onnx / .pt model")
    p.add_argument("--imgsz", type=int, default=640, help="YOLO inference size")
    p.add_argument("--conf", type=float, default=0.35, help="YOLO confidence threshold")
    p.add_argument("--iou", type=float, default=0.45, help="YOLO NMS IoU threshold")
    p.add_argument("--min-box-px", type=int, default=4,
                   help="Ignore 2D boxes smaller than this many pixels")
    p.add_argument("--classes", type=str, default="",
                   help="Comma-separated class names to keep (empty = all)")
    p.add_argument("--target-class", type=str, default="",
                   help="Class name to publish on /vision/target_pose (empty = closest OK object)")
    p.add_argument("--enhance", type=str, default="none", choices=["none", "clahe", "uw_wb"],
                   help="Optional underwater image enhancement for YOLO ONLY (ZED stereo always uses raw)")

    # ZED 2i Camera, Underwater Calibration, ROI Mask & ISP
    p.add_argument("--resolution", type=str, default="HD720",
                   choices=["VGA", "HD720", "HD1080", "HD2K"])
    p.add_argument("--fps", type=int, default=60, help="ZED 2i camera FPS")
    p.add_argument("--depth-mode", type=str, default=default_depth, choices=depth_modes,
                   help="ZED depth mode (PERFORMANCE=60fps; try NEURAL_LIGHT@30fps for thin flares)")
    p.add_argument("--min-depth", type=float, default=0.3, help="Min valid depth [m]")
    p.add_argument("--max-depth", type=float, default=10.0, help="Max valid depth [m]")
    p.add_argument("--depth-conf", type=int, default=60,
                   help="ZED depth confidence threshold [1-100]; lower removes noisy edge/water pts")
    p.add_argument("--texture-conf", type=int, default=95,
                   help="ZED texture confidence threshold [1-100]; filters featureless pool water")
    p.add_argument("--depth-stab", type=int, default=30,
                   help="ZED temporal depth stabilization [0=off .. 100]")
    p.add_argument("--calib", type=str, default="",
                   help="Underwater OpenCV stereo calibration YAML (auto-disables ZED self-calib)")
    p.add_argument("--disable-self-calib", action="store_true",
                   help="Disable ZED runtime self-calibration (recommended underwater)")
    p.add_argument("--roi-mask", type=str, default="",
                   help="Grayscale PNG mask (255=keep, 0=ignore static chassis/bolts in ZED depth & VIO)")
    p.add_argument("--roi-crop-margins", type=str, default="",
                   help="Quick edge mask fractions L,R,T,B (e.g. '0.12,0.05,0.0,0.0') to ignore chassis edges")
    p.add_argument("--ae-roi-top", type=float, default=0.30,
                   help="Fraction of top frame excluded from Auto Exposure/Gain [0.0=full, 0.30=lower 70%%]")
    p.add_argument("--wb-temp", type=int, default=0,
                   help="Manual white balance temperature [2800..6500 K, 0=auto]")
    p.add_argument("--sharpness", type=int, default=2,
                   help="ZED sharpness [0..8, -1=leave default; 2 avoids underwater speckle]")

    # Underwater Reflection Rejection & Floor Altitude
    p.add_argument("--max-target-z", type=float, default=None,
                   help="Reject 3D detections with gravity-aligned height above camera > this value [m]")
    p.add_argument("--surface-pressure-hpa", type=float, default=0.0,
                   help="Surface pressure [hPa] (e.g. 1013.25) to auto-reject water-surface reflections via /master/telemetry")
    p.add_argument("--surface-margin-m", type=float, default=0.15,
                   help="Safety margin below water surface for reflection rejection [m]")
    p.add_argument("--floor-check-hz", type=float, default=5.0,
                   help="Pool-floor altitude sampling rate [Hz] (0 = disable; uses tiny 160x90 map)")

    # Tracking, Temporal Class Voting, VIO & Publishing
    p.add_argument("--area-memory", action="store_true",
                   help="Enable VIO area memory (OFF by default underwater to prevent tile loop-closure jumps)")
    p.add_argument("--vel-alpha", type=float, default=0.35,
                   help="EMA smoothing alpha for body-frame VIO velocity [0..1]")
    p.add_argument("--prediction-timeout", type=float, default=0.5,
                   help="Seconds ZED keeps predicting an occluded track before terminating")
    p.add_argument("--class-vote-window", type=int, default=5,
                   help="Per-track majority voting window [frames] to stop orange/red flicker (1=off)")
    p.add_argument("--include-searching", action="store_true",
                   help="Include occluded SEARCHING tracks in /vision/detections_3d (never on /vision/target_pose)")
    p.add_argument("--publish-odom", action="store_true",
                   help="Also publish nav_msgs/Odometry on /zed/odom")
    p.add_argument("--frame-id", type=str, default="zed_left_camera_frame")

    # SVO2 Playback, Recording & CSV Flight Logging
    p.add_argument("--svo", type=str, default="", help="Optional .svo/.svo2 input file")
    p.add_argument("--svo-loop", action="store_true", help="Loop SVO file at EOF")
    p.add_argument("--no-svo-realtime", action="store_true",
                   help="Process SVO as fast as possible (default: real-time to avoid SDK race)")
    p.add_argument("--record", type=str, default="",
                   help="Record live pool run to .svo2 path OR directory (auto-timestamped if dir)")
    p.add_argument("--record-codec", type=str, default="H264", choices=["H264", "H265", "LOSSLESS"],
                   help="SVO2 compression (auto-falls back to LOSSLESS if NVENC unavailable)")
    p.add_argument("--log-csv", type=str, default="",
                   help="Write per-frame telemetry & detection metrics CSV (path or directory)")

    # Preview Stream (TCP GStreamer -> Topside ffplay)
    p.add_argument("--no-stream", action="store_true", help="Disable TCP H.264 preview stream")
    p.add_argument("--debug-view", type=str, default="rgb", choices=["rgb", "rgbd"],
                   help="Preview layout: 'rgb' (640x360) or 'rgbd' (1280x360 Left RGB | TURBO Depth)")
    p.add_argument("--stream-port", type=int, default=5000)
    p.add_argument("--stream-fps", type=int, default=15, help="Preview stream FPS (decimated)")
    p.add_argument("--stream-encoder", type=str, default="x264", choices=["x264", "nvenc"])

    return p.parse_args(cli_args)


# ---------------------------------------------------------------------------
# Main ROS 2 Node
# ---------------------------------------------------------------------------

CSV_HEADER = [
    "wall_ts", "frame_idx", "grab_ms", "yolo_ms", "track_ms",
    "vio_ok", "vio_x", "vio_y", "vio_z", "vel_x", "vel_y", "floor_alt_m",
    "n_2d", "n_3d", "n_reflect",
    "target_class", "target_id", "target_x", "target_y", "target_z",
    "target_sx", "target_sy", "target_sz", "target_conf",
    "hull_temp_c", "hull_press_hpa",
]


class GenericZedTracker(Node):
    def __init__(self, args):
        super().__init__("generic_zed_tracker")
        self.args = args
        self.allowed_classes = {
            c.strip().lower() for c in args.classes.split(",") if c.strip()
        }
        self.target_class = args.target_class.strip().lower()
        self._roi_margins = _parse_margins(args.roi_crop_margins)
        self._stop_event = threading.Event()
        self._zed_opened = False
        self._recording_active = False
        self.streamer: Optional[AsyncTcpStreamer] = None
        self._csv_file = None
        self._csv_writer = None
        self._clahe = (
            cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
            if args.enhance in ("clahe", "uw_wb")
            else None
        )
        self._track_class_votes: Dict[int, deque] = {}

        if not os.path.exists(args.model):
            raise FileNotFoundError(
                f"YOLO model not found: {args.model}. Pass --model /path/to/model.engine"
            )

        vision_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.det_3d_pub = self.create_publisher(Detection3DArray, "/vision/detections_3d", vision_qos)
        self.det_2d_pub = self.create_publisher(Detection2DArray, "/vision/detections", vision_qos)
        self.pose_pub = self.create_publisher(PoseStamped, "/vision/target_pose", vision_qos)
        self.vio_pose_pub = self.create_publisher(PoseStamped, "/zed/pose", vision_qos)
        self.vel_pub = self.create_publisher(TwistStamped, "/zed/velocity", vision_qos)
        self.imu_pub = self.create_publisher(Imu, "/zed/imu", vision_qos)
        self.floor_pub = (
            self.create_publisher(Float32, "/zed/floor_altitude", vision_qos)
            if args.floor_check_hz > 0.0
            else None
        )

        self.odom_pub = None
        self._odom_cls = None
        if args.publish_odom:
            try:
                from nav_msgs.msg import Odometry
                self._odom_cls = Odometry
                self.odom_pub = self.create_publisher(Odometry, "/zed/odom", vision_qos)
                self.get_logger().info("Publishing nav_msgs/Odometry on /zed/odom")
            except ImportError:
                self.get_logger().warn(
                    "--publish-odom requested but nav_msgs is not installed "
                    "(using /zed/pose + /zed/velocity instead)"
                )

        self._water_depth_m: Optional[float] = None
        if args.surface_pressure_hpa > 0.0:
            self.create_subscription(Telemetry, "/master/telemetry", self._telem_cb, 10)
            self.get_logger().info(
                f"Dynamic reflection filter enabled (surface_pressure={args.surface_pressure_hpa:.2f} hPa, "
                f"margin={args.surface_margin_m:.2f} m)"
            )

        # 1. Load YOLO model + 1-frame GPU/TRT warmup
        self.get_logger().info(f"Loading YOLO model: {args.model}")
        self.model = YOLO(args.model, task="detect")
        self.get_logger().info(f"Model classes: {list(self.model.names.values())}")
        dummy = np.zeros((args.imgsz, args.imgsz, 3), dtype=np.uint8)
        self.model.predict(
            dummy, imgsz=args.imgsz, conf=args.conf, iou=args.iou, verbose=False
        )
        self.get_logger().info("YOLO TensorRT/CUDA warmup complete")

        # 2. Open ZED 2i (ROS REP-103 FLU: +X forward, +Y left, +Z up)
        self.zed = sl.Camera()
        init_params = sl.InitParameters()
        init_params.coordinate_units = sl.UNIT.METER
        init_params.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
        init_params.depth_mode = _available_depth_modes()[args.depth_mode]
        init_params.depth_minimum_distance = float(args.min_depth)
        init_params.depth_maximum_distance = float(args.max_depth)
        init_params.depth_stabilization = int(np.clip(args.depth_stab, 0, 100))
        init_params.camera_resolution = getattr(sl.RESOLUTION, args.resolution)
        init_params.camera_fps = int(args.fps)

        if args.calib:
            if not os.path.exists(args.calib):
                raise FileNotFoundError(f"Calibration file not found: {args.calib}")
            init_params.optional_opencv_calibration_file = args.calib
            init_params.camera_disable_self_calib = True
            self.get_logger().info(
                f"Loaded underwater OpenCV calibration: {args.calib} (self-calib disabled)"
            )
        elif args.disable_self_calib:
            init_params.camera_disable_self_calib = True
            self.get_logger().info("ZED runtime self-calibration disabled")

        if args.svo:
            if not os.path.exists(args.svo):
                raise FileNotFoundError(f"SVO file not found: {args.svo}")
            init_params.set_from_svo_file(args.svo)
            init_params.svo_real_time_mode = not args.no_svo_realtime

        status = self.zed.open(init_params)
        if status != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED open() failed: {status}")
        self._zed_opened = True

        # 3. Apply Static Chassis/Housing ROI Mask (both live & SVO replay)
        self._configure_roi_mask()

        # 4. Apply Underwater ZED 2i ISP Settings (live camera only)
        if not args.svo:
            self._configure_underwater_isp()

        # 5. Optional Hardware SVO2 Flight Recorder (live camera only)
        if args.record and not args.svo:
            self._start_recording(args.record, args.record_codec)

        # 6. Optional Per-Frame CSV Flight Logger
        if args.log_csv:
            self._open_csv_logger(args.log_csv)

        # 7. Underwater-Tuned Positional Tracking (VIO)
        tracking_params = sl.PositionalTrackingParameters()
        tracking_params.enable_area_memory = bool(args.area_memory)
        tracking_params.enable_imu_fusion = True
        tracking_params.set_gravity_as_origin = True
        tracking_params.enable_pose_smoothing = True
        if hasattr(sl, "POSITIONAL_TRACKING_MODE") and hasattr(
            sl.POSITIONAL_TRACKING_MODE, "GEN_2"
        ):
            tracking_params.mode = sl.POSITIONAL_TRACKING_MODE.GEN_2

        track_err = self.zed.enable_positional_tracking(tracking_params)
        if track_err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED enable_positional_tracking() failed: {track_err}")

        # 8. Custom 3D Object Tracking (segmentation OFF for 60 FPS speed)
        obj_params = sl.ObjectDetectionParameters()
        obj_params.detection_model = sl.OBJECT_DETECTION_MODEL.CUSTOM_BOX_OBJECTS
        obj_params.enable_tracking = True
        obj_params.enable_segmentation = False
        obj_params.max_range = float(args.max_depth)
        if hasattr(obj_params, "prediction_timeout_s"):
            obj_params.prediction_timeout_s = float(args.prediction_timeout)
        if hasattr(obj_params, "filtering_mode") and hasattr(sl, "OBJECT_FILTERING_MODE"):
            if hasattr(sl.OBJECT_FILTERING_MODE, "NMS3D_PER_CLASS"):
                obj_params.filtering_mode = sl.OBJECT_FILTERING_MODE.NMS3D_PER_CLASS

        od_err = self.zed.enable_object_detection(obj_params)
        if od_err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED enable_object_detection() failed: {od_err}")

        # 9. Underwater-Tuned Runtime Depth Parameters
        self.runtime_params = sl.RuntimeParameters()
        self.runtime_params.enable_depth = True
        self.runtime_params.enable_fill_mode = False  # STANDARD: prevents water background bleed
        self.runtime_params.confidence_threshold = int(np.clip(args.depth_conf, 1, 100))
        self.runtime_params.texture_confidence_threshold = int(np.clip(args.texture_conf, 1, 100))
        self.runtime_params.remove_saturated_areas = True  # Reject caustic specular spikes
        self.runtime_params.measure3D_reference_frame = sl.REFERENCE_FRAME.CAMERA

        self.obj_runtime_params = sl.ObjectDetectionRuntimeParameters()

        # Pre-allocated SDK buffers (zero per-frame allocations at 60 FPS)
        self.image_left = sl.Mat()
        self._depth_view = sl.Mat()
        self._depth_view_res = sl.Resolution(640, 360)
        self.objects = sl.Objects()
        self.zed_pose = sl.Pose()
        self.sensors_data = sl.SensorsData()
        self._py_trans = sl.Translation()
        self._py_orient = sl.Orientation()
        self._floor_xyz = sl.Mat()
        self._floor_res = sl.Resolution(160, 90)

        # VIO velocity & diagnostic state
        self._prev_vio_pos: Optional[np.ndarray] = None
        self._prev_vio_ts_ns: int = 0
        self._last_vio_pos = np.full(3, np.nan, dtype=np.float64)
        self._vel_body = np.zeros(3, dtype=np.float64)
        self._last_R_world_from_cam = np.eye(3, dtype=np.float64)
        self._last_floor_alt_m: Optional[float] = None
        self._last_floor_t: float = 0.0
        self._floor_period: float = (
            1.0 / float(args.floor_check_hz) if args.floor_check_hz > 0.0 else 0.0
        )
        self._hull_temp_c: Optional[float] = None
        self._hull_press_hpa: Optional[float] = None

        # 10. Non-blocking TCP preview streamer (RGB or RGB+Depth split view)
        if not args.no_stream:
            self.streamer = AsyncTcpStreamer(
                port=args.stream_port,
                stream_fps=args.stream_fps,
                debug_view=args.debug_view,
                encoder=args.stream_encoder,
                roi_margins=self._roi_margins,
                logger=self.get_logger(),
            )
            self.get_logger().info(
                f"Async TCP streamer active on port {args.stream_port} "
                f"({args.debug_view.upper()} {self.streamer.width}x{self.streamer.height} "
                f"@ {args.stream_fps} FPS, encoder={self.streamer.encoder})"
            )

        self.get_logger().info(
            f"ZED 2i SAUVC Tracker ready | {args.resolution}@{args.fps}Hz | "
            f"depth={args.depth_mode} (conf={args.depth_conf}, tex={args.texture_conf}, "
            f"stab={args.depth_stab}) | enhance={args.enhance} | vote={args.class_vote_window} | "
            f"frame={args.frame_id} (ROS FLU)"
        )

    def _configure_roi_mask(self):
        """Mask out static chassis/thruster/housing edges from ZED depth and VIO."""
        mask_path = ""
        if self.args.roi_mask:
            if not os.path.exists(self.args.roi_mask):
                raise FileNotFoundError(f"ROI mask PNG not found: {self.args.roi_mask}")
            mask_path = self.args.roi_mask
        elif self._roi_margins is not None:
            cam_res = self.zed.get_camera_information().camera_configuration.resolution
            cam_w, cam_h = int(cam_res.width), int(cam_res.height)
            ml, mr, mt, mb = self._roi_margins
            mask = np.full((cam_h, cam_w), 255, dtype=np.uint8)
            if ml > 0:
                mask[:, : int(cam_w * ml)] = 0
            if mr > 0:
                mask[:, cam_w - int(cam_w * mr):] = 0
            if mt > 0:
                mask[: int(cam_h * mt), :] = 0
            if mb > 0:
                mask[cam_h - int(cam_h * mb):, :] = 0
            mask_path = "/tmp/mira_zed_roi_mask.png"
            cv2.imwrite(mask_path, mask)

        if not mask_path:
            return

        if not hasattr(self.zed, "set_region_of_interest"):
            self.get_logger().warn("set_region_of_interest not supported by this pyzed build")
            return

        roi_mat = sl.Mat()
        read_err = roi_mat.read(mask_path)
        if read_err != sl.ERROR_CODE.SUCCESS:
            self.get_logger().error(f"Failed to read ROI mask '{mask_path}': {read_err}")
            return

        roi_err = self.zed.set_region_of_interest(roi_mat)
        self.get_logger().info(f"Applied ZED ROI mask '{mask_path}' -> {roi_err}")

    def _configure_underwater_isp(self):
        cam_res = self.zed.get_camera_information().camera_configuration.resolution
        cam_w, cam_h = int(cam_res.width), int(cam_res.height)

        if 0.0 < self.args.ae_roi_top < 0.6:
            y0 = int(cam_h * self.args.ae_roi_top)
            h_roi = cam_h - y0
            if cam_w >= 256 and h_roi >= 256:
                roi = sl.Rect(0, y0, cam_w, h_roi)
                err = self.zed.set_camera_settings_roi(
                    sl.VIDEO_SETTINGS.AEC_AGC_ROI, roi, sl.SIDE.BOTH
                )
                self.get_logger().info(
                    f"AEC/AGC ROI set to lower {int((1.0 - self.args.ae_roi_top) * 100)}% "
                    f"(0,{y0},{cam_w},{h_roi}) -> {err}"
                )

        if self.args.wb_temp > 0:
            wb_k = int(np.clip(self.args.wb_temp, 2800, 6500))
            self.zed.set_camera_settings(sl.VIDEO_SETTINGS.WHITEBALANCE_AUTO, 0)
            self.zed.set_camera_settings(sl.VIDEO_SETTINGS.WHITEBALANCE_TEMPERATURE, wb_k)
            self.get_logger().info(f"White balance locked manually at {wb_k} K")

        if self.args.sharpness >= 0:
            sh = int(np.clip(self.args.sharpness, 0, 8))
            self.zed.set_camera_settings(sl.VIDEO_SETTINGS.SHARPNESS, sh)

    def _resolve_output_path(self, raw_path: str, ext: str) -> str:
        if raw_path.endswith("/") or os.path.isdir(raw_path):
            os.makedirs(raw_path, exist_ok=True)
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            return os.path.join(raw_path, f"run_{ts}.{ext}")
        parent = os.path.dirname(os.path.abspath(raw_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        return raw_path

    def _start_recording(self, raw_path: str, codec_name: str):
        path = self._resolve_output_path(raw_path, "svo2")
        parent = os.path.dirname(os.path.abspath(path))
        free_gb = shutil.disk_usage(parent).free / (1024.0 ** 3)
        if free_gb < 1.0:
            self.get_logger().error(
                f"Refusing to start SVO2 recording: only {free_gb:.2f} GB free on {parent}"
            )
            return
        if free_gb < 5.0:
            self.get_logger().warn(f"Low disk space before SVO2 recording: {free_gb:.2f} GB free")

        mode_map = {
            "H264": sl.SVO_COMPRESSION_MODE.H264,
            "H265": sl.SVO_COMPRESSION_MODE.H265,
            "LOSSLESS": sl.SVO_COMPRESSION_MODE.LOSSLESS,
        }
        rec_params = sl.RecordingParameters(path, mode_map[codec_name])
        err = self.zed.enable_recording(rec_params)
        if err != sl.ERROR_CODE.SUCCESS and codec_name != "LOSSLESS":
            self.get_logger().warn(
                f"SVO2 {codec_name} recording failed ({err}); falling back to LOSSLESS"
            )
            rec_params = sl.RecordingParameters(path, sl.SVO_COMPRESSION_MODE.LOSSLESS)
            err = self.zed.enable_recording(rec_params)

        if err == sl.ERROR_CODE.SUCCESS:
            self._recording_active = True
            self.get_logger().info(f"Recording SVO2 flight log -> {path} ({free_gb:.1f} GB free)")
        else:
            self.get_logger().error(f"Failed to start SVO2 recording: {err}")

    def _open_csv_logger(self, raw_path: str):
        path = self._resolve_output_path(raw_path, "csv")
        self._csv_file = open(path, "w", newline="")
        self._csv_writer = csv.writer(self._csv_file)
        self._csv_writer.writerow(CSV_HEADER)
        self._csv_file.flush()
        self.get_logger().info(f"Logging per-frame metrics CSV -> {path}")

    def _telem_cb(self, msg: Telemetry):
        if msg.external_pressure > 0.0 and self.args.surface_pressure_hpa > 0.0:
            depth_m = max(0.0, (float(msg.external_pressure) - self.args.surface_pressure_hpa) / 98.0665)
            self._water_depth_m = depth_m

    def _active_max_target_z(self) -> Optional[float]:
        if self.args.max_target_z is not None:
            return float(self.args.max_target_z)
        if self._water_depth_m is not None:
            return max(0.15, self._water_depth_m - float(self.args.surface_margin_m))
        return None

    def request_stop(self):
        self._stop_event.set()

    def _vote_track_class(self, track_id: int, raw_cls_id: int) -> int:
        """Temporal majority vote per ZED track ID to eliminate orange/red flicker."""
        win = int(self.args.class_vote_window)
        if win <= 1:
            return raw_cls_id
        hist = self._track_class_votes.get(track_id)
        if hist is None:
            hist = deque(maxlen=win)
            self._track_class_votes[track_id] = hist
        hist.append(raw_cls_id)
        return Counter(hist).most_common(1)[0][0]

    @staticmethod
    def _extract_flu_dimensions(obj) -> Optional[Tuple[float, float, float]]:
        corners = np.asarray(obj.bounding_box, dtype=np.float32)
        if corners.shape == (8, 3) and np.all(np.isfinite(corners)):
            extents = np.ptp(corners, axis=0)
            if np.all(extents >= 0.0):
                return float(extents[0]), float(extents[1]), float(extents[2])

        dims = np.asarray(obj.dimensions, dtype=np.float32)
        if dims.shape == (3,) and np.all(np.isfinite(dims)) and np.all(dims >= 0.0):
            return float(dims[2]), float(dims[0]), float(dims[1])
        return None

    def _update_vio_and_sensors(self, stamp, read_diagnostics: bool) -> bool:
        gyr_rad = np.zeros(3, dtype=np.float64)
        imu_valid = False

        if self.zed.get_sensors_data(self.sensors_data, sl.TIME_REFERENCE.IMAGE) == sl.ERROR_CODE.SUCCESS:
            imu = self.sensors_data.get_imu_data()
            acc = imu.get_linear_acceleration()
            gyr_deg = imu.get_angular_velocity()
            q_imu = imu.get_pose().get_orientation().get()

            if np.all(np.isfinite(acc)) and np.all(np.isfinite(gyr_deg)):
                gyr_rad[0] = math.radians(float(gyr_deg[0]))
                gyr_rad[1] = math.radians(float(gyr_deg[1]))
                gyr_rad[2] = math.radians(float(gyr_deg[2]))
                imu_valid = True

                imu_msg = Imu()
                imu_msg.header.stamp = stamp
                imu_msg.header.frame_id = self.args.frame_id
                if np.all(np.isfinite(q_imu)):
                    imu_msg.orientation.x = float(q_imu[0])
                    imu_msg.orientation.y = float(q_imu[1])
                    imu_msg.orientation.z = float(q_imu[2])
                    imu_msg.orientation.w = float(q_imu[3])
                imu_msg.angular_velocity.x = float(gyr_rad[0])
                imu_msg.angular_velocity.y = float(gyr_rad[1])
                imu_msg.angular_velocity.z = float(gyr_rad[2])
                imu_msg.linear_acceleration.x = float(acc[0])
                imu_msg.linear_acceleration.y = float(acc[1])
                imu_msg.linear_acceleration.z = float(acc[2])
                self.imu_pub.publish(imu_msg)

            if read_diagnostics:
                try:
                    baro = self.sensors_data.get_barometer_data()
                    if np.isfinite(baro.pressure) and baro.pressure > 0.0:
                        self._hull_press_hpa = float(baro.pressure)
                except Exception:
                    pass
                try:
                    temp = self.sensors_data.get_temperature_data().get(sl.SENSOR_LOCATION.IMU)
                    if np.isfinite(temp) and temp > -40.0:
                        self._hull_temp_c = float(temp)
                except Exception:
                    pass

        pos_state = self.zed.get_position(self.zed_pose, sl.REFERENCE_FRAME.WORLD)
        if pos_state != sl.POSITIONAL_TRACKING_STATE.OK:
            self._prev_vio_pos = None
            self._last_vio_pos[:] = np.nan
            self._vel_body[:] = 0.0
            return False

        t_world = np.asarray(self.zed_pose.get_translation(self._py_trans).get(), dtype=np.float64)
        q_world = np.asarray(self.zed_pose.get_orientation(self._py_orient).get(), dtype=np.float64)
        if not (np.all(np.isfinite(t_world)) and np.all(np.isfinite(q_world))):
            return False

        R_w_c = quat_to_rot_matrix(q_world)
        self._last_R_world_from_cam = R_w_c
        self._last_vio_pos = t_world.copy()

        vp = PoseStamped()
        vp.header.stamp = stamp
        vp.header.frame_id = "odom"
        vp.pose.position.x = float(t_world[0])
        vp.pose.position.y = float(t_world[1])
        vp.pose.position.z = float(t_world[2])
        vp.pose.orientation.x = float(q_world[0])
        vp.pose.orientation.y = float(q_world[1])
        vp.pose.orientation.z = float(q_world[2])
        vp.pose.orientation.w = float(q_world[3])
        self.vio_pose_pub.publish(vp)

        ts_ns = int(self.zed_pose.timestamp.get_nanoseconds())
        if ts_ns <= 0:
            ts_ns = time.monotonic_ns()

        if self._prev_vio_pos is not None:
            dt = (ts_ns - self._prev_vio_ts_ns) * 1e-9
            if 0.002 <= dt <= 0.5:
                v_world = (t_world - self._prev_vio_pos) / dt
                v_body_raw = R_w_c.T @ v_world
                if float(np.linalg.norm(v_body_raw)) < 5.0:
                    a = float(np.clip(self.args.vel_alpha, 0.05, 1.0))
                    self._vel_body = a * v_body_raw + (1.0 - a) * self._vel_body

        self._prev_vio_pos = t_world.copy()
        self._prev_vio_ts_ns = ts_ns

        tw = TwistStamped()
        tw.header.stamp = stamp
        tw.header.frame_id = self.args.frame_id
        tw.twist.linear.x = float(self._vel_body[0])
        tw.twist.linear.y = float(self._vel_body[1])
        tw.twist.linear.z = float(self._vel_body[2])
        if imu_valid:
            tw.twist.angular.x = float(gyr_rad[0])
            tw.twist.angular.y = float(gyr_rad[1])
            tw.twist.angular.z = float(gyr_rad[2])
        self.vel_pub.publish(tw)

        if self.odom_pub is not None and self._odom_cls is not None:
            odom = self._odom_cls()
            odom.header.stamp = stamp
            odom.header.frame_id = "odom"
            odom.child_frame_id = self.args.frame_id
            odom.pose.pose = vp.pose
            odom.twist.twist = tw.twist
            self.odom_pub.publish(odom)

        return True

    def _update_floor_altitude(self, now_mono: float):
        if self.floor_pub is None or (now_mono - self._last_floor_t) < self._floor_period:
            return
        self._last_floor_t = now_mono

        err = self.zed.retrieve_measure(
            self._floor_xyz, sl.MEASURE.XYZ, sl.MEM.CPU, self._floor_res
        )
        if err != sl.ERROR_CODE.SUCCESS:
            return

        xyz = self._floor_xyz.get_data()[:, :, :3]
        strip = xyz[int(xyz.shape[0] * 0.75):, :, :].reshape(-1, 3)
        finite = np.all(np.isfinite(strip), axis=1)
        pts = strip[finite]
        if pts.shape[0] < 20:
            return

        fwd_mask = (pts[:, 0] >= self.args.min_depth) & (pts[:, 0] <= 4.0)
        pts = pts[fwd_mask]
        if pts.shape[0] < 20:
            return

        r2 = self._last_R_world_from_cam[2, :]
        h_vert = pts[:, 0] * r2[0] + pts[:, 1] * r2[1] + pts[:, 2] * r2[2]
        below = h_vert[h_vert < -0.05]
        if below.size < 15:
            return

        alt_m = float(np.median(-below))
        if 0.05 <= alt_m <= 6.0:
            self._last_floor_alt_m = alt_m
            msg = Float32()
            msg.data = alt_m
            self.floor_pub.publish(msg)

    def run_loop(self):
        last_log = time.monotonic()
        fps_count = 0
        fps_display = 0.0
        frame_idx = 0
        grab_failures = 0
        min_box_px = int(self.args.min_box_px)

        while rclpy.ok() and not self._stop_event.is_set():
            # --- STAGE 1: ZED Grab ---
            t0 = time.perf_counter()
            grab_err = self.zed.grab(self.runtime_params)
            if grab_err == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                if self.args.svo_loop:
                    self.get_logger().info("SVO reached EOF — looping to frame 0")
                    self.zed.set_svo_position(0)
                    continue
                self.get_logger().info("SVO playback finished")
                break
            if grab_err != sl.ERROR_CODE.SUCCESS:
                grab_failures += 1
                if grab_failures == 1 or grab_failures % 50 == 0:
                    self.get_logger().warn(f"ZED grab error ({grab_failures}): {grab_err}")
                time.sleep(0.01)
                continue
            grab_failures = 0
            frame_idx += 1

            stamp = self.get_clock().now().to_msg()
            now_mono = time.monotonic()
            read_diag = (now_mono - last_log) >= 1.0

            self.zed.retrieve_image(self.image_left, sl.VIEW.LEFT)
            frame_bgra = self.image_left.get_data()
            img_bgr = cv2.cvtColor(frame_bgra, cv2.COLOR_BGRA2BGR)
            img_h, img_w = img_bgr.shape[:2]
            t_grab = (time.perf_counter() - t0) * 1000.0

            # --- STAGE 1b: VIO Pose, Body Velocity, IMU & Periodic Floor Altitude ---
            vio_ok = self._update_vio_and_sensors(stamp, read_diagnostics=read_diag)
            self._update_floor_altitude(now_mono)

            # --- STAGE 2: YOLO Inference (optional underwater enhance on YOLO input only) ---
            t0 = time.perf_counter()
            yolo_in = apply_underwater_enhance(img_bgr, self.args.enhance, self._clahe)
            results = self.model.predict(
                yolo_in,
                imgsz=self.args.imgsz,
                conf=self.args.conf,
                iou=self.args.iou,
                verbose=False,
            )[0]
            t_yolo = (time.perf_counter() - t0) * 1000.0

            # --- STAGE 3: Custom Box Ingestion Prep ---
            custom_boxes = []
            raw_2d_items = []
            raw_2d_overlays = []

            boxes = results.boxes
            if boxes is not None and len(boxes) > 0:
                xyxy_arr = boxes.xyxy.cpu().numpy()
                cls_arr = boxes.cls.cpu().numpy().astype(int)
                conf_arr = boxes.conf.cpu().numpy()

                for i in range(len(boxes)):
                    cls_id = int(cls_arr[i])
                    cls_name = str(self.model.names.get(cls_id, f"class_{cls_id}")).lower()
                    if self.allowed_classes and cls_name not in self.allowed_classes:
                        continue

                    x1 = max(0, min(img_w - 1, int(round(xyxy_arr[i, 0]))))
                    y1 = max(0, min(img_h - 1, int(round(xyxy_arr[i, 1]))))
                    x2 = max(0, min(img_w - 1, int(round(xyxy_arr[i, 2]))))
                    y2 = max(0, min(img_h - 1, int(round(xyxy_arr[i, 3]))))
                    if (x2 - x1) < min_box_px or (y2 - y1) < min_box_px:
                        continue

                    conf = float(np.clip(conf_arr[i], 0.0, 1.0))

                    custom_box = sl.CustomBoxObjectData()
                    custom_box.unique_object_id = sl.generate_unique_id()
                    custom_box.bounding_box_2d = np.array(
                        [[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.int32
                    )
                    custom_box.label = cls_id
                    custom_box.probability = conf
                    custom_box.is_grounded = False
                    custom_boxes.append(custom_box)
                    raw_2d_items.append(((x1, y1, x2, y2), cls_name, conf))
                    raw_2d_overlays.append((x1, y1, x2, y2, cls_name, conf))

            # --- STAGE 4: ZED 3D Localization & Tracking ---
            t0 = time.perf_counter()
            ingest_err = self.zed.ingest_custom_box_objects(custom_boxes)
            if ingest_err != sl.ERROR_CODE.SUCCESS:
                self.get_logger().warn(f"ingest_custom_box_objects failed: {ingest_err}")
            ret_err = self.zed.retrieve_objects(self.objects, self.obj_runtime_params)
            t_track = (time.perf_counter() - t0) * 1000.0

            # --- STAGE 5: Reflection Filtering, Class Voting & ROS 2 Publishing ---
            det_3d_msg = Detection3DArray()
            det_3d_msg.header.stamp = stamp
            det_3d_msg.header.frame_id = self.args.frame_id

            z_limit = self._active_max_target_z()
            r2 = self._last_R_world_from_cam[2, :]

            tracked_summary = []
            overlays_3d = []
            rejected_2d_boxes = []
            active_track_ids = set()
            closest_dist = float("inf")
            primary_pose: Optional[PoseStamped] = None
            primary_meta = None  # (cls_name, obj_id, x, y, z, sx, sy, sz, conf)

            if ret_err == sl.ERROR_CODE.SUCCESS:
                for obj in self.objects.object_list:
                    active_track_ids.add(int(obj.id))
                    is_ok = obj.tracking_state == sl.OBJECT_TRACKING_STATE.OK
                    is_searching = obj.tracking_state == sl.OBJECT_TRACKING_STATE.SEARCHING
                    if not (is_ok or (self.args.include_searching and is_searching)):
                        continue

                    pos = np.asarray(obj.position, dtype=np.float32)
                    if pos.shape != (3,) or not np.all(np.isfinite(pos)):
                        continue

                    x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
                    dist = float(math.sqrt(x * x + y * y + z * z))
                    if x <= 0.0 or dist < self.args.min_depth or dist > self.args.max_depth:
                        continue

                    voted_cls_id = self._vote_track_class(int(obj.id), int(obj.raw_label))
                    cls_name = str(self.model.names.get(voted_cls_id, f"class_{voted_cls_id}")).lower()

                    # Geometric water-surface reflection rejection
                    h_vert = float(r2[0] * x + r2[1] * y + r2[2] * z)
                    if z_limit is not None and h_vert > z_limit:
                        if len(obj.bounding_box_2d) >= 4:
                            bx1, by1 = obj.bounding_box_2d[0]
                            bx2, by2 = obj.bounding_box_2d[2]
                            rejected_2d_boxes.append((bx1, by1, bx2, by2))
                            if self.streamer is not None:
                                overlays_3d.append(
                                    (bx1, by1, bx2, by2, f"[REFLECT] {cls_name} Z:{h_vert:+.2f}m", (110, 110, 110))
                                )
                        continue

                    dims_flu = self._extract_flu_dimensions(obj)
                    if dims_flu is None:
                        continue
                    sx_m, sy_m, sz_m = dims_flu
                    conf_norm = float(np.clip(obj.confidence / 100.0, 0.0, 1.0))

                    state_tag = "" if is_ok else "?"
                    tracked_summary.append(f"{cls_name}#{obj.id}{state_tag}(F:{x:.2f}m,L:{y:+.2f}m)")

                    det3d = Detection3D()
                    det3d.header = det_3d_msg.header
                    det3d.id = str(obj.id)

                    hyp = ObjectHypothesisWithPose()
                    hyp.hypothesis.class_id = cls_name
                    hyp.hypothesis.score = conf_norm
                    hyp.pose.pose.position.x = x
                    hyp.pose.pose.position.y = y
                    hyp.pose.pose.position.z = z
                    hyp.pose.pose.orientation.w = 1.0
                    det3d.results.append(hyp)

                    det3d.bbox.center.position.x = x
                    det3d.bbox.center.position.y = y
                    det3d.bbox.center.position.z = z
                    det3d.bbox.center.orientation.w = 1.0
                    det3d.bbox.size.x = sx_m
                    det3d.bbox.size.y = sy_m
                    det3d.bbox.size.z = sz_m
                    det_3d_msg.detections.append(det3d)

                    if is_ok and (not self.target_class or cls_name == self.target_class):
                        if dist < closest_dist:
                            closest_dist = dist
                            primary_pose = PoseStamped()
                            primary_pose.header = det_3d_msg.header
                            primary_pose.pose.position.x = x
                            primary_pose.pose.position.y = y
                            primary_pose.pose.position.z = z
                            primary_pose.pose.orientation.w = 1.0
                            primary_meta = (
                                cls_name, int(obj.id), x, y, z, sx_m, sy_m, sz_m, conf_norm
                            )

                    if self.streamer is not None and len(obj.bounding_box_2d) >= 4:
                        bx1, by1 = obj.bounding_box_2d[0]
                        bx2, by2 = obj.bounding_box_2d[2]
                        color = get_color(voted_cls_id) if is_ok else (160, 160, 160)
                        label = f"{cls_name}#{obj.id}{state_tag} F:{x:.2f} L:{y:+.2f} U:{z:+.2f}m"
                        overlays_3d.append((bx1, by1, bx2, by2, label, color))

            # Prune expired track vote buffers
            if self._track_class_votes:
                for tid in list(self._track_class_votes.keys()):
                    if tid not in active_track_ids:
                        del self._track_class_votes[tid]

            # Publish 2D Detections (preserves 8-12m far detections, drops confirmed reflections)
            det_2d_msg = Detection2DArray()
            det_2d_msg.header.stamp = stamp
            det_2d_msg.header.frame_id = self.args.frame_id
            for (xyxy, cls_name, conf) in raw_2d_items:
                if rejected_2d_boxes and any(box_iou_xyxy(xyxy, rb) > 0.45 for rb in rejected_2d_boxes):
                    continue
                x1, y1, x2, y2 = xyxy
                d2d = Detection2D()
                d2d.header = det_2d_msg.header
                d2d.id = cls_name
                d2d.bbox.center.position.x = float((x1 + x2) / (2.0 * img_w))
                d2d.bbox.center.position.y = float((y1 + y2) / (2.0 * img_h))
                d2d.bbox.center.theta = 0.0
                d2d.bbox.size_x = float((x2 - x1) / float(img_w))
                d2d.bbox.size_y = float((y2 - y1) / float(img_h))

                hyp2d = ObjectHypothesisWithPose()
                hyp2d.hypothesis.class_id = cls_name
                hyp2d.hypothesis.score = conf
                d2d.results.append(hyp2d)
                det_2d_msg.detections.append(d2d)

            self.det_2d_pub.publish(det_2d_msg)
            self.det_3d_pub.publish(det_3d_msg)
            if primary_pose is not None:
                self.pose_pub.publish(primary_pose)

            # --- STAGE 5b: Optional CSV Flight Telemetry Log ---
            if self._csv_writer is not None:
                pm = primary_meta
                self._csv_writer.writerow([
                    f"{time.time():.4f}",
                    frame_idx,
                    f"{t_grab:.2f}",
                    f"{t_yolo:.2f}",
                    f"{t_track:.2f}",
                    1 if vio_ok else 0,
                    f"{self._last_vio_pos[0]:.4f}" if vio_ok else "",
                    f"{self._last_vio_pos[1]:.4f}" if vio_ok else "",
                    f"{self._last_vio_pos[2]:.4f}" if vio_ok else "",
                    f"{self._vel_body[0]:.4f}",
                    f"{self._vel_body[1]:.4f}",
                    f"{self._last_floor_alt_m:.3f}" if self._last_floor_alt_m is not None else "",
                    len(det_2d_msg.detections),
                    len(det_3d_msg.detections),
                    len(rejected_2d_boxes),
                    pm[0] if pm else "",
                    pm[1] if pm else "",
                    f"{pm[2]:.4f}" if pm else "",
                    f"{pm[3]:.4f}" if pm else "",
                    f"{pm[4]:.4f}" if pm else "",
                    f"{pm[5]:.4f}" if pm else "",
                    f"{pm[6]:.4f}" if pm else "",
                    f"{pm[7]:.4f}" if pm else "",
                    f"{pm[8]:.3f}" if pm else "",
                    f"{self._hull_temp_c:.2f}" if self._hull_temp_c is not None else "",
                    f"{self._hull_press_hpa:.2f}" if self._hull_press_hpa is not None else "",
                ])

            # --- STAGE 6: Non-Blocking Preview Submission (depth view retrieved ONLY at stream_fps) ---
            if self.streamer is not None and self.streamer.ready_for_frame(now_mono):
                depth_gray = None
                if self.args.debug_view == "rgbd":
                    if (
                        self.zed.retrieve_image(
                            self._depth_view, sl.VIEW.DEPTH, sl.MEM.CPU, self._depth_view_res
                        )
                        == sl.ERROR_CODE.SUCCESS
                    ):
                        depth_gray = self._depth_view.get_data()[:, :, 0]

                hud_top = (
                    f"FPS:{fps_display:4.1f} | Grab:{t_grab:4.1f} YOLO:{t_yolo:4.1f} "
                    f"Trk:{t_track:4.1f}ms | {self.args.depth_mode} | 2D:{len(det_2d_msg.detections)} 3D:{len(det_3d_msg.detections)}"
                )
                alt_s = f"{self._last_floor_alt_m:.2f}m" if self._last_floor_alt_m is not None else "--"
                temp_s = f"{self._hull_temp_c:.1f}C" if self._hull_temp_c is not None else "--"
                baro_s = f"{self._hull_press_hpa:.0f}hPa" if self._hull_press_hpa is not None else "--"
                hud_bot = (
                    f"Vel(F,L):{self._vel_body[0]:+.2f},{self._vel_body[1]:+.2f}m/s | "
                    f"Floor:{alt_s} | Hull:{temp_s} {baro_s}"
                    + (" | REC" if self._recording_active else "")
                )
                self.streamer.submit(
                    yolo_in if self.args.enhance != "none" else img_bgr,
                    depth_gray,
                    overlays_3d,
                    raw_2d_overlays,
                    hud_top,
                    hud_bot,
                    vio_ok,
                    now_mono=now_mono,
                )

            # Terminal Telemetry + CSV Flush (1 Hz)
            fps_count += 1
            elapsed = now_mono - last_log
            if elapsed >= 1.0:
                fps_display = fps_count / elapsed
                fps_count = 0
                last_log = now_mono
                if self._csv_file is not None:
                    self._csv_file.flush()
                summary_str = ", ".join(tracked_summary) if tracked_summary else "none"
                alt_s = f"{self._last_floor_alt_m:.2f}m" if self._last_floor_alt_m is not None else "--"
                vio_s = "OK" if vio_ok else "LOST"
                print(
                    f"[FPS:{fps_display:5.1f}] Grab:{t_grab:4.1f}ms YOLO:{t_yolo:4.1f}ms "
                    f"Trk:{t_track:4.1f}ms | VIO:{vio_s} V:({self._vel_body[0]:+.2f},{self._vel_body[1]:+.2f}) "
                    f"Alt:{alt_s} | 2D:{len(det_2d_msg.detections)} 3D:{len(tracked_summary)} [{summary_str}]",
                    flush=True,
                )

            rclpy.spin_once(self, timeout_sec=0.0)

    def destroy_node(self):
        self._stop_event.set()
        if self.streamer is not None:
            self.streamer.close()
            self.streamer = None
        if self._csv_file is not None:
            try:
                self._csv_file.flush()
                self._csv_file.close()
            except Exception:
                pass
            self._csv_file = None
            self._csv_writer = None
        if self._zed_opened:
            if self._recording_active:
                self.zed.disable_recording()
                self._recording_active = False
            self.zed.disable_object_detection()
            self.zed.disable_positional_tracking()
            self.zed.close()
            self._zed_opened = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    cli_args = remove_ros_args(args=sys.argv)[1:]
    parsed_args = parse_args(cli_args)

    node: Optional[GenericZedTracker] = None

    def _handle_signal(_sig, _frame):
        if node is not None:
            node.request_stop()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    try:
        node = GenericZedTracker(parsed_args)
        node.run_loop()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"[FATAL] {exc}", file=sys.stderr, flush=True)
        sys.exit(1)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Dedicated zero-drop ZED 2i .svo2 recorder for pool sessions (DEPTH_MODE.NONE).

Use this for:
  1. Underwater stereo calibration capture: --resolution HD1080 --fps 30 --tag calib
  2. Raw dataset / ground-truth capture:    --resolution HD720  --fps 60 --tag depth_truth

Runs with DEPTH_MODE.NONE so Jetson Orin never drops frames, while streaming a
lightweight 10 FPS framing preview to topside ffplay (tcp://<ORIN_IP>:5000).
"""

import argparse
import datetime
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Optional

import cv2
import numpy as np
import pyzed.sl as sl

MIN_START_FREE_GB = 2.0
MIN_LIVE_FREE_GB = 1.0


class PreviewStreamer:
    """Minimal non-blocking 10 FPS TCP preview for framing verification during recording."""

    def __init__(self, port: int = 5000, fps: int = 10, width: int = 640, height: int = 360):
        self.port = port
        self.fps = max(1, int(fps))
        self.width = width
        self.height = height
        self._interval = 1.0 / float(self.fps)
        self._last_t = 0.0
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._stop = threading.Event()
        self._pending: Optional[tuple] = None
        self._proc: Optional[subprocess.Popen] = None
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _start_proc(self) -> bool:
        self._stop_proc()
        cmd = [
            "gst-launch-1.0", "-q",
            "fdsrc", "!",
            "rawvideoparse", f"width={self.width}", f"height={self.height}",
            "format=bgr", f"framerate={self.fps}/1", "!",
            "videoconvert", "!",
            "video/x-raw,format=I420", "!",
            "x264enc", "tune=zerolatency", "speed-preset=ultrafast",
            "threads=2", f"key-int-max={self.fps}", "bitrate=900", "!",
            "h264parse", "config-interval=-1", "!",
            "mpegtsmux", "!",
            "tcpserversink", "host=0.0.0.0", f"port={self.port}", "sync=false",
        ]
        try:
            self._proc = subprocess.Popen(
                cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            return True
        except Exception:
            self._proc = None
            return False

    def _stop_proc(self):
        proc = self._proc
        self._proc = None
        if proc is None:
            return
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

    def submit(self, bgr: np.ndarray, hud: str):
        now = time.monotonic()
        if now - self._last_t < self._interval:
            return
        self._last_t = now
        small = cv2.resize(bgr, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
        with self._lock:
            self._pending = (small, hud)
        self._event.set()

    def _loop(self):
        while not self._stop.is_set():
            if not self._event.wait(timeout=0.2):
                continue
            self._event.clear()
            with self._lock:
                item = self._pending
                self._pending = None
            if item is None:
                continue
            frame, hud = item
            cx, cy = self.width // 2, self.height // 2
            cv2.line(frame, (cx - 16, cy), (cx + 16, cy), (0, 255, 255), 1)
            cv2.line(frame, (cx, cy - 16), (cx, cy + 16), (0, 255, 255), 1)
            cv2.rectangle(frame, (0, 0), (self.width, 24), (0, 0, 0), -1)
            cv2.putText(frame, hud, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1)

            if self._proc is None or self._proc.poll() is not None:
                if not self._start_proc():
                    time.sleep(1.0)
                    continue
            try:
                assert self._proc is not None and self._proc.stdin is not None
                self._proc.stdin.write(frame.tobytes())
                self._proc.stdin.flush()
            except (BrokenPipeError, OSError):
                self._stop_proc()
                time.sleep(0.2)
        self._stop_proc()

    def close(self):
        self._stop.set()
        self._event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._stop_proc()


def free_gb(path: str) -> float:
    return shutil.disk_usage(path).free / (1024.0 ** 3)


def parse_args():
    p = argparse.ArgumentParser(description="Zero-drop ZED 2i SVO2 pool recorder")
    p.add_argument("--out-dir", type=str, default="/workspace/logs")
    p.add_argument("--tag", type=str, default="pool")
    p.add_argument("--resolution", type=str, default="HD720", choices=["VGA", "HD720", "HD1080", "HD2K"])
    p.add_argument("--fps", type=int, default=60)
    p.add_argument("--duration", type=float, default=0.0, help="Auto-stop after N seconds (0 = Ctrl+C)")
    p.add_argument("--codec", type=str, default="H264", choices=["H264", "H265", "LOSSLESS"])
    p.add_argument("--ae-roi-top", type=float, default=0.30, help="Exclude top fraction from AE/AGC (0=off)")
    p.add_argument("--wb-temp", type=int, default=0, help="Manual white balance K (0=auto)")
    p.add_argument("--sharpness", type=int, default=2, help="Sharpness 0..8 (-1=default)")
    p.add_argument("--disable-self-calib", action="store_true")
    p.add_argument("--stream-port", type=int, default=5000)
    p.add_argument("--no-stream", action="store_true")
    return p.parse_args()


def main():
    args = parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    avail = free_gb(args.out_dir)
    if avail < MIN_START_FREE_GB:
        print(f"[FATAL] Only {avail:.2f} GB free in {args.out_dir} (need >= {MIN_START_FREE_GB} GB)", file=sys.stderr)
        sys.exit(1)

    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_tag = "".join(c if c.isalnum() or c in "-_" else "_" for c in args.tag)
    out_path = os.path.join(args.out_dir, f"{ts}_{safe_tag}_{args.resolution}_{args.fps}fps.svo2")

    stop_event = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: stop_event.set())

    zed = sl.Camera()
    init = sl.InitParameters()
    init.depth_mode = sl.DEPTH_MODE.NONE  # Zero depth overhead -> zero dropped frames
    init.camera_resolution = getattr(sl.RESOLUTION, args.resolution)
    init.camera_fps = int(args.fps)
    if args.disable_self_calib:
        init.camera_disable_self_calib = True

    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        print(f"[FATAL] ZED open failed: {err}", file=sys.stderr)
        sys.exit(1)

    info = zed.get_camera_information()
    cam_w = int(info.camera_configuration.resolution.width)
    cam_h = int(info.camera_configuration.resolution.height)
    actual_fps = float(info.camera_configuration.fps)
    print(f"[INFO] ZED SN={info.serial_number} | {cam_w}x{cam_h} @ {actual_fps:.0f} FPS")
    if actual_fps < args.fps * 0.8:
        print(
            f"[WARN] Requested {args.fps} FPS but camera opened at {actual_fps:.0f} FPS! "
            "Check USB 3.0 link (`lsusb -t` should show 5000M, not 480M).",
            flush=True,
        )

    if 0.0 < args.ae_roi_top < 0.6:
        y0 = int(cam_h * args.ae_roi_top)
        if cam_w >= 256 and (cam_h - y0) >= 256:
            zed.set_camera_settings_roi(
                sl.VIDEO_SETTINGS.AEC_AGC_ROI, sl.Rect(0, y0, cam_w, cam_h - y0), sl.SIDE.BOTH
            )
    if args.wb_temp > 0:
        zed.set_camera_settings(sl.VIDEO_SETTINGS.WHITEBALANCE_AUTO, 0)
        zed.set_camera_settings(sl.VIDEO_SETTINGS.WHITEBALANCE_TEMPERATURE, int(np.clip(args.wb_temp, 2800, 6500)))
    if args.sharpness >= 0:
        zed.set_camera_settings(sl.VIDEO_SETTINGS.SHARPNESS, int(np.clip(args.sharpness, 0, 8)))

    codec_map = {
        "H264": sl.SVO_COMPRESSION_MODE.H264,
        "H265": sl.SVO_COMPRESSION_MODE.H265,
        "LOSSLESS": sl.SVO_COMPRESSION_MODE.LOSSLESS,
    }
    rec_err = zed.enable_recording(sl.RecordingParameters(out_path, codec_map[args.codec]))
    if rec_err != sl.ERROR_CODE.SUCCESS and args.codec != "LOSSLESS":
        print(f"[WARN] {args.codec} failed ({rec_err}); falling back to LOSSLESS", flush=True)
        rec_err = zed.enable_recording(sl.RecordingParameters(out_path, sl.SVO_COMPRESSION_MODE.LOSSLESS))
    if rec_err != sl.ERROR_CODE.SUCCESS:
        zed.close()
        print(f"[FATAL] enable_recording failed: {rec_err}", file=sys.stderr)
        sys.exit(1)

    streamer = None if args.no_stream else PreviewStreamer(port=args.stream_port, fps=10)
    print(f"[REC] Recording -> {out_path}  (Ctrl+C to stop)", flush=True)

    rt = sl.RuntimeParameters()
    img_mat = sl.Mat()
    t_start = time.monotonic()
    last_log = t_start
    frames = 0

    try:
        while not stop_event.is_set():
            if zed.grab(rt) != sl.ERROR_CODE.SUCCESS:
                time.sleep(0.005)
                continue
            frames += 1
            now = time.monotonic()
            elapsed = now - t_start

            if streamer is not None:
                zed.retrieve_image(img_mat, sl.VIEW.LEFT)
                bgr = cv2.cvtColor(img_mat.get_data(), cv2.COLOR_BGRA2BGR)
                hud = f"REC {safe_tag} | {elapsed:5.1f}s | {frames}f | {avail:.1f}GB free"
                streamer.submit(bgr, hud)

            if now - last_log >= 1.0:
                last_log = now
                avail = free_gb(args.out_dir)
                size_mb = os.path.getsize(out_path) / (1024.0 ** 2) if os.path.exists(out_path) else 0.0
                print(
                    f"[REC] {elapsed:5.1f}s | {frames:5d} frames ({frames / max(elapsed, 1e-3):4.1f} FPS) | "
                    f"{size_mb:6.1f} MB | Disk free: {avail:.2f} GB",
                    flush=True,
                )
                if avail < MIN_LIVE_FREE_GB:
                    print("[WARN] Free disk < 1.0 GB — stopping cleanly!", flush=True)
                    break

            if args.duration > 0.0 and elapsed >= args.duration:
                print(f"[INFO] Reached duration {args.duration:.1f}s", flush=True)
                break
    finally:
        if streamer is not None:
            streamer.close()
        zed.disable_recording()
        zed.close()
        size_mb = os.path.getsize(out_path) / (1024.0 ** 2) if os.path.exists(out_path) else 0.0
        print(f"[DONE] Saved {out_path} ({frames} frames, {size_mb:.1f} MB)", flush=True)


if __name__ == "__main__":
    main()

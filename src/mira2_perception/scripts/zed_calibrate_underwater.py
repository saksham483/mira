#!/usr/bin/env python3
"""
Offline Underwater Stereo Calibrator for ZED 2i -> ZED SDK 4.2 OpenCV YAML.

Reads LEFT_UNRECTIFIED & RIGHT_UNRECTIFIED frames from a recorded underwater
checkerboard .svo2 (captured at HD1080 or HD2K with DEPTH_MODE.NONE), runs
OpenCV stereo calibration (rational distortion model for flat underwater ports),
validates RMS error & 120 mm baseline, and writes a ZED-SDK-compatible YAML
(Size, K_LEFT, K_RIGHT, D_LEFT, D_RIGHT, 3x1 Rodrigues R, 3x1 mm T).

Usage:
  ros2 run mira2_perception zed_calibrate_underwater \
    --svo /workspace/logs/calib_hd1080.svo2 \
    --cols 9 --rows 6 --square-mm 40.0 \
    --out /workspace/src/mira2_perception/config/zed_underwater.yml
"""

import argparse
import os
import sys
from typing import List, Tuple

import cv2
import numpy as np


def _format_opencv_matrix(name: str, mat: np.ndarray) -> str:
    arr = np.asarray(mat, dtype=np.float64)
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    rows, cols = arr.shape
    flat = ", ".join(f"{float(v):.16e}" for v in arr.ravel())
    return (
        f"{name}: !!opencv-matrix\n"
        f"   rows: {rows}\n"
        f"   cols: {cols}\n"
        f"   dt: d\n"
        f"   data: [ {flat} ]\n"
    )


def write_zed_opencv_yaml(
    out_path: str,
    size_wh: Tuple[int, int],
    k_left: np.ndarray,
    d_left: np.ndarray,
    k_right: np.ndarray,
    d_right: np.ndarray,
    r_mat: np.ndarray,
    t_mm: np.ndarray,
):
    """Write exact YAML layout expected by sl.InitParameters.optional_opencv_calibration_file."""
    rvec, _ = cv2.Rodrigues(np.asarray(r_mat, dtype=np.float64))
    tvec = np.asarray(t_mm, dtype=np.float64).reshape(3, 1)

    def _pad14(d: np.ndarray) -> np.ndarray:
        flat = np.asarray(d, dtype=np.float64).ravel()
        out = np.zeros((1, 14), dtype=np.float64)
        n = min(14, flat.size)
        out[0, :n] = flat[:n]
        return out

    parent = os.path.dirname(os.path.abspath(out_path))
    if parent:
        os.makedirs(parent, exist_ok=True)

    content = (
        "%YAML:1.0\n"
        "---\n"
        f"Size: [ {int(size_wh[0])}, {int(size_wh[1])} ]\n"
        + _format_opencv_matrix("K_LEFT", k_left)
        + _format_opencv_matrix("K_RIGHT", k_right)
        + _format_opencv_matrix("D_LEFT", _pad14(d_left))
        + _format_opencv_matrix("D_RIGHT", _pad14(d_right))
        + _format_opencv_matrix("R", rvec.reshape(3, 1))
        + _format_opencv_matrix("T", tvec)
    )
    with open(out_path, "w") as f:
        f.write(content)

    # Round-trip verify with OpenCV FileStorage parser
    fs = cv2.FileStorage(out_path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise RuntimeError(f"OpenCV FileStorage failed to re-open {out_path}")
    for key in ("Size", "K_LEFT", "K_RIGHT", "D_LEFT", "D_RIGHT", "R", "T"):
        node = fs.getNode(key)
        if node.empty():
            fs.release()
            raise RuntimeError(f"Verification failed: missing key '{key}' in {out_path}")
    fs.release()


def _detect_corners(gray: np.ndarray, pattern: Tuple[int, int]):
    """Detect chessboard corners robustly in low-contrast murky water."""
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    enh = clahe.apply(gray)

    if hasattr(cv2, "findChessboardCornersSB"):
        flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY
        ok, corners = cv2.findChessboardCornersSB(enh, pattern, flags)
        if ok:
            return True, corners.astype(np.float32)

    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(enh, pattern, flags)
    if not ok:
        return False, None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    return True, corners.astype(np.float32)


def parse_args():
    p = argparse.ArgumentParser(description="ZED 2i Offline Underwater Stereo Calibrator")
    p.add_argument("--svo", required=True, help="Underwater checkerboard .svo2 (recorded at HD1080 or HD2K)")
    p.add_argument("--cols", type=int, required=True, help="Inner corners horizontally (squares_x - 1)")
    p.add_argument("--rows", type=int, required=True, help="Inner corners vertically (squares_y - 1)")
    p.add_argument("--square-mm", type=float, required=True, help="Checkerboard square size in MILLIMETRES")
    p.add_argument("--out", required=True, help="Output OpenCV YAML path for --calib")
    p.add_argument("--stride", type=int, default=10, help="Sample every Nth SVO frame")
    p.add_argument("--max-pairs", type=int, default=60, help="Max stereo corner pairs to use")
    p.add_argument("--min-shift-px", type=float, default=25.0,
                   help="Skip duplicate stationary frames whose board center moved < N px")
    p.add_argument("--expected-baseline-mm", type=float, default=120.0,
                   help="Expected ZED 2i stereo baseline in mm (for sanity check)")
    return p.parse_args()


def main():
    args = parse_args()
    import pyzed.sl as sl

    if not os.path.exists(args.svo):
        print(f"[FATAL] SVO not found: {args.svo}", file=sys.stderr)
        sys.exit(1)

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), dtype=np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * float(args.square_mm)

    zed = sl.Camera()
    init = sl.InitParameters()
    init.set_from_svo_file(args.svo)
    init.svo_real_time_mode = False
    init.depth_mode = sl.DEPTH_MODE.NONE
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        print(f"[FATAL] ZED open failed: {err}", file=sys.stderr)
        sys.exit(1)

    total = int(zed.get_svo_number_of_frames())
    res = zed.get_camera_information().camera_configuration.resolution
    img_w, img_h = int(res.width), int(res.height)
    print(f"[INFO] SVO: {args.svo} | {img_w}x{img_h} | {total} frames | pattern={pattern} ({args.square_mm} mm)")

    rt = sl.RuntimeParameters()
    mat_l, mat_r = sl.Mat(), sl.Mat()
    obj_pts: List[np.ndarray] = []
    img_pts_l: List[np.ndarray] = []
    img_pts_r: List[np.ndarray] = []
    last_center = None

    idx = 0
    while len(obj_pts) < args.max_pairs:
        g_err = zed.grab(rt)
        if g_err == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
            break
        if g_err != sl.ERROR_CODE.SUCCESS:
            continue
        idx += 1
        if idx % args.stride != 0:
            continue

        # Calibrate on unrectified views per ZED SDK OpenCV calibration spec
        zed.retrieve_image(mat_l, sl.VIEW.LEFT_UNRECTIFIED)
        zed.retrieve_image(mat_r, sl.VIEW.RIGHT_UNRECTIFIED)
        gray_l = cv2.cvtColor(mat_l.get_data(), cv2.COLOR_BGRA2GRAY)
        gray_r = cv2.cvtColor(mat_r.get_data(), cv2.COLOR_BGRA2GRAY)

        ok_l, c_l = _detect_corners(gray_l, pattern)
        if not ok_l:
            continue
        ok_r, c_r = _detect_corners(gray_r, pattern)
        if not ok_r:
            continue

        center = c_l.mean(axis=0).ravel()
        if last_center is not None and float(np.linalg.norm(center - last_center)) < args.min_shift_px:
            continue
        last_center = center

        obj_pts.append(objp)
        img_pts_l.append(c_l)
        img_pts_r.append(c_r)
        print(f"  [{len(obj_pts):2d}/{args.max_pairs}] Accepted stereo pair at frame {idx}/{total}", flush=True)

    zed.close()

    if len(obj_pts) < 15:
        print(
            f"[FATAL] Only found {len(obj_pts)} valid stereo checkerboard pairs (need >= 15). "
            "Check --cols/--rows or lower --stride / improve lighting.",
            file=sys.stderr,
        )
        sys.exit(1)

    print(f"[INFO] Running monocular + stereo calibration on {len(obj_pts)} pairs...")
    mono_flags = cv2.CALIB_RATIONAL_MODEL
    rms_l, k_l, d_l, _, _ = cv2.calibrateCamera(obj_pts, img_pts_l, (img_w, img_h), None, None, flags=mono_flags)
    rms_r, k_r, d_r, _, _ = cv2.calibrateCamera(obj_pts, img_pts_r, (img_w, img_h), None, None, flags=mono_flags)

    stereo_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
    stereo_flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_RATIONAL_MODEL
    rms_s, k_l, d_l, k_r, d_r, R_mat, T_mm, _, _ = cv2.stereoCalibrate(
        obj_pts, img_pts_l, img_pts_r,
        k_l, d_l, k_r, d_r,
        (img_w, img_h),
        criteria=stereo_criteria,
        flags=stereo_flags,
    )

    baseline_mm = float(np.linalg.norm(T_mm))
    write_zed_opencv_yaml(args.out, (img_w, img_h), k_l, d_l, k_r, d_r, R_mat, T_mm)

    print("\n" + "=" * 64)
    print("  ZED 2i UNDERWATER STEREO CALIBRATION SUMMARY")
    print("=" * 64)
    print(f"  Output YAML         : {args.out}")
    print(f"  Resolution          : {img_w} x {img_h}")
    print(f"  Pairs used          : {len(obj_pts)}")
    print(f"  Mono RMS (L / R)    : {rms_l:.3f} px / {rms_r:.3f} px")
    print(f"  Stereo RMS error    : {rms_s:.3f} px  (target < 0.60 px)")
    print(f"  Calibrated baseline : {baseline_mm:.2f} mm  (expected ~{args.expected_baseline_mm:.1f} mm)")
    print(f"  T (mm)              : [{T_mm[0,0]:.2f}, {T_mm[1,0]:.2f}, {T_mm[2,0]:.2f}]")
    if rms_s > 0.8:
        print("  [WARN] High stereo RMS (> 0.8 px) — re-capture sharper/less motion-blurred views!")
    if abs(baseline_mm - args.expected_baseline_mm) > 8.0:
        print("  [WARN] Baseline deviates > 8 mm from 120 mm — check --square-mm and board flatness!")
    else:
        print("  [PASS] Baseline & format validated. Ready for zed_yolo_tracker --calib!")
    print("=" * 64)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Offline SAUVC Perception Toolkit for ZED 2i .svo2 clips & tracker CSV logs.

Subcommands:
  1. bench        Replay an .svo2 across ZED depth modes (PERFORMANCE, QUALITY,
                  ULTRA, NEURAL_LIGHT, NEURAL) + YOLO to measure FPS, 3D lock %,
                  depth jitter (cm), VIO uptime, and ground-truth error.
  2. extract      Extract strided left frames from .svo2 into a YOLO dataset folder,
                  optionally auto-prelabeling with an existing model.
  3. analyze-csv  Summarize any --log-csv output from zed_yolo_tracker.py
                  (no pyzed/GPU required — runs on any laptop!).
"""

import argparse
from collections import defaultdict
import csv
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional

import numpy as np


# ---------------------------------------------------------------------------
# Subcommand 1: Offline Multi-Mode SVO2 Benchmark (runs on Orin / GPU host)
# ---------------------------------------------------------------------------

def _apply_enhance(img_bgr: np.ndarray, mode: str, clahe):
    import cv2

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


def _bench_single_mode(args, mode_name: str, model, sl, cv2) -> Optional[dict]:
    if not hasattr(sl.DEPTH_MODE, mode_name):
        print(f"[SKIP] DEPTH_MODE.{mode_name} not available in this ZED SDK")
        return None

    zed = sl.Camera()
    init = sl.InitParameters()
    init.set_from_svo_file(args.svo)
    init.svo_real_time_mode = False
    init.coordinate_units = sl.UNIT.METER
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
    init.depth_mode = getattr(sl.DEPTH_MODE, mode_name)
    init.depth_minimum_distance = float(args.min_depth)
    init.depth_maximum_distance = float(args.max_depth)
    init.depth_stabilization = int(args.depth_stab)

    if args.calib:
        init.optional_opencv_calibration_file = args.calib
        init.camera_disable_self_calib = True

    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        print(f"[ERROR] Failed to open SVO in {mode_name}: {err}")
        return None

    if args.roi_mask and os.path.exists(args.roi_mask) and hasattr(zed, "set_region_of_interest"):
        roi_mat = sl.Mat()
        if roi_mat.read(args.roi_mask) == sl.ERROR_CODE.SUCCESS:
            zed.set_region_of_interest(roi_mat)

    tp = sl.PositionalTrackingParameters()
    tp.enable_area_memory = False
    tp.enable_imu_fusion = True
    tp.set_gravity_as_origin = True
    tp.enable_pose_smoothing = True
    if hasattr(sl, "POSITIONAL_TRACKING_MODE") and hasattr(sl.POSITIONAL_TRACKING_MODE, "GEN_2"):
        tp.mode = sl.POSITIONAL_TRACKING_MODE.GEN_2
    zed.enable_positional_tracking(tp)

    op = sl.ObjectDetectionParameters()
    op.detection_model = sl.OBJECT_DETECTION_MODEL.CUSTOM_BOX_OBJECTS
    op.enable_tracking = True
    op.enable_segmentation = False
    op.max_range = float(args.max_depth)
    zed.enable_object_detection(op)

    rt = sl.RuntimeParameters()
    rt.enable_depth = True
    rt.enable_fill_mode = False
    rt.confidence_threshold = int(args.depth_conf)
    rt.texture_confidence_threshold = int(args.texture_conf)
    rt.remove_saturated_areas = True
    rt.measure3D_reference_frame = sl.REFERENCE_FRAME.CAMERA
    obj_rt = sl.ObjectDetectionRuntimeParameters()

    img_mat = sl.Mat()
    objects = sl.Objects()
    pose = sl.Pose()
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if args.enhance != "none" else None

    target_filter = args.target_class.strip().lower()
    grab_ms_list, yolo_ms_list, trk_ms_list = [], [], []
    vio_ok_count = 0
    total_frames = 0
    total_2d = 0
    total_3d_ok = 0
    per_class_2d: Dict[str, int] = defaultdict(int)
    per_class_3d: Dict[str, int] = defaultdict(int)
    per_class_x: Dict[str, List[float]] = defaultdict(list)

    if args.start_frame > 0:
        zed.set_svo_position(args.start_frame)

    t_wall0 = time.perf_counter()
    try:
        while args.max_frames <= 0 or total_frames < args.max_frames:
            t0 = time.perf_counter()
            gerr = zed.grab(rt)
            if gerr == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                break
            if gerr != sl.ERROR_CODE.SUCCESS:
                continue
            zed.retrieve_image(img_mat, sl.VIEW.LEFT)
            img_bgr = cv2.cvtColor(img_mat.get_data(), cv2.COLOR_BGRA2BGR)
            img_h, img_w = img_bgr.shape[:2]
            grab_ms_list.append((time.perf_counter() - t0) * 1000.0)
            total_frames += 1

            if zed.get_position(pose, sl.REFERENCE_FRAME.WORLD) == sl.POSITIONAL_TRACKING_STATE.OK:
                vio_ok_count += 1

            t0 = time.perf_counter()
            yolo_in = _apply_enhance(img_bgr, args.enhance, clahe)
            res = model.predict(
                yolo_in, imgsz=args.imgsz, conf=args.conf, iou=args.iou, verbose=False
            )[0]
            yolo_ms_list.append((time.perf_counter() - t0) * 1000.0)

            custom_boxes = []
            boxes = res.boxes
            if boxes is not None and len(boxes) > 0:
                xyxy = boxes.xyxy.cpu().numpy()
                cls_ids = boxes.cls.cpu().numpy().astype(int)
                confs = boxes.conf.cpu().numpy()
                for i in range(len(boxes)):
                    cid = int(cls_ids[i])
                    cname = str(model.names.get(cid, f"class_{cid}")).lower()
                    if target_filter and cname != target_filter:
                        continue
                    x1 = max(0, min(img_w - 1, int(round(xyxy[i, 0]))))
                    y1 = max(0, min(img_h - 1, int(round(xyxy[i, 1]))))
                    x2 = max(0, min(img_w - 1, int(round(xyxy[i, 2]))))
                    y2 = max(0, min(img_h - 1, int(round(xyxy[i, 3]))))
                    if (x2 - x1) < 4 or (y2 - y1) < 4:
                        continue
                    cb = sl.CustomBoxObjectData()
                    cb.unique_object_id = sl.generate_unique_id()
                    cb.bounding_box_2d = np.array(
                        [[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.int32
                    )
                    cb.label = cid
                    cb.probability = float(confs[i])
                    cb.is_grounded = False
                    custom_boxes.append(cb)
                    total_2d += 1
                    per_class_2d[cname] += 1

            t0 = time.perf_counter()
            zed.ingest_custom_box_objects(custom_boxes)
            rerr = zed.retrieve_objects(objects, obj_rt)
            trk_ms_list.append((time.perf_counter() - t0) * 1000.0)

            if rerr == sl.ERROR_CODE.SUCCESS:
                for obj in objects.object_list:
                    if obj.tracking_state != sl.OBJECT_TRACKING_STATE.OK:
                        continue
                    pos = np.asarray(obj.position, dtype=np.float32)
                    if pos.shape != (3,) or not np.all(np.isfinite(pos)):
                        continue
                    x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
                    dist = math.sqrt(x * x + y * y + z * z)
                    if x <= 0.0 or dist < args.min_depth or dist > args.max_depth:
                        continue
                    cname = str(model.names.get(int(obj.raw_label), f"class_{obj.raw_label}")).lower()
                    if target_filter and cname != target_filter:
                        continue
                    total_3d_ok += 1
                    per_class_3d[cname] += 1
                    per_class_x[cname].append(x)
    finally:
        zed.disable_object_detection()
        zed.disable_positional_tracking()
        zed.close()

    wall_s = max(1e-6, time.perf_counter() - t_wall0)
    fps = total_frames / wall_s

    all_x = [v for xs in per_class_x.values() for v in xs]
    med_x = float(np.median(all_x)) if all_x else float("nan")
    jitter_cm = float(np.std(np.diff(all_x)) * 100.0) if len(all_x) >= 3 else float("nan")
    err_cm = (med_x - args.true_dist) * 100.0 if (args.true_dist and all_x) else float("nan")
    lock_pct = (100.0 * total_3d_ok / total_2d) if total_2d > 0 else 0.0

    per_class_summary = {}
    for cname in sorted(set(per_class_2d.keys()) | set(per_class_3d.keys())):
        n2 = per_class_2d[cname]
        n3 = per_class_3d[cname]
        xs = per_class_x[cname]
        per_class_summary[cname] = {
            "n_2d": n2,
            "n_3d": n3,
            "lock_pct": round(100.0 * n3 / n2, 1) if n2 > 0 else 0.0,
            "med_x_m": round(float(np.median(xs)), 3) if xs else None,
            "jitter_cm": round(float(np.std(np.diff(xs)) * 100.0), 2) if len(xs) >= 3 else None,
        }

    return {
        "mode": mode_name,
        "frames": total_frames,
        "fps": round(fps, 1),
        "grab_ms": round(float(np.mean(grab_ms_list)), 2) if grab_ms_list else 0.0,
        "yolo_ms": round(float(np.mean(yolo_ms_list)), 2) if yolo_ms_list else 0.0,
        "track_ms": round(float(np.mean(trk_ms_list)), 2) if trk_ms_list else 0.0,
        "p95_total_ms": round(
            float(np.percentile(np.array(grab_ms_list) + np.array(yolo_ms_list) + np.array(trk_ms_list), 95)), 2
        ) if grab_ms_list else 0.0,
        "vio_ok_pct": round(100.0 * vio_ok_count / max(1, total_frames), 1),
        "n_2d": total_2d,
        "n_3d": total_3d_ok,
        "lock_pct": round(lock_pct, 1),
        "med_x_m": None if math.isnan(med_x) else round(med_x, 3),
        "err_cm": None if math.isnan(err_cm) else round(err_cm, 1),
        "jitter_cm": None if math.isnan(jitter_cm) else round(jitter_cm, 2),
        "per_class": per_class_summary,
    }


def cmd_bench(args):
    import cv2
    import pyzed.sl as sl
    from ultralytics import YOLO

    if not os.path.exists(args.svo):
        sys.exit(f"[ERROR] SVO file not found: {args.svo}")
    if not os.path.exists(args.model):
        sys.exit(f"[ERROR] Model not found: {args.model}")

    print(f"Loading YOLO model: {args.model}")
    model = YOLO(args.model, task="detect")
    # Warmup
    dummy = np.zeros((args.imgsz, args.imgsz, 3), dtype=np.uint8)
    model.predict(dummy, imgsz=args.imgsz, conf=args.conf, iou=args.iou, verbose=False)

    modes = [m.strip().upper() for m in args.modes.split(",") if m.strip()]
    results = []
    for m in modes:
        print(f"\n>>> Benchmarking {m} on {os.path.basename(args.svo)} ...")
        r = _bench_single_mode(args, m, model, sl, cv2)
        if r is not None:
            results.append(r)

    print("\n" + "=" * 108)
    print(f" SVO BENCHMARK: {args.svo} | enhance={args.enhance} | depth_conf={args.depth_conf} tex_conf={args.texture_conf}")
    print("=" * 108)
    print(
        f"{'Mode':<13} | {'FPS':>5} | {'Grab':>5} {'YOLO':>5} {'Trk':>5} {'P95':>6} | "
        f"{'VIO OK':>6} | {'2D':>5} {'3D':>5} {'Lock%':>6} | {'MedX':>6} {'Err(cm)':>7} {'Jit(cm)':>7}"
    )
    print("-" * 108)
    for r in results:
        mx = f"{r['med_x_m']:.2f}m" if r["med_x_m"] is not None else "  --  "
        er = f"{r['err_cm']:+6.1f}" if r["err_cm"] is not None else "    -- "
        jt = f"{r['jitter_cm']:6.2f}" if r["jitter_cm"] is not None else "    -- "
        print(
            f"{r['mode']:<13} | {r['fps']:5.1f} | {r['grab_ms']:5.1f} {r['yolo_ms']:5.1f} "
            f"{r['track_ms']:5.1f} {r['p95_total_ms']:6.1f} | {r['vio_ok_pct']:5.1f}% | "
            f"{r['n_2d']:5d} {r['n_3d']:5d} {r['lock_pct']:5.1f}% | {mx:>6} {er:>7} {jt:>7}"
        )
    print("=" * 108)

    for r in results:
        if r["per_class"]:
            cls_bits = []
            for k, v in r["per_class"].items():
                mx_c = f"{v['med_x_m']:.2f}m" if v["med_x_m"] is not None else "--"
                jt_c = f"{v['jitter_cm']:.2f}cm" if v["jitter_cm"] is not None else "--"
                cls_bits.append(
                    f"{k}: {v['n_3d']}/{v['n_2d']} ({v['lock_pct']}% lock, medX={mx_c}, jit={jt_c})"
                )
            print(f"  [{r['mode']}] " + " | ".join(cls_bits))

    if args.out_json:
        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w") as f:
            json.dump(results, f, indent=2)
        print(f"\nSaved JSON report -> {args.out_json}")


# ---------------------------------------------------------------------------
# Subcommand 2: SVO2 -> YOLO Dataset Frame Extractor (+ Optional Auto-Label)
# ---------------------------------------------------------------------------

def cmd_extract(args):
    import cv2
    import pyzed.sl as sl

    if not os.path.exists(args.svo):
        sys.exit(f"[ERROR] SVO file not found: {args.svo}")

    img_dir = os.path.join(args.out_dir, "images")
    lbl_dir = os.path.join(args.out_dir, "labels")
    os.makedirs(img_dir, exist_ok=True)
    if args.autolabel:
        os.makedirs(lbl_dir, exist_ok=True)

    model = None
    if args.autolabel:
        from ultralytics import YOLO
        if not args.model or not os.path.exists(args.model):
            sys.exit("[ERROR] --autolabel requires a valid --model path")
        model = YOLO(args.model, task="detect")
        with open(os.path.join(args.out_dir, "classes.txt"), "w") as f:
            for cid in sorted(model.names.keys()):
                f.write(f"{model.names[cid]}\n")

    zed = sl.Camera()
    init = sl.InitParameters()
    init.set_from_svo_file(args.svo)
    init.svo_real_time_mode = False
    init.depth_mode = sl.DEPTH_MODE.NONE  # Ultra-fast extraction (no depth compute)
    if args.calib:
        init.optional_opencv_calibration_file = args.calib
        init.camera_disable_self_calib = True

    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        sys.exit(f"[ERROR] ZED open failed: {err}")

    rt = sl.RuntimeParameters()
    img_mat = sl.Mat()
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if args.enhance != "none" else None
    prefix = args.prefix or os.path.splitext(os.path.basename(args.svo))[0]

    idx = 0
    saved = 0
    try:
        while True:
            gerr = zed.grab(rt)
            if gerr == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                break
            if gerr != sl.ERROR_CODE.SUCCESS:
                continue
            if idx % args.stride == 0:
                zed.retrieve_image(img_mat, sl.VIEW.LEFT)
                bgr = cv2.cvtColor(img_mat.get_data(), cv2.COLOR_BGRA2BGR)
                bgr = _apply_enhance(bgr, args.enhance, clahe)
                stem = f"{prefix}_{idx:06d}"
                out_img = os.path.join(img_dir, f"{stem}.jpg")
                cv2.imwrite(out_img, bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])

                if model is not None:
                    res = model.predict(bgr, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]
                    lines = []
                    if res.boxes is not None and len(res.boxes) > 0:
                        xywhn = res.boxes.xywhn.cpu().numpy()
                        cids = res.boxes.cls.cpu().numpy().astype(int)
                        for b_i in range(len(res.boxes)):
                            cx, cy, bw, bh = xywhn[b_i]
                            lines.append(f"{cids[b_i]} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}\n")
                    with open(os.path.join(lbl_dir, f"{stem}.txt"), "w") as lf:
                        lf.writelines(lines)

                saved += 1
                if args.max_images > 0 and saved >= args.max_images:
                    break
            idx += 1
    finally:
        zed.close()

    print(f"Extracted {saved} frames (from {idx} scanned) -> {args.out_dir}")


# ---------------------------------------------------------------------------
# Subcommand 3: Post-Run CSV Flight Telemetry Analyzer (zero pyzed needed!)
# ---------------------------------------------------------------------------

def cmd_analyze_csv(args):
    if not os.path.exists(args.csv):
        sys.exit(f"[ERROR] CSV file not found: {args.csv}")

    ts_list = []
    grab_l, yolo_l, trk_l = [], [], []
    vio_ok_l = []
    floor_l = []
    n2d_sum = n3d_sum = nref_sum = 0
    frames_with_2d = frames_with_3d = 0
    per_cls_x: Dict[str, List[float]] = defaultdict(list)
    per_cls_y: Dict[str, List[float]] = defaultdict(list)
    temp_l, press_l = [], []

    with open(args.csv, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                ts_list.append(float(row["wall_ts"]))
                grab_l.append(float(row["grab_ms"]))
                yolo_l.append(float(row["yolo_ms"]))
                trk_l.append(float(row["track_ms"]))
                vio_ok_l.append(int(row["vio_ok"]))
                n2 = int(row["n_2d"])
                n3 = int(row["n_3d"])
                nr = int(row["n_reflect"])
                n2d_sum += n2
                n3d_sum += n3
                nref_sum += nr
                if n2 > 0:
                    frames_with_2d += 1
                if n3 > 0:
                    frames_with_3d += 1
                if row["floor_alt_m"]:
                    floor_l.append(float(row["floor_alt_m"]))
                if row["target_class"] and row["target_x"]:
                    per_cls_x[row["target_class"]].append(float(row["target_x"]))
                    per_cls_y[row["target_class"]].append(float(row["target_y"]))
                if row["hull_temp_c"]:
                    temp_l.append(float(row["hull_temp_c"]))
                if row["hull_press_hpa"]:
                    press_l.append(float(row["hull_press_hpa"]))
            except (KeyError, ValueError):
                continue

    n = len(ts_list)
    if n == 0:
        sys.exit("[ERROR] No valid rows found in CSV")

    dur_s = max(1e-6, ts_list[-1] - ts_list[0])
    avg_fps = (n - 1) / dur_s if n > 1 else 0.0
    tot_ms = np.array(grab_l) + np.array(yolo_l) + np.array(trk_l)
    vio_pct = 100.0 * sum(vio_ok_l) / n
    lock_pct = (100.0 * n3d_sum / n2d_sum) if n2d_sum > 0 else 0.0

    print("\n" + "=" * 72)
    print(f" PERCEPTION FLIGHT LOG REPORT: {args.csv}")
    print("=" * 72)
    print(f"Frames / Duration   : {n} frames over {dur_s:.2f} s  (Effective FPS: {avg_fps:.1f})")
    print(f"Stage Latency (avg) : Grab {np.mean(grab_l):.2f} ms | YOLO {np.mean(yolo_l):.2f} ms | Track {np.mean(trk_l):.2f} ms")
    print(f"Total Loop Latency  : P50 {np.percentile(tot_ms, 50):.2f} ms | P95 {np.percentile(tot_ms, 95):.2f} ms | P99 {np.percentile(tot_ms, 99):.2f} ms | Max {np.max(tot_ms):.2f} ms")
    print(f"VIO Tracking Uptime : {vio_pct:.1f}% ({sum(vio_ok_l)}/{n} frames OK)")
    print(f"Detections          : 2D={n2d_sum} ({frames_with_2d} frames) | 3D={n3d_sum} ({frames_with_3d} frames) | 3D Lock Ratio={lock_pct:.1f}%")
    print(f"Surface Reflections : {nref_sum} rejected")
    if floor_l:
        print(f"Pool Floor Altitude : min {np.min(floor_l):.2f} m | median {np.median(floor_l):.2f} m | max {np.max(floor_l):.2f} m")
    if temp_l or press_l:
        t_s = f"{np.min(temp_l):.1f}..{np.max(temp_l):.1f} C" if temp_l else "--"
        p_s = f"{np.min(press_l):.1f}..{np.max(press_l):.1f} hPa" if press_l else "--"
        print(f"Hull Diagnostics    : Temp {t_s} | Internal Baro {p_s}")

    if per_cls_x:
        print("-" * 72)
        print("PRIMARY TARGET STATS BY CLASS:")
        for cname in sorted(per_cls_x.keys()):
            xs = np.array(per_cls_x[cname])
            ys = np.array(per_cls_y[cname])
            jit_cm = float(np.std(np.diff(xs)) * 100.0) if len(xs) >= 3 else 0.0
            err_str = ""
            if args.true_dist:
                err_cm = (float(np.median(xs)) - args.true_dist) * 100.0
                err_str = f" | Err vs {args.true_dist:.2f}m: {err_cm:+.1f} cm"
            print(
                f"  {cname:<14} : n={len(xs):4d} | X(fwd) med={np.median(xs):.2f}m "
                f"[{np.min(xs):.2f}..{np.max(xs):.2f}] | Y(lat) med={np.median(ys):+.2f}m | "
                f"Jitter={jit_cm:.2f}cm{err_str}"
            )
    print("=" * 72 + "\n")


# ---------------------------------------------------------------------------
# CLI Entry Point
# ---------------------------------------------------------------------------

def main():
    p = argparse.ArgumentParser(description="SAUVC ZED 2i Offline Benchmark & Analysis Toolkit")
    sub = p.add_subparsers(dest="cmd", required=True)

    # bench
    pb = sub.add_parser("bench", help="Benchmark ZED depth modes + YOLO on an .svo2 clip")
    pb.add_argument("--svo", required=True, help="Input .svo/.svo2 clip")
    pb.add_argument("--model", required=True, help="YOLO .engine / .onnx / .pt model")
    pb.add_argument("--modes", default="PERFORMANCE,QUALITY,ULTRA,NEURAL_LIGHT",
                    help="Comma-separated ZED depth modes to compare")
    pb.add_argument("--calib", default="", help="Optional underwater OpenCV calibration YAML")
    pb.add_argument("--roi-mask", default="", help="Optional static chassis ROI PNG mask")
    pb.add_argument("--enhance", default="none", choices=["none", "clahe", "uw_wb"])
    pb.add_argument("--target-class", default="", help="Restrict stats to one class (e.g. orange_flare)")
    pb.add_argument("--true-dist", type=float, default=0.0,
                    help="Known ground-truth distance [m] from knotted rope (computes error in cm)")
    pb.add_argument("--imgsz", type=int, default=640)
    pb.add_argument("--conf", type=float, default=0.35)
    pb.add_argument("--iou", type=float, default=0.45)
    pb.add_argument("--min-depth", type=float, default=0.3)
    pb.add_argument("--max-depth", type=float, default=10.0)
    pb.add_argument("--depth-conf", type=int, default=60)
    pb.add_argument("--texture-conf", type=int, default=95)
    pb.add_argument("--depth-stab", type=int, default=30)
    pb.add_argument("--start-frame", type=int, default=0)
    pb.add_argument("--max-frames", type=int, default=0, help="0 = full clip")
    pb.add_argument("--out-json", default="", help="Optional output JSON report path")
    pb.set_defaults(func=cmd_bench)

    # extract
    pe = sub.add_parser("extract", help="Extract strided frames from .svo2 for YOLO labeling")
    pe.add_argument("--svo", required=True, help="Input .svo/.svo2 clip")
    pe.add_argument("--out-dir", required=True, help="Output dataset directory")
    pe.add_argument("--stride", type=int, default=10, help="Save 1 of every N frames")
    pe.add_argument("--max-images", type=int, default=0, help="Max frames to extract (0=all)")
    pe.add_argument("--prefix", default="", help="Filename prefix (defaults to SVO stem)")
    pe.add_argument("--calib", default="", help="Optional underwater calibration YAML (undistorts images)")
    pe.add_argument("--enhance", default="none", choices=["none", "clahe", "uw_wb"])
    pe.add_argument("--autolabel", action="store_true", help="Pre-generate YOLO .txt labels with --model")
    pe.add_argument("--model", default="", help="YOLO model path (required if --autolabel)")
    pe.add_argument("--imgsz", type=int, default=640)
    pe.add_argument("--conf", type=float, default=0.35)
    pe.set_defaults(func=cmd_extract)

    # analyze-csv
    pa = sub.add_parser("analyze-csv", help="Summarize a zed_yolo_tracker --log-csv flight log")
    pa.add_argument("--csv", required=True, help="Path to CSV flight log")
    pa.add_argument("--true-dist", type=float, default=0.0,
                    help="Optional known ground-truth distance [m] to compute cm error")
    pa.set_defaults(func=cmd_analyze_csv)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()

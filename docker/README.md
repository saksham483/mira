# Dual-Docker, Zenoh Bridge & ZED 2i Perception Guide

Operating and debugging manual for MIRA's split-ROS architecture (`ROS 2 Humble` Perception ↔ `Zenoh` ↔ `ROS 2 Jazzy` Controls ↔ `Topside`) and the `zed_yolo_tracker` perception + pool toolkit.

---

## 1. Architecture Overview

```
┌─────────────────────────────────────────┐       ┌─────────────────────────────────────────┐
│ mira-perception (ROS 2 Humble, Domain 10)│       │  mira-controls (ROS 2 Jazzy, Domain 20)  │
│  • ZED SDK 4.2 + CUDA 12.6 + TensorRT   │       │  • BehaviorTree.CPP (mira2_actions)     │
│  • zed_yolo_tracker / pool_record       │       │  • alt_master / guided_master (Pixhawk) │
│  • install_perception/                  │       │  • install_controls/                    │
└───────────────────┬─────────────────────┘       └───────────────────┬─────────────────────┘
                    │ CycloneDDS (lo only)                            │ CycloneDDS (lo only)
                    ▼                                                 ▼
┌─────────────────────────────────────────┐       ┌─────────────────────────────────────────┐
│ zenoh-perception (Domain 10, :7448)     │──────▶│ zenoh-controls (Domain 20, :7447)       │
│  REST admin: http://127.0.0.1:8002      │ TCP   │  REST admin: http://127.0.0.1:8020      │
└─────────────────────────────────────────┘       └───────────────────┬─────────────────────┘
                                                                      │ TCP (tether LAN :7447)
                                                                      ▼
                                                  ┌─────────────────────────────────────────┐
                                                  │ Topside Laptop (Domain 30, read-only)   │
                                                  │  • docker/zenoh/topside_rules.json5     │
                                                  │  • ffplay tcp://<ORIN_IP>:5000          │
                                                  └─────────────────────────────────────────┘
```

### Key Design Rules

- **Loopback-only DDS (`docker/cyclonedds_local.xml`):** Both ROS domains run on `network_mode: host` and `ipc: host`, bound strictly to `lo` (`127.0.0.1`) with multicast disabled. Domain 10 and Domain 20 only exchange topics explicitly listed in `docker/zenoh/*.json5`.
- **Safety isolation:** `docker/zenoh/perception_rules.json5` cannot publish `/master/commands`, `/controller/state`, or `/emergency_stop`. `docker/zenoh/topside_rules.json5` sets `publishers: []` (strictly read-only). Cross-domain ROS services and actions are blocked (`[]`).
- **Persistent Docker volumes (`docker-compose.yml`):**
  - `zed_resources` → `/usr/local/zed/resources` (caches ZED `NEURAL` / `NEURAL_LIGHT` TensorRT optimizations).
  - `zed_settings` → `/usr/local/zed/settings` (caches ZED factory calibration `.conf` for offline pool use).
  - `mira_ccache` → `/root/.ccache` (speeds up `mira-controls` C++ rebuilds).
- **Isolated build trees:** Perception builds into `build_perception/`, `install_perception/`, `log_perception/`. Controls builds into `build_controls/`, `install_controls/`, `log_controls/`. Container entrypoints (`docker/entrypoint_*.sh`) unset `VIRTUAL_ENV`, `PYTHONHOME`, and `ROS_LOCALHOST_ONLY` so host `.venv` or ROS env vars never leak into containers.

---

## 2. First-Time Setup & Build (Jetson Orin)

### Step 1 — Build Docker images

```bash
make docker-build-all
# Or individually:
make docker-build-perception
make docker-build-controls
```

> **Note:** `docker/perception.Dockerfile` targets Jetson Orin (`aarch64`, L4T R36.4 / JetPack 6). `.dockerignore` excludes `*.pt`, `*.onnx`, `*.engine`, and `*.trt` from image build contexts; at runtime the repo is bind-mounted at `/workspace`.

### Step 2 — Build ROS 2 workspaces

```bash
# Builds Perception (Humble, skips local cv_bridge to use ros-humble-cv-bridge)
make build-perception

# Builds Controls (Jazzy; add COMPETITION=SAUVC for SAUVC executables)
make build-controls COMPETITION=SAUVC

# Or both:
make build-all
```

### Step 3 — Export TensorRT `.engine` on the Orin

TensorRT `.engine` files are tied to the Orin's exact GPU and TensorRT version. Export inside `mira-perception`:

```bash
make mira-perception
yolo export model=/workspace/src/mira2_perception/models/weights/best.pt format=engine half=True imgsz=640
```

### Step 4 — Start the persistent stack

```bash
make up          # Starts zenoh-controls, zenoh-perception, mira-perception, mira-controls
make zenoh-status
```

Open interactive shells anytime (safe across multiple terminals):

```bash
make mira-perception   # Domain 10, Humble + ZED + YOLO
make mira-controls     # Domain 20, Jazzy + Pixhawk + BT
```

Shut down cleanly:

```bash
make down              # Keeps zed_resources, zed_settings, mira_ccache intact
```

> **Warning:** Never run `docker compose down -v` before a pool session—it deletes `zed_settings` and `zed_resources`, forcing re-download of ZED factory calibration and a 3–5 minute `NEURAL` depth re-optimization.

---

## 3. Operating Procedures

### A. Dry-Table Preflight (Before Entering Water)

```bash
make up
make pool-preflight
```

Verify in the output:
1. **Disk space:** `>= 15 GB` free under `/workspace`.
2. **USB 3.0 link:** `lsusb -t` shows `5000M` (not `480M`) for Stereolabs ZED (`2b03`).
3. **Containers:** `zenoh-controls` (`healthy`), `zenoh-perception` (`healthy`), `mira-perception`, `mira-controls` are up.
4. **Offline calibration cache:** `/usr/local/zed/settings` contains the camera serial `.conf` file.

### B. Zero-Drop Raw Recording (`pool_record.py`)

Use `pool-record` (`DEPTH_MODE.NONE`) when capturing stereo calibration clips or raw dataset runs without GPU depth overhead:

```bash
# Underwater checkerboard calibration (HD1080 @ 30 FPS)
make pool-record TAG=calib RES=HD1080 FPS=30

# Dataset / knotted-rope depth ground truth (HD720 @ 60 FPS)
make pool-record TAG=depth_truth RES=HD720 FPS=60

# Timed 10-second ISP test clip
make pool-record TAG=isp_wb4500 RES=HD720 FPS=60 DUR=10
```

View the 10 FPS framing preview on the topside laptop:

```bash
ffplay -fflags nobuffer -flags low_delay -framedrop tcp://<ORIN_IP>:5000
```

Press `Ctrl+C` (or wait for `DUR`) to stop cleanly; recording also stops automatically if free disk drops below `1.0 GB`. Output is saved under `logs/<timestamp>_<TAG>_<RES>_<FPS>fps.svo2`.

### C. Offline Underwater Stereo Calibration (`zed_calibrate_underwater.py`)

Flat acrylic ports refract light underwater (~1.33× apparent magnification). Calibrate offline from the `HD1080` checkerboard `.svo2`:

```bash
make pool-calib SVO=logs/<timestamp>_calib_HD1080_30fps.svo2 COLS=9 ROWS=6 SQUARE_MM=40.0
```

This reads `LEFT_UNRECTIFIED` and `RIGHT_UNRECTIFIED`, fits `cv2.CALIB_RATIONAL_MODEL`, writes `/workspace/src/mira2_perception/config/zed_underwater.yml`, and checks:
- Stereo RMS reprojection error (target `< 0.60 px`, warns `> 0.80 px`).
- Stereo baseline vs ZED 2i's `120 mm` (warns if `> ±8 mm` off—indicates wrong `--square-mm` or blurry corners).

### D. Live Pool Run (`zed_yolo_tracker.py`)

```bash
make pool-live \
  TAG=gate_test \
  MODEL=/workspace/src/mira2_perception/models/weights/best.engine \
  CALIB=/workspace/src/mira2_perception/config/zed_underwater.yml
```

View the split `RGB | TURBO Depth` live debug stream from topside (`:5000`):

```bash
ffplay -fflags nobuffer -flags low_delay -framedrop tcp://<ORIN_IP>:5000
```

What `zed_yolo_tracker.py` publishes (ROS REP-103 FLU: `+X` forward, `+Y` left, `+Z` up):

| Topic | Type | Notes |
|---|---|---|
| `/vision/detections` | `vision_msgs/Detection2DArray` | Normalized `[0..1]` 2D boxes (reflection-filtered) |
| `/vision/detections_3d` | `vision_msgs/Detection3DArray` | 3D FLU centroids, sizes, voted classes, track IDs |
| `/vision/target_pose` | `geometry_msgs/PoseStamped` | Closest `OK` track (`--target-class` filters class) |
| `/zed/pose` | `geometry_msgs/PoseStamped` | Gravity-aligned VIO pose in `odom` |
| `/zed/velocity` | `geometry_msgs/TwistStamped` | Body-frame EMA linear velocity + IMU gyro |
| `/zed/imu` | `sensor_msgs/Imu` | ZED 2i IMU in FLU (`m/s²`, `rad/s`) |
| `/zed/floor_altitude` | `std_msgs/Float32` | Vertical height above pool floor (`m`) |
| `/zed/odom` | `nav_msgs/Odometry` | Published when `--publish-odom` is set |

Useful tuning flags (pass directly to `ros2 run mira2_perception zed_yolo_tracker ...` inside `make mira-perception`):
- **Mask chassis/bolts:** `--roi-crop-margins 0.12,0.05,0.0,0.0` (L,R,T,B fractions) or `--roi-mask /path/mask.png`.
- **Thin flares / low texture:** `--depth-mode NEURAL_LIGHT --fps 30 --depth-conf 50 --texture-conf 90`.
- **Water-surface reflection rejection:** `--surface-pressure-hpa 1013.25 --surface-margin-m 0.15` (subscribes to `/master/telemetry`) or static `--max-target-z 0.8`.
- **Flare class flicker suppression:** `--class-vote-window 7`.
- **Underwater contrast/WB (YOLO only; ZED stereo stays raw):** `--enhance clahe` or `--enhance uw_wb`, `--wb-temp 4500 --ae-roi-top 0.30`.

### E. Offline Benchmarking, Frame Extraction & CSV Analysis (`svo_benchmark.py`)

Compare all ZED depth modes offline against a knotted-rope clip:

```bash
# SVO must be relative to /workspace (e.g., logs/...)
make pool-bench \
  SVO=logs/<clip>.svo2 \
  MODEL=/workspace/src/mira2_perception/models/weights/best.engine \
  CALIB=/workspace/src/mira2_perception/config/zed_underwater.yml \
  TRUE_DIST=2.0
```

Summarize any `--log-csv` run (works on any laptop—no GPU or `pyzed` needed):

```bash
make csv-report CSV=logs/<run>.csv TRUE_DIST=2.0
```

Extract frames for YOLO labeling inside `mira-perception`:

```bash
ros2 run mira2_perception svo_benchmark extract \
  --svo /workspace/logs/<clip>.svo2 \
  --out-dir /workspace/datasets/pool_run1 \
  --stride 15 --autolabel --model /workspace/src/mira2_perception/models/weights/best.engine
```

### F. Topside Read-Only Monitoring (Domain 30)

On the topside laptop (with `zenoh-bridge-ros2dds` and `ROS_DOMAIN_ID=30`):

```bash
zenoh-bridge-ros2dds -c docker/zenoh/topside_rules.json5
# In another terminal:
ROS_DOMAIN_ID=30 ros2 topic list
ROS_DOMAIN_ID=30 ros2 topic echo /zed/pose
```

---

## 4. Step-by-Step Debugging Procedure

Follow this order whenever something fails—isolate **Hardware → Container → ROS Domain → Zenoh Bridge → Node**:

1. **Check containers & health:**
   ```bash
   docker compose ps
   ```
   Both `zenoh-controls` and `zenoh-perception` must show `(healthy)`. If not, run `make zenoh-logs`.
2. **Check bridged routes:**
   ```bash
   make zenoh-status
   ```
   Verify expected topic routes appear in both `:8020` (Controls) and `:8002` (Perception).
3. **Test inside a single domain first:**
   - In `make mira-perception`: `ros2 topic hz /vision/detections_3d` and `ros2 topic echo /zed/pose --once`.
   - In `make mira-controls`: `ros2 topic hz /vision/detections_3d` (confirms Zenoh bridged it from Domain 10 → 20).
4. **Verify DDS env vars in the active shell:**
   ```bash
   env | grep -E "ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|ROS_LOCALHOST_ONLY"
   ```
   - `mira-perception` must have `ROS_DOMAIN_ID=10`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `CYCLONEDDS_URI=file:///workspace/docker/cyclonedds_local.xml`.
   - `mira-controls` must have `ROS_DOMAIN_ID=20` with the same CycloneDDS vars.
5. **Inspect visual overlays & CSV logs:**
   Run `zed_yolo_tracker` with `--debug-view rgbd --log-csv /workspace/logs/debug.csv` and watch `ffplay` (`2D:` white YOLO boxes vs colored 3D tracks vs `[REFLECT]` gray boxes vs black depth holes).

---

## 5. Troubleshooting Reference (Potential Issues & Solutions)

### Dual-Docker & Build Issues

| Symptom | Cause | Fix |
|---|---|---|
| `build_perception/` or `src/` files owned by `root` on host | Containers run as `root` against mounted `.:/workspace` | Run `make docker-fix-perms` (or `sudo chown -R $(id -u):$(id -g) .`). |
| `mira-perception` fails to build/start on x86 laptop | `perception.Dockerfile` uses JetPack 6 `l4t-r36.4` (`aarch64`) + `runtime: nvidia` | Build/run `mira-perception` on Jetson Orin; use `make csv-report` natively on laptops. |
| `colcon build` fails with mixed Python/ROS errors or stale CMake cache | Host `.venv` or old `build/` paths leaked in | Use `make build-perception` / `make build-controls`; if corrupted, run `make clean-dual && make build-all`. |
| `No module named 'cv_bridge'` or `numpy.dtype size changed` in `mira-perception` | `pip install` upgraded NumPy to `2.x`, breaking `pyzed` / Humble `cv_bridge` | Rebuild `mira-perception` (`perception.Dockerfile` pins `numpy==1.26.4`, `opencv-python<4.12`); keep skipping local `cv_bridge` in `build-perception`. |
| `yolo` fails with TensorRT deserialization / engine error | `.engine` was exported on a different GPU or TensorRT version | Re-export `.engine` directly inside `mira-perception` on the target Orin. |

### Zenoh Bridge & Cross-Domain Issues

| Symptom | Cause | Fix |
|---|---|---|
| Topics visible in `mira-perception` (Domain 10) but missing in `mira-controls` (Domain 20) | Topic missing from allowlist, or `zenoh-perception` not connected to `:7447` | Check `make zenoh-logs` & `make zenoh-status`. Ensure the topic is listed in **both** `perception_rules.json5` (`allow.publishers`) and `controls_rules.json5` (`allow.subscribers`). |
| `ros2 service call` or actions fail across containers | Cross-domain services/actions are explicitly blocked (`[]`) in Zenoh rules | Run service clients in the same container/domain as the server, or bridge via a topic. |
| No discovery even inside the same container | `lo` interface issue, wrong `ROS_DOMAIN_ID`, or FastDDS used instead of CycloneDDS | Source `/workspace/docker/entrypoint_*.sh` and confirm `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `CYCLONEDDS_URI` points to `cyclonedds_local.xml`. |
| Topside laptop (Domain 30) sees no topics | Wrong Orin IP in `topside_rules.json5` (`192.168.2.6:7447`) or firewall blocking TCP `7447` | Update `connect.endpoints` in `docker/zenoh/topside_rules.json5` and allow TCP `7447` on Orin. |
| `docker/zenoh/benchmark/run_full_benchmark.py` drops 100% frames | `/camera/image_raw` and `/camera/latency_echo` are not in production `*_rules.json5` allowlists | Temporarily add those topics to `perception_rules.json5` and `controls_rules.json5` only while benchmarking. |

### ZED 2i, Depth, VIO & Streaming Issues

| Symptom | Cause | Fix |
|---|---|---|
| `ZED open() failed: CAMERA_NOT_DETECTED` or `< 30 FPS` at HD720 | USB 2.0 link (`480M`) or another process holds the ZED camera | Run `make pool-preflight`; check `lsusb -t` for `5000M` (flip Type-C / check tether/hub) and kill other `zed_*` / `pool_record` processes. |
| Startup freezes 3–5 minutes on `NEURAL` / `NEURAL_LIGHT` | First-run TensorRT depth model optimization | Wait once for completion; it caches in `zed_resources`. Do not wipe Docker volumes (`-v`). |
| Offline pool launch fails with calibration download error | `zed_settings` volume empty (first run wasn't done online) | Run `zed_yolo_tracker` once with internet access to cache factory `.conf` in `zed_settings`. |
| Underwater distances read ~1.3× too far or warp near edges | Dry factory air calibration used behind flat housing port | Calibrate underwater with `pool-record` + `pool-calib` and pass `--calib .../zed_underwater.yml`. |
| Objects show 2D white box in `rgbd` stream but no 3D box (or depth panel is black) | Featureless target, high `--depth-conf`/`--texture-conf`, or target closer than `--min-depth` | Lower `--depth-conf` (e.g. `45`), switch to `--depth-mode NEURAL_LIGHT --fps 30`, or verify `--min-depth 0.3`. |
| Water-surface mirror reflections trigger false detections | Reflection filter disabled or `--max-target-z` unset | Pass `--surface-pressure-hpa <surface_hpa>` (with `/master/telemetry` active) or `--max-target-z <m>`. |
| `VIO:LOST` or sudden position jumps in pool | Chassis/bolts in view or `--area-memory` loop closure on identical pool tiles | Keep `--area-memory` OFF (default) and mask static chassis edges with `--roi-crop-margins` or `--roi-mask`. |
| `ffplay` shows nothing or freezes on `tcp://<ORIN_IP>:5000` | Another `ffplay` client is already connected to `tcpserversink`, or wrong flags | Close existing `ffplay` windows (single TCP client at a time) and run `ffplay -fflags nobuffer -flags low_delay -framedrop tcp://<ORIN_IP>:5000`. |
| `Ctrl+C` ignored during ZED open / TensorRT warmup | Signal handler in `zed_yolo_tracker.py` waits for `node` initialization | Wait for warmup to finish, or stop via `docker compose exec mira-perception pkill -9 -f zed_yolo_tracker`. |
| `make pool-bench` fails with `SVO file not found: /workspace//workspace/...` | `pool-bench` prepends `/workspace/` to `SVO` | Pass a path relative to `/workspace`: `make pool-bench SVO=logs/clip.svo2`. |

### Known Integration Caveats (Controls ↔ Perception)

- **MAVROS VIO frame mismatch:** `zed_yolo_tracker.py --publish-odom` publishes `/zed/odom` with `child_frame_id: zed_left_camera_frame`, whereas `src/mira2_control_master/launch/mavros_odom.launch.py` defaults `zed_odom_topic` to `/zed/zed_node/odom` and `odom_child_id_des` to `base_link`. Pass `zed_odom_topic:=/zed/odom` and either pass `--frame-id base_link` to `zed_yolo_tracker` or publish a `base_link -> zed_left_camera_frame` static TF.
- **2D vs 3D class voting:** `--class-vote-window` stabilizes `/vision/detections_3d` and `/vision/target_pose`, while `/vision/detections` (2D) currently emits raw per-frame YOLO labels.
- **Disk safety during `pool-live`:** `zed_yolo_tracker.py` checks disk space only at startup (unlike `pool_record.py`, which checks every 1s). Monitor `df -h` on long `pool-live` recordings.
- **Safety / control blockers before autonomous pool runs:** `alt_master.py` uses blocking `recv_match(..., blocking=True)` calls, `/emergency_stop` is not published by `killswitch.py`/`alt_master.py`, `sauvc_controller_node` publishes neutral `STABILIZE` commands while `IDLE` (overriding `EmergencySurface`), and `DiveToDepth` compares meter targets against raw hPa `external_pressure`. Fix those before untethered autonomous runs.

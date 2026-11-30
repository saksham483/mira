.PHONY: master alt_master commands_normaliser position_zed guided_master build source install-deps submodules update install-udev bs fix-vscode dashboard telemetry-viz up down zenoh-logs zenoh-status mira-perception mira-controls build-perception build-controls build-all clean-dual docker-build-perception docker-build-controls docker-build-all build-docker-container pool-live pool-bench csv-report pool-preflight pool-record pool-calib

export FORCE_COLOR=1
export RCUTILS_COLORIZED_OUTPUT=1
export RCUTILS_CONSOLE_OUTPUT_FORMAT={severity} {message}
# export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export MACHINE_IP=$(shell hostname -I | awk '{print $$1}')
export OPENCV_FFMPEG_CAPTURE_OPTIONS="fifo_size;500000|overrun_nonfatal;1|fflags;nobuffer|flags;low_delay|framedrop;1|vf;setpts=0"
export _UID=$(shell id -u)
export _GID=$(shell id -g)

ifeq ($(MACHINE_IP),192.168.2.6)
export MACHINE_NAME=ORIN
else ifeq ($(MACHINE_IP),192.168.2.4)
export MACHINE_NAME=RPI4
endif

SHELL := /bin/bash

# Check if commands/directories exist at parse time
UV_EXISTS := $(shell command -v uv 2>/dev/null)
VENV_EXISTS := $(wildcard .venv)
ROS_JAZZY_EXISTS := $(wildcard /opt/ros/jazzy)
MAVPROXY_EXISTS := $(wildcard .venv/bin/mavproxy*) $(shell command -v mavproxy 2>/dev/null)

all: build

check-uv:
ifndef UV_EXISTS
	$(error ❌ uv is not installed. Install it with: curl -LsSf https://astral.sh/uv/install.sh | sh)
endif

check-ros: check-uv
ifndef ROS_JAZZY_EXISTS
	$(error ❌ ROS Jazzy not found at /opt/ros/jazzy. Only ROS Jazzy is supported by this workspace.)
endif

build:
	@python3 mira.py build $(P)

b:
	@python3 mira.py b $(P)

repoversion:
	@python3 mira.py repoversion

docker-ensure:
	@python3 mira.py docker-ensure

docker-x11:
	xhost +local:docker || true

build-docker-container: docker-build-all

docker-fix-perms:
	@python3 mira.py docker-fix-perms

docker: docker-x11
	@python3 mira.py docker

# Install dependencies
install-deps:
	@python3 mira.py install-deps

PYTHON_VERSION ?= python3.12
install-mavproxy:
	@python3 mira.py install-mavproxy $(PYTHON_VERSION)

shell:
	@python3 mira.py shell

proxy-pixhawk:
	@python3 mira.py proxy-pixhawk $(LAPTOP_IP)

# Get submodules
get-submodules:
	@python3 mira.py get-submodules

# Get latest from remote
force-update:
	@python3 mira.py force-update

# Install udev rules
install-udev:
	@python3 mira.py install-udev

# Fix VSCode settings paths
fix-vscode:
	@python3 mira.py fix-vscode

validate-all:
	@python3 mira.py validate-all

camera_zed:
	@python3 mira.py camera zed

camera_bottomcam:
	@python3 mira.py camera bottomcam

camera_auto:
	@python3 mira.py camera auto

camera_frontcam:
	@python3 mira.py camera frontcam

PIXHAWK_PORT ?= /dev/Pixhawk
alt_master:
	@python3 mira.py alt-master $(PIXHAWK_PORT)

commands_normaliser:
	@python3 mira.py commands-normaliser

position_zed: check-ros
	${WS} && \
	ros2 launch mira2_control_master mavros_odom.launch.py pixhawk_address:=${PIXHAWK_PORT}

guided_master: check-ros
	${WS} && \
	ros2 launch mira2_control_master guided_master.launch pixhawk_address:=${PIXHAWK_PORT}

alt_master_sitl:
	@python3 mira.py alt-master-sitl

teleop:
	@python3 mira.py teleop

ARUCO_ID ?= 5
VIDEO ?= rtsp://192.168.2.6:2000/image_rtsp
tune-lateral: check-ros
	source .venv/bin/activate && source install/setup.bash && ros2 launch mira2_pid_control aruco_tuner.launch.py target_id:=${ARUCO_ID} axis:=lateral rtsp_url:=${VIDEO}

tune-forward: check-ros
	source .venv/bin/activate && source install/setup.bash && ros2 launch mira2_pid_control aruco_tuner.launch.py target_id:=${ARUCO_ID} axis:=forward rtsp_url:=${VIDEO}

tune-gui: check-ros
	source .venv/bin/activate && source install/setup.bash && ros2 launch mira2_pid_control pid_tuner_gui.launch.py target_id:=${ARUCO_ID} rtsp_url:=${VIDEO}

# Development setup
setup:
	@python3 mira.py setup

# Clean build artifacts
clean:
	@python3 mira.py clean

PERCEPTION_PACKAGES = custom_msgs utils vision_boundingbox mira2_perception
CONTROLS_PACKAGES   = custom_msgs control_utils mira2_actions mira2_control_master mira2_path_planning mira2_pid_control mira2_rov
COMPETITION        ?=

docker-build-perception:
	docker compose build mira-perception

docker-build-controls:
	docker compose build mira-controls

docker-build-all: docker-build-perception docker-build-controls

# Start both Zenoh bridges + persistent perception & controls containers
up:
	xhost +local:docker || true
	docker compose up -d

# Stop bridges and containers cleanly
down:
	docker compose down

# Inspect Zenoh bridge logs & active bridged routes
zenoh-logs:
	docker compose logs -f zenoh-controls zenoh-perception

zenoh-status:
	@echo "=== Controls bridge (Domain 20, :8020) routes ==="
	@curl -s http://127.0.0.1:8020/@/local/ros2/route/** | python3 -m json.tool || true
	@echo "=== Perception bridge (Domain 10, :8002) routes ==="
	@curl -s http://127.0.0.1:8002/@/local/ros2/route/** | python3 -m json.tool || true

# Isolated builds: --no-deps avoids touching bridges; --entrypoint "" avoids sourcing stale overlays
build-perception:
	docker compose run --rm --no-deps --entrypoint "" mira-perception \
		bash -c "unset VIRTUAL_ENV PYTHONHOME ROS_LOCALHOST_ONLY && \
		source /opt/ros/humble/setup.bash && \
		colcon --log-base log_perception build \
			--build-base build_perception \
			--install-base install_perception \
			--packages-skip cv_bridge \
			--packages-up-to $(PERCEPTION_PACKAGES) \
			--cmake-args -GNinja -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache"

build-controls:
	docker compose run --rm --no-deps --entrypoint "" -e COMPETITION=$(COMPETITION) mira-controls \
		bash -c "unset VIRTUAL_ENV PYTHONHOME ROS_LOCALHOST_ONLY && \
		source /opt/ros/jazzy/setup.bash && \
		colcon --log-base log_controls build \
			--build-base build_controls \
			--install-base install_controls \
			--packages-up-to $(CONTROLS_PACKAGES) \
			--cmake-args -GNinja -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
			-DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=lld -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=lld"

build-all: build-perception build-controls

# Open interactive shells into the persistent containers (safe to open multiple terminals!)
mira-perception:
	xhost +local:docker || true
	docker compose up -d zenoh-controls zenoh-perception mira-perception
	docker compose exec mira-perception /workspace/docker/entrypoint_perception.sh bash

mira-controls:
	docker compose up -d zenoh-controls zenoh-perception mira-controls
	docker compose exec mira-controls /workspace/docker/entrypoint_controls.sh bash

clean-dual:
	@if docker image inspect mira-controls:latest >/dev/null 2>&1; then \
		docker compose run --rm --no-deps --entrypoint "" mira-controls \
			rm -rf build_perception install_perception log_perception build_controls install_controls log_controls; \
	else \
		rm -rf build_perception install_perception log_perception build_controls install_controls log_controls; \
	fi

TAG       ?= pool
MODEL     ?= /workspace/src/mira2_perception/models/weights/yolo11n.engine
CALIB     ?=
SVO       ?=
CSV       ?=
TRUE_DIST ?= 0

# Live pool run: RGB+Depth split debug stream (:5000) + SVO2 flight log + CSV telemetry log
pool-live:
	@TS=$$(date +%Y%m%d_%H%M%S) && \
	mkdir -p logs && \
	docker compose up -d zenoh-controls zenoh-perception mira-perception && \
	docker compose exec -it mira-perception /workspace/docker/entrypoint_perception.sh \
		ros2 run mira2_perception zed_yolo_tracker \
			--model $(MODEL) \
			$(if $(CALIB),--calib $(CALIB),) \
			--debug-view rgbd \
			--depth-mode PERFORMANCE --fps 60 --stream-fps 15 \
			--publish-odom \
			--record /workspace/logs/$${TS}_$(TAG).svo2 \
			--log-csv /workspace/logs/$${TS}_$(TAG).csv

# Offline multi-depth-mode benchmark on a recorded .svo2 clip (runs on Orin, zero pool time!)
pool-bench:
	@test -n "$(SVO)" || (echo "Usage: make pool-bench SVO=logs/clip.svo2 [MODEL=...] [TRUE_DIST=2.0]" && exit 1)
	docker compose up -d mira-perception
	docker compose exec -it mira-perception /workspace/docker/entrypoint_perception.sh \
		ros2 run mira2_perception svo_benchmark bench \
			--svo /workspace/$(SVO) \
			--model $(MODEL) \
			$(if $(CALIB),--calib $(CALIB),) \
			--true-dist $(TRUE_DIST) \
			--out-json /workspace/$(SVO).bench.json

# Instant flight-log report from any --log-csv file (runs natively on laptop OR Orin!)
csv-report:
	@test -n "$(CSV)" || (echo "Usage: make csv-report CSV=logs/run.csv [TRUE_DIST=2.0]" && exit 1)
	python3 src/mira2_perception/scripts/svo_benchmark.py analyze-csv --csv $(CSV) --true-dist $(TRUE_DIST)

COLS      ?= 9
ROWS      ?= 6
SQUARE_MM ?= 40.0
RES       ?= HD720
FPS       ?= 60
DUR       ?= 0

# Run BEFORE entering the water: verifies USB 3.0 (5000M), ZED settings volume, Zenoh bridges, and disk space
pool-preflight:
	@echo "=== 1. Disk Space (need >= 15 GB for pool session) ==="
	@df -h /workspace 2>/dev/null || df -h .
	@echo "=== 2. ZED 2i USB 3.0 Link Check (look for 5000M, NOT 480M) ==="
	@lsusb -t | grep -iE "5000M|480M" || true
	@lsusb | grep -i "2b03" || echo "WARNING: Stereolabs ZED (2b03) not detected on USB!"
	@echo "=== 3. Zenoh Bridges & Persistent Containers ==="
	@docker compose ps
	@echo "=== 4. Cached ZED Factory Calib (offline pool check) ==="
	@docker compose exec mira-perception ls -la /usr/local/zed/settings /usr/local/zed/resources || true

# Zero-drop SVO2 recording (Calibration: make pool-record TAG=calib RES=HD1080 FPS=30)
pool-record:
	docker compose up -d zenoh-controls zenoh-perception mira-perception
	docker compose exec -it mira-perception /workspace/docker/entrypoint_perception.sh \
		ros2 run mira2_perception pool_record \
		--tag $(TAG) --resolution $(RES) --fps $(FPS) --duration $(DUR) --disable-self-calib

# Generate underwater OpenCV stereo YAML from a calibration .svo2
pool-calib:
	@test -n "$(SVO)" || (echo "Usage: make pool-calib SVO=logs/calib.svo2 [COLS=9] [ROWS=6] [SQUARE_MM=40.0]" && exit 1)
	docker compose up -d mira-perception
	docker compose exec -it mira-perception /workspace/docker/entrypoint_perception.sh \
		ros2 run mira2_perception zed_calibrate_underwater \
		--svo $(SVO) --cols $(COLS) --rows $(ROWS) --square-mm $(SQUARE_MM) \
		--out /workspace/src/mira2_perception/config/zed_underwater.yml
# Help target
help:
	$(info Available targets:)
	$(info   build         - Build the ROS workspace)
	$(info   source        - Source the workspace environment)
	$(info   install-deps  - Install ROS dependencies with rosdep)
	$(info   submodules    - Update git submodules)
	$(info   proxy-pixhawk - Download and run mavp2p for Pixhawk telemetry proxying)
	$(info                  Use DEVPATH=/dev/ttyACM0 to specify device path if needed)
	$(info   update        - Get latest changes from remote)
	$(info   install-udev  - Install udev rules)
	$(info   b 		   - Build specific package (set P=package_name))
	$(info   bs            - Build and source workspace)
	$(info   fix-vscode    - Fix VSCode settings paths)
	$(info   setup         - Complete workspace setup)
	$(info   clean         - Clean build artifacts)
	$(info )
	$(info ROS Launch targets:)
	$(info   master        - Launch master control)
	$(info   alt_master    - Launch alternative master control)
	$(info   commands_normaliser - Launch normalized-command bridge node)
	$(info   position_zed  - Launch ZED MAVROS VIO for GUIDED mode)
	$(info   guided_master  - Launch GUIDED mode master control)
	$(info   teleop        - Launch teleoperation)
	$(info )
	$(info Dashboard applications:)
	$(info   dashboard     - Launch main dashboard)
	$(info   telemetry-viz - Launch telemetry visualization)
	$(info )
	$(info   help          - Show this help message)


# Delegate any unrecognised target to mira.py
# Usage: make <task> [P=pkg] [LAPTOP_IP=x.x.x.x] [ARGS="extra args"]
%:
	python3 mira.py $@ $(P) $(LAPTOP_IP) $(ARGS)

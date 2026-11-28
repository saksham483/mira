#!/usr/bin/env python3
"""
Full Automated Benchmark Orchestrator for Zenoh Bridge Camera Latency.
Runs multiple scenarios between perception docker (Domain 10) and controls docker (Domain 20).
"""

import json
import os
import subprocess
import sys
import time

RESULTS_DIR = "/workspace/docker/zenoh/benchmark/results"
HOST_RESULTS_DIR = os.path.join(os.path.dirname(__file__), "results")

SCENARIOS = [
    {
        "name": "640x480_raw_30fps",
        "description": "VGA Raw RGB8 (640x480) @ 30 FPS",
        "mode": "synthetic",
        "topic": "/camera/image_raw",
        "sub_mode": "raw",
        "width": 640,
        "height": 480,
        "fps": 30,
        "count": 300,
        "timeout": 15.0
    },
    {
        "name": "1280x720_raw_30fps",
        "description": "HD 720p Raw RGB8 (1280x720) @ 30 FPS (Front Cam Profile)",
        "mode": "synthetic",
        "topic": "/camera/image_raw",
        "sub_mode": "raw",
        "width": 1280,
        "height": 720,
        "fps": 30,
        "count": 300,
        "timeout": 15.0
    },
    {
        "name": "1280x720_raw_15fps",
        "description": "HD 720p Raw RGB8 (1280x720) @ 15 FPS",
        "mode": "synthetic",
        "topic": "/camera/image_raw",
        "sub_mode": "raw",
        "width": 1280,
        "height": 720,
        "fps": 15,
        "count": 150,
        "timeout": 15.0
    },
    {
        "name": "webcam_raw_30fps",
        "description": "Physical Webcam (/dev/video0) @ 30 FPS",
        "mode": "webcam",
        "topic": "/camera/image_raw",
        "sub_mode": "raw",
        "width": 640,
        "height": 480,
        "fps": 30,
        "count": 200,
        "timeout": 15.0
    },
    {
        "name": "compressed_jpeg_30fps",
        "description": "Compressed JPEG Stream @ 30 FPS",
        "mode": "compressed",
        "topic": "/camera/image_compressed",
        "sub_mode": "compressed",
        "width": 640,
        "height": 480,
        "fps": 30,
        "count": 300,
        "timeout": 15.0
    }
]


def run_scenario(scenario):
    name = scenario["name"]
    print("\n" + "=" * 70)
    print(f"RUNNING SCENARIO: {scenario['description']} ({name})")
    print("=" * 70)

    csv_path = f"{RESULTS_DIR}/{name}.csv"
    json_path = f"{RESULTS_DIR}/{name}.json"

    # Start subscriber in mira_controls
    sub_cmd = [
        "docker", "exec", "mira_controls", "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && python3 /workspace/docker/zenoh/benchmark/camera_subscriber.py "
        f"--topic {scenario['topic']} --mode {scenario['sub_mode']} --count {scenario['count']} "
        f"--timeout {scenario['timeout']} --csv {csv_path} --json {json_path}"
    ]
    sub_proc = subprocess.Popen(sub_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    # Allow subscriber and zenoh bridge discovery to establish
    time.sleep(2.0)

    # Start publisher in mira_perception
    pub_cmd = [
        "docker", "exec", "mira_perception", "bash", "-c",
        f"source /opt/ros/humble/setup.bash && python3 /workspace/docker/zenoh/benchmark/camera_publisher.py "
        f"--mode {scenario['mode']} --topic {scenario['topic']} --width {scenario['width']} "
        f"--height {scenario['height']} --fps {scenario['fps']} --count {scenario['count']}"
    ]
    pub_proc = subprocess.Popen(pub_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    pub_out, pub_err = pub_proc.communicate()
    sub_out, sub_err = sub_proc.communicate()

    print("[Publisher Output Preview]:")
    for line in pub_out.strip().splitlines()[-6:]:
        print("  ", line)

    print("\n[Subscriber Output Preview]:")
    for line in sub_out.strip().splitlines()[-25:]:
        print("  ", line)

    # Read back json results
    host_json_path = os.path.join(HOST_RESULTS_DIR, f"{name}.json")
    if os.path.exists(host_json_path):
        with open(host_json_path) as f:
            data = json.load(f)
            data["name"] = name
            data["description"] = scenario["description"]
            return data
    else:
        print(f"ERROR: Result json not found at {host_json_path}")
        return None


def main():
    os.makedirs(HOST_RESULTS_DIR, exist_ok=True)

    # Ensure both Docker containers are running
    check_running = subprocess.run(
        ["docker", "compose", "ps", "--services", "--filter", "status=running"],
        stdout=subprocess.PIPE, text=True
    )
    running_services = set(check_running.stdout.strip().splitlines())
    required_services = {"mira-perception", "mira-controls"}
    if not required_services.issubset(running_services):
        print("[Docker] Initializing containers via 'docker compose up -d'...")
        subprocess.run(["docker", "compose", "up", "-d"], check=True)
        print("[Docker] Waiting 2s for Zenoh bridges to connect...")
        time.sleep(2.0)

    all_results = []

    for sc in SCENARIOS:
        res = run_scenario(sc)
        if res:
            all_results.append(res)
        time.sleep(2.0)

    # Save summary
    summary_path = os.path.join(HOST_RESULTS_DIR, "benchmark_summary.json")
    with open(summary_path, "w") as f:
        json.dump(all_results, f, indent=2)

    # Print comparison table
    print("\n\n" + "#" * 80)
    print("                     ZENOH CAMERA TRANSMISSION SUMMARY TABLE")
    print("#" * 80)
    header = f"{'Scenario':<38} | {'Payload':<8} | {'FPS':<6} | {'Loss':<5} | {'Mean Lat':<9} | {'P95 Lat':<9} | {'Throughput'}"
    print(header)
    print("-" * 80)
    for r in all_results:
        lat = r["latency_ms"]
        payload_str = f"{r['payload_per_frame_kb']:.0f} KB"
        fps_str = f"{r['actual_fps']:.1f}"
        loss_str = f"{r['dropped_frames']}"
        mean_str = f"{lat['mean']:.2f} ms"
        p95_str = f"{lat['p95']:.2f} ms"
        tp_str = f"{r['throughput_mbps']:.1f} Mbps"
        print(f"{r['description']:<38} | {payload_str:<8} | {fps_str:<6} | {loss_str:<5} | {mean_str:<9} | {p95_str:<9} | {tp_str}")
    print("#" * 80 + "\n")


if __name__ == "__main__":
    main()

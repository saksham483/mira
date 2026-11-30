#!/usr/bin/env python3
"""
Convenience Launcher for MIRA Dual-Docker Live Camera Comparison.
Starts the Controls echo node in mira_controls (Domain 20)
and launches the live Side-by-Side Viewer in mira_perception (Domain 10).
"""

import argparse
import os
import subprocess
import sys
import time

def main():
    parser = argparse.ArgumentParser(description="MIRA Live Camera Comparison Viewer")
    parser.add_argument('--mode', choices=['webcam', 'synthetic', 'compressed'], default='webcam',
                        help="Camera source mode (default: webcam)")
    parser.add_argument('--topic', default='/camera/image_raw', help="ROS topic name (default: /camera/image_raw)")
    parser.add_argument('--echo-topic', default='/camera/latency_echo', help="Echo topic name (default: /camera/latency_echo)")
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--device', type=int, default=0, help="Webcam device index (default: 0)")
    parser.add_argument('--web-port', type=int, default=8088, help="Port for web dashboard (default: 8088)")
    parser.add_argument('--no-gui', action='store_true', help="Disable native X11 window (web view only)")
    args = parser.parse_args()

    # Allow X11 access for docker
    subprocess.run(["xhost", "+local:docker"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # 0. Ensure both Docker containers are running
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
    else:
        print("[Docker] Both containers (mira_perception & mira_controls) are running.")

    # Ensure previous instances are stopped
    subprocess.run(["docker", "exec", "mira_controls", "pkill", "-f", "controls_echo_node.py"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["docker", "exec", "mira_perception", "pkill", "-f", "live_side_by_side_viewer.py"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    print("=" * 70)
    print("   LAUNCHING MIRA DUAL-DOCKER LIVE CAMERA COMPARISON")
    print("=" * 70)
    print(f"Camera Mode:           {args.mode.upper()}")
    print(f"Resolution:            {args.width}x{args.height} @ {args.fps} FPS")
    print(f"Forward Topic:         {args.topic} (Perception D10 -> Controls D20 via Zenoh)")
    print(f"Echo Topic:            {args.echo_topic} (Controls D20 -> Perception D10 via Zenoh)")
    if args.web_port > 0:
        print(f"Web Browser Stream:    http://localhost:{args.web_port}")
    print("Controls:              [Q]/[ESC] to Exit in Window  |  Ctrl+C in Terminal")
    print("=" * 70 + "\n")

    # 1. Start Echo Node in mira_controls (Domain 20)
    echo_mode = 'compressed' if args.mode == 'compressed' else 'raw'
    echo_cmd = [
        "docker", "exec", "mira_controls", "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && python3 /workspace/docker/zenoh/benchmark/controls_echo_node.py "
        f"--topic {args.topic} --echo-topic {args.echo_topic} --mode {echo_mode}"
    ]
    echo_proc = subprocess.Popen(echo_cmd)
    print("[1/2] Controls Echo Node started in mira_controls (Domain 20)")

    # Brief delay for Zenoh discovery
    time.sleep(1.0)

    # 2. Start Live Side-by-Side Viewer in mira_perception (Domain 10)
    display_env = os.environ.get("DISPLAY", ":0")
    no_gui_flag = "--no-gui" if args.no_gui else ""
    viewer_cmd = [
        "docker", "exec", "-it",
        "-e", f"DISPLAY={display_env}",
        "mira_perception", "bash", "-c",
        f"source /opt/ros/humble/setup.bash && python3 /workspace/docker/zenoh/benchmark/live_side_by_side_viewer.py "
        f"--mode {args.mode} --topic {args.topic} --echo-topic {args.echo_topic} "
        f"--width {args.width} --height {args.height} --fps {args.fps} --device {args.device} "
        f"--web-port {args.web_port} {no_gui_flag}"
    ]
    print("[2/2] Launching Side-by-Side Live Viewer in mira_perception...")

    try:
        subprocess.run(viewer_cmd)
    except KeyboardInterrupt:
        pass
    finally:
        print("\nShutting down streaming processes...")
        echo_proc.terminate()
        try:
            echo_proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            echo_proc.kill()
        subprocess.run(["docker", "exec", "mira_controls", "pkill", "-f", "controls_echo_node.py"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(["docker", "exec", "mira_perception", "pkill", "-f", "live_side_by_side_viewer.py"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print("All processes stopped cleanly.")


if __name__ == '__main__':
    main()

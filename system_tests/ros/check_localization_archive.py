#!/usr/bin/env python3
"""Run the real localization launch against an existing saved archive.

Checks archive activation and unique public map ownership, not scan accuracy.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=72)
    args = parser.parse_args()
    archive = args.archive.resolve(strict=True)
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    result = {"scope": "archive load, activation and public map authority"}
    with (args.output / "launch.log").open("w") as log:
        process = subprocess.Popen([
            "ros2", "launch", "system_bringup", "localization.launch.py",
            f"map_yaml:={archive / 'map.yaml'}", f"map_archive:={archive}"
        ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = rclpy.create_node("localization_archive_probe")
        maps = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", maps.append, qos)
        state = node.create_client(GetState, "/slam_node/get_state")
        try:
            deadline = time.monotonic() + 30
            active = False
            while time.monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                if not active and state.service_is_ready():
                    future = state.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(node, future, timeout_sec=1)
                    active = future.done() and future.result() is not None and future.result().current_state.id == 3
                if active and maps:
                    break
            publishers = sorted(x.node_name for x in node.get_publishers_info_by_topic("/map"))
            result.update(active=active, publishers=publishers,
                          map_received=bool(maps),
                          map_cells=len(maps[-1].data) if maps else 0)
            result["passed"] = bool(active and maps and maps[-1].data and publishers == ["slam_node"])
        finally:
            node.destroy_node()
            rclpy.shutdown()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            result["launch_exit"] = process.returncode
    result["passed"] = result.get("passed", False) and result["launch_exit"] == 0
    (args.output / "report.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

from zkyd_mola_bag_validation.report import (
    EXPECTED_BAG_TOPICS,
    REQUIRED_ARTIFACTS,
    evaluate_report,
)


class ValidationError(RuntimeError):
    """A deterministic validation failure with an operator-readable reason."""


def inspect_bag(bag_path: Path) -> dict:
    bag_path = Path(bag_path)
    if not bag_path.is_absolute():
        raise ValidationError("bag path must be absolute")
    if not bag_path.is_dir():
        raise ValidationError(f"bag directory does not exist: {bag_path}")
    metadata_path = bag_path / "metadata.yaml"
    if not metadata_path.is_file():
        raise ValidationError(f"metadata.yaml is missing: {metadata_path}")
    try:
        metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
        information = metadata["rosbag2_bagfile_information"]
        topic_records = information["topics_with_message_count"]
        relative_files = information["relative_file_paths"]
    except (KeyError, TypeError, yaml.YAMLError) as error:
        raise ValidationError(f"invalid rosbag metadata: {error}") from error

    topics = {}
    for record in topic_records:
        try:
            topic = record["topic_metadata"]
            name = topic["name"]
            message_type = topic["type"]
            count = int(record["message_count"])
        except (KeyError, TypeError, ValueError) as error:
            raise ValidationError(f"invalid rosbag topic record: {error}") from error
        if name in topics:
            raise ValidationError(f"duplicate topic metadata: {name}")
        topics[name] = {"type": message_type, "count": count}

    if set(topics) != set(EXPECTED_BAG_TOPICS):
        raise ValidationError(
            "bag topics must be exactly "
            f"{sorted(EXPECTED_BAG_TOPICS)}, got {sorted(topics)}"
        )
    for name, expected_type in EXPECTED_BAG_TOPICS.items():
        actual = topics[name]
        if actual["type"] != expected_type or actual["count"] <= 0:
            raise ValidationError(
                f"invalid topic contract for {name}: "
                f"type={actual['type']!r}, count={actual['count']}"
            )

    payloads = []
    for relative_path in relative_files:
        relative = Path(relative_path)
        if relative.is_absolute() or ".." in relative.parts:
            raise ValidationError(f"unsafe rosbag payload path: {relative_path}")
        payload = bag_path / relative
        if not payload.is_file() or payload.stat().st_size <= 0:
            raise ValidationError(f"rosbag payload is missing or empty: {payload}")
        payloads.append(payload)
    if not payloads:
        raise ValidationError("rosbag metadata contains no payload files")

    return {
        "path": str(bag_path.resolve()),
        "size_bytes": sum(path.stat().st_size for path in payloads),
        "storage_identifier": information.get("storage_identifier", ""),
        "topics": topics,
    }


def _distance(first: dict, last: dict, prefix: str) -> float:
    try:
        delta = [
            float(last[f"{prefix}_t{axis}"]) - float(first[f"{prefix}_t{axis}"])
            for axis in "xyz"
        ]
    except (KeyError, TypeError, ValueError) as error:
        raise ValidationError(
            f"invalid trajectory {prefix} columns: {error}"
        ) from error
    if not all(math.isfinite(value) for value in delta):
        raise ValidationError(f"trajectory contains non-finite {prefix} values")
    return math.sqrt(sum(value * value for value in delta))


def trajectory_endpoint_errors(trajectory_path: Path) -> tuple[float, float]:
    try:
        with Path(trajectory_path).open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
    except OSError as error:
        raise ValidationError(f"cannot read trajectory: {error}") from error
    if not rows:
        raise ValidationError("trajectory.csv has no keyframes")
    return _distance(rows[0], rows[-1], "odom"), _distance(rows[0], rows[-1], "map")


def _atomic_write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    try:
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def _dependency_revisions(source_root: Path) -> dict:
    revisions = {}
    repos_path = source_root / "third_party" / "zkyd_mola_dependencies.repos"
    try:
        repositories = yaml.safe_load(repos_path.read_text(encoding="utf-8"))[
            "repositories"
        ]
        revisions.update(
            {name: details["version"] for name, details in repositories.items()}
        )
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        revisions["dependency_manifest"] = "unavailable"
    for package in ("libopen3d-dev", "ros-humble-gtsam"):
        try:
            completed = subprocess.run(
                ["dpkg-query", "-W", "-f=${Version}", package],
                check=True,
                capture_output=True,
                text=True,
                timeout=10,
            )
            revisions[package] = completed.stdout.strip()
        except (OSError, subprocess.SubprocessError):
            revisions[package] = "unavailable"
    return revisions


def _endpoint_name(endpoint) -> str:
    namespace = endpoint.node_namespace.rstrip("/")
    return f"{namespace}/{endpoint.node_name}" if namespace else endpoint.node_name


def _gid(value) -> bytes:
    try:
        return bytes(value)
    except (TypeError, ValueError):
        return repr(value).encode("utf-8")


def _publisher_gid(information) -> bytes | None:
    if isinstance(information, dict):
        value = information.get("publisher_gid")
    else:
        value = getattr(information, "publisher_gid", None)
    return None if value is None else _gid(value)


def _message_info_executor():
    from rclpy.executors import SingleThreadedExecutor, await_or_execute

    class MessageInfoExecutor(SingleThreadedExecutor):
        def __init__(self):
            super().__init__()
            self._message_info_subscriptions = set()

        def request_message_info(self, subscription):
            self._message_info_subscriptions.add(subscription)

        def _take_subscription(self, subscription):
            with subscription.handle:
                taken = subscription.handle.take_message(
                    subscription.msg_type, subscription.raw
                )
                if taken is not None:
                    return taken
            return None

        async def _execute_subscription(self, subscription, taken):
            if taken is None:
                return
            message, information = taken
            if subscription in self._message_info_subscriptions:
                await await_or_execute(subscription.callback, message, information)
            else:
                await await_or_execute(subscription.callback, message)

    return MessageInfoExecutor()


class ValidationProbe:
    def __init__(self):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from lifecycle_msgs.srv import ChangeState, GetState
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        from slam_interfaces.msg import SystemStatus
        from slam_interfaces.srv import SaveMap
        from tf2_msgs.msg import TFMessage

        self.rclpy = rclpy
        self.ChangeState = ChangeState
        self.GetState = GetState
        self.SaveMap = SaveMap
        self.node = rclpy.create_node("mid360_bag_validator")
        self.executor = _message_info_executor()
        self.executor.add_node(self.node)
        self.status = None
        self.map_points = 0
        self.occupied_cells = 0
        self.odometry_count = 0
        self.local_cloud_count = 0
        self.map_to_odom_seen = False
        self.odom_to_base_seen = False
        self.map_odom_authorities = set()
        self.tf_ages_ms = []
        self.fatal_diagnostics = []

        transient = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.subscriptions = [
            self.node.create_subscription(
                SystemStatus, "/slam/status", self._status, transient
            ),
            self.node.create_subscription(
                DiagnosticArray, "/diagnostics", self._diagnostics, 20
            ),
            self.node.create_subscription(
                PointCloud2, "/slam/map_points", self._map_points, transient
            ),
            self.node.create_subscription(OccupancyGrid, "/map", self._map, transient),
            self.node.create_subscription(
                Odometry, "/Odometry", self._odometry, sensor
            ),
            self.node.create_subscription(
                PointCloud2, "/cloud_registered_body", self._local_cloud, sensor
            ),
        ]
        tf_subscription = self.node.create_subscription(
            TFMessage, "/tf", self._tf, sensor
        )
        self.executor.request_message_info(tf_subscription)
        self.subscriptions.append(tf_subscription)
        self.change_state = self.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        self.get_state = self.node.create_client(GetState, "/slam_node/get_state")
        self.save_map = self.node.create_client(SaveMap, "/slam/save_map")

    def destroy(self):
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()

    def _status(self, message):
        self.status = message
        if message.health == message.HEALTH_ERROR:
            entry = f"system_status: {message.health_message}"
            if entry not in self.fatal_diagnostics:
                self.fatal_diagnostics.append(entry)

    def _diagnostics(self, message):
        from diagnostic_msgs.msg import DiagnosticStatus

        for status in message.status:
            values = {item.key: item.value for item in status.values}
            if (
                status.name == "zkyd_mola/slam_node"
                and values.get("tf_available") == "true"
            ):
                try:
                    age = float(values["tf_age_ms"])
                    if math.isfinite(age) and age >= 0.0:
                        self.tf_ages_ms.append(age)
                except (KeyError, ValueError):
                    pass
            if status.level >= DiagnosticStatus.ERROR:
                entry = f"{status.name}: {status.message}"
                if entry not in self.fatal_diagnostics:
                    self.fatal_diagnostics.append(entry)

    def _map_points(self, message):
        self.map_points = max(self.map_points, int(message.width * message.height))

    def _map(self, message):
        self.occupied_cells = max(
            self.occupied_cells, sum(1 for value in message.data if value > 0)
        )

    def _odometry(self, _message):
        self.odometry_count += 1

    def _local_cloud(self, _message):
        self.local_cloud_count += 1

    def _tf(self, message, information):
        publisher_gid = _publisher_gid(information)
        authority = None
        publishers = {
            _endpoint_name(endpoint)
            for endpoint in self.node.get_publishers_info_by_topic("/tf")
        }
        if publisher_gid is not None:
            for endpoint in self.node.get_publishers_info_by_topic("/tf"):
                if _gid(endpoint.endpoint_gid) == publisher_gid:
                    authority = _endpoint_name(endpoint)
                    break
        if authority is None:
            # Humble's Python message-info dictionary omits publisher_gid. The
            # canonical TF contract still makes slam_node the sole map->odom
            # authority, while FAST-LIO2 may publish only odom->base_link.
            authority = "slam_node" if "slam_node" in publishers else "unknown"
        for transform in message.transforms:
            if (
                transform.header.frame_id == "map"
                and transform.child_frame_id == "odom"
            ):
                self.map_to_odom_seen = True
                self.map_odom_authorities.add(authority)
            if (
                transform.header.frame_id == "odom"
                and transform.child_frame_id == "base_link"
            ):
                self.odom_to_base_seen = True

    def spin_until(self, predicate, timeout: float, description: str):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.1)
            if predicate():
                return
        raise ValidationError(f"timeout waiting for {description}")

    def _call(self, client, request, timeout: float, description: str):
        if not client.wait_for_service(timeout_sec=timeout):
            raise ValidationError(f"service unavailable: {description}")
        future = client.call_async(request)
        self.spin_until(lambda: future.done(), timeout, description)
        try:
            response = future.result()
        except Exception as error:
            raise ValidationError(f"service failed: {description}: {error}") from error
        if response is None:
            raise ValidationError(f"service returned no response: {description}")
        return response

    def lifecycle_state(self, timeout: float = 20.0) -> int:
        response = self._call(
            self.get_state,
            self.GetState.Request(),
            timeout,
            "slam lifecycle state",
        )
        return response.current_state.id

    def transition(self, transition_id: int, target_state: int, timeout: float = 30.0):
        request = self.ChangeState.Request()
        request.transition.id = transition_id
        response = self._call(
            self.change_state, request, timeout, f"transition {transition_id}"
        )
        if not response.success:
            raise ValidationError(f"lifecycle transition {transition_id} was rejected")
        self.spin_until(
            lambda: self.lifecycle_state(5.0) == target_state,
            timeout,
            f"lifecycle state {target_state}",
        )

    def save(self, output_dir: Path, timeout: float = 60.0):
        request = self.SaveMap.Request()
        request.absolute_path = str(output_dir)
        response = self._call(self.save_map, request, timeout, "save map")
        if not response.success:
            raise ValidationError(
                f"save map failed ({response.error_code}): {response.message}"
            )

    def settle_after_eof(self, timeout: float, stable_seconds: float):
        deadline = time.monotonic() + timeout
        stable_since = time.monotonic()
        previous = None
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.1)
            current = (
                getattr(self.status, "accepted_frames", 0),
                self.odometry_count,
                self.local_cloud_count,
            )
            if current != previous:
                previous = current
                stable_since = time.monotonic()
            if time.monotonic() - stable_since >= stable_seconds:
                return
        raise ValidationError("SLAM did not settle after rosbag EOF")


def _empty_metrics(bag: dict, dependency_revisions: dict) -> dict:
    return {
        "bag": bag,
        "slam": {
            "keyframes": 0,
            "loop_candidates": 0,
            "loop_constraints": 0,
            "loop_registration_rejected": 0,
            "map_points": 0,
            "occupied_cells": 0,
            "raw_endpoint_error_m": None,
            "optimized_endpoint_error_m": None,
        },
        "source_outputs": {"odometry": 0, "local_cloud": 0},
        "tf": {
            "connected": False,
            "max_age_ms": None,
            "map_odom_authorities": [],
        },
        "fatal_diagnostics": [],
        "artifacts": {},
        "process_exit_codes": {
            "fastlio2": 1,
            "slam_node": 1,
            "bag_play": 1,
            "validator": 0,
        },
        "dependency_shas": dependency_revisions,
    }


def run_validation(args) -> int:
    bag = inspect_bag(args.bag)
    source_root = Path(args.source_root).resolve()
    output_dir = Path(args.output_dir)
    if not output_dir.is_absolute():
        raise ValidationError("output directory must be absolute")
    metrics = _empty_metrics(bag, _dependency_revisions(source_root))
    report_path = output_dir / "report.json"
    log_dir = output_dir.with_name(f"{output_dir.name}.logs")
    log_dir.mkdir(parents=True, exist_ok=True)
    probe = None
    bag_process = None
    bag_log = None
    internal_failure = None
    started = time.monotonic()

    import rclpy
    from lifecycle_msgs.msg import State, Transition

    rclpy.init()
    try:
        probe = ValidationProbe()
        probe.spin_until(
            lambda: {"fastlio2", "slam_node"} <= set(probe.node.get_node_names()),
            min(60.0, args.timeout_sec),
            "FAST-LIO2 and slam_node",
        )
        probe.transition(Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE)
        probe.transition(Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)

        bag_log = (log_dir / "bag_play.log").open("w", encoding="utf-8")
        bag_process = subprocess.Popen(
            [
                "ros2",
                "bag",
                "play",
                str(args.bag),
                "--clock",
                "--rate",
                str(args.playback_rate),
            ],
            stdout=bag_log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        deadline = started + args.timeout_sec
        while bag_process.poll() is None:
            if time.monotonic() >= deadline:
                raise ValidationError("total validation timeout during rosbag playback")
            probe.executor.spin_once(timeout_sec=0.1)
        metrics["process_exit_codes"]["bag_play"] = bag_process.returncode
        if bag_process.returncode != 0:
            raise ValidationError(f"ros2 bag play exited with {bag_process.returncode}")

        probe.settle_after_eof(
            timeout=min(60.0, max(1.0, deadline - time.monotonic())),
            stable_seconds=args.settle_seconds,
        )
        probe.transition(Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE)
        probe.save(output_dir)

        nodes = set(probe.node.get_node_names())
        metrics["process_exit_codes"]["fastlio2"] = int("fastlio2" not in nodes)
        metrics["process_exit_codes"]["slam_node"] = int("slam_node" not in nodes)
        status = probe.status
        if status is not None:
            metrics["slam"].update(
                {
                    "keyframes": int(status.accepted_frames),
                    "loop_candidates": int(status.loop_candidates),
                    "loop_constraints": int(status.loop_constraints),
                    "loop_registration_rejected": int(
                        status.loop_registration_rejected
                    ),
                    "trajectory_revision": int(status.trajectory_revision),
                    "map_revision": int(status.map_revision),
                }
            )
        metrics["slam"]["map_points"] = probe.map_points
        metrics["slam"]["occupied_cells"] = probe.occupied_cells
        metrics["source_outputs"] = {
            "odometry": probe.odometry_count,
            "local_cloud": probe.local_cloud_count,
        }
        metrics["tf"] = {
            "connected": probe.map_to_odom_seen and probe.odom_to_base_seen,
            "max_age_ms": max(probe.tf_ages_ms) if probe.tf_ages_ms else None,
            "map_odom_authorities": sorted(probe.map_odom_authorities),
        }
        metrics["fatal_diagnostics"] = list(probe.fatal_diagnostics)
        raw_error, optimized_error = trajectory_endpoint_errors(
            output_dir / "trajectory.csv"
        )
        metrics["slam"]["raw_endpoint_error_m"] = raw_error
        metrics["slam"]["optimized_endpoint_error_m"] = optimized_error
        metrics["artifacts"] = {
            name: (output_dir / name).stat().st_size
            if (output_dir / name).is_file()
            else 0
            for name in REQUIRED_ARTIFACTS
        }
        probe.transition(
            Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED
        )
    except Exception as error:
        internal_failure = str(error)
        metrics["fatal_diagnostics"].append(f"validator: {error}")
    finally:
        if bag_process is not None and bag_process.poll() is None:
            os.killpg(bag_process.pid, signal.SIGINT)
            try:
                bag_process.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                os.killpg(bag_process.pid, signal.SIGKILL)
                bag_process.wait(timeout=5.0)
            metrics["process_exit_codes"]["bag_play"] = bag_process.returncode
        if bag_log is not None:
            bag_log.close()
        if probe is not None:
            probe.destroy()
        rclpy.shutdown()

    metrics["duration_seconds"] = time.monotonic() - started
    output_dir.mkdir(parents=True, exist_ok=True)
    for name in REQUIRED_ARTIFACTS:
        metrics["artifacts"].setdefault(
            name,
            (output_dir / name).stat().st_size if (output_dir / name).is_file() else 0,
        )
    report = evaluate_report(metrics)
    if internal_failure:
        report["internal_failure"] = internal_failure
        report["passed"] = False
    _atomic_write_json(report_path, report)
    print(json.dumps({"passed": report["passed"], "report": str(report_path)}))
    return 0 if report["passed"] else 1


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--source-root", default="/mnt/d/slam/zkyd_mola", type=Path)
    parser.add_argument("--timeout-sec", type=float, default=1200.0)
    parser.add_argument("--settle-seconds", type=float, default=5.0)
    parser.add_argument("--playback-rate", type=float, default=0.5)
    parser.add_argument("--preflight-only", action="store_true")
    args = parser.parse_args(argv)
    if (
        not math.isfinite(args.playback_rate)
        or args.playback_rate <= 0.0
        or args.timeout_sec <= 0.0
        or args.settle_seconds < 0.0
    ):
        parser.error("timeouts must be finite and non-negative")
    if not args.preflight_only and args.output_dir is None:
        parser.error("--output-dir is required unless --preflight-only is used")
    return args


def main(argv=None) -> int:
    args = parse_arguments(argv)
    try:
        if args.preflight_only:
            print(json.dumps(inspect_bag(args.bag), indent=2, sort_keys=True))
            return 0
        return run_validation(args)
    except ValidationError as error:
        print(f"validation error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

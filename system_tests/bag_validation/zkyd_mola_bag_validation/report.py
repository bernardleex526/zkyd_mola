import copy
import json
import math
import os
import sys
from argparse import ArgumentParser
from collections.abc import Mapping
from pathlib import Path


REQUIRED_ARTIFACTS = ("map.pcd", "map.pgm", "map.yaml", "trajectory.csv")
EXPECTED_BAG_TOPICS = {
    "/LIDAR/POINTS": "sensor_msgs/msg/PointCloud2",
    "/IMU": "sensor_msgs/msg/Imu",
}


def _positive_number(value) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
        and value > 0
    )


def _nonnegative_number(value) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
        and value >= 0
    )


def _check(check_id: str, passed: bool, detail: str) -> dict:
    return {"id": check_id, "passed": bool(passed), "detail": detail}


def _bag_input_check(bag: Mapping) -> tuple[bool, str]:
    topics = bag.get("topics", {})
    topic_names_match = set(topics) == set(EXPECTED_BAG_TOPICS)
    topic_contracts_match = topic_names_match and all(
        isinstance(topics[name], Mapping)
        and topics[name].get("type") == expected_type
        and _positive_number(topics[name].get("count"))
        for name, expected_type in EXPECTED_BAG_TOPICS.items()
    )
    path = bag.get("path", "")
    size = bag.get("size_bytes")
    passed = bool(path) and str(path).startswith("/") and _positive_number(size)
    passed = passed and topic_contracts_match
    return passed, (
        f"path={path!r}, size_bytes={size!r}, "
        f"topics={sorted(topics) if isinstance(topics, Mapping) else topics!r}"
    )


def _endpoint_check(slam: Mapping) -> tuple[bool, str]:
    raw = slam.get("raw_endpoint_error_m")
    optimized = slam.get("optimized_endpoint_error_m")
    if not _nonnegative_number(raw) or not _nonnegative_number(optimized):
        return False, f"raw={raw!r}, optimized={optimized!r}"
    limit = raw * 0.8 if raw > 0.5 else raw + 0.1
    return optimized <= limit, (
        f"raw={raw:.6f}m, optimized={optimized:.6f}m, limit={limit:.6f}m"
    )


def evaluate_report(metrics: Mapping) -> dict:
    """Evaluate immutable acceptance metrics and return a JSON-ready report."""
    bag = metrics.get("bag", {})
    slam = metrics.get("slam", {})
    source_outputs = metrics.get("source_outputs", {})
    tf_metrics = metrics.get("tf", {})
    artifacts = metrics.get("artifacts", {})
    exit_codes = metrics.get("process_exit_codes", {})
    fatal_diagnostics = metrics.get("fatal_diagnostics", [])

    bag_passed, bag_detail = _bag_input_check(bag)
    endpoint_passed, endpoint_detail = _endpoint_check(slam)
    authorities = tf_metrics.get("map_odom_authorities", [])
    artifact_sizes = {
        name: artifacts.get(name) if isinstance(artifacts, Mapping) else None
        for name in REQUIRED_ARTIFACTS
    }
    checks = [
        _check("bag_input", bag_passed, bag_detail),
        _check(
            "keyframes",
            _positive_number(slam.get("keyframes")),
            f"keyframes={slam.get('keyframes')!r}",
        ),
        _check(
            "loop_candidates",
            _positive_number(slam.get("loop_candidates")),
            f"loop_candidates={slam.get('loop_candidates')!r}",
        ),
        _check(
            "geometric_loops",
            _positive_number(slam.get("loop_constraints")),
            f"loop_constraints={slam.get('loop_constraints')!r}",
        ),
        _check(
            "map_points",
            _positive_number(slam.get("map_points")),
            f"map_points={slam.get('map_points')!r}",
        ),
        _check(
            "occupied_cells",
            _positive_number(slam.get("occupied_cells")),
            f"occupied_cells={slam.get('occupied_cells')!r}",
        ),
        _check("endpoint_improvement", endpoint_passed, endpoint_detail),
        _check(
            "source_outputs",
            _positive_number(source_outputs.get("odometry"))
            and _positive_number(source_outputs.get("local_cloud")),
            f"odometry={source_outputs.get('odometry')!r}, "
            f"local_cloud={source_outputs.get('local_cloud')!r}",
        ),
        _check(
            "tf_connected",
            tf_metrics.get("connected") is True,
            f"connected={tf_metrics.get('connected')!r}",
        ),
        _check(
            "tf_age",
            _nonnegative_number(tf_metrics.get("max_age_ms"))
            and tf_metrics.get("max_age_ms") <= 500.0,
            f"max_age_ms={tf_metrics.get('max_age_ms')!r}",
        ),
        _check(
            "tf_authority",
            isinstance(authorities, list)
            and len(authorities) == 1
            and bool(authorities[0]),
            f"map_odom_authorities={authorities!r}",
        ),
        _check(
            "fatal_diagnostics",
            isinstance(fatal_diagnostics, list) and not fatal_diagnostics,
            f"fatal_diagnostics={fatal_diagnostics!r}",
        ),
        _check(
            "artifacts",
            all(_positive_number(size) for size in artifact_sizes.values()),
            f"sizes={artifact_sizes!r}",
        ),
        _check(
            "process_exit_codes",
            isinstance(exit_codes, Mapping)
            and bool(exit_codes)
            and all(code == 0 for code in exit_codes.values()),
            f"exit_codes={dict(exit_codes) if isinstance(exit_codes, Mapping) else exit_codes!r}",
        ),
    ]
    report = copy.deepcopy(dict(metrics))
    report["schema_version"] = 1
    report["checks"] = checks
    report["passed"] = all(check["passed"] for check in checks)
    return report


def finalize_report(report_path: Path, exit_codes: Mapping[str, int]) -> dict:
    path = Path(report_path)
    try:
        current = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise RuntimeError(f"cannot read validation report: {error}") from error
    metrics = {
        key: value
        for key, value in current.items()
        if key not in {"checks", "passed", "schema_version"}
    }
    metrics.setdefault("process_exit_codes", {}).update(exit_codes)
    finalized = evaluate_report(metrics)
    if finalized.get("internal_failure"):
        finalized["passed"] = False

    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    try:
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(finalized, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
    return finalized


def _parse_exit_code(value: str) -> tuple[str, int]:
    try:
        name, code = value.split("=", 1)
        parsed = int(code)
    except (ValueError, TypeError) as error:
        raise ValueError("exit code must use NAME=INTEGER") from error
    if not name:
        raise ValueError("exit code name must not be empty")
    return name, parsed


def main(argv=None) -> int:
    parser = ArgumentParser(description="Finalize a rosbag validation report")
    parser.add_argument("--finalize", required=True, type=Path)
    parser.add_argument("--exit-code", action="append", default=[])
    args = parser.parse_args(argv)
    try:
        exit_codes = dict(_parse_exit_code(value) for value in args.exit_code)
        report = finalize_report(args.finalize, exit_codes)
    except (RuntimeError, ValueError) as error:
        print(f"report finalization failed: {error}", file=sys.stderr)
        return 2
    print(json.dumps({"passed": report["passed"], "report": str(args.finalize)}))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

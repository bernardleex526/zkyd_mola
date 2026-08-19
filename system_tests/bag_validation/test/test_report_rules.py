from copy import deepcopy

import pytest

from zkyd_mola_bag_validation.report import evaluate_report, finalize_report


REQUIRED_ARTIFACTS = {
    "map.pcd": 1024,
    "map.pgm": 512,
    "map.yaml": 128,
    "trajectory.csv": 256,
}


def passing_metrics():
    return {
        "bag": {
            "path": "/tmp/mid360-office-loop",
            "size_bytes": 1_000_000,
            "topics": {
                "/LIDAR/POINTS": {
                    "type": "sensor_msgs/msg/PointCloud2",
                    "count": 452,
                },
                "/IMU": {"type": "sensor_msgs/msg/Imu", "count": 8301},
            },
        },
        "slam": {
            "keyframes": 42,
            "loop_candidates": 3,
            "loop_constraints": 1,
            "map_points": 1200,
            "occupied_cells": 300,
            "raw_endpoint_error_m": 1.0,
            "optimized_endpoint_error_m": 0.8,
        },
        "source_outputs": {"odometry": 420, "local_cloud": 420},
        "tf": {
            "connected": True,
            "max_age_ms": 500.0,
            "map_odom_authorities": ["slam_node"],
        },
        "fatal_diagnostics": [],
        "artifacts": deepcopy(REQUIRED_ARTIFACTS),
        "process_exit_codes": {
            "fastlio2": 0,
            "slam_node": 0,
            "bag_play": 0,
            "validator": 0,
        },
        "dependency_shas": {"fast_lio": "abc123", "open3d": "0.14.1"},
    }


def failed_check_ids(report):
    return {check["id"] for check in report["checks"] if not check["passed"]}


def test_all_acceptance_rules_pass_at_inclusive_boundaries():
    report = evaluate_report(passing_metrics())

    assert report["passed"] is True
    assert failed_check_ids(report) == set()


@pytest.mark.parametrize(
    ("mutation", "expected_check"),
    [
        (lambda metrics: metrics["slam"].update(keyframes=0), "keyframes"),
        (
            lambda metrics: metrics["slam"].update(loop_candidates=0),
            "loop_candidates",
        ),
        (
            lambda metrics: metrics["slam"].update(loop_constraints=0),
            "geometric_loops",
        ),
        (lambda metrics: metrics["slam"].update(map_points=0), "map_points"),
        (
            lambda metrics: metrics["slam"].update(occupied_cells=0),
            "occupied_cells",
        ),
        (lambda metrics: metrics["tf"].update(connected=False), "tf_connected"),
        (lambda metrics: metrics["tf"].update(max_age_ms=500.01), "tf_age"),
        (
            lambda metrics: metrics["tf"].update(
                map_odom_authorities=["slam_node", "other_node"]
            ),
            "tf_authority",
        ),
        (
            lambda metrics: metrics["fatal_diagnostics"].append("backend failed"),
            "fatal_diagnostics",
        ),
        (lambda metrics: metrics["artifacts"].pop("map.pcd"), "artifacts"),
        (
            lambda metrics: metrics["artifacts"].update({"map.pgm": 0}),
            "artifacts",
        ),
        (
            lambda metrics: metrics["source_outputs"].update(odometry=0),
            "source_outputs",
        ),
        (
            lambda metrics: metrics["bag"]["topics"]["/IMU"].update(count=0),
            "bag_input",
        ),
        (
            lambda metrics: metrics["bag"]["topics"]["/LIDAR/POINTS"].update(
                type="livox_ros_driver2/msg/CustomMsg"
            ),
            "bag_input",
        ),
        (
            lambda metrics: metrics["process_exit_codes"].update(bag_play=1),
            "process_exit_codes",
        ),
    ],
)
def test_each_hard_acceptance_rule_can_fail_independently(mutation, expected_check):
    metrics = passing_metrics()
    mutation(metrics)

    report = evaluate_report(metrics)

    assert report["passed"] is False
    assert expected_check in failed_check_ids(report)


def test_large_raw_endpoint_error_requires_twenty_percent_improvement():
    metrics = passing_metrics()
    metrics["slam"].update(
        raw_endpoint_error_m=2.0,
        optimized_endpoint_error_m=1.600001,
    )

    report = evaluate_report(metrics)

    assert report["passed"] is False
    assert "endpoint_improvement" in failed_check_ids(report)


def test_small_raw_endpoint_error_allows_at_most_ten_centimeters_regression():
    metrics = passing_metrics()
    metrics["slam"].update(
        raw_endpoint_error_m=0.5,
        optimized_endpoint_error_m=0.600001,
    )

    report = evaluate_report(metrics)

    assert report["passed"] is False
    assert "endpoint_improvement" in failed_check_ids(report)


def test_non_finite_endpoint_metrics_fail_closed():
    metrics = passing_metrics()
    metrics["slam"]["optimized_endpoint_error_m"] = float("nan")

    report = evaluate_report(metrics)

    assert report["passed"] is False
    assert "endpoint_improvement" in failed_check_ids(report)


def test_finalize_report_rechecks_actual_runner_exit_codes(tmp_path):
    report_path = tmp_path / "report.json"
    report_path.write_text(
        __import__("json").dumps(evaluate_report(passing_metrics())),
        encoding="utf-8",
    )

    finalized = finalize_report(report_path, {"stack_launch": 7, "validator": 0})

    assert finalized["passed"] is False
    assert finalized["process_exit_codes"]["stack_launch"] == 7
    assert "process_exit_codes" in failed_check_ids(finalized)

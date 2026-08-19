import csv
import subprocess
from pathlib import Path

import pytest
import yaml

from zkyd_mola_bag_validation.validator import (
    ValidationError,
    _publisher_gid,
    inspect_bag,
    parse_arguments,
    trajectory_endpoint_errors,
)


SOURCE_ROOT = Path(__file__).resolve().parents[3]


def write_bag(tmp_path: Path, topics=None) -> Path:
    bag = tmp_path / "mid360_bag"
    bag.mkdir()
    database = bag / "input_0.db3"
    database.write_bytes(b"sqlite payload")
    if topics is None:
        topics = [
            ("/LIDAR/POINTS", "sensor_msgs/msg/PointCloud2", 452),
            ("/IMU", "sensor_msgs/msg/Imu", 8301),
        ]
    metadata = {
        "rosbag2_bagfile_information": {
            "storage_identifier": "sqlite3",
            "relative_file_paths": [database.name],
            "topics_with_message_count": [
                {
                    "topic_metadata": {"name": name, "type": message_type},
                    "message_count": count,
                }
                for name, message_type, count in topics
            ],
        }
    }
    (bag / "metadata.yaml").write_text(yaml.safe_dump(metadata), encoding="utf-8")
    return bag


def test_inspect_bag_returns_exact_topic_contract_and_payload_size(tmp_path):
    bag = write_bag(tmp_path)

    inspected = inspect_bag(bag)

    assert inspected["path"] == str(bag.resolve())
    assert inspected["size_bytes"] > 0
    assert inspected["topics"]["/LIDAR/POINTS"]["count"] == 452
    assert inspected["topics"]["/IMU"]["type"] == "sensor_msgs/msg/Imu"


@pytest.mark.parametrize(
    "topics",
    [
        [("/LIDAR/POINTS", "sensor_msgs/msg/PointCloud2", 452)],
        [
            ("/LIDAR/POINTS", "sensor_msgs/msg/PointCloud2", 452),
            ("/IMU", "sensor_msgs/msg/Imu", 0),
        ],
        [
            ("/LIDAR/POINTS", "livox_ros_driver2/msg/CustomMsg", 452),
            ("/IMU", "sensor_msgs/msg/Imu", 8301),
        ],
        [
            ("/LIDAR/POINTS", "sensor_msgs/msg/PointCloud2", 452),
            ("/IMU", "sensor_msgs/msg/Imu", 8301),
            ("/unexpected", "std_msgs/msg/String", 1),
        ],
    ],
)
def test_inspect_bag_rejects_topic_contract_drift(tmp_path, topics):
    bag = write_bag(tmp_path, topics)

    with pytest.raises(ValidationError):
        inspect_bag(bag)


def test_inspect_bag_requires_an_absolute_directory(tmp_path, monkeypatch):
    bag = write_bag(tmp_path)
    monkeypatch.chdir(tmp_path)

    with pytest.raises(ValidationError):
        inspect_bag(Path(bag.name))


def test_inspect_bag_rejects_missing_database_payload(tmp_path):
    bag = write_bag(tmp_path)
    (bag / "input_0.db3").unlink()

    with pytest.raises(ValidationError):
        inspect_bag(bag)


def test_humble_message_info_without_publisher_gid_is_safe():
    assert _publisher_gid({"source_timestamp": 1, "received_timestamp": 2}) is None


def test_trajectory_endpoint_errors_use_odom_and_optimized_columns(tmp_path):
    trajectory = tmp_path / "trajectory.csv"
    fieldnames = [
        "keyframe_id",
        "timestamp_ns",
        "map_tx",
        "map_ty",
        "map_tz",
        "odom_tx",
        "odom_ty",
        "odom_tz",
    ]
    with trajectory.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerow(
            {
                "keyframe_id": 1,
                "timestamp_ns": 1,
                "map_tx": 0,
                "map_ty": 0,
                "map_tz": 0,
                "odom_tx": 0,
                "odom_ty": 0,
                "odom_tz": 0,
            }
        )
        writer.writerow(
            {
                "keyframe_id": 2,
                "timestamp_ns": 2,
                "map_tx": 0.6,
                "map_ty": 0.8,
                "map_tz": 0,
                "odom_tx": 0,
                "odom_ty": 2,
                "odom_tz": 0,
            }
        )

    raw, optimized = trajectory_endpoint_errors(trajectory)

    assert raw == pytest.approx(2.0)
    assert optimized == pytest.approx(1.0)


def test_runner_exposes_non_interactive_operator_contract():
    result = subprocess.run(
        [
            "bash",
            str(SOURCE_ROOT / "scripts" / "run_mid360_bag_validation.sh"),
            "--help",
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    assert "--bag" in result.stdout
    assert "--fresh" in result.stdout
    assert "--playback-rate" in result.stdout
    assert "20 minutes" in result.stdout


def test_validator_accepts_positive_playback_rate():
    args = parse_arguments(
        [
            "--bag",
            "/tmp/input-bag",
            "--output-dir",
            "/tmp/output",
            "--playback-rate",
            "0.5",
        ]
    )

    assert args.playback_rate == pytest.approx(0.5)


def test_validator_rejects_non_positive_playback_rate():
    with pytest.raises(SystemExit):
        parse_arguments(
            [
                "--bag",
                "/tmp/input-bag",
                "--output-dir",
                "/tmp/output",
                "--playback-rate",
                "0",
            ]
        )

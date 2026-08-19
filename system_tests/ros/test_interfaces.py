from slam_interfaces.msg import (
    ProviderFrameV1,
    ProviderFrameV2,
    ProviderInfo,
    ProviderLocalizationPoseV1,
    ProviderLocalizationPoseV2,
    ProviderRuntimeStatusV1,
    ProviderRuntimeStatusV2,
    SystemStatus,
)
from slam_interfaces.srv import (
    GetProviderInfo,
    LoadMap,
    ResetProviderSession,
    ResetSession,
    SaveMap,
    SetInitialPose,
)


def test_system_status_exposes_runtime_and_plugin_contract() -> None:
    assert SystemStatus.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "mode": "uint8",
        "lifecycle_state": "uint8",
        "trajectory_revision": "uint64",
        "map_revision": "uint64",
        "health": "uint8",
        "health_message": "string",
        "accepted_frames": "uint64",
        "late_frame_dropped": "uint64",
        "duplicate_frames_rejected": "uint64",
        "loop_query_dropped": "uint64",
        "loop_candidates": "uint64",
        "loop_registration_rejected": "uint64",
        "loop_constraints": "uint64",
        "source_plugin_class_id": "string",
        "detector_plugin_class_id": "string",
        "registration_plugin_class_id": "string",
        "backend_plugin_class_id": "string",
        "global_map_plugin_class_id": "string",
        "projection_plugin_class_id": "string",
    }
    assert (SystemStatus.MODE_MAPPING, SystemStatus.MODE_LOCALIZATION) == (0, 1)
    assert SystemStatus.MODE_VALIDATION == 2
    assert (
        SystemStatus.HEALTH_HEALTHY,
        SystemStatus.HEALTH_DEGRADED,
        SystemStatus.HEALTH_ERROR,
    ) == (0, 1, 2)


def test_map_services_use_absolute_paths_and_structured_errors() -> None:
    expected_response = {
        "success": "boolean",
        "error_code": "uint16",
        "message": "string",
    }
    assert SaveMap.Request.get_fields_and_field_types() == {
        "absolute_path": "string"
    }
    assert LoadMap.Request.get_fields_and_field_types() == {
        "absolute_path": "string"
    }
    assert SaveMap.Response.get_fields_and_field_types() == expected_response
    assert LoadMap.Response.get_fields_and_field_types() == expected_response


def test_reset_session_declares_map_preservation_and_structured_errors() -> None:
    assert ResetSession.Request.get_fields_and_field_types() == {
        "preserve_loaded_map": "boolean"
    }
    assert ResetSession.Response.get_fields_and_field_types() == {
        "success": "boolean",
        "error_code": "uint16",
        "message": "string",
    }


def test_provider_info_exposes_versioned_contract_fields() -> None:
    assert ProviderInfo.get_fields_and_field_types() == {
        "contract_major": "uint32",
        "contract_minor": "uint32",
        "provider_id": "string",
        "provider_major": "uint32",
        "provider_minor": "uint32",
        "mode": "uint8",
        "lifecycle_state": "uint8",
        "health": "uint8",
        "health_message": "string",
        "capabilities": "sequence<string>",
    }


def test_provider_info_declares_mode_health_and_capability_constants() -> None:
    assert (ProviderInfo.MODE_MAPPING, ProviderInfo.MODE_LOCALIZATION) == (0, 1)
    assert ProviderInfo.MODE_VALIDATION == 2
    assert (
        ProviderInfo.HEALTH_HEALTHY,
        ProviderInfo.HEALTH_DEGRADED,
        ProviderInfo.HEALTH_ERROR,
    ) == (0, 1, 2)
    assert ProviderInfo.CAP_POSE == "pose"
    assert ProviderInfo.CAP_ODOMETRY == "odometry"
    assert ProviderInfo.CAP_MAP_OUTPUT == "map_output"
    assert ProviderInfo.CAP_SAVE_MAP == "save_map"
    assert ProviderInfo.CAP_LOAD_MAP == "load_map"
    assert ProviderInfo.CAP_SESSION_RESET == "session_reset"
    assert ProviderInfo.CAP_HEALTH == "health"
    assert ProviderInfo.CAP_LOCALIZATION_POSE == "localization_pose"
    assert (
        ProviderInfo.CAP_VALIDATION_PROFILE_POSE_HEALTH_SMOKE
        == "validation_profile:pose_health_smoke"
    )


def test_get_provider_info_wraps_description_with_status() -> None:
    assert GetProviderInfo.Request.get_fields_and_field_types() == {}
    assert GetProviderInfo.Response.get_fields_and_field_types() == {
        "info": "slam_interfaces/ProviderInfo",
        "success": "boolean",
        "error_message": "string",
    }


def test_provider_frame_v1_exposes_frozen_shape() -> None:
    assert ProviderFrameV1.get_fields_and_field_types() == {
        "contract_minor": "uint32",
        "provider_id": "string",
        "provider_instance": "string",
        "session_id": "string",
        "stream_revision": "uint64",
        "frame_sequence": "uint64",
        "measurement_stamp": "builtin_interfaces/Time",
        "odom_frame": "string",
        "base_frame": "string",
        "odom_pose": "geometry_msgs/PoseWithCovariance",
        "local_cloud": "sensor_msgs/PointCloud2",
        "quality": "float",
    }


def test_provider_runtime_status_v1_exposes_frozen_shape() -> None:
    assert ProviderRuntimeStatusV1.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "contract_minor": "uint32",
        "provider_id": "string",
        "provider_instance": "string",
        "session_id": "string",
        "stream_revision": "uint64",
        "mode": "uint8",
        "lifecycle_state": "uint8",
        "health": "uint8",
        "health_message": "string",
        "last_pose_stamp": "builtin_interfaces/Time",
        "last_frame_stamp": "builtin_interfaces/Time",
        "accepted_frames": "uint64",
        "rejected_frames": "uint64",
        "gap_events": "uint64",
        "duplicate_events": "uint64",
    }
    assert (
        ProviderRuntimeStatusV1.MODE_MAPPING,
        ProviderRuntimeStatusV1.MODE_LOCALIZATION,
        ProviderRuntimeStatusV1.MODE_VALIDATION,
    ) == (0, 1, 2)
    assert (
        ProviderRuntimeStatusV1.HEALTH_HEALTHY,
        ProviderRuntimeStatusV1.HEALTH_DEGRADED,
        ProviderRuntimeStatusV1.HEALTH_ERROR,
    ) == (0, 1, 2)


def test_reset_provider_session_declares_session_and_revision() -> None:
    assert ResetProviderSession.Request.get_fields_and_field_types() == {
        "requested_session_id": "string"
    }
    assert ResetProviderSession.Response.get_fields_and_field_types() == {
        "success": "boolean",
        "session_id": "string",
        "stream_revision": "uint64",
        "error_message": "string",
    }


def test_provider_localization_pose_v1_exposes_frozen_shape() -> None:
    assert ProviderLocalizationPoseV1.get_fields_and_field_types() == {
        "contract_minor": "uint32",
        "provider_id": "string",
        "provider_instance": "string",
        "session_id": "string",
        "stream_revision": "uint64",
        "localization_sequence": "uint64",
        "measurement_stamp": "builtin_interfaces/Time",
        "map_frame": "string",
        "odom_frame": "string",
        "base_frame": "string",
        "map_pose": "geometry_msgs/PoseWithCovariance",
        "odom_pose": "geometry_msgs/PoseWithCovariance",
        "converged": "boolean",
        "quality": "float",
    }


def test_set_initial_pose_declares_request_response_shapes() -> None:
    assert SetInitialPose.Request.get_fields_and_field_types() == {
        "initial_pose": "geometry_msgs/PoseWithCovarianceStamped"
    }
    assert SetInitialPose.Response.get_fields_and_field_types() == {
        "success": "boolean",
        "message": "string",
    }


def test_provider_frame_v2_extends_identity_without_changing_v1() -> None:
    assert ProviderFrameV2.get_fields_and_field_types() == {
        "contract_minor": "uint32",
        "provider_id": "string",
        "provider_instance": "string",
        "session_id": "string",
        "stream_revision": "uint64",
        "frame_sequence": "uint64",
        "measurement_stamp": "builtin_interfaces/Time",
        "robot_namespace": "string",
        "sensor_id": "string",
        "sensor_type": "string",
        "calibration_revision": "uint64",
        "clock_health": "uint8",
        "estimated_clock_offset_ns": "int64",
        "map_frame": "string",
        "odom_frame": "string",
        "base_frame": "string",
        "cloud_frame": "string",
        "odom_pose": "geometry_msgs/PoseWithCovariance",
        "local_cloud": "sensor_msgs/PointCloud2",
        "quality": "float",
    }
    assert (ProviderFrameV2.CLOCK_UNKNOWN, ProviderFrameV2.CLOCK_SYNCED,
            ProviderFrameV2.CLOCK_DEGRADED, ProviderFrameV2.CLOCK_ERROR) == (0, 1, 2, 3)


def test_provider_localization_pose_v2_exposes_robot_sensor_and_clock_identity() -> None:
    assert ProviderLocalizationPoseV2.get_fields_and_field_types() == {
        "contract_minor": "uint32",
        "provider_id": "string",
        "provider_instance": "string",
        "session_id": "string",
        "stream_revision": "uint64",
        "localization_sequence": "uint64",
        "measurement_stamp": "builtin_interfaces/Time",
        "robot_namespace": "string",
        "sensor_id": "string",
        "sensor_type": "string",
        "calibration_revision": "uint64",
        "clock_health": "uint8",
        "estimated_clock_offset_ns": "int64",
        "map_frame": "string",
        "odom_frame": "string",
        "base_frame": "string",
        "map_pose": "geometry_msgs/PoseWithCovariance",
        "odom_pose": "geometry_msgs/PoseWithCovariance",
        "converged": "boolean",
        "quality": "float",
    }


def test_provider_runtime_status_v2_exposes_clock_health() -> None:
    fields = ProviderRuntimeStatusV2.get_fields_and_field_types()
    assert fields["robot_namespace"] == "string"
    assert fields["sensor_id"] == "string"
    assert fields["sensor_type"] == "string"
    assert fields["calibration_revision"] == "uint64"
    assert fields["clock_health"] == "uint8"
    assert fields["estimated_clock_offset_ns"] == "int64"
    assert (ProviderRuntimeStatusV2.CLOCK_UNKNOWN, ProviderRuntimeStatusV2.CLOCK_SYNCED,
            ProviderRuntimeStatusV2.CLOCK_DEGRADED, ProviderRuntimeStatusV2.CLOCK_ERROR) == (0, 1, 2, 3)

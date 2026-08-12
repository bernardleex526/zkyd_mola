from slam_interfaces.msg import SystemStatus
from slam_interfaces.srv import LoadMap, ResetSession, SaveMap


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

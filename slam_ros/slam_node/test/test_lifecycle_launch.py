import os
import time
import unittest
from pathlib import Path

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import lifecycle_msgs.msg
import pytest
import rclpy
from lifecycle_msgs.msg import State, TransitionEvent
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters


def _plugin_parameters(source_root: Path) -> dict:
    metadata = source_root / "system_tests" / "test_plugins" / "metadata"
    roles = {
        "source": (
            "source",
            "zkyd_mola_test/TestSource",
            "source.yaml",
            "local_map_frames",
        ),
        "detector": (
            "detector",
            "zkyd_mola_test/TestDetector",
            "detector.yaml",
            "loop_candidates",
        ),
        "registration": (
            "registration",
            "zkyd_mola_test/TestRegistration",
            "registration.yaml",
            "registration",
        ),
        "backend": (
            "backend",
            "zkyd_mola_test/TestBackend",
            "backend.yaml",
            "pose_graph",
        ),
        "global_map": (
            "global_map",
            "zkyd_mola_test/TestGlobalMap",
            "global_map.yaml",
            "global_map",
        ),
        "projection": (
            "projection",
            "zkyd_mola_test/TestProjection",
            "projection.yaml",
            "occupancy",
        ),
    }
    parameters = {
        "mode": "mapping",
        "plugins.detector.params.marker": 11,
    }
    for role, (name, class_id, manifest, capability) in roles.items():
        prefix = f"plugins.{role}"
        parameters[f"{prefix}.name"] = name
        parameters[f"{prefix}.type"] = class_id
        parameters[f"{prefix}.manifest"] = str(metadata / manifest)
        parameters[f"{prefix}.required_capabilities"] = [capability]
    return parameters


@pytest.mark.launch_test
def generate_test_description():
    source_root = Path(
        os.environ.get("ZKYD_MOLA_SOURCE_ROOT", Path(__file__).resolve().parents[3])
    )
    slam_process = launch_ros.actions.LifecycleNode(
        package="slam_node",
        executable="slam_node",
        name="slam_node",
        namespace="",
        output="screen",
        parameters=[_plugin_parameters(source_root)],
    )
    return (
        launch.LaunchDescription([slam_process, launch_testing.actions.ReadyToTest()]),
        {"slam_process": slam_process},
    )


class TestLifecycleContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("slam_lifecycle_test")
        cls.change_state = cls.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        cls.get_state = cls.node.create_client(GetState, "/slam_node/get_state")
        cls.set_parameters = cls.node.create_client(
            SetParameters, "/slam_node/set_parameters"
        )
        cls.observed_state = None
        cls.transition_events = cls.node.create_subscription(
            TransitionEvent,
            "/slam_node/transition_event",
            lambda message: setattr(cls, "observed_state", message.goal_state.id),
            10,
        )
        for client in (cls.change_state, cls.get_state, cls.set_parameters):
            assert client.wait_for_service(timeout_sec=15.0)
        time.sleep(0.5)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=15.0)
        self.assertTrue(future.done())
        self.assertIsNotNone(future.result())
        return future.result()

    def _transition(self, transition_id: int, expected_success: bool = True):
        expected_state = {
            lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE: (
                State.PRIMARY_STATE_INACTIVE
                if expected_success
                else State.PRIMARY_STATE_UNCONFIGURED
            ),
            lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE: (
                State.PRIMARY_STATE_ACTIVE
            ),
            lifecycle_msgs.msg.Transition.TRANSITION_DEACTIVATE: (
                State.PRIMARY_STATE_INACTIVE
            ),
            lifecycle_msgs.msg.Transition.TRANSITION_CLEANUP: (
                State.PRIMARY_STATE_UNCONFIGURED
            ),
        }[transition_id]
        type(self).observed_state = None
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if future.done():
                self.assertIsNotNone(future.result())
                self.assertEqual(future.result().success, expected_success)
                return
            if self.observed_state == expected_state:
                future.cancel()
                return
        self.fail(
            f"transition {transition_id} produced neither a response nor "
            f"state {expected_state}; last state was {self.observed_state}"
        )

    def _state(self) -> int:
        if self.observed_state is not None:
            return self.observed_state
        response = self._call(self.get_state, GetState.Request())
        return response.current_state.id

    def _set_string_parameter(self, name: str, value: str):
        request = SetParameters.Request()
        request.parameters = [
            Parameter(
                name=name,
                value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING,
                    string_value=value,
                ),
            )
        ]
        return self._call(self.set_parameters, request).results[0]

    def test_transactional_lifecycle_and_restart_only_configuration(self):
        transition = lifecycle_msgs.msg.Transition
        state = lifecycle_msgs.msg.State

        self._transition(transition.TRANSITION_CONFIGURE)
        self.assertEqual(self._state(), state.PRIMARY_STATE_INACTIVE)

        self._transition(transition.TRANSITION_ACTIVATE)
        self.assertEqual(self._state(), state.PRIMARY_STATE_ACTIVE)
        rejected = self._set_string_parameter(
            "plugins.backend.type", "zkyd_mola_test/DoesNotExist"
        )
        self.assertFalse(rejected.successful)
        self.assertIn("deactivate", rejected.reason)

        for _ in range(2):
            self._transition(transition.TRANSITION_DEACTIVATE)
            self.assertEqual(self._state(), state.PRIMARY_STATE_INACTIVE)
            self._transition(transition.TRANSITION_ACTIVATE)
            self.assertEqual(self._state(), state.PRIMARY_STATE_ACTIVE)

        self._transition(transition.TRANSITION_DEACTIVATE)
        self._transition(transition.TRANSITION_CLEANUP)
        self.assertEqual(self._state(), state.PRIMARY_STATE_UNCONFIGURED)

        accepted = self._set_string_parameter(
            "plugins.backend.type", "zkyd_mola_test/DoesNotExist"
        )
        self.assertTrue(accepted.successful)
        self._transition(transition.TRANSITION_CONFIGURE, expected_success=False)
        self.assertEqual(self._state(), state.PRIMARY_STATE_UNCONFIGURED)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, slam_process):
        launch_testing.asserts.assertExitCodes(proc_info, process=slam_process)

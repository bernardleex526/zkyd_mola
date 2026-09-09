import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Empty

from localization_provider.amcl_provider import AmclProvider


def test_stationary_refresh_requests_measurements_without_fabricating_pose():
    rclpy.init()
    provider = AmclProvider()
    service_node = Node("nomotion_service_test")
    calls = []
    service_node.create_service(Empty, "/request_nomotion_update",
                                lambda request, response: calls.append(request) or response)
    executor = SingleThreadedExecutor()
    executor.add_node(provider)
    executor.add_node(service_node)
    try:
        provider.trigger_configure()
        provider.trigger_activate()
        end = time.monotonic() + 3
        while time.monotonic() < end and len(calls) < 2:
            executor.spin_once(timeout_sec=0.1)
        assert len(calls) >= 2
        assert provider._accepted == 0
        assert provider._last_pose_stamp is None
        provider.trigger_deactivate()
        count = len(calls)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)
        assert len(calls) <= count + 1
        provider.trigger_cleanup()
    finally:
        executor.shutdown()
        provider.destroy_node()
        service_node.destroy_node()
        rclpy.shutdown()

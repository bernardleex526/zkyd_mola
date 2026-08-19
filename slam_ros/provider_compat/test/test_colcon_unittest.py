import unittest
from provider_compat.v2_to_v1 import frame_v1, status_v1
from slam_interfaces.msg import ProviderFrameV1, ProviderFrameV2, ProviderRuntimeStatusV1, ProviderRuntimeStatusV2

class ProviderCompatColconTest(unittest.TestCase):
    def test_v2_frame_converts_to_v1(self):
        self.assertIsInstance(frame_v1(ProviderFrameV2()), ProviderFrameV1)
    def test_clock_error_degrades_health(self):
        source = ProviderRuntimeStatusV2()
        source.clock_health = source.CLOCK_ERROR
        self.assertEqual(status_v1(source).health, ProviderRuntimeStatusV1.HEALTH_DEGRADED)

from provider_compat.v2_to_v1 import frame_v1, localization_v1, status_v1
from slam_interfaces.msg import (
    ProviderFrameV1, ProviderFrameV2, ProviderLocalizationPoseV1,
    ProviderLocalizationPoseV2, ProviderRuntimeStatusV1, ProviderRuntimeStatusV2,
)


def test_frame_bridge_copies_v1_shape():
    source = ProviderFrameV2()
    source.quality = 0.75
    result = frame_v1(source)
    assert isinstance(result, ProviderFrameV1)
    assert result.quality == source.quality


def test_localization_bridge_copies_v1_shape():
    assert isinstance(localization_v1(ProviderLocalizationPoseV2()), ProviderLocalizationPoseV1)


def test_clock_error_degrades_v1_health():
    source = ProviderRuntimeStatusV2()
    source.health = ProviderRuntimeStatusV2.HEALTH_HEALTHY
    source.clock_health = ProviderRuntimeStatusV2.CLOCK_ERROR
    result = status_v1(source)
    assert isinstance(result, ProviderRuntimeStatusV1)
    assert result.health == ProviderRuntimeStatusV1.HEALTH_DEGRADED
    assert "clock" in result.health_message.lower()

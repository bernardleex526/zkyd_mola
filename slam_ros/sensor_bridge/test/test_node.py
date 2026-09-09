import pytest
import rclpy
from sensor_bridge.node import PointCloudNormalizer


@pytest.mark.parametrize("extra", [[], ["-r", "/raw:=/points"]])
def test_topic_aliases_and_remaps_cannot_create_feedback(extra):
    source = "/raw" if extra else "points"
    rclpy.init(args=["--ros-args", "-p", "input_topic:="+source,
                    "-p", "output_topic:=/points"]+extra)
    node = None
    try:
        with pytest.raises(ValueError, match="distinct"):
            node = PointCloudNormalizer()
    finally:
        if node is not None: node.destroy_node()
        rclpy.shutdown()

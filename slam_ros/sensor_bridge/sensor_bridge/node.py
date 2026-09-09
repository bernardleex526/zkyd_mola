import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from .normalize import normalize_cloud


class PointCloudNormalizer(Node):
    def __init__(self):
        super().__init__("pointcloud_normalizer")
        self.declare_parameter("input_topic", "/points_raw")
        self.declare_parameter("output_topic", "/points_timed")
        defaults = {"time_field": "timestamp", "time_unit": "s", "time_reference": "absolute",
                    "ring_field": "ring", "max_scan_duration": 0.25}
        self.options = {key: self.declare_parameter(key, value).value for key,value in defaults.items()}
        source = self.get_parameter("input_topic").value
        target = self.get_parameter("output_topic").value
        if not source or not target or self.resolve_topic_name(source) == self.resolve_topic_name(target):
            raise ValueError("normalizer requires distinct nonempty input/output topics")
        self.publisher = self.create_publisher(PointCloud2, target, 3)
        self.create_subscription(PointCloud2, source, self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, message):
        try:
            self.publisher.publish(normalize_cloud(message, **self.options))
        except (ValueError, OverflowError) as error:
            self.get_logger().error(f"Rejected pointcloud: {error}", throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudNormalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

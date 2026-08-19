import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from .profile import load_profile


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class RobotProfileNode(Node):
    def __init__(self):
        super().__init__("robot_profile")
        path = self.declare_parameter("profile_path", "").value
        if not path:
            raise RuntimeError("profile_path is required")
        self.profile = load_profile(path)
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.publisher = self.create_publisher(String, "/robot/profile", qos)
        self.static_tf = None
        if bool(self.declare_parameter("publish_sensor_static_tf", False).value):
            self.static_tf = StaticTransformBroadcaster(self)
            transforms = self._sensor_transforms()
            if transforms:
                self.static_tf.sendTransform(transforms)
        self.timer = self.create_timer(1.0, self.publish_profile)
        self.publish_profile()

    def _sensor_transforms(self):
        now = self.get_clock().now().to_msg()
        transforms = []
        seen = set()
        for name, sensor in self.profile.sensors.items():
            if not bool(sensor.get("available", False)) or not sensor.get("frame"):
                continue
            parent = str(sensor["parent_frame"])
            child = str(sensor["frame"])
            if parent == child or (parent, child) in seen:
                continue
            seen.add((parent, child))
            x, y, z, roll, pitch, yaw = sensor["extrinsics"]
            qx, qy, qz, qw = _quaternion_from_rpy(roll, pitch, yaw)
            transform = TransformStamped()
            transform.header.stamp = now
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.translation.z = z
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            transforms.append(transform)
            self.get_logger().info(
                f"publishing sensor static TF {parent} -> {child} for {name}"
            )
        return transforms

    def publish_profile(self):
        msg = String()
        msg.data = self.profile.normalized_json()
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotProfileNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

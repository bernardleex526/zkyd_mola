import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_interfaces.msg import (
    ProviderFrameV1, ProviderFrameV2, ProviderLocalizationPoseV1,
    ProviderLocalizationPoseV2, ProviderRuntimeStatusV1, ProviderRuntimeStatusV2,
)


def frame_v1(msg):
    out=ProviderFrameV1()
    for name in ("contract_minor","provider_id","provider_instance","session_id","stream_revision","frame_sequence","measurement_stamp","odom_frame","base_frame","odom_pose","local_cloud","quality"):
        setattr(out,name,getattr(msg,name))
    return out


def localization_v1(msg):
    out=ProviderLocalizationPoseV1()
    for name in ("contract_minor","provider_id","provider_instance","session_id","stream_revision","localization_sequence","measurement_stamp","map_frame","odom_frame","base_frame","map_pose","odom_pose","converged","quality"):
        setattr(out,name,getattr(msg,name))
    return out


def status_v1(msg):
    out=ProviderRuntimeStatusV1()
    for name in ("header","contract_minor","provider_id","provider_instance","session_id","stream_revision","mode","lifecycle_state","health","health_message","last_pose_stamp","last_frame_stamp","accepted_frames","rejected_frames","gap_events","duplicate_events"):
        setattr(out,name,getattr(msg,name))
    if msg.clock_health in (ProviderRuntimeStatusV2.CLOCK_DEGRADED, ProviderRuntimeStatusV2.CLOCK_ERROR):
        out.health=max(out.health, ProviderRuntimeStatusV1.HEALTH_DEGRADED)
        out.health_message=(out.health_message + "; " if out.health_message else "") + "V2 clock health is not synced"
    return out


class ProviderV2ToV1(Node):
    def __init__(self):
        super().__init__("provider_v2_to_v1")
        self.declare_parameter("provider_namespace","slam/providers/provider")
        ns="/"+str(self.get_parameter("provider_namespace").value).strip("/")
        status_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.frame_pub=self.create_publisher(ProviderFrameV1,ns+"/frame_v1",10)
        self.loc_pub=self.create_publisher(ProviderLocalizationPoseV1,ns+"/localization_pose_v1",10)
        self.status_pub=self.create_publisher(ProviderRuntimeStatusV1,ns+"/runtime_status_v1",status_qos)
        self.create_subscription(ProviderFrameV2,ns+"/frame_v2",lambda m:self.frame_pub.publish(frame_v1(m)),10)
        self.create_subscription(ProviderLocalizationPoseV2,ns+"/localization_pose_v2",lambda m:self.loc_pub.publish(localization_v1(m)),10)
        self.create_subscription(ProviderRuntimeStatusV2,ns+"/runtime_status_v2",lambda m:self.status_pub.publish(status_v1(m)),status_qos)


def main(args=None):
    rclpy.init(args=args)
    node = ProviderV2ToV1()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


from __future__ import annotations

import math
import threading
import uuid

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_interfaces.msg import ProviderInfo, ProviderLocalizationPoseV1, ProviderRuntimeStatusV1
from slam_interfaces.srv import GetProviderInfo, ResetProviderSession

CONTRACT_MINOR = 0


def _stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _finite_pose(value) -> bool:
    position = value.pose.position
    orientation = value.pose.orientation
    values = [
        position.x, position.y, position.z,
        orientation.x, orientation.y, orientation.z, orientation.w,
        *value.covariance,
    ]
    if len(value.covariance) != 36 or not all(math.isfinite(v) for v in values):
        return False
    norm = math.sqrt(
        orientation.x * orientation.x + orientation.y * orientation.y
        + orientation.z * orientation.z + orientation.w * orientation.w
    )
    return abs(norm - 1.0) <= 1e-3


class AmclProvider(LifecycleNode):
    """Lifecycle adapter that converts AMCL + odometry into Provider V1."""

    def __init__(self):
        super().__init__("amcl_localization_provider")
        self.declare_parameter("provider_id", "nav2_amcl")
        self.declare_parameter("provider_instance", "amcl-0")
        self.declare_parameter("provider_namespace", "slam/providers/amcl")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("amcl_pose_topic", "/amcl_pose")
        self.declare_parameter("odometry_topic", "/odom")
        self.declare_parameter("max_pair_age_ms", 250)
        self.declare_parameter("nomotion_update_service", "/request_nomotion_update")
        self.declare_parameter("nomotion_update_period_ms", 200)

        self._lock = threading.RLock()
        self._active = False
        self._configured = False
        self._session = str(uuid.uuid4())
        self._revision = 1
        self._sequence = 0
        self._last_odom = None
        self._last_pose_stamp = None
        self._accepted = 0
        self._rejected = 0
        self._health = ProviderRuntimeStatusV1.HEALTH_DEGRADED
        self._health_message = "unconfigured"
        self._status_pub = None
        self._pose_pub = None
        self._timer = None
        self._pose_sub = None
        self._odom_sub = None
        self._info_service = None
        self._reset_service = None
        self._update_client = None
        self._update_timer = None
        self._update_future = None

    def on_configure(self, state):
        del state
        namespace = str(self.get_parameter("provider_namespace").value).strip("/")
        self._provider_id = str(self.get_parameter("provider_id").value).strip()
        self._instance = str(self.get_parameter("provider_instance").value).strip()
        self._map = str(self.get_parameter("map_frame").value).strip().strip("/")
        self._odom = str(self.get_parameter("odom_frame").value).strip().strip("/")
        self._base = str(self.get_parameter("base_frame").value).strip().strip("/")
        pair_age_ms = int(self.get_parameter("max_pair_age_ms").value)
        if (
            not namespace or not self._provider_id or not self._instance
            or not all((self._map, self._odom, self._base))
            or len({self._map, self._odom, self._base}) != 3
            or pair_age_ms <= 0
        ):
            self.get_logger().error("invalid provider identity, namespace, frames, or max_pair_age_ms")
            return TransitionCallbackReturn.FAILURE
        update_period_ms = int(self.get_parameter("nomotion_update_period_ms").value)
        if update_period_ms <= 0:
            self.get_logger().error("nomotion_update_period_ms must be positive")
            return TransitionCallbackReturn.FAILURE
        self._max_pair_age_ns = pair_age_ms * 1_000_000

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pose_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE)
        prefix = f"/{namespace}"
        self._status_pub = self.create_lifecycle_publisher(
            ProviderRuntimeStatusV1, f"{prefix}/runtime_status_v1", status_qos
        )
        self._pose_pub = self.create_lifecycle_publisher(
            ProviderLocalizationPoseV1, f"{prefix}/localization_pose_v1", pose_qos
        )
        self._pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter("amcl_pose_topic").value),
            self._on_pose,
            pose_qos,
        )
        self._odom_sub = self.create_subscription(
            Odometry, str(self.get_parameter("odometry_topic").value), self._on_odom, 10
        )
        self._info_service = self.create_service(GetProviderInfo, f"{prefix}/provider_info", self._get_info)
        self._reset_service = self.create_service(ResetProviderSession, f"{prefix}/reset_session", self._reset_session)
        self._timer = self.create_timer(0.5, self._publish_status)
        service = str(self.get_parameter("nomotion_update_service").value)
        if service:
            self._update_client = self.create_client(Empty, service)
            self._update_timer = self.create_timer(update_period_ms / 1000.0, self._request_update)
        self._configured = True
        self._health_message = "configured"
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        result = super().on_activate(state)
        if result != TransitionCallbackReturn.SUCCESS or not self._configured:
            return TransitionCallbackReturn.FAILURE
        self._active = True
        self._health = ProviderRuntimeStatusV1.HEALTH_DEGRADED
        self._health_message = "waiting for AMCL pose and odometry"
        self._publish_status()
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        self._health = ProviderRuntimeStatusV1.HEALTH_DEGRADED
        self._health_message = "inactive"
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        del state
        self._active = False
        self._configured = False
        if self._timer is not None:
            self.destroy_timer(self._timer)
        if self._update_timer is not None:
            self.destroy_timer(self._update_timer)
        if self._update_client is not None:
            self.destroy_client(self._update_client)
        self._update_timer = self._update_client = self._update_future = None
        for subscription in (self._pose_sub, self._odom_sub):
            if subscription is not None:
                self.destroy_subscription(subscription)
        for service in (self._info_service, self._reset_service):
            if service is not None:
                self.destroy_service(service)
        for publisher in (self._status_pub, self._pose_pub):
            if publisher is not None:
                self.destroy_lifecycle_publisher(publisher)
        self._timer = self._pose_sub = self._odom_sub = None
        self._status_pub = self._pose_pub = None
        self._info_service = self._reset_service = None
        self._last_odom = None
        return TransitionCallbackReturn.SUCCESS

    def _request_update(self):
        # AMCL otherwise suppresses stationary pose updates. Request a fresh
        # scan update, never synthesize or restamp a stale localization pose.
        # One outstanding request bounds work if AMCL stops responding.
        if (self._active and self._update_client is not None
                and self._update_client.service_is_ready()
                and (self._update_future is None or self._update_future.done())):
            self._update_future = self._update_client.call_async(Empty.Request())

    def _on_odom(self, msg):
        if not self._active:
            return
        if msg.header.frame_id.strip("/") != self._odom or msg.child_frame_id.strip("/") != self._base or not _finite_pose(msg.pose):
            with self._lock:
                self._rejected += 1
                self._health = ProviderRuntimeStatusV1.HEALTH_DEGRADED
                self._health_message = "invalid canonical odometry"
            return
        with self._lock:
            self._last_odom = msg

    def _on_pose(self, msg):
        if not self._active:
            return
        with self._lock:
            odom = self._last_odom
            if msg.header.frame_id.strip("/") != self._map or not _finite_pose(msg.pose) or odom is None:
                self._rejected += 1
                self._health = ProviderRuntimeStatusV1.HEALTH_DEGRADED
                self._health_message = "AMCL pose has no valid paired odometry"
                return
            age = abs(_stamp_ns(msg.header.stamp) - _stamp_ns(odom.header.stamp))
            if age > self._max_pair_age_ns:
                self._rejected += 1
                self._health = ProviderRuntimeStatusV1.HEALTH_DEGRADED
                self._health_message = "AMCL/odometry pair is stale"
                return

            output = ProviderLocalizationPoseV1()
            output.contract_minor = CONTRACT_MINOR
            output.provider_id = self._provider_id
            output.provider_instance = self._instance
            output.session_id = self._session
            output.stream_revision = self._revision
            output.localization_sequence = self._sequence
            self._sequence += 1
            output.measurement_stamp = msg.header.stamp
            output.map_frame = self._map
            output.odom_frame = self._odom
            output.base_frame = self._base
            output.map_pose = msg.pose
            output.odom_pose = odom.pose
            output.converged = True
            output.quality = float(max(0.0, msg.pose.covariance[0] + msg.pose.covariance[7] + msg.pose.covariance[35]))
            self._pose_pub.publish(output)
            self._accepted += 1
            self._last_pose_stamp = msg.header.stamp
            self._health = ProviderRuntimeStatusV1.HEALTH_HEALTHY
            self._health_message = "tracking"

    def _publish_status(self):
        if not self._active or self._status_pub is None:
            return
        with self._lock:
            msg = ProviderRuntimeStatusV1()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._map
            msg.contract_minor = CONTRACT_MINOR
            msg.provider_id = self._provider_id
            msg.provider_instance = self._instance
            msg.session_id = self._session
            msg.stream_revision = self._revision
            msg.mode = ProviderRuntimeStatusV1.MODE_LOCALIZATION
            msg.lifecycle_state = State.PRIMARY_STATE_ACTIVE
            msg.health = self._health
            msg.health_message = self._health_message
            if self._last_pose_stamp is not None:
                msg.last_pose_stamp = self._last_pose_stamp
            msg.accepted_frames = self._accepted
            msg.rejected_frames = self._rejected
            self._status_pub.publish(msg)

    def _get_info(self, request, response):
        del request
        response.success = True
        response.error_message = ""
        info = response.info
        info.contract_major = 1
        info.contract_minor = CONTRACT_MINOR
        info.provider_id = getattr(self, "_provider_id", str(self.get_parameter("provider_id").value))
        info.provider_major = 1
        info.provider_minor = 0
        info.mode = ProviderInfo.MODE_LOCALIZATION
        info.lifecycle_state = (
            State.PRIMARY_STATE_ACTIVE if self._active
            else State.PRIMARY_STATE_INACTIVE if self._configured
            else State.PRIMARY_STATE_UNCONFIGURED
        )
        info.health = self._health
        info.health_message = self._health_message
        info.capabilities = sorted([
            ProviderInfo.CAP_HEALTH,
            ProviderInfo.CAP_LOCALIZATION_POSE,
            ProviderInfo.CAP_ODOMETRY,
            ProviderInfo.CAP_POSE,
            ProviderInfo.CAP_SESSION_RESET,
        ])
        return response

    def _reset_session(self, request, response):
        with self._lock:
            if self._active:
                response.success = False
                response.error_message = "reset requires inactive lifecycle state"
                return response
            requested = request.requested_session_id.strip()
            self._session = requested or str(uuid.uuid4())
            self._revision += 1
            self._sequence = 0
            self._last_odom = None
            self._last_pose_stamp = None
            self._accepted = 0
            self._rejected = 0
            response.success = True
            response.error_message = ""
            response.session_id = self._session
            response.stream_revision = self._revision
        return response


def main(args=None):
    rclpy.init(args=args)
    node = AmclProvider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

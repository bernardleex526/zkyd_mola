import json
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_interfaces.msg import SystemStatus
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from system_supervisor.node import SystemSupervisor


def test_latched_map_survives_and_stopped_tf_blocks_real_ros_commands():
    rclpy.init()
    source = rclpy.create_node("supervisor_fixture")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    maps = source.create_publisher(OccupancyGrid, "/map", qos)
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = grid.info.height = 2
    grid.info.resolution = 0.1
    grid.info.origin.orientation.w = 1.0
    grid.data = [0, 0, 0, 0]
    # Publish before the supervisor exists: it must receive the retained map.
    maps.publish(grid)
    supervisor = SystemSupervisor()
    executor = SingleThreadedExecutor()
    executor.add_node(source)
    executor.add_node(supervisor)
    status_pub = source.create_publisher(SystemStatus, "/slam/status", 10)
    pose_pub = source.create_publisher(PoseWithCovarianceStamped, "/slam/pose", 10)
    cmd_pub = source.create_publisher(Twist, "/cmd_vel_nav", 10)
    tf = TransformBroadcaster(source)
    state = {}
    velocities = []
    source.create_subscription(String, "/system/safety_state",
                               lambda msg: state.update(json.loads(msg.data)), 10)
    source.create_subscription(Twist, "/cmd_vel", lambda msg: velocities.append(msg.linear.x), 10)
    publish_tf = True

    def publish_inputs():
        stamp = source.get_clock().now().to_msg()
        status = SystemStatus()
        status.header.stamp = stamp
        status.lifecycle_state = 3
        status.health = 0
        status.mode = 1
        status_pub.publish(status)
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = stamp
        pose.pose.pose.orientation.w = 1.0
        pose_pub.publish(pose)
        if publish_tf:
            transform = TransformStamped()
            transform.header.frame_id = "map"
            transform.child_frame_id = "base_link"
            transform.header.stamp = stamp
            transform.transform.rotation.w = 1.0
            tf.sendTransform(transform)
        cmd = Twist()
        cmd.linear.x = 0.1
        cmd_pub.publish(cmd)

    source.create_timer(0.05, publish_inputs)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

    try:
        spin_for(6.2)
        assert state.get("motion_allowed"), state
        assert any(v > 0 for v in velocities[-10:]), velocities[-10:]
        publish_tf = False
        spin_for(1.0)
        assert state.get("reason") == "canonical_tf_missing_or_stale", state
        assert all(v == 0 for v in velocities[-5:]), velocities[-5:]
        publish_tf = True
        spin_for(0.5)
        assert state.get("motion_allowed"), state
        grid.data = []
        maps.publish(grid)
        spin_for(0.3)
        assert state.get("reason") == "map_missing_or_invalid", state
    finally:
        executor.shutdown()
        supervisor.destroy_node()
        source.destroy_node()
        rclpy.shutdown()


def test_velocity_limits_apply_to_vector_and_ackermann_curvature():
    from system_supervisor.node import bounded_command
    command = Twist()
    command.linear.x = command.linear.y = 1.0
    command.angular.z = 2.0
    limited = bounded_command(command, 0.5, 1.0, "omnidirectional", 0.0)
    assert abs((limited.linear.x ** 2 + limited.linear.y ** 2) ** 0.5 - 0.5) < 1e-9
    assert limited.angular.z == 1.0
    command.linear.x = 0.1
    limited = bounded_command(command, 0.5, 1.0, "ackermann", 2.0)
    assert limited.linear.y == 0.0
    assert limited.angular.z == 0.05
    command.linear.x = 0.0
    assert bounded_command(command, 0.5, 1.0, "ackermann", 2.0).angular.z == 0.0
    command.linear.x = float("nan")
    assert bounded_command(command, 0.5, 1.0, "differential", 0.0) is None


def test_paused_simulation_clock_still_emits_stop_without_new_commands():
    from rosgraph_msgs.msg import Clock
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    source = rclpy.create_node("paused_clock_fixture")
    supervisor = SystemSupervisor()
    executor = SingleThreadedExecutor()
    executor.add_node(source); executor.add_node(supervisor)
    clock_pub = source.create_publisher(Clock, "/clock", 10)
    status_pub = source.create_publisher(SystemStatus, "/slam/status", 10)
    pose_pub = source.create_publisher(PoseWithCovarianceStamped, "/slam/pose", 10)
    cmd_pub = source.create_publisher(Twist, "/cmd_vel_nav", 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    map_pub = source.create_publisher(OccupancyGrid, "/map", qos)
    tf = TransformBroadcaster(source)
    velocities = []
    source.create_subscription(Twist, "/cmd_vel", lambda m: velocities.append(m.linear.x), 10)
    grid = OccupancyGrid(); grid.header.frame_id="map"
    grid.info.width=grid.info.height=1; grid.info.resolution=0.1; grid.data=[0]
    grid.info.origin.orientation.w=1.0
    map_pub.publish(grid)
    try:
        started = time.monotonic()
        while time.monotonic() - started < 1.8:
            now_ns = 10_000_000_000 + int((time.monotonic()-started)*1e9)
            clock = Clock(); clock.clock.sec,clock.clock.nanosec=divmod(now_ns,1_000_000_000)
            clock_pub.publish(clock)
            status=SystemStatus();status.mode=1;status.lifecycle_state=3;status.health=0
            status_pub.publish(status)
            pose=PoseWithCovarianceStamped();pose.header.frame_id="map";pose.pose.pose.orientation.w=1.0
            pose_pub.publish(pose)
            transform=TransformStamped();transform.header.frame_id="map";transform.child_frame_id="base_link"
            transform.header.stamp=clock.clock;transform.transform.rotation.w=1.0;tf.sendTransform(transform)
            cmd=Twist();cmd.linear.x=0.1;cmd_pub.publish(cmd)
            for _ in range(10): executor.spin_once(timeout_sec=0.002)
        assert any(v > 0 for v in velocities[-10:]), velocities[-10:]
        old_count=len(velocities)
        until=time.monotonic()+1.2
        while time.monotonic()<until: executor.spin_once(timeout_sec=0.02)
        assert len(velocities)>old_count and velocities[-1]==0.0, velocities[-10:]
    finally:
        executor.shutdown();supervisor.destroy_node();source.destroy_node();rclpy.shutdown()

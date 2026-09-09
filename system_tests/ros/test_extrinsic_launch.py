"""Real provider/host processes preserve world geometry with nonzero calibration."""
import math
import os
import time
import unittest
from pathlib import Path
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data, qos_profile_sensor_data
from test_tf_authority_launch import _slam_parameters, _provider_parameters, PROVIDER_NAMESPACE


@pytest.mark.launch_test
def generate_test_description():
    root=Path(os.environ["ZKYD_MOLA_SOURCE_ROOT"])
    extrinsic=[1.,0.,0.,0.,0.,math.sin(math.pi/4),math.cos(math.pi/4)]
    source=_provider_parameters()
    source.update({"input.t_base_body":extrinsic,"output.odom_frame":"wheel_odom",
                   "output.base_frame":"robot_base","output.cloud_frame":"robot_imu"})
    params=_slam_parameters(root)
    params.update({"plugins.source.params.t_base_cloud":extrinsic,
                   "plugins.source.params.observation_origin_in_cloud":[.5,.5,.5],
                   "frames.map":"world","frames.odom":"wheel_odom","frames.base":"robot_base",
                   "frames.lidar":"robot_lidar","frames.imu":"robot_imu",
                   "plugins.global_map.params.map_frame":"world"})
    provider=launch_ros.actions.LifecycleNode(package="fastlio2_adapter",executable="fastlio2_provider",
        name="fastlio2_provider",namespace=PROVIDER_NAMESPACE,parameters=[source],output="screen")
    slam=launch_ros.actions.LifecycleNode(package="slam_node",executable="slam_node",name="slam_node",
        namespace="",parameters=[params],output="screen")
    return launch.LaunchDescription([provider,slam,launch_testing.actions.ReadyToTest()]), {
        "provider_process":provider,"slam_process":slam}


class TestExtrinsicGeometry(unittest.TestCase):
    def test_transformed_pose_and_cloud_have_consistent_world_geometry(self):
        rclpy.init()
        node=rclpy.create_node("extrinsic_geometry_probe")
        try:
            def call(kind,name,request):
                client=node.create_client(kind,name)
                try:
                    self.assertTrue(client.wait_for_service(timeout_sec=10))
                    future=client.call_async(request)
                    rclpy.spin_until_future_complete(node,future,timeout_sec=10)
                    if not future.done():
                        future.cancel()
                        return None
                    self.assertIsNotNone(future.result())
                    return future.result()
                finally: node.destroy_client(client)

            def transition(name,operation,expected):
                request=ChangeState.Request();request.transition.id=operation
                response=call(ChangeState,name+"/change_state",request)
                if response is not None:
                    self.assertTrue(response.success)
                # A lost transition reply is reconciled against the actual state.
                # Never replay a potentially completed lifecycle mutation.
                state = None
                for _ in range(3):
                    state = call(GetState,name+"/get_state",GetState.Request())
                    if state is not None:
                        break
                self.assertIsNotNone(state)
                self.assertEqual(state.current_state.id,expected)

            provider=PROVIDER_NAMESPACE+"/fastlio2_provider"
            transition(provider,Transition.TRANSITION_CONFIGURE,State.PRIMARY_STATE_INACTIVE)
            transition(provider,Transition.TRANSITION_ACTIVATE,State.PRIMARY_STATE_ACTIVE)
            transition("/slam_node",Transition.TRANSITION_CONFIGURE,State.PRIMARY_STATE_INACTIVE)
            transition("/slam_node",Transition.TRANSITION_ACTIVATE,State.PRIMARY_STATE_ACTIVE)
            received={}
            node.create_subscription(Odometry,PROVIDER_NAMESPACE+"/odometry",
                                     lambda m: received.update(odometry=m),qos_profile_sensor_data)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(PointCloud2,"/slam/map_points",lambda m: received.update(cloud=m),qos)
            node.create_subscription(OccupancyGrid,"/map",lambda m: received.update(grid=m),qos)
            odom_pub=node.create_publisher(Odometry,"/tf_authority/odometry",10)
            cloud_pub=node.create_publisher(PointCloud2,"/tf_authority/cloud",10)
            fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1)
                    for i,n in enumerate(["x","y","z","intensity"])]
            deadline=time.monotonic()+15
            while time.monotonic()<deadline and not ("odometry" in received and "cloud" in received and "grid" in received):
                stamp=node.get_clock().now().to_msg()
                odom=Odometry();odom.header=Header(stamp=stamp,frame_id="camera_init")
                odom.child_frame_id="body";odom.pose.pose.position.x=10.
                odom.pose.pose.orientation.z=math.sin(math.pi/4);odom.pose.pose.orientation.w=math.cos(math.pi/4)
                for i in range(6): odom.pose.covariance[i*6+i]=.1
                cloud=point_cloud2.create_cloud(Header(stamp=stamp,frame_id="body"),fields,
                                               [(1.,2.,1.,1.),(2.,0.,1.,1.),(3.,1.,2.,1.)])
                odom_pub.publish(odom);cloud_pub.publish(cloud)
                until=time.monotonic()+.1
                while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.02)
            self.assertIn("odometry",received);self.assertIn("cloud",received)
            odom=received["odometry"]
            self.assertEqual(odom.header.frame_id,"wheel_odom");self.assertEqual(odom.child_frame_id,"robot_base")
            self.assertAlmostEqual(odom.pose.pose.position.x,9.,places=6)
            self.assertAlmostEqual(odom.pose.pose.orientation.z,0.,places=6)
            self.assertAlmostEqual(odom.pose.covariance[7],.2,places=6)
            cloud=received["cloud"]
            self.assertEqual(cloud.header.frame_id,"world")
            points=list(point_cloud2.read_points(cloud,field_names=("x","y","z"),skip_nans=True))
            self.assertTrue(any(sum((float(p[i])-v)**2 for i,v in enumerate((8.,1.,1.)))<1e-6 for p in points),points)
            self.assertIn("grid", received)
            grid = received["grid"]
            self.assertEqual(grid.header.frame_id, "world")
            def cell(x, y):
                ix = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
                iy = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
                self.assertTrue(0 <= ix < grid.info.width and 0 <= iy < grid.info.height)
                return grid.data[iy * grid.info.width + ix]
            # (.5,.5,.5) in the IMU cloud becomes (9.5,.5,.5) in world.
            self.assertEqual(cell(9.5, .5), 0)
            self.assertEqual(cell(8., 2.5), -1)
            transition("/slam_node",Transition.TRANSITION_DEACTIVATE,State.PRIMARY_STATE_INACTIVE)
            transition("/slam_node",Transition.TRANSITION_CLEANUP,State.PRIMARY_STATE_UNCONFIGURED)
            transition(provider,Transition.TRANSITION_DEACTIVATE,State.PRIMARY_STATE_INACTIVE)
            transition(provider,Transition.TRANSITION_CLEANUP,State.PRIMARY_STATE_UNCONFIGURED)
        finally:
            node.destroy_node();rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit(self,proc_info,provider_process,slam_process):
        launch_testing.asserts.assertExitCodes(proc_info,process=provider_process)
        launch_testing.asserts.assertExitCodes(proc_info,process=slam_process)

import time
import unittest

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_testing.actions import ReadyToTest
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_list
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


TEST_NAMESPACE = '/lidar_obstacles_test'


def generate_test_description():
    return LaunchDescription([
        DeclareLaunchArgument('executable'),
        ExecuteProcess(cmd=[
            LaunchConfiguration('executable'), '--ros-args', '-r', f'__ns:={TEST_NAMESPACE}',
            '-p', 'system_state_mode:=idle',
            '-p', 'lidar_topic:=lidar', '-p', 'lidar_obstacles_topic:=filtered',
            '-p', 'lidar_self_filter_markers_topic:=filter_markers',
            '-p', 'lidar_self_filter_radius:=0.35',
            '-p', 'lidar_self_filter_min_z:=0.0', '-p', 'lidar_self_filter_max_z:=0.55',
        ]),
        ReadyToTest(),
    ])


class TestLidarObstacles(unittest.TestCase):

    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('test_driver', namespace=TEST_NAMESPACE)
        self.addCleanup(self.node.destroy_node)
        self.lidar = self.node.create_publisher(PointCloud2, 'lidar', qos_profile_sensor_data)
        self.node.create_subscription(
            PointCloud2, 'filtered', self.on_cloud, qos_profile_sensor_data)
        self.cloud = None
        self.params = self.node.create_client(
            SetParametersAtomically, 'nav_controller_node/set_parameters_atomically')

        self.tf = StaticTransformBroadcaster(self.node)
        transform = TransformStamped()
        transform.header.frame_id = 'base_link'
        transform.child_frame_id = 'lidar_link'
        transform.transform.translation.x = 0.25
        transform.transform.translation.z = 0.125
        transform.transform.rotation.w = 1.0
        self.tf.sendTransform(transform)

        self.wait_for(lambda: self.lidar.get_subscription_count()
                      and self.node.count_publishers('filtered'))

    def wait_for(self, ready):
        deadline = time.monotonic() + 5.0
        while not ready():
            self.assertLess(time.monotonic(), deadline, 'Timed out waiting for ROS messages')
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def on_cloud(self, msg):
        self.cloud = msg

    def set_filter(self, *parameters):
        self.assertTrue(self.params.wait_for_service(timeout_sec=5.0))
        request = SetParametersAtomically.Request(
            parameters=[parameter.to_parameter_msg() for parameter in parameters])
        future = self.params.call_async(request)
        self.wait_for(future.done)
        result = future.result().result
        self.assertTrue(result.successful, result.reason)

    def check_cloud(self, seconds, points, expected):
        stamp = Time(sec=seconds, nanosec=123)
        header = Header(stamp=stamp, frame_id='lidar_link')
        cloud = create_cloud_xyz32(header, points)
        deadline = time.monotonic() + 5.0
        while self.cloud is None or self.cloud.header.stamp != stamp:
            self.assertLess(time.monotonic(), deadline, 'Timed out waiting for filtered LiDAR')
            self.lidar.publish(cloud)
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertEqual(self.cloud.header.frame_id, 'base_link')
        self.assertEqual(read_points_list(self.cloud), expected)

    def test_filters_and_publishes_with_only_lidar(self):
        self_point = (-0.125, 0.0, 0.125)
        obstacle = (0.75, 0.5, 0.625)
        obstacle_base = (1.0, 0.5, 0.75)
        self.check_cloud(10, [self_point, obstacle], [obstacle_base])
        self.check_cloud(11, [self_point], [])

        self.addCleanup(self.set_filter, Parameter('lidar_self_filter_radius', value=0.35))
        self.set_filter(Parameter('lidar_self_filter_radius', value=0.0))

        self.check_cloud(12, [self_point, obstacle], [(0.125, 0.0, 0.25), obstacle_base])

    def test_shows_filter_volumes_without_lidar_input(self):
        snapshots = []
        self.node.create_subscription(
            MarkerArray, 'filter_markers', snapshots.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.wait_for(lambda: snapshots and len(snapshots[-1].markers) == 2)
        clear, cylinder = snapshots[-1].markers
        self.assertEqual(clear.action, Marker.DELETEALL)
        self.assertEqual(cylinder.type, Marker.CYLINDER)
        self.assertAlmostEqual(cylinder.scale.x, 0.7)
        self.assertAlmostEqual(cylinder.scale.y, 0.7)
        self.assertAlmostEqual(cylinder.scale.z, 0.55)
        self.assertAlmostEqual(cylinder.pose.position.z, 0.275)

        radius = 'lidar_self_filter_radius'
        prisms = 'lidar_self_filter_prisms'
        boxes = 'lidar_self_filter_boxes'
        empty_prisms = Parameter(prisms, Parameter.Type.DOUBLE_ARRAY, [])
        empty_boxes = Parameter(boxes, Parameter.Type.DOUBLE_ARRAY, [])
        self.addCleanup(self.set_filter, Parameter(radius, value=0.35), empty_prisms, empty_boxes)
        base = [(-0.25, -0.25), (0.5, -0.25), (0.0, 0.0), (-0.25, 0.5)]
        self.set_filter(
            Parameter(radius, value=0.5),
            Parameter(prisms, value=[n for corner in base for n in corner] + [0.75]),
            Parameter(boxes, value=[0.75, 0.5, 1.25, -0.25, -0.5, 0.25]),
        )
        self.wait_for(lambda: len(snapshots[-1].markers) == 4)
        clear, cylinder, prism, box = snapshots[-1].markers
        self.assertEqual(clear.action, Marker.DELETEALL)
        for marker in (cylinder, prism, box):
            self.assertEqual(marker.action, Marker.ADD)
            self.assertEqual(marker.header.frame_id, 'base_link')
            self.assertTrue(marker.frame_locked)
        self.assertAlmostEqual(cylinder.scale.x, 1.0)
        self.assertEqual(prism.type, Marker.LINE_LIST)
        self.assertEqual(len(prism.points), 24)
        self.assertEqual({(p.x, p.y, p.z) for p in prism.points},
                         {(x, y, z) for x, y in base for z in (0.0, 0.75)})
        self.assertEqual(box.type, Marker.CUBE)
        self.assertEqual((box.scale.x, box.scale.y, box.scale.z), (1.0, 1.0, 1.0))
        position = box.pose.position
        self.assertEqual((position.x, position.y, position.z), (0.25, 0.0, 0.75))

        self.set_filter(Parameter(radius, value=0.0), empty_prisms, empty_boxes)
        self.wait_for(lambda: len(snapshots[-1].markers) == 1)
        self.assertEqual(snapshots[-1].markers[0].action, Marker.DELETEALL)

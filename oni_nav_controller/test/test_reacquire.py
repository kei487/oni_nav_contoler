import time
import unittest

from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_testing.actions import ReadyToTest
from oni_msgs.msg import BBox, SystemState
import rclpy
from rclpy.qos import qos_profile_sensor_data


TEST_NAMESPACE = '/reacquire_test'


def generate_test_description():
    return LaunchDescription([
        DeclareLaunchArgument('executable'),
        ExecuteProcess(cmd=[
            LaunchConfiguration('executable'), '--ros-args', '-r', f'__ns:={TEST_NAMESPACE}',
            '-p', 'bbox_topic:=bbox', '-p', 'system_state_topic:=state',
            '-p', 'cmd_vel_topic:=cmd_vel', '-p', 'cmd_vel_raw_topic:=cmd_vel_raw',
            '-p', 'image_width:=1920.0', '-p', 'omega_max:=1.25',
        ]),
        ReadyToTest(),
    ])


class TestReacquire(unittest.TestCase):

    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('test_driver', namespace=TEST_NAMESPACE)
        self.addCleanup(self.node.destroy_node)
        self.bbox_pub = self.node.create_publisher(BBox, 'bbox', qos_profile_sensor_data)
        self.node.create_subscription(SystemState, 'state', self.on_state, 10)
        self.node.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.state = None
        self.cmd = None

    def on_state(self, msg):
        self.state = msg.state

    def on_cmd(self, msg):
        self.cmd = msg

    def publish_until(self, bbox, state, moving=False):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            self.bbox_pub.publish(bbox)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if (self.state == state and self.cmd is not None
                    and (self.cmd.angular.z != 0.0) == moving):
                return self.cmd
        self.fail(f'Timed out waiting for state={state} and moving={moving}')

    def test_uses_the_last_visible_side_of_the_image(self):
        for visible_u, lost_u, expected_omega in [(850.0, 1100.0, 1.25), (1100.0, 850.0, -1.25)]:
            with self.subTest(visible_u=visible_u):
                self.publish_until(BBox(lost=False, u=visible_u, h=100.0), SystemState.CHASE)
                cmd = self.publish_until(
                    BBox(lost=True, u=lost_u, h=100.0), SystemState.LOST, moving=True)
                self.assertAlmostEqual(cmd.angular.z, expected_omega)
                self.assertEqual(cmd.linear.x, 0.0)
                self.assertEqual(cmd.linear.y, 0.0)
                self.publish_until(BBox(lost=True), SystemState.IDLE)

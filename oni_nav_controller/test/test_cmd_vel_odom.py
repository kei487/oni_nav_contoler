import math
import time
import unittest

from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import rclpy
from rosgraph_msgs.msg import Clock


TEST_NAMESPACE = '/cmd_vel_odom_test'


def generate_test_description():
    return LaunchDescription([
        DeclareLaunchArgument('executable'),
        ExecuteProcess(cmd=[
            LaunchConfiguration('executable'), '--ros-args', '-p', 'use_sim_time:=true',
            '-r', f'/clock:={TEST_NAMESPACE}/clock',
            '-r', f'/cmd_vel:={TEST_NAMESPACE}/cmd_vel',
            '-r', f'/odom:={TEST_NAMESPACE}/odom',
        ]),
        ReadyToTest(),
    ])


class TestCommandOdometry(unittest.TestCase):

    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('test_driver', namespace=TEST_NAMESPACE)
        self.addCleanup(self.node.destroy_node)
        self.clock = self.node.create_publisher(Clock, 'clock', 10)
        self.cmd = self.node.create_publisher(Twist, 'cmd_vel', 10)
        self.odom = None
        self.node.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.wait_for(lambda: self.clock.get_subscription_count()
                      and self.cmd.get_subscription_count()
                      and self.node.count_publishers('odom'))

    def wait_for(self, ready):
        deadline = time.monotonic() + 5.0
        while not ready():
            self.assertLess(time.monotonic(), deadline, 'Timed out waiting for ROS messages')
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def on_odom(self, msg):
        self.odom = msg

    def set_clock(self, ms):
        msg = Clock()
        msg.clock.sec, remainder = divmod(ms, 1000)
        msg.clock.nanosec = remainder * 1_000_000
        self.clock.publish(msg)
        return msg.clock

    def check_odom(self, ms, pose, velocity=(0.0, 0.0, 0.0)):
        stamp = self.set_clock(ms)
        self.wait_for(lambda: self.odom is not None and self.odom.header.stamp == stamp)
        self.assertEqual(self.odom.header.frame_id, 'odom')
        self.assertEqual(self.odom.child_frame_id, 'base_link')
        x, y, yaw = pose
        position = self.odom.pose.pose.position
        orientation = self.odom.pose.pose.orientation
        twist = self.odom.twist.twist
        actual = (position.x, position.y, orientation.z, orientation.w,
                  twist.linear.x, twist.linear.y, twist.angular.z)
        expected = (x, y, math.sin(yaw / 2), math.cos(yaw / 2), *velocity)
        for value, target in zip(actual, expected):
            self.assertAlmostEqual(value, target, places=9)

    def send(self, vx=0.0, vy=0.0, omega=0.0):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, omega
        self.cmd.publish(msg)
        # Let the subscriber take the unstamped command before advancing /clock.
        time.sleep(0.1)

    def test_planar_motion_and_timeout(self):
        self.set_clock(1000)
        self.check_odom(1100, (0.0, 0.0, 0.0))

        self.send(vx=1.0)
        self.check_odom(1300, (0.2, 0.0, 0.0), (1.0, 0.0, 0.0))
        self.send(vy=-2.0)
        self.check_odom(1500, (0.2, -0.4, 0.0), (0.0, -2.0, 0.0))

        omega = math.pi
        self.send(omega=omega)
        self.check_odom(1850, (0.2, -0.4, 0.35 * omega), (0.0, 0.0, omega))
        self.check_odom(2000, (0.2, -0.4, math.pi / 2))

        self.send(vx=1.0, vy=1.0, omega=-omega)
        arc_end = (0.2, -0.4 + 2.0 / omega, 0.0)
        # The timer runs late, but displacement stops at the 500 ms deadline.
        self.check_odom(2700, arc_end)
        self.check_odom(2800, arc_end)

        # Switch commands between timer ticks and integrate each over its own interval.
        self.send(vx=-1.0)
        self.set_clock(2820)
        time.sleep(0.1)
        self.send(vy=1.0)
        pose = (arc_end[0] - 0.02, arc_end[1] + 0.03, 0.0)
        self.check_odom(2850, pose, (0.0, 1.0, 0.0))

        self.set_clock(500)
        time.sleep(0.1)
        self.check_odom(600, pose)

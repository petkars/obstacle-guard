"""IT-xx: integration tests on the real obstacle_guard_node process.

No simulator: synthetic PointCloud2 messages are published directly, so this
runs in plain CI. Asserts the node-level safety behaviour (fail-safe default,
obstacle stop, clear-path go, stale-input stop) that unit tests cannot see:
QoS, timers, threading, message conversion.
"""
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String


def ground(step=0.2):
    return [(x * step, y * step - 3.0, -1.0) for x in range(31) for y in range(31)]


def box(x0, y0, size=0.4):
    pts = []
    for i in range(9):
        for k in range(11):
            pts.append((x0, y0 + i * size / 8, -1.0 + k * 0.1))
    return pts


@pytest.mark.launch_test
def generate_test_description():
    guard = launch_ros.actions.Node(
        package='obstacle_guard',
        executable='obstacle_guard_node',
        name='obstacle_guard',
        parameters=[{'watchdog_timeout_ms': 300}],
    )
    return launch.LaunchDescription([guard, launch_testing.actions.ReadyToTest()]), {'guard': guard}


class TestObstacleGuardNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('it_tester')
        self.pub = self.node.create_publisher(PointCloud2, '/lidar/points', qos_profile_sensor_data)
        self.stop, self.state = [], []
        self.node.create_subscription(Bool, '/obstacle_guard/stop', lambda m: self.stop.append(m.data), 10)
        self.node.create_subscription(String, '/obstacle_guard/state', lambda m: self.state.append(m.data), 10)

    def tearDown(self):
        self.node.destroy_node()

    def _spin_publish(self, points, seconds, rate_hz=10.0):
        end = time.monotonic() + seconds
        next_pub = 0.0
        while time.monotonic() < end:
            if points is not None and time.monotonic() >= next_pub:
                hdr = Header(frame_id='lidar_link', stamp=self.node.get_clock().now().to_msg())
                self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, points))
                next_pub = time.monotonic() + 1.0 / rate_hz
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_it01_fail_safe_before_first_cloud(self):
        """IT-01 / REQ-05: no input yet => STOP."""
        # NOTE: relies on running before any cloud is sent in this process.
        # TODO(shubham): make it order-independent (fresh launch per test).
        self._spin_publish(None, 1.0)
        self.assertTrue(self.stop, 'no /stop messages received')
        self.assertTrue(all(self.stop[-5:]))

    def test_it02_stop_for_obstacle_in_field(self):
        """IT-02 / REQ-01: obstacle at 2 m in path => STOP with state OBSTACLE."""
        self._spin_publish(ground() + box(2.0, -0.2), 2.0)
        self.assertTrue(self.stop[-1])
        self.assertEqual(self.state[-1], 'OBSTACLE')

    def test_it03_go_when_clear(self):
        """IT-03 / REQ-06: clear path with fresh input => GO."""
        self._spin_publish(ground(), 2.0)
        self.assertFalse(self.stop[-1])
        self.assertEqual(self.state[-1], 'OK')

    def test_it04_stale_input_stops(self):
        """IT-04 / REQ-05: input stops arriving => STOP within timeout + margin."""
        self._spin_publish(ground(), 1.5)
        self.assertFalse(self.stop[-1])
        self.stop.clear()
        self.state.clear()
        self._spin_publish(None, 0.8)  # 300 ms timeout + 50 ms timer + margin
        self.assertTrue(self.stop[-1])
        self.assertEqual(self.state[-1], 'FAULT_STALE')

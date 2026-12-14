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
from rclpy.duration import Duration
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
        self._wait_for_guard()

    def _wait_for_guard(self, timeout_s=10.0):
        # The guard publishes /stop every 50 ms whatever its input. Wait until
        # this new test node receives it, so discovery time on a slow CI
        # runner is not counted as part of the test, then start clean.
        end = time.monotonic() + timeout_s
        while not self.stop and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(self.stop, 'guard did not publish /stop within 10 s')
        self.stop.clear()
        self.state.clear()

    def tearDown(self):
        self.node.destroy_node()

    def _spin_publish(self, points, seconds, rate_hz=10.0, stamp_age_s=0.0):
        end = time.monotonic() + seconds
        next_pub = 0.0
        while time.monotonic() < end:
            if points is not None and time.monotonic() >= next_pub:
                stamp = self.node.get_clock().now() - Duration(seconds=stamp_age_s)
                hdr = Header(frame_id='lidar_link', stamp=stamp.to_msg())
                self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, points))
                next_pub = time.monotonic() + 1.0 / rate_hz
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def _last(self, msgs, topic):
        self.assertTrue(msgs, f'no {topic} messages received')
        return msgs[-1]

    # IT-01 (fail-safe before the first cloud) lives in test_node_startup.py,
    # because it needs a node that has never received input.

    def test_it02_stop_for_obstacle_in_field(self):
        """IT-02 / REQ-01: obstacle at 2 m in path => STOP with state OBSTACLE."""
        self._spin_publish(ground() + box(2.0, -0.2), 2.0)
        self.assertTrue(self._last(self.stop, '/stop'))
        self.assertEqual(self._last(self.state, '/state'), 'OBSTACLE')

    def test_it03_go_when_clear(self):
        """IT-03 / REQ-06: clear path with fresh input => GO."""
        self._spin_publish(ground(), 2.0)
        self.assertFalse(self._last(self.stop, '/stop'))
        self.assertEqual(self._last(self.state, '/state'), 'OK')

    def test_it04_stale_input_stops(self):
        """IT-04 / REQ-05: input stops arriving => STOP within timeout + margin."""
        self._spin_publish(ground(), 1.5)
        self.assertFalse(self._last(self.stop, '/stop'))
        self.stop.clear()
        self.state.clear()
        self._spin_publish(None, 0.8)  # 300 ms timeout + 50 ms timer + margin
        self.assertTrue(self._last(self.stop, '/stop'))
        self.assertEqual(self._last(self.state, '/state'), 'FAULT_STALE')

    def test_it05_old_data_stops(self):
        """IT-05 / REQ-04 (ISSUE-6): frames arrive on time but each is 400 ms old => STOP."""
        self._spin_publish(ground(), 1.5)
        self.assertFalse(self._last(self.stop, '/stop'))
        self.stop.clear()
        self.state.clear()
        self._spin_publish(ground(), 1.5, stamp_age_s=0.4)
        self.assertTrue(self._last(self.stop, '/stop'))
        self.assertEqual(self._last(self.state, '/state'), 'FAULT_STALE')

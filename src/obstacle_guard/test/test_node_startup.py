"""IT-01: fail-safe default of a freshly started obstacle_guard_node.

Kept in its own launch test so the node under test has never seen a cloud.
launch_testing starts one process per file, so this result does not depend on
which other IT tests ran first.
"""
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Bool, String


@pytest.mark.launch_test
def generate_test_description():
    guard = launch_ros.actions.Node(
        package='obstacle_guard',
        executable='obstacle_guard_node',
        name='obstacle_guard',
        parameters=[{'watchdog_timeout_ms': 300}],
    )
    return launch.LaunchDescription([guard, launch_testing.actions.ReadyToTest()]), {'guard': guard}


class TestStartup(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_it01_fail_safe_before_first_cloud(self):
        """IT-01 / REQ-05: no input yet => STOP with state FAULT_NO_INPUT."""
        node = rclpy.create_node('it01_tester')
        stop, state = [], []
        node.create_subscription(Bool, '/obstacle_guard/stop', lambda m: stop.append(m.data), 10)
        node.create_subscription(String, '/obstacle_guard/state', lambda m: state.append(m.data), 10)
        try:
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            node.destroy_node()
        self.assertGreaterEqual(len(stop), 5, 'too few /stop messages received')
        self.assertTrue(all(stop), f'GO seen before any input: {stop}')
        self.assertTrue(state, 'no /state messages received')
        self.assertEqual(set(state), {'FAULT_NO_INPUT'})

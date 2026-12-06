"""launch_testing: start the C++ zone_lock_server and check its rules through
the Python client the workcell uses (RosZoneLock)."""

import time
import unittest

import pytest

pytest.importorskip("rclpy", reason="ROS 2 is not installed or not sourced")
pytest.importorskip("launch_testing", reason="launch_testing is not installed")

import launch  # noqa: E402
import launch_ros.actions  # noqa: E402
import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import launch_testing.asserts  # noqa: E402
import rclpy  # noqa: E402

from benchpilot_ros._spin import Spinner  # noqa: E402
from benchpilot_ros.ros_zone import RosZoneLock  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    server = launch_ros.actions.Node(package="benchpilot_zone_lock", executable="zone_lock_server",
                                     name="zone_lock_server", output="screen")
    return launch.LaunchDescription([server, launch_testing.actions.ReadyToTest()]), {"server": server}


class TestZoneLockServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("zone_lock_test")
        cls.spinner = Spinner(cls.node)
        cls.zone = RosZoneLock(cls.node, timeout_s=10.0)

    @classmethod
    def tearDownClass(cls):
        cls.spinner.shutdown()
        cls.node.destroy_node()
        rclpy.try_shutdown()

    def test_one_holder_at_a_time_and_second_is_refused(self):
        z = self.zone
        self.assertIsNone(z.query())
        self.assertTrue(z.acquire("arm"))
        self.assertEqual(z.holder, "arm")
        self.assertTrue(z.acquire("arm"), "taking it again while holding it is fine")
        self.assertFalse(z.acquire("ot2"), "the OT-2 must be refused while the arm holds the zone")
        self.assertEqual(z.holder, "arm")
        z.release("ot2")  # not the holder: changes nothing
        self.assertEqual(z.query(), "arm")
        z.release("arm")
        self.assertIsNone(z.holder)
        self.assertTrue(z.acquire("ot2"))
        self.assertFalse(z.acquire("arm"))
        z.release("ot2")
        self.assertIsNone(z.query())

    def test_late_subscriber_gets_current_holder_from_latched_topic(self):
        self.assertTrue(self.zone.acquire("arm"))
        other = RosZoneLock(self.node)  # subscribes now, after the change
        deadline = time.monotonic() + 10
        while other.holder != "arm" and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertEqual(other.holder, "arm")
        self.assertEqual(other.calls, 0, "it learned the holder from the topic, not from a service call")
        self.zone.release("arm")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_server_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

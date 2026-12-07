"""No-flight tests for the dedicated fixed-wing SITL start latch."""

import os
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import rclpy
from std_msgs.msg import Bool
from px4_msgs.msg import VehicleStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from interceptor_control.intercept import FlightState, InterceptNode


class TestSitlTopicStart(unittest.TestCase):
    def make_node(self, extra=()):
        args = ['--ros-args', '-p', 'mission_start_source:=sitl_topic',
                '-p', 'target_mode:=fixed_wing', '-p', 'use_sim_time:=true',
                '-p', 'sitl_yaw_test:=true', '-p', 'enable_flight:=true', *extra]
        rclpy.init(args=args)
        self.addCleanup(rclpy.shutdown)
        with patch.dict(os.environ, {'ROS_DOMAIN_ID': '81', 'ROS_LOCALHOST_ONLY': '1'}):
            node = InterceptNode()
        self.addCleanup(node.destroy_node)
        return node

    @staticmethod
    def ready(node):
        now = time.monotonic()
        node._status_rx_wall = now
        node._position_rx_wall = now
        node._odometry_rx_wall = now
        node.vehicle_status.pre_flight_checks_pass = True
        node.vehicle_status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        node.vehicle_status.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL
        node.vehicle_status.failsafe = False
        node.local_pos.xy_valid = True
        node.local_pos.z_valid = True
        node.local_pos.x = node.local_pos.y = node.local_pos.z = 0.0
        node.local_pos.heading = 0.0

    def test_no_arm_before_false_to_true_edge(self):
        n = self.make_node()
        self.ready(n)
        with patch.object(n, 'arm') as arm, patch.object(n, '_publish_position_sp') as position:
            n._control_loop()
            n._cb_mission_start(Bool(data=True))  # legacy topic cannot start SITL topic mode
            n._cb_sitl_topic_enable(Bool(data=True))  # no preceding false
            n._control_loop()
            arm.assert_not_called()
            position.assert_not_called()
        self.assertFalse(n._mission_active)

    def test_enable_flight_false_stays_disarmed(self):
        n = self.make_node(('-p', 'enable_flight:=false'))
        self.ready(n)
        n._cb_sitl_topic_enable(Bool(data=False))
        n._cb_sitl_topic_enable(Bool(data=True))
        with patch.object(n, 'arm') as arm:
            n._control_loop()
            arm.assert_not_called()
        self.assertFalse(n._mission_active)

    def test_valid_edge_only_and_false_latches_stop(self):
        n = self.make_node()
        self.ready(n)
        n._cb_sitl_topic_enable(Bool(data=False))
        n._cb_sitl_topic_enable(Bool(data=True))
        self.assertTrue(n._mission_active)
        n.state = FlightState.TRACK
        with patch.object(n, '_publish_velocity_sp') as zero:
            n._cb_sitl_topic_enable(Bool(data=False))
            zero.assert_called_once_with()
        self.assertFalse(n._mission_active)
        self.assertTrue(n._mission_stopped)
        n._cb_sitl_topic_enable(Bool(data=True))
        self.assertFalse(n._mission_active)

    def test_heartbeat_timeout_stops(self):
        n = self.make_node()
        self.ready(n)
        n._cb_sitl_topic_enable(Bool(data=False))
        n._cb_sitl_topic_enable(Bool(data=True))
        n._sitl_topic_last_rx -= 1.0
        logger = Mock()
        with patch.object(n, 'get_logger', return_value=logger):
            self.assertFalse(n._mission_guard())
        self.assertIn('cause=HEARTBEAT_TIMEOUT', logger.warning.call_args.args[0])
        self.assertIn('raw_data=True', logger.warning.call_args.args[0])
        self.assertTrue(n._mission_stopped)

    def test_false_message_is_the_only_disabled_reason(self):
        n = self.make_node()
        self.ready(n)
        n._cb_sitl_topic_enable(Bool(data=False))
        n._cb_sitl_topic_enable(Bool(data=True))
        logger = Mock()
        with patch.object(n, 'get_logger', return_value=logger):
            n._cb_sitl_topic_enable(Bool(data=False))
        self.assertIn('cause=FALSE_MESSAGE', logger.warning.call_args.args[0])
        self.assertIn('raw_data=False', logger.warning.call_args.args[0])
        self.assertIn('state=PREFLIGHT', logger.warning.call_args.args[0])

    def test_continuous_true_through_preflight_arm_and_takeoff(self):
        n = self.make_node()
        self.ready(n)
        n._cb_sitl_topic_enable(Bool(data=False))
        n._cb_sitl_topic_enable(Bool(data=True))
        base = time.monotonic()
        with patch.object(n, '_mission_input_error', return_value=None), \
             patch.object(n, '_is_vehicle_status_fresh', return_value=True), \
             patch.object(n, '_is_local_position_ready', return_value=True), \
             patch.object(n, '_is_odometry_fresh', return_value=True), \
             patch.object(n, '_publish_offboard_mode'), \
             patch.object(n, '_publish_position_sp'), \
             patch.object(n, 'engage_offboard'), \
             patch.object(n, 'arm') as arm:
            for i in range(80):  # 8 seconds at 10 Hz: longer than 5-second ARM prestream
                with patch('interceptor_control.intercept.time.monotonic', return_value=base + i * .1):
                    n._cb_sitl_topic_enable(Bool(data=True))
                    n._control_loop()
                if n.state == FlightState.TAKEOFF:
                    n.vehicle_status.arming_state = VehicleStatus.ARMING_STATE_ARMED
                    n.vehicle_status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
                self.assertTrue(n._mission_active)
                self.assertTrue(n._sitl_topic_level)
                self.assertFalse(n._mission_stopped)
            arm.assert_called_once()
        self.assertEqual(n.state, FlightState.TAKEOFF)

    def test_invalid_modes_rejected_and_rc_default_preserved(self):
        for extra in (('-p', 'target_mode:=balloon'),
                      ('-p', 'use_sim_time:=false'),
                      ('-p', 'sitl_yaw_test:=false')):
            with self.subTest(extra=extra):
                rclpy.init(args=['--ros-args', '-p', 'mission_start_source:=sitl_topic',
                                 '-p', 'target_mode:=fixed_wing', '-p', 'use_sim_time:=true',
                                 '-p', 'sitl_yaw_test:=true', *extra])
                try:
                    with patch.dict(os.environ, {'ROS_DOMAIN_ID': '81', 'ROS_LOCALHOST_ONLY': '1'}):
                        with self.assertRaises(ValueError):
                            InterceptNode()
                finally:
                    rclpy.shutdown()
        rclpy.init()
        try:
            node = InterceptNode()
            self.assertEqual(node.mission_start_source, 'rc')
            self.assertEqual(node.target_mode, 'balloon')
            node.destroy_node()
        finally:
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()

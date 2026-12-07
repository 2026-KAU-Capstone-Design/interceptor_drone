"""Real InterceptNode callbacks, without spinning ROS or issuing flight commands."""

import sys
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import rclpy
from std_msgs.msg import Header
from interceptor_interfaces.msg import TargetDetection, TargetDistance

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from interceptor_control.intercept import FlightState, InterceptNode


class TestFixedWingNodeLock(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=['--ros-args', '-p', 'target_mode:=fixed_wing',
                         '-p', 'fixed_image_width:=1920',
                         '-p', 'fixed_image_height:=1080',
                         '-p', 'enable_flight:=false'])
        self.node = InterceptNode()

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def pair(self, stamp_ns):
        header = Header()
        header.frame_id = 'camera'
        header.stamp.sec, header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        detection = TargetDetection()
        detection.header = header
        detection.detected = True
        detection.class_id = 1
        detection.x1, detection.x2 = 917.0, 1017.0  # dx=7
        detection.y1, detection.y2 = 522.0, 622.0   # dy=32
        distance = TargetDistance()
        distance.header = header
        distance.valid = True
        distance.distance_m = 7.0
        distance.sync_diff_ms = 0.0
        return detection, distance

    def test_five_interleaved_real_pairs_acquire(self):
        n = self.node
        self.assertFalse(any(s.topic_name == '/target/balloon_bbox'
                             for s in n.subscriptions))
        base = n.get_clock().now().nanoseconds - 50_000_000
        pairs = [self.pair(base + i * 5_000_000) for i in range(5)]
        logger = Mock()
        with patch.object(n, 'get_logger', return_value=logger):
            for i, (detection, distance) in enumerate(pairs):
                n._cb_target_detection(detection)
                if i + 1 < len(pairs):
                    n._cb_target_detection(pairs[i + 1][0])
                n._cb_target_distance(distance)
                self.assertTrue(n.target_pair_valid)
                self.assertEqual(n.fixed_wing_lock.count, i + 1)
                self.assertEqual(n.lock_on, i == 4)
        messages = [call.args[0] for call in logger.info.call_args_list]
        self.assertEqual(sum('LOCK_ACQUIRED' in m for m in messages), 1)
        self.assertAlmostEqual(n.distance_m, 7.0)
        self.assertAlmostEqual(n.bbox_dx, 7.0)
        self.assertAlmostEqual(n.bbox_dy, 32.0)

    def test_wait_timeout_and_approach_clock_are_separate(self):
        n = self.node
        n.sitl_approach_test = True
        n.sitl_lock_wait_sec = 15.0
        n.sitl_approach_sec = 15.0
        n.state = FlightState.TRACK
        n.sitl_approach_started = False
        n.sitl_lock_wait_t0 = time.monotonic() - 16.0
        n.sitl_approach_t0 = None
        with patch.object(n, '_publish_velocity_sp') as zero:
            self.assertTrue(n._fixed_wing_lock_wait_expired())
            zero.assert_called_once_with()
        self.assertEqual(n.state, FlightState.RTL)
        self.assertEqual(n._ibvs_approach_end_reason, 'LOCK_WAIT_TIMEOUT')

        n.state = FlightState.TRACK
        n.sitl_approach_started = True
        n.sitl_approach_t0 = time.monotonic()
        self.assertFalse(n._fixed_wing_lock_wait_expired())

    def test_first_forward_cycle_starts_approach_clock(self):
        n = self.node
        n.enable_flight = True
        n.control_mode = 'full_mission'
        n.state = FlightState.TRACK
        n.sitl_approach_test = True
        n.sitl_approach_started = False
        n.sitl_approach_t0 = None
        n.sitl_lock_wait_t0 = time.monotonic() - 2.0
        n.sitl_approach_speed = .3
        n.sitl_approach_stop_dist = 3.0
        n.distance_m = 7.0
        n.lock_on = True
        n.near_2m = False
        n.miss_count = 0
        started = time.monotonic()
        with patch.object(n, '_mission_guard', return_value=True), \
             patch.object(n, '_monitor_vehicle_status'), \
             patch.object(n, '_check_wind_safety', return_value=True), \
             patch.object(n, '_is_vehicle_status_fresh', return_value=True), \
             patch.object(n, '_is_odometry_fresh', return_value=True), \
             patch.object(n, '_has_valid_detection', return_value=True), \
             patch.object(n, '_publish_offboard_mode'), \
             patch.object(n, '_publish_velocity_sp') as publish, \
             patch.object(n, '_compute_velocity_cmd', return_value=(.3, 0.0, 0.0, 0.0)):
            n._control_loop()
        self.assertTrue(n.sitl_approach_started)
        self.assertGreaterEqual(n.sitl_approach_t0, started)
        self.assertEqual(publish.call_args.args[0], .3)


if __name__ == '__main__':
    unittest.main()

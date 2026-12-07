import sys
import unittest
from collections import OrderedDict
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from interceptor_control.fixed_wing_lock import FixedWingLock
from interceptor_control.intercept import InterceptNode, FlightState


class Clock:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, other):
        return Clock(self.nanoseconds - other.nanoseconds)


class TestFixedWingPair(unittest.TestCase):
    def setUp(self):
        self.node = object.__new__(InterceptNode)
        n = self.node
        n.target_mode = 'fixed_wing'
        n.expected_target_class = 1
        n.fixed_image_width = 1000
        n.fixed_image_height = 800
        n.fixed_wing_lock = FixedWingLock()
        n.target_pairs = OrderedDict()
        n.target_pair_valid = False
        n.detected = False
        n.lock_on = False
        n.distance_m = -1.0
        n.bbox_dx = n.bbox_dy = 0.0
        n.last_bbox_time = None
        n.last_target_pair_time = None
        n.last_accepted_target_stamp_ns = None
        n.target_data_age_limit_ns = 150_000_000
        n.target_pair_timeout_sec = .30
        n.detection_timeout_sec = .5
        self.now = 2_000_000_000
        n.get_clock = lambda: NS(now=lambda: Clock(self.now))
        n.get_logger = lambda: NS(info=lambda *args, **kwargs: None)

    def pair(self, index, detected=True, depth_valid=True, class_id=1, distance=8.0,
             dx=0.0, dy=0.0):
        stamp = NS(sec=2, nanosec=index * 10_000_000)
        header = NS(stamp=stamp, frame_id='camera')
        detection = NS(header=header, detected=detected, class_id=class_id,
                       x1=450.0 + dx, x2=550.0 + dx,
                       y1=350.0 + dy, y2=450.0 + dy)
        depth = NS(header=header, valid=depth_valid, distance_m=distance, sync_diff_ms=0.0)
        self.now = 2_000_000_000 + index * 10_000_000
        self.node._store_target_pair('detection', detection)
        self.node._store_target_pair('distance', depth)
        return detection, depth

    def acquire(self):
        for i in range(1, 6):
            self.pair(i)
        self.assertTrue(self.node.lock_on)

    def test_invalid_yolo_and_depth_pairs_release(self):
        for kwargs in ({'detected': False}, {'class_id': 0}, {'depth_valid': False},
                       {'distance': float('nan')}):
            with self.subTest(kwargs=kwargs):
                self.setUp()
                self.acquire()
                self.pair(6, **kwargs)
                self.assertFalse(self.node.lock_on)
                self.assertFalse(self.node.target_pair_valid)
                self.assertEqual(self.node.fixed_wing_lock.count, 0)

    def test_timeout_and_duplicate_frame(self):
        self.acquire()
        self.now += 400_000_000
        self.assertFalse(self.node._has_valid_detection())
        self.assertFalse(self.node.lock_on)
        self.assertEqual(self.node.fixed_wing_lock.count, 0)

        self.setUp()
        self.pair(1)
        self.pair(1)  # 재전송은 새로운 성공으로 인정하지 않음
        self.assertFalse(self.node.target_pair_valid)
        self.assertEqual(self.node.fixed_wing_lock.count, 0)

    def test_incomplete_interleaved_stamps_do_not_reset_lock(self):
        self.acquire()
        detection, _ = self.pair(6)
        self.node._store_target_pair('detection', NS(**{**vars(detection), 'header': NS(stamp=NS(sec=2, nanosec=70_000_000), frame_id='camera')}))
        self.node._store_target_pair('distance', NS(header=NS(stamp=NS(sec=2, nanosec=80_000_000), frame_id='camera'), valid=True, distance_m=8.0, sync_diff_ms=0.0))
        self.assertTrue(self.node.lock_on)
        self.assertTrue(self.node.target_pair_valid)
        self.assertEqual(self.node.fixed_wing_lock.count, 5)

    def test_moving_target_reacquisition(self):
        self.node.fixed_image_width = 1280
        self.node.fixed_image_height = 960
        frames = [(100, 40), (80, 30), (110, 20), (70, -20), (90, -30)]
        # pair()의 bbox 중심은 500,400이므로 1280x960 중심에 맞춰 이동시킨다.
        for i, (dx, dy) in enumerate(frames, 1):
            self.pair(i, distance=6.0, dx=dx + 140, dy=dy + 80)
            self.assertEqual(self.node.lock_on, i == 5)
            self.assertTrue(self.node.target_pair_valid)
        self.pair(6, distance=6.0, dx=180 + 140, dy=100 + 80)
        self.assertTrue(self.node.lock_on)  # ±10% 밖, ±15% 안
        self.pair(7, distance=6.0, dx=193 + 140, dy=80)
        self.assertFalse(self.node.lock_on)
        self.assertEqual(self.node.fixed_wing_lock.count, 0)
        for i in range(8, 13):
            self.pair(i, distance=6.0, dx=140, dy=80)
            self.assertEqual(self.node.lock_on, i == 12)

    def test_distance_transition(self):
        for i in range(1, 6):
            self.pair(i, distance=15.1)
            self.assertTrue(self.node.target_pair_valid)
            self.assertFalse(self.node.lock_on)
        for i in range(6, 11):
            self.pair(i, distance=15.0)
            self.assertEqual(self.node.lock_on, i == 10)
        self.pair(11, distance=3.0)
        self.assertFalse(self.node.lock_on)
        self.assertEqual(self.node.fixed_wing_lock.count, 0)

    def test_partial_streak_reset_logged_once(self):
        logger = Mock()
        self.node.get_logger = lambda: logger
        self.pair(1)
        self.assertEqual(self.node.fixed_wing_lock.count, 1)
        self.pair(2, distance=16.0)
        self.pair(3, distance=16.0)
        resets = [call.args[0] for call in logger.info.call_args_list
                  if 'LOCK_STREAK_RESET' in call.args[0]]
        self.assertEqual(len(resets), 1)
        self.assertIn('reason=DISTANCE_UNSAFE', resets[0])
        self.assertIn('previous_count=1', resets[0])

    def test_track_cycle_clears_previous_forward_setpoint(self):
        n = self.node
        n.enable_flight = True
        n.control_mode = 'full_mission'
        n.state = FlightState.TRACK
        n.sitl_approach_test = False
        n.sitl_yaw_test = False
        n.sitl_approach_t0 = None
        n.sitl_yaw_t0 = None
        n.near_2m = False
        n.miss_count = 0
        n.lock_miss_limit = 15
        n.v_approach = .3
        n.intercept_dry_run = True
        n._mission_guard = lambda: True
        n._monitor_vehicle_status = lambda: None
        n._check_wind_safety = lambda: True
        n._is_vehicle_status_fresh = lambda: True
        n._is_odometry_fresh = lambda: True
        n._publish_offboard_mode = lambda **kwargs: None
        n._compute_velocity_cmd = lambda forward: (forward, 0.0, 0.0, 0.0)
        commands = []
        n._publish_velocity_sp = lambda *args, **kwargs: commands.append(args)
        self.acquire()
        n._control_loop()
        self.assertEqual(commands[-1][0], .3)
        self.pair(6, dx=151)  # 기존 1000px 화면의 ±15% 밖
        n._control_loop()
        self.assertEqual(commands[-1][0], 0.0)
        self.pair(7, detected=False)
        n._control_loop()
        self.assertEqual(commands[-1], ())  # 기본 인자: vx=vy=vz=yawspeed=0

    def test_balloon_uses_existing_d16_lock(self):
        self.node.target_mode = 'balloon'
        data = [0.0] * 17
        data[0], data[10], data[11], data[13], data[15], data[16] = 1.0, 1000.0, 800.0, 5.0, 0.0, 1.0
        self.node._cb_bbox(NS(data=data))
        self.assertTrue(self.node.lock_on)
        self.assertEqual(self.node.fixed_wing_lock.count, 0)
        data[16] = 0.0
        self.node._cb_bbox(NS(data=data))
        self.assertFalse(self.node.lock_on)



if __name__ == '__main__':
    unittest.main()

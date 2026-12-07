import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from interceptor_control.fixed_wing_lock import FixedWingLock


class TestFixedWingLock(unittest.TestCase):
    def setUp(self):
        self.lock = FixedWingLock()

    def sample(self, valid=True, distance=8.0, dx=0.0, dy=0.0, reason='INVALID_DATA'):
        return self.lock.update(valid, distance, dx, dy, 1000, 800, reason)

    def acquire(self):
        for _ in range(5):
            self.sample()
        self.assertTrue(self.lock.locked)

    def test_five_consecutive_samples(self):
        for n in range(1, 5):
            self.assertEqual(self.sample(), (False, None))
            self.assertFalse(self.lock.locked)
            self.assertEqual(self.lock.count, n)
        self.assertEqual(self.sample(), (True, None))

    def test_center_threshold_and_hysteresis(self):
        for _ in range(6):
            self.sample(dx=101)
        self.assertFalse(self.lock.locked)
        self.assertEqual(self.lock.count, 0)
        self.acquire()
        self.sample(dx=149, dy=119)
        self.assertTrue(self.lock.locked)
        self.assertEqual(self.sample(dx=151), (True, 'CENTER_LOST'))
        self.assertEqual(self.lock.count, 0)

    def test_distance_limits(self):
        for distance in (3.0, 15.01):
            self.acquire()
            self.assertEqual(self.sample(distance=distance), (True, 'DISTANCE_UNSAFE'))
            self.assertEqual(self.lock.count, 0)
        for _ in range(5):
            self.sample(distance=15.0)
        self.assertTrue(self.lock.locked)

    def test_invalid_and_timeout_reset(self):
        for reason in ('INVALID_DATA', 'DATA_TIMEOUT'):
            self.acquire()
            self.assertEqual(self.sample(valid=False, reason=reason), (True, reason))
            self.assertEqual(self.lock.count, 0)
            self.sample()
            self.assertFalse(self.lock.locked)
            self.assertEqual(self.lock.count, 1)
            self.sample(valid=False, reason=reason)
            self.assertEqual(self.lock.count, 0)

    def test_invalid_configuration(self):
        for kwargs in ({'required': 0}, {'required': 1.5}, {'center_on': 0},
                       {'center_off': .05}, {'min_distance': 0},
                       {'max_distance': 3}, {'max_distance': float('nan')}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                FixedWingLock(**kwargs)


if __name__ == '__main__':
    unittest.main()

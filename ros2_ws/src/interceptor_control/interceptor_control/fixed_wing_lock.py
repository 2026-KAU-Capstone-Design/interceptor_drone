"""ROS-independent fixed-wing lock decision."""

import math


class FixedWingLock:
    def __init__(self, required=5, center_on=0.10, center_off=0.15,
                 min_distance=3.0, max_distance=15.0):
        if type(required) is not int or required < 1:
            raise ValueError('fixed_wing_lock_required must be an integer >= 1')
        if not math.isfinite(center_on) or center_on <= 0:
            raise ValueError('fixed_wing_center_on_ratio must be finite and > 0')
        if not math.isfinite(center_off) or center_off < center_on:
            raise ValueError('fixed_wing_center_off_ratio must be finite and >= center_on_ratio')
        if not math.isfinite(min_distance) or min_distance <= 0:
            raise ValueError('fixed_wing_lock_min_distance must be finite and > 0')
        if not math.isfinite(max_distance) or max_distance <= min_distance:
            raise ValueError('fixed_wing_lock_max_distance must be finite and > min_distance')
        self.required = required
        self.center_on = center_on
        self.center_off = center_off
        self.min_distance = min_distance
        self.max_distance = max_distance
        self.count = 0
        self.locked = False

    def update(self, valid, distance, dx, dy, width, height, invalid_reason='INVALID_DATA'):
        """Return (changed, reason); an invalid sample always resets the streak."""
        before = self.locked
        reason = None
        if not valid or not all(math.isfinite(v) for v in (distance, dx, dy, width, height)) or width <= 0 or height <= 0:
            reason = invalid_reason
        elif not self.min_distance < distance <= self.max_distance:
            reason = 'DISTANCE_UNSAFE'
        else:
            ratio = self.center_off if self.locked else self.center_on
            if abs(dx) > width * ratio or abs(dy) > height * ratio:
                reason = 'CENTER_LOST'

        if reason:
            self.locked = False
            self.count = 0
        elif not self.locked:
            self.count += 1
            self.locked = self.count >= self.required
        return self.locked != before, reason

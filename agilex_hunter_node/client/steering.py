"""Hunter SE steering geometry: the base takes the INNER front wheel angle (measured 2026-11-28: R 2.17 m at an
inner 0.282 rad = L / tan(0.282) + T/2), the planner means the centre (bicycle) angle."""
import math


def center_to_inner(c, L, T):
    """Centre (bicycle) steering angle -> inner front wheel angle, same sign."""
    t = math.tan(abs(c))
    return math.copysign(math.atan(t / (1.0 - T * t / (2.0 * L))), c) if t > 0 else 0.0


def inner_to_center(i, L, T):
    t = math.tan(abs(i))
    return math.copysign(math.atan(t / (1.0 + T * t / (2.0 * L))), i) if t > 0 else 0.0

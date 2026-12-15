"""Near-upright PD shaping for the optional stand profile."""
import math


def rate_gain(error, rate):
    """Soft knee on large derivative commands only, no extra filter delay."""
    near = max(0., min(1., (4. - abs(error)) / 2.))
    speed = abs(rate)
    if speed <= 10.:
        return 1.
    # Retain initial angular-rate response and reduce high-rate slope by 35%.
    return 1. - .35 * near * (speed - 10.) / speed


def stand_duty(cmd, applied, limit):
    """Hysteresis. A direction change always requires the higher threshold."""
    if not math.isfinite(cmd):
        raise ValueError('Invalid motor command')
    threshold = 4.0 if cmd * applied > 0 else 6.0
    return 0. if abs(cmd) < threshold else max(-limit, min(limit, cmd))

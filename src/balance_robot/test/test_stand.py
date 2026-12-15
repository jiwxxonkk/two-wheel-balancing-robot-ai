import pytest

from balance_robot.stand import rate_gain, stand_duty
from balance_robot.motor_node import DirectionPolicy


def test_soft_d():
    for direction in (1, -1):
        assert rate_gain(0, direction * 10) == 1.
        assert rate_gain(4, direction * 60) == 1.
        assert rate_gain(1, direction * 30) == pytest.approx(23 / 30)
        assert rate_gain(3, direction * 30) == pytest.approx(26.5 / 30)


def test_hysteresis_and_reversal():
    policy = DirectionPolicy(0.)
    def send(cmd, now):
        return policy.update(stand_duty(cmd, policy.applied, 70.), now)[2]
    assert send(5, 1.) == 0
    assert send(6, 1.01) == 6
    assert send(4, 1.02) == 4
    assert send(-5, 1.03) == 0
    assert send(-8, 1.04) == 0
    assert send(-8, 1.06) == -8
    assert send(-3.9, 1.07) == 0
    assert send(-99, 1.08) == -70
    with pytest.raises(ValueError):
        send(float('nan'), 1.09)

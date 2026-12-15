import pytest
from balance_robot.pid_node import UprightDamping


def test_noise_and_one_way_motion():
    d = UprightDamping()
    for i, v in enumerate([1, -1, 3, -3, 20, 40, 80, 100]):
        assert d.scale(i * 10000000, 1, v) == 1


def test_only_repeated_reversals_and_fade():
    d = UprightDamping()
    assert d.scale(0, 1, 30) == 1
    assert d.scale(60000000, 1, -30) == 1
    assert d.scale(120000000, 1, 30) == .75
    assert d.scale(130000000, 3.5, 30) == pytest.approx(.875)
    assert d.scale(215000000, 1, 30) == pytest.approx(.875)
    assert d.scale(250000000, 1, 30) == 1


def test_exit_and_reset():
    d = UprightDamping()
    for i in range(3):
        d.scale(i * 60000000, 1, 30 * (-1)**i)
    assert d.scale(130000000, -5, -60) == 1
    assert d.scale(140000000, 1, 60) == 1

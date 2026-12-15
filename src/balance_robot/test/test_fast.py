from contextlib import ExitStack
import math
import struct
from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time

from balance_robot import balance_fast_node as fast

CAL = {'gyro_bias_y': 0., 'angle_offset_deg': 0.}


def test_burst():
    bus = Mock()
    bus.read_i2c_block_data.return_value = list(struct.pack('>7h', -16384, 0, 16384, 11, 131, -262, 0))
    a, g = fast.read_frame(bus)
    bus.read_i2c_block_data.assert_called_once_with(0x68, 0x3b, 14)
    assert a == pytest.approx((-9.80665, 0, 9.80665))
    assert g == pytest.approx((math.radians(1), math.radians(-2), 0))
    bus.read_i2c_block_data.return_value = [0]*14
    with pytest.raises(ValueError):
        fast.read_frame(bus)


def test_pd_bias_angle_and_timeouts():
    pd = fast.FastPD(dict(gyro_bias_y=.02, angle_offset_deg=1.))
    a = (-math.sin(math.radians(3)), 0, math.cos(math.radians(3)))
    g = (0, .02, 0)
    assert pd.step(0, a, g) == pd.step(5000000, a, g) == 0
    assert pd.step(10000000, a, g) == pytest.approx(-2 * fast.KP)
    assert pd.step(15000000, a, (0, .02+math.radians(3), 0)) < -2*fast.KP
    assert pd.step(70000000, a, g) == 0
    pd.pitch = -45
    assert pd.step(75000000, a, g) == 0
    assert pd.step(80000000, a, g) == 0


def test_direction_and_watchdog(monkeypatch):
    now = [1000000000]
    monkeypatch.setattr(fast.time, 'monotonic_ns', lambda: now[0])
    monkeypatch.setattr(fast.time, 'monotonic', lambda: now[0]/1e9)
    first, second = Mock(), Mock()
    drive = fast.Drive([first, second])
    def apply(cmd):
        return drive.apply(now[0], cmd)[1][2]
    assert apply(-100) == fast.OUTPUT_LIMIT
    assert apply(50) == 0
    now[0] += 19000000
    assert apply(50) == 0
    now[0] += 2000000
    assert apply(50) == -50
    assert drive.check_timeout(now[0]+fast.COMMAND_TIMEOUT_NS)
    first.set_duty.assert_called_with(0.)
    second.set_duty.assert_called_with(0.)
    with pytest.raises(TimeoutError):
        drive.apply(now[0]-fast.COMMAND_TIMEOUT_NS, 10)


def test_tick_with_passive_topics(monkeypatch):
    node = object.__new__(fast.BalanceFastNode)
    node.get_clock = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=3)
    node.bus = Mock()
    node.bus.read_i2c_block_data.return_value = list(struct.pack('>7h', -1200, 0, 16384, 0, 0, 0, 0))
    for key in ('state','raw','pid','motor','time','cmd','angle','rate'):
        setattr(node, key + '_pub', Mock())
    node.drive = fast.Drive([])
    node.pd = fast.FastPD(CAL)
    node.enable_at = 15000000
    for t in range(0, 20000000, 5000000):
        monkeypatch.setattr(fast.time, 'monotonic_ns', lambda: t)
        node.tick()
        if t < node.enable_at:
            assert node.drive.policy.applied == 0
    assert node.drive.policy.applied > 0
    assert len(node.pid_pub.publish.call_args.args[0].data) == 18
    assert len(node.time_pub.publish.call_args.args[0].data) == 5
    assert node.cmd_pub.publish.call_args.args[0].data < 0


def test_cleanup_on_partial_initialization(monkeypatch):
    node = object.__new__(fast.BalanceFastNode)
    node.dry = False
    bus, channel = Mock(), Mock()
    monkeypatch.setattr(fast.smbus, 'SMBus', Mock(return_value=bus))
    monkeypatch.setattr(fast, 'SysfsPWM', Mock(side_effect=[channel, OSError('busy')]))
    with pytest.raises(OSError), ExitStack() as stack:
        node.start(stack)
    channel.close.assert_called_once()
    bus.close.assert_called_once()

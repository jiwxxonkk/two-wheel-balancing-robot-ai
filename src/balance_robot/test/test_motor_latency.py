import time
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import Vector3Stamped

from balance_robot.motor_node import DirectionPolicy, MotorNode, SysfsPWM


def make_motor():
    node = object.__new__(MotorNode)
    node.fault = False
    node.policy = DirectionPolicy(time.monotonic())
    node.dry_run = True
    node.last_seen_ns = node.rejected = 0
    node.timing_publisher = Mock()
    node.publish_debug = Mock()
    node.get_logger = Mock()
    return node


def message(sent):
    msg = Vector3Stamped()
    sec, ns = divmod(sent, 10**9)
    msg.vector.x, msg.vector.y, msg.vector.z = 21., float(sec), float(ns)
    return msg


def test_loss_timeout_and_replay():
    n = make_motor()
    now = time.monotonic_ns()
    n.motor_callback(message(now))
    n.watchdog_callback()
    assert n.policy.applied == -21.
    n.sent_ns -= 51_000_000
    n.watchdog_callback()
    assert n.policy.applied == 0 and n.watchdog_active
    for t in (now, now - 1, now + 10**9):
        n.motor_callback(message(t))
        assert n.policy.applied == 0 and n.last_cmd_time is None
    assert n.rejected == 3
    n = make_motor()
    n.motor_callback(message(now - 80_000_000))
    assert n.rejected == 1 and n.policy.applied == 0


def test_reversal():
    policy = DirectionPolicy(0.)
    assert policy.update(15., 1.)[2] == 15
    assert policy.update(-15., 2.)[2] == 0
    assert policy.update(-15., 2.019)[2] == 0
    assert policy.update(-15., 2.021)[2] == -15


def test_skip_redundant_write_but_keep_verification(tmp_path):
    channel = object.__new__(SysfsPWM)
    channel.pwm = channel.chip = tmp_path
    channel.last_duty_ns = None
    (tmp_path / 'enable').write_text('1')
    channel.write = Mock(wraps=channel.write)
    channel.set_duty(50.)
    channel.set_duty(50.)
    assert channel.write.call_count == 1
    (tmp_path / 'duty_cycle').write_text('0')
    with pytest.raises(RuntimeError, match='duty mismatch'):
        channel.set_duty(50.)

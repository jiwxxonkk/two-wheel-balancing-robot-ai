import math
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import Imu
from rclpy.node import Node

from balance_robot import calibration_node as cal
from balance_robot.balance_node import BalanceNode


@pytest.fixture
def path(tmp_path, monkeypatch):
    file = tmp_path / 'cal.yaml'
    monkeypatch.setattr(cal, 'calibration_path', lambda: file)
    return file


def test_reuse(path, monkeypatch):
    msg = Imu()
    msg.linear_acceleration.x = -9.81 * math.sin(math.radians(2))
    msg.linear_acceleration.z = 9.81 * math.cos(math.radians(2))
    msg.angular_velocity.y = 0.012
    sampler = object.__new__(cal.CalibrationNode)
    sampler.start = sampler.last = None
    sampler.samples = []
    for i in range(501):
        msg.header.stamp.sec = i // 100
        msg.header.stamp.nanosec = i % 100 * 10000000
        sampler.collect(msg)
    cal.save_calibration(sampler.result)
    assert cal.load_calibration()['angle_offset_deg'] == pytest.approx(2)
    monkeypatch.setattr(Node, '__init__', lambda *args: None)
    monkeypatch.setattr(Node, 'declare_parameter', lambda self, key, val: setattr(self, key, val))
    monkeypatch.setattr(Node, 'get_parameter', lambda self, key: Mock(value=getattr(self, key)))
    for method in ['get_logger', 'create_publisher', 'create_subscription']:
        monkeypatch.setattr(Node, method, lambda *args: Mock())
    for _ in range(2):
        node = BalanceNode()
        node.imu_callback(msg)
        msg.header.stamp.nanosec += 10000000
        node.imu_callback(msg)
        state = node.state_publisher.publish.call_args.args[0].vector
        assert state.x == pytest.approx(0)
        assert state.y == pytest.approx(0)
        assert state.z == pytest.approx(0.01)


def test_reject_motion():
    with pytest.raises(ValueError, match='moved'):
        cal.estimate([(0, 0, 9.81, 0, (-1)**i * 0.03, 0) for i in range(500)])


def test_missing_invalid_and_preserve(path):
    with pytest.raises(ValueError):
        cal.load_calibration()
    path.write_text('invalid: [')
    with pytest.raises(ValueError):
        cal.load_calibration()
    data = dict(gyro_bias_y=0.01, angle_offset_deg=1.5)
    cal.save_calibration(data)
    with pytest.raises(ValueError):
        cal.save_calibration(dict(data, gyro_bias_y=math.nan))
    assert cal.load_calibration() == data


def test_stationary_low_gravity_readings():
    rows = [(-0.320823, 0.150835, 8.995016), (-0.474052, 0.004788, 8.968679),
            (-0.469264, 0.124498, 8.939949), (-0.591368, -0.004788, 8.932766),
            (-0.548272, 0.016759, 8.932766)]
    sampler = object.__new__(cal.CalibrationNode)
    sampler.start = sampler.last = None
    sampler.samples = []
    msg = Imu()
    a = msg.linear_acceleration
    for i in range(501):
        msg.header.stamp.sec = i // 100
        msg.header.stamp.nanosec = i % 100 * 10000000
        a.x, a.y, a.z = rows[i % len(rows)]
        sampler.collect(msg)
    assert sampler.result['angle_offset_deg'] == pytest.approx(3.07, abs=0.02)
    msg.header.stamp.nanosec += 10000000
    a.z = 7.0
    with pytest.raises(ValueError, match='Acceleration'):
        sampler.collect(msg)

"""Collect a stationary, upright IMU window on explicit request only."""
import math
import os
from pathlib import Path
import pwd
from statistics import mean, pstdev
import tempfile
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import yaml


def calibration_path():
    user = os.getenv('SUDO_USER')
    home = Path(pwd.getpwnam(user).pw_dir) if user else Path.home()
    return home / '.config/balance_robot/imu_calibration.yaml'


def validate(data):
    for key, limit in [('gyro_bias_y', math.radians(5)), ('angle_offset_deg', 10)]:
        value = data.get(key) if isinstance(data, dict) else None
        if type(value) not in (float, int) or not -limit <= value <= limit:
            raise ValueError(f'Invalid calibration field {key}')
    return data


def load_calibration():
    path = calibration_path()
    try:
        return validate(yaml.safe_load(path.read_text()))
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise ValueError(f'{path}: {exc}. Run ros2 run balance_robot calibration_node') from exc


def save_calibration(data):
    validate(data)
    path = calibration_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, mode='w', delete=False) as tmp:
        try:
            yaml.safe_dump(data, tmp)
            tmp.close()
            os.replace(tmp.name, path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def estimate(samples):
    if len(samples) < 300:
        raise ValueError('Too few IMU samples')
    columns = list(zip(*samples))
    for i, col in enumerate(columns):
        # Acceleration in m/s², angular velocity in rad/s.
        if pstdev(col) > (0.15 if i < 3 else math.radians(0.5)):
            raise ValueError('IMU moved during calibration')
    angles = [math.degrees(math.atan2(-x, math.hypot(y, z)))
              for x, y, z, *_ in samples]
    return validate(dict(gyro_bias_y=mean(columns[4]), angle_offset_deg=mean(angles)))


class CalibrationNode(Node):
    def __init__(self):
        super().__init__('calibration_node')
        self.samples = []
        self.start = self.last = None
        self.result = None
        self.create_subscription(Imu, '/imu/data_raw', self.collect, 10)
        self.get_logger().info('Keep upright and still for 5 seconds. Waiting for imu_node.')

    def collect(self, msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        row = (a.x, a.y, a.z, g.x, g.y, g.z)
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is not None and not 0 < now - self.last <= 0.1:
            raise ValueError('Interrupted IMU stream')
        if not all(map(math.isfinite, row)):
            raise ValueError('Non-finite IMU sample')
        magnitude = math.hypot(*row[:3])
        if not 8.5 < magnitude < 10.6:
            raise ValueError(f'Acceleration {magnitude:.3f} m/s² outside (8.5, 10.6)')
        if max(map(abs, row[3:])) > math.radians(5):
            raise ValueError('Excessive angular velocity')
        if self.start is None:
            self.start = now
        self.last = now
        self.samples.append(row)
        if now - self.start >= 5:
            self.result = estimate(self.samples)


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationNode()
    try:
        deadline = time.monotonic() + 20
        while node.result is None:
            if time.monotonic() >= deadline:
                raise ValueError('Timed out. Check imu_node and /imu/data_raw')
            rclpy.spin_once(node, timeout_sec=0.2)
        gravity = mean(math.hypot(*row[:3]) for row in node.samples)
        if abs(gravity - 9.80665) > 0.5:
            node.get_logger().warning(
                f'Mean acceleration {gravity:.3f} m/s² differs from gravity. '
                'Check accelerometer calibration before motor tests.')
        save_calibration(node.result)
        node.get_logger().info(f'Saved {node.result} to {calibration_path()}')
    except (ValueError, OSError) as exc:
        raise SystemExit(f'Calibration failed: {exc}') from exc
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

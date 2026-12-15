"""Observe raw IMU only. No hardware writes or calibration changes."""
import argparse
import math
import os
import pwd
from pathlib import Path
from statistics import mean, median, pstdev
import time

import rclpy
from sensor_msgs.msg import Imu
import yaml


def report(rows, config):
    stamps, x, y, z, gyro = zip(*rows)
    gaps = [(b-a)/1e6 for a, b in zip(stamps, stamps[1:])]
    if min(gaps) <= 0:
        raise ValueError('IMU timestamps out of order')
    axes = list(zip(x, y, z))
    norm = [math.hypot(*v) for v in axes]
    pitch = [math.degrees(math.atan2(-a, math.hypot(b, c))) for a,b,c in axes]
    rate = [math.degrees(g-config['gyro_bias_y']) for g in gyro]
    print(f'{len(rows)} samples, {1000/mean(gaps):.1f} Hz, median/max gap {median(gaps):.2f}/{max(gaps):.2f} ms')
    print('mean XYZ (m/s²):', *(round(mean(v), 4) for v in (x,y,z)))
    print(f'|a| mean {mean(norm):.4f}, std {pstdev(norm):.4f} m/s²')
    print(f'accel pitch minus offset {mean(pitch)-config["angle_offset_deg"]:+.3f}°, std {pstdev(pitch):.3f}°')
    print(f'corrected Y rate {mean(rate):+.3f}°/s, std {pstdev(rate):.3f}°/s')


def read_config(path=None):
    if path is None:
        user = os.getenv('SUDO_USER')
        home = Path(pwd.getpwnam(user).pw_dir) if user and user != 'root' else Path.home()
        path = home / '.config/balance_robot/imu_calibration.yaml'
    try:
        config = yaml.safe_load(path.read_text())
        for key in ('gyro_bias_y', 'angle_offset_deg'):
            if not math.isfinite(config[key]):
                raise ValueError(key)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise SystemExit(f'Cannot load {path}: {exc}. Specify --calibration PATH') from exc
    print(f'Calibration: {path}')
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, help='Explicit IMU calibration YAML')
    config = read_config(parser.parse_args().calibration)
    rows = []

    def collect(msg):
        a = msg.linear_acceleration
        t = msg.header.stamp
        rows.append((t.sec*10**9+t.nanosec, a.x, a.y, a.z, msg.angular_velocity.y))

    rclpy.init()
    node = rclpy.create_node('check_stationary_imu')
    try:
        node.create_subscription(Imu, '/imu/data_raw', collect, 10)
        print('Keep still for 5 s. Waiting for /imu/data_raw ...', flush=True)
        deadline = time.monotonic()+15
        while not rows or rows[-1][0]-rows[0][0] < 5_000_000_000:
            if time.monotonic() > deadline:
                raise SystemExit('Timeout: check imu_node and ROS domain')
            rclpy.spin_once(node, timeout_sec=0.2)
        report(rows, config)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

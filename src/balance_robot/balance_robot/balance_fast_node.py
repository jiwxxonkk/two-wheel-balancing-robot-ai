"""Single 200 Hz target loop. ROS topics are observation-only."""
from contextlib import ExitStack
import math
import struct
import threading
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import smbus
from std_msgs.msg import Float64, Float64MultiArray

from balance_robot.calibration_node import load_calibration
from balance_robot.imu_node import MPU6050Node as MPU
from balance_robot.motor_node import (
    COMMAND_TIMEOUT_NS, CONTROL_PERIOD, DEADBAND, OUTPUT_LIMIT, PWM_ADDRESS,
    PWM1_CHANNEL, PWM2_CHANNEL, DirectionPolicy, MotorNode, SysfsPWM)

KP, KD = 4.0, 4.3
TARGET_DEG = 0.0
FILTER_TAU, D_TAU = 0.49, 0.23
SAFETY_DEG = 35.0
CODES = {'STOP': 0, 'FORWARD': 1, 'REVERSE': -1, 'REVERSAL_WAIT': 2}


def read_frame(bus):
    block = bus.read_i2c_block_data(MPU.MPU6050_ADDR, MPU.ACCEL_XOUT_H, 14)
    ax, ay, az, _, gx, gy, gz = struct.unpack('>7h', bytes(block))
    accel = tuple(v * MPU.GRAVITY / MPU.ACCEL_SCALE for v in (ax, ay, az))
    gyro = tuple(math.radians(v / MPU.GYRO_SCALE) for v in (gx, gy, gz))
    if math.hypot(*accel) < 1e-6:
        raise ValueError('Invalid accelerometer sample')
    return accel, gyro


class FastPD:
    def __init__(self, calibration):
        self.bias = calibration['gyro_bias_y']
        self.offset = calibration['angle_offset_deg']
        self.previous = None
        self.filtered = None

    def step(self, start, accel, gyro):
        ax, ay, az = accel
        pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        rate = math.degrees(gyro[1] - self.bias)
        delta = 0 if self.previous is None else start - self.previous
        self.previous = start
        dt = delta * 1e-9
        valid = 0 < delta < COMMAND_TIMEOUT_NS
        if valid:
            alpha = FILTER_TAU / (FILTER_TAU + dt)
            self.pitch = alpha * (self.pitch + rate * dt) + (1 - alpha) * pitch
        else:
            self.pitch = pitch
        angle = self.pitch - self.offset
        if not all(math.isfinite(v) for v in (angle, rate)):
            raise ValueError('Invalid IMU state')
        self.state = angle, rate, dt
        self.debug = None
        if not valid or abs(angle) >= SAFETY_DEG:
            self.filtered = None
            return 0.0
        if self.filtered is None:
            self.filtered = rate
            return 0.0
        self.filtered += dt / (D_TAU + dt) * (rate - self.filtered)
        error = TARGET_DEG - angle
        p, d = KP * error, -KD * self.filtered
        raw = p + d
        command = max(-100., min(100., raw))
        self.debug = [angle, rate, self.filtered, dt, error, p, 0., d, raw,
                      command, KP, 0., KD, TARGET_DEG, D_TAU]
        return command


class Drive:
    """Serialize watchdog stops with writes, including reversal dead time."""
    def __init__(self, channels):
        self.channels = channels
        self.policy = DirectionPolicy(time.monotonic())
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.last = None
        self.fault = None
        self.thread = threading.Thread(target=self.watch, daemon=True)

    def write(self, a, b):
        if not (0 <= a <= OUTPUT_LIMIT and 0 <= b <= OUTPUT_LIMIT and not a*b):
            raise ValueError('Invalid duty')
        if self.channels:
            first, second = self.channels
            if a:
                second.set_duty(0.)
                first.set_duty(a)
            else:
                first.set_duty(0.)
                second.set_duty(b)

    def apply(self, start, command):
        with self.lock:
            if self.fault:
                raise RuntimeError('Watchdog PWM fault') from self.fault
            if time.monotonic_ns() - start >= COMMAND_TIMEOUT_NS:
                raise TimeoutError('IMU sample exceeded 50 ms')
            requested = MotorNode.limit_command(-command)
            moving = self.policy.applied != 0
            a, b, applied, state = self.policy.update(requested, time.monotonic())
            self.write(a, b)
            end = time.monotonic_ns()
            if moving and not applied:
                self.policy.brake_since = end / 1e9
            self.last = start
            return end, [-command, requested, applied, a, b, float(CODES[state]),
                         float(abs(command) > OUTPUT_LIMIT), float(0 < abs(command) < DEADBAND)]

    def check_timeout(self, now):
        with self.lock:
            if self.last is not None and now - self.last >= COMMAND_TIMEOUT_NS:
                self.write(0., 0.)
                self.policy.stop(time.monotonic(), 'WATCHDOG_STOP')
                self.last = None
                return True
        return False

    def watch(self):
        while not self.done.wait(CONTROL_PERIOD):
            try:
                if self.check_timeout(time.monotonic_ns()):
                    print('WATCHDOG_STOP: no fresh control sample', flush=True)
            except Exception as exc:
                with self.lock:
                    self.fault = exc
                    for channel in self.channels:
                        channel.close()
                return

    def close(self):
        self.done.set()
        if self.thread.is_alive():
            self.thread.join()
        self.write(0., 0.)


class BalanceFastNode(Node):
    def __init__(self):
        super().__init__('balance_fast_node')
        self.dry = self.declare_parameter('dry_run', True).value
        self.pd = FastPD(load_calibration())
        def pub(kind, topic):
            return self.create_publisher(kind, topic, qos_profile_sensor_data)
        self.raw_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.state_pub = self.create_publisher(Vector3Stamped, '/balance/state', 1)
        self.angle_pub = self.create_publisher(Float64, '/balance/angle', 10)
        self.rate_pub = self.create_publisher(Float64, '/balance/angular_velocity', 10)
        self.pid_pub = pub(Float64MultiArray, '/balance/pid_debug')
        self.cmd_pub = pub(Float64, '/motor_cmd')
        self.motor_pub = pub(Float64MultiArray, '/balance/motor_debug')
        self.time_pub = pub(Float64MultiArray, '/balance/fast_timing')

    def start(self, stack):
        self.bus = smbus.SMBus(MPU.I2C_BUS)
        stack.callback(self.bus.close)
        for register in (MPU.PWR_MGMT_1, MPU.GYRO_CONFIG, MPU.ACCEL_CONFIG):
            self.bus.write_byte_data(MPU.MPU6050_ADDR, register, 0)
        channels = []
        if not self.dry:
            for number in (PWM1_CHANNEL, PWM2_CHANNEL):
                channel = SysfsPWM(PWM_ADDRESS, number)
                stack.callback(channel.close)
                channels.append(channel)
                channel.set_duty(0.)
        self.drive = Drive(channels)
        stack.callback(self.drive.close)
        self.drive.thread.start()
        self.enable_at = time.monotonic_ns() + 5_000_000_000
        self.get_logger().info(
            f'Fast PD target 200 Hz, dry_run={self.dry}, Kp={KP}, Kd={KD}, '
            f'limit={OUTPUT_LIMIT}%, deadband={DEADBAND}%, 5 s zero-output warmup')
        self.create_timer(CONTROL_PERIOD, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        start = time.monotonic_ns()
        accel, gyro = read_frame(self.bus)
        read = time.monotonic_ns()
        command = self.pd.step(start, accel, gyro)
        if start < self.enable_at:
            command = 0.
            self.pd.debug = None
        calc = time.monotonic_ns()
        end, motor = self.drive.apply(start, command)
        # No ROS delivery is required for this sample to reach the PWM driver.
        self.publish_sample(stamp, accel, gyro, command, motor, [
            self.pd.state[2]*1000, (read-start)/1e6, (calc-read)/1e6,
            (end-calc)/1e6, (end-start)/1e6])

    def publish_sample(self, stamp, accel, gyro, command, motor, timing):
        raw = Imu()
        raw.header.frame_id = 'imu_link'
        raw.header.stamp = stamp
        raw.orientation_covariance[0] = -1.
        a, g = raw.linear_acceleration, raw.angular_velocity
        a.x, a.y, a.z = accel
        g.x, g.y, g.z = gyro
        state = Vector3Stamped()
        state.header = raw.header
        state.vector.x, state.vector.y, state.vector.z = self.pd.state
        self.state_pub.publish(state)
        self.cmd_pub.publish(Float64(data=command))
        self.motor_pub.publish(Float64MultiArray(data=motor))
        if self.pd.debug is not None:
            self.pid_pub.publish(Float64MultiArray(data=self.pd.debug + [
                float(stamp.sec), float(stamp.nanosec), timing[1]+timing[2]]))
        self.time_pub.publish(Float64MultiArray(data=timing))
        self.raw_pub.publish(raw)
        self.angle_pub.publish(Float64(data=state.vector.x))
        self.rate_pub.publish(Float64(data=state.vector.y))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BalanceFastNode()
        with ExitStack() as stack:
            node.start(stack)
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

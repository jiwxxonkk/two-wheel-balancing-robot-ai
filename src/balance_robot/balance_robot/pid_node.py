import math
import time

from balance_robot.stand import rate_gain
from balance_robot.command_qos import COMMAND_TOPIC, LATEST

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float64, Float64MultiArray
from rclpy.qos import qos_profile_sensor_data


class UprightDamping:
    """Experimental D gain reduction for repeated near-upright rate reversals."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.sign = 0
        self.last_turn = None
        self.repeats = 0

    def scale(self, stamp, error, rate):
        # Ignore small gyro fluctuations. Require three alternating excursions.
        if abs(error) >= 5 or (self.last_turn is not None and
                               stamp - self.last_turn > 120_000_000):
            self.reset()
        if abs(error) >= 5:
            return 1.0
        if abs(rate) >= 12:
            sign = 1 if rate > 0 else -1
            if sign != self.sign:
                self.repeats = min(2, self.repeats + int(self.sign != 0))
                self.sign = sign
                self.last_turn = stamp
        if self.repeats < 2:
            return 1.0
        # Taper back to baseline between 2 and 5 degrees and after 70 ms.
        proximity = min(1.0, (5 - abs(error)) / 3)
        recent = min(1.0, (120_000_000 - (stamp - self.last_turn)) / 50_000_000)
        return 1.0 - 0.25 * proximity * recent


class PIDNode(Node):
    upright = None
    stand = False

    def __init__(self):
        super().__init__('pid_node')

        # =========================
        # PID parameters
        # =========================

        self.kp = 5
        self.ki = 0.0
        self.kd = 1.1
        self.stand = self.declare_parameter('stand', False).value
        quiet = self.declare_parameter('quiet_stand', False).value
        if self.stand:
            self.get_logger().info('stand enabled: soft D near upright')
        elif quiet:
            self.upright = UprightDamping()
            self.get_logger().info('quiet_stand enabled: adaptive D near upright')

        # 목표 각도 [deg]
        self.target_angle = 0.0

        # 모터 출력 제한
        self.max_output = 100.0
        self.min_output = -100.0

        # 이 각도를 넘으면 제어 중단
        self.safety_angle = 35.0

        # =========================
        # PID internal states
        # =========================
        
        # 자이로 Low Pass Filter 시정수: 키우면 노이즈 감소, 지연 증가 
        self.derivative_tau = 0.010
        self.filtered_rate = None
        self.integral = 0.0
        self.last_stamp = None

        # =========================
        # ROS Subscriber
        # =========================

        # Sustained PWM compensation, not measured wheel speed.
        self.pwm_feedback = self.declare_parameter('pwm_feedback', False).value
        self.pwm_tau = self.declare_parameter('pwm_tau', 0.20).value
        self.pwm_gain = self.declare_parameter('pwm_gain', 0.05).value  # deg / %
        self.pwm_stamp = None
        self.filtered_pwm = 0.0
        if self.pwm_feedback:
            if (not math.isfinite(self.pwm_tau) or self.pwm_tau <= 0
                    or not math.isfinite(self.pwm_gain) or self.pwm_gain < 0):
                raise ValueError('Require pwm_tau > 0 and pwm_gain >= 0')
            self.motor_feedback = self.create_subscription(
                Float64MultiArray, '/balance/motor_debug', self.motor_callback, LATEST)
            self.get_logger().info(
                f'PWM feedback: tau={self.pwm_tau}s gain={self.pwm_gain} deg/%')

        self.subscription = self.create_subscription(
            Vector3Stamped,
            '/balance/state',
            self.angle_callback,
            1
        )

        # =========================
        # ROS Publisher
        # =========================

        self.debug_publisher = self.create_publisher(
            Float64MultiArray, '/balance/pid_debug', qos_profile_sensor_data)
        self.motor_publisher = self.create_publisher(
            Vector3Stamped, COMMAND_TOPIC, LATEST)
        # Compatibility mirror for the recorder, never used to drive the motor.
        self.command_monitor = self.create_publisher(Float64, '/motor_cmd', LATEST)

        self.get_logger().info(
            'PID node started.'
        )

        self.get_logger().info(
            f'Kp={self.kp}, Ki={self.ki}, Kd={self.kd}'
        )

    def stop(self, reason):
        self.filtered_pwm = 0.0
        self.pwm_stamp = None
        if self.last_stamp is not None:
            self.get_logger().warn(reason)
        self.last_stamp = None
        self.filtered_rate = None
        self.integral = 0.0
        self.publish_motor_command(0.0)

    def motor_callback(self, msg):
        # motor_debug[2] is signed duty AFTER deadband and reversal wait.
        # This message has no header, so use local receipt intervals.
        now = self.get_clock().now().nanoseconds
        data = msg.data
        if (len(data) < 6 or data[5] not in (-1, 0, 1, 2)
                or not math.isfinite(data[2]) or abs(data[2]) > 100):
            self.pwm_stamp = None
            self.filtered_pwm = 0.0
            return
        previous = self.pwm_stamp
        self.pwm_stamp = now
        if (previous is None or self.last_stamp is None
                or not 0 < now - previous <= 100_000_000):
            self.filtered_pwm = 0.0
            return
        dt = (now - previous) / 1e9
        self.filtered_pwm += dt / (self.pwm_tau + dt) * (data[2] - self.filtered_pwm)

    def angle_callback(self, msg):
        # 같은 IMU 샘플의 각도 [deg], 각속도 [deg/s], 측정 간격 [s]
        angle, rate, dt = msg.vector.x, msg.vector.y, msg.vector.z
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if (not all(math.isfinite(v) for v in (angle, rate, dt))
                or not 0.0 < dt <= 0.1
                or not 0 <= age <= 100_000_000
                or (self.last_stamp is not None and stamp <= self.last_stamp)):
            self.stop('Invalid or stale balance state')
            return

        if abs(angle) >= self.safety_angle:
            self.stop(f'Safety stop: angle={angle:.2f} deg')
            return

        reference = self.target_angle
        if self.pwm_feedback:
            if (self.pwm_stamp is None
                    or not 0 <= self.get_clock().now().nanoseconds - self.pwm_stamp <= 100_000_000):
                self.stop('Missing or stale motor feedback')
                return
            # motor_node inverts /motor_cmd. Adding signed applied duty to
            # the reference therefore opposes sustained PID commands.
            correction = self.pwm_gain * self.filtered_pwm
            reference += max(-1.0, min(1.0, correction))

        previous = self.last_stamp
        self.last_stamp = stamp
        if previous is None or stamp - previous > 100_000_000:
            # 시작 또는 수신 중단 후 첫 샘플로 필터만 초기화
            self.filtered_pwm = 0.0
            self.filtered_rate = rate
            if self.upright is not None:
                self.upright.reset()
            self.integral = 0.0
            self.publish_motor_command(0.0)
            return

        error = reference - angle
        p_term = self.kp * error
        self.integral += error * dt
        i_term = self.ki * self.integral

        # 목표각 변경에 따른 미분 킥을 피하도록 측정 각속도만 사용
        beta = dt / (self.derivative_tau + dt)
        self.filtered_rate += beta * (rate - self.filtered_rate)
        effective_kd = self.kd
        if self.stand:
            effective_kd *= rate_gain(error, self.filtered_rate)
        if self.upright is not None:
            effective_kd *= self.upright.scale(stamp, error, self.filtered_rate)
        d_term = -effective_kd * self.filtered_rate

        output = p_term + i_term + d_term
        if not math.isfinite(output):
            self.stop('Invalid PID output')
            return
        command = max(self.min_output, min(self.max_output, output))
        self.publish_motor_command(command)
        # Publish after the motor command. Keep timestamp parts exact in float64.
        self.debug_publisher.publish(Float64MultiArray(data=[
            angle, rate, self.filtered_rate, dt, error, p_term, i_term, d_term,
            output, command, float(self.kp), float(self.ki), float(effective_kd),
            float(reference), float(self.derivative_tau),
            float(msg.header.stamp.sec), float(msg.header.stamp.nanosec), age / 1e6]))

    def publish_motor_command(self, command):

        msg = Vector3Stamped()
        msg.vector.x = float(command)
        # Both nodes run on the same host. Monotonic time survives wall-clock
        # adjustments. Keep second and nanosecond parts exact in float64.
        msg.header.stamp = self.get_clock().now().to_msg()
        sec, ns = divmod(time.monotonic_ns(), 1_000_000_000)
        msg.vector.y, msg.vector.z = float(sec), float(ns)
        self.motor_publisher.publish(msg)
        self.command_monitor.publish(Float64(data=float(command)))


def main(args=None):

    rclpy.init(args=args)

    node = PIDNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

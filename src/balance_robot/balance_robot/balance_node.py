"""Publish synchronized pitch (deg), Y rate (deg/s) and sample interval (s)."""
import math
from balance_robot.calibration_node import load_calibration
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from geometry_msgs.msg import Vector3Stamped


class BalanceNode(Node):
    def __init__(self):
        super().__init__('balance_node')
        calibration = load_calibration()
        self.gyro_bias = calibration['gyro_bias_y']
        self.declare_parameter('angle_offset_deg', float(calibration['angle_offset_deg']))
        self.offset = float(self.get_parameter('angle_offset_deg').value)
        if not math.isfinite(self.offset):
            raise ValueError('Invalid angle offset')
        self.tau = 0.49  # alpha=0.98 at nominal dt=0.01 s
        self.pitch = 0.0
        self.previous_time = None
        self.angle_publisher = self.create_publisher(Float64, '/balance/angle', 10)
        self.rate_publisher = self.create_publisher(Float64, '/balance/angular_velocity', 10)
        self.state_publisher = self.create_publisher(Vector3Stamped, '/balance/state', 1)
        self.subscription = self.create_subscription(Imu, '/imu/data_raw', self.imu_callback, 1)
        self.get_logger().info(f'Loaded Y bias {self.gyro_bias} rad/s, offset {self.offset} deg')

    def imu_callback(self, msg):
        stamp = msg.header.stamp
        now = stamp.sec * 1_000_000_000 + stamp.nanosec
        ax, ay, az = (msg.linear_acceleration.x, msg.linear_acceleration.y,
                      msg.linear_acceleration.z)
        gyro = msg.angular_velocity.y
        if not all(math.isfinite(v) for v in (ax, ay, az, gyro)):
            self.invalidate(msg)
            return
        norm = math.sqrt(ax*ax + ay*ay + az*az)
        if norm < 1e-6:
            self.invalidate(msg)
            return
        accel_pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        prev = self.previous_time
        self.previous_time = now
        if prev is None:
            self.pitch = accel_pitch
            return
        dt = (now - prev) * 1e-9
        if not 0.0 < dt <= 0.1:
            self.invalidate(msg)
            self.pitch = accel_pitch
            return
        rate = math.degrees(gyro-self.gyro_bias)
        alpha = self.tau/(self.tau+dt)
        self.pitch = alpha*(self.pitch+rate*dt)+(1-alpha)*accel_pitch
        angle = self.pitch-self.offset
        self.angle_publisher.publish(Float64(data=angle))
        self.rate_publisher.publish(Float64(data=rate))
        # One message keeps angle and rate from the same IMU sample.
        state = Vector3Stamped()
        state.header = msg.header
        state.vector.x = angle
        state.vector.y = rate
        state.vector.z = dt
        self.state_publisher.publish(state)

    def invalidate(self, msg):
        self.previous_time = None
        # Zero dt signals a rejected sample even if the next sample arrives soon.
        state = Vector3Stamped()
        state.header = msg.header
        self.state_publisher.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = BalanceNode()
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


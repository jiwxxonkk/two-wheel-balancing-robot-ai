import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

import smbus


class MPU6050Node(Node):

    # MPU6050 I2C 설정
    I2C_BUS = 1
    MPU6050_ADDR = 0x68

    # MPU6050 Register 주소
    PWR_MGMT_1 = 0x6B

    ACCEL_XOUT_H = 0x3B
    ACCEL_YOUT_H = 0x3D
    ACCEL_ZOUT_H = 0x3F

    GYRO_XOUT_H = 0x43
    GYRO_YOUT_H = 0x45
    GYRO_ZOUT_H = 0x47

    GYRO_CONFIG = 0x1B
    ACCEL_CONFIG = 0x1C

    # 기본 측정 범위
    # Accelerometer: ±2g
    # Gyroscope: ±250 deg/s
    ACCEL_SCALE = 16384.0
    GYRO_SCALE = 131.0

    GRAVITY = 9.80665

    def __init__(self):
        super().__init__('imu_node')

        # I2C bus 연결
        self.bus = smbus.SMBus(self.I2C_BUS)

        # MPU6050 초기화
        self.initialize_mpu6050()

        # ROS2 Publisher 생성
        self.publisher_ = self.create_publisher(
            Imu,
            '/imu/data_raw',
            10
        )

        # 100 Hz 주기로 센서 읽기
        self.timer = self.create_timer(
            0.005,
            self.timer_callback
        )

        self.get_logger().info(
            f'MPU6050 initialized: '
            f'bus={self.I2C_BUS}, '
            f'address=0x{self.MPU6050_ADDR:02X}'
        )

    def initialize_mpu6050(self):
        # Sleep mode 해제
        self.bus.write_byte_data(
            self.MPU6050_ADDR,
            self.PWR_MGMT_1,
            0x00
        )

        # Gyroscope 측정 범위 ±250 deg/s
        self.bus.write_byte_data(
            self.MPU6050_ADDR,
            self.GYRO_CONFIG,
            0x00
        )

        # Accelerometer 측정 범위 ±2g
        self.bus.write_byte_data(
            self.MPU6050_ADDR,
            self.ACCEL_CONFIG,
            0x00
        )

    def read_raw_data(self, register):
        high = self.bus.read_byte_data(
            self.MPU6050_ADDR,
            register
        )

        low = self.bus.read_byte_data(
            self.MPU6050_ADDR,
            register + 1
        )

        value = (high << 8) | low

        # 16-bit signed integer 변환
        if value >= 0x8000:
            value -= 65536

        return value

    def read_accelerometer(self):
        raw_ax = self.read_raw_data(self.ACCEL_XOUT_H)
        raw_ay = self.read_raw_data(self.ACCEL_YOUT_H)
        raw_az = self.read_raw_data(self.ACCEL_ZOUT_H)

        # raw → g
        ax_g = raw_ax / self.ACCEL_SCALE
        ay_g = raw_ay / self.ACCEL_SCALE
        az_g = raw_az / self.ACCEL_SCALE

        # g → m/s²
        ax = ax_g * self.GRAVITY
        ay = ay_g * self.GRAVITY
        az = az_g * self.GRAVITY

        return ax, ay, az

    def read_gyroscope(self):
        raw_gx = self.read_raw_data(self.GYRO_XOUT_H)
        raw_gy = self.read_raw_data(self.GYRO_YOUT_H)
        raw_gz = self.read_raw_data(self.GYRO_ZOUT_H)

        # raw → degree/s
        gx_deg = raw_gx / self.GYRO_SCALE
        gy_deg = raw_gy / self.GYRO_SCALE
        gz_deg = raw_gz / self.GYRO_SCALE

        # degree/s → rad/s
        gx = math.radians(gx_deg)
        gy = math.radians(gy_deg)
        gz = math.radians(gz_deg)

        return gx, gy, gz

    def timer_callback(self):
        try:
            ax, ay, az = self.read_accelerometer()
            gx, gy, gz = self.read_gyroscope()

            msg = Imu()

            # ROS timestamp
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'imu_link'

            # 아직 orientation 계산 안 함
            msg.orientation_covariance[0] = -1.0

            # Gyroscope
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz

            # Accelerometer
            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az

            self.publisher_.publish(msg)

        except OSError as e:
            self.get_logger().error(
                f'MPU6050 I2C read failed: {e}'
            )

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = MPU6050Node()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

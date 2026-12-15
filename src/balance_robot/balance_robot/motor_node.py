"""Dual-channel Pi 4 PWM with dry-run diagnostics.

The software watchdog cannot disable PWM if the process hangs or is killed.
Driver polarity, reversal timing and independent cutoff need hardware validation.
"""
from balance_robot.stand import stand_duty
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float64MultiArray
from balance_robot.command_qos import COMMAND_TOPIC, LATEST

PWM_BASE = Path('/sys/class/pwm')
PWM_PERIOD = 5_000_000  # 200 Hz
PWM_ADDRESS = 'fe20c000.pwm'
PWM1_CHANNEL = 0  # physical pin 32
PWM2_CHANNEL = 1  # physical pin 33
OUTPUT_LIMIT = 65.0
DEADBAND = 4.0  # 감소 시 작은 출력도 통과, 증가 시 작은 출력 무시
WATCHDOG_TIMEOUT = 0.2
COMMAND_TIMEOUT_NS = 50_000_000  # discard delayed commands and expire held duty
CONTROL_PERIOD = 0.005
REVERSAL_DEAD_TIME = 0.02  # illustrative, not validated for a motor


class SysfsPWM:
    def __init__(self, address, channel):
        self.channel = channel
        self.chip = self.find_chip(address)
        self.pwm = self.chip / f'pwm{channel}'
        self.last_duty_ns = None
        self.exported = False
        if self.pwm.exists():
            raise RuntimeError(f'PWM already exported: {self.chip}')
        try:
            self.write(self.chip / 'export', self.channel)
            self.exported = True
            time.sleep(0.2)
            period = self.read(self.pwm / 'period')
            if period > 0:
                if self.read(self.pwm / 'enable'):
                    self.write(self.pwm / 'enable', 0)
                self.write(self.pwm / 'duty_cycle', 0)
            self.write(self.pwm / 'period', PWM_PERIOD)
            self.write(self.pwm / 'duty_cycle', 0)
            self.write(self.pwm / 'enable', 1)
            if self.read(self.pwm / 'period') != PWM_PERIOD:
                raise RuntimeError('PWM period mismatch')
        except Exception:
            self.close()
            raise

    @staticmethod
    def find_chip(address):
        matches = [p for p in PWM_BASE.glob('pwmchip*')
                   if address in p.resolve().parts]
        if len(matches) != 1:
            raise RuntimeError(f'PWM controller not uniquely found: {address}')
        return matches[0]

    @staticmethod
    def write(path, value):
        path.write_text(str(value))

    @staticmethod
    def read(path):
        return int(path.read_text().strip())

    def set_duty(self, duty):
        if not math.isfinite(duty) or not 0 <= duty <= 100:
            raise ValueError('Invalid PWM duty')
        ns = round(PWM_PERIOD * duty / 100)
        # Skip redundant writes but still verify both registers every tick.
        if ns != self.last_duty_ns:
            self.write(self.pwm / 'duty_cycle', ns)
        if self.read(self.pwm / 'duty_cycle') != ns:
            raise RuntimeError(f'PWM duty mismatch: {self.chip}')
        if self.read(self.pwm / 'enable') != 1:
            raise RuntimeError(f'PWM unexpectedly disabled: {self.chip}')

        self.last_duty_ns = ns

    def close(self):
        if not self.exported:
            return
        # Independent cleanup attempts; an error does not skip later steps.
        for name, value in [('duty_cycle', 0), ('enable', 0)]:
            try:
                if self.read(self.pwm / 'period') > 0:
                    self.write(self.pwm / name, value)
            except Exception as e:
                print(f'PWM cleanup {name} error: {e}', flush=True)
        try:
            self.write(self.chip / 'unexport', self.channel)
            self.exported = False
        except Exception as e:
            print(f'PWM unexport error: {e}', flush=True)


class DirectionPolicy:
    """Plan mutually exclusive PWM outputs with a reversal pause."""
    def __init__(self, now):
        self.direction = 0
        self.applied = 0.0
        self.brake_since = now

    def stop(self, now, state='STOP'):
        if self.applied != 0:
            self.brake_since = now
        self.applied = 0.0
        return 0.0, 0.0, 0.0, state

    def update(self, cmd, now):
        if cmd == 0:
            return self.stop(now)
        target = 1 if cmd > 0 else -1
        if self.direction and target != self.direction:
            if self.applied != 0:
                return self.stop(now, 'REVERSAL_WAIT')
            if now - self.brake_since < REVERSAL_DEAD_TIME:
                return self.stop(now, 'REVERSAL_WAIT')
        self.direction = target
        self.applied = cmd
        return (abs(cmd) if cmd > 0 else 0.0,
                abs(cmd) if cmd < 0 else 0.0,
                cmd, 'FORWARD' if cmd > 0 else 'REVERSE')


class MotorNode(Node):
    stand = False

    def __init__(self):
        super().__init__('motor_node')
        self.declare_parameter('dry_run', True)
        self.dry_run = self.get_parameter('dry_run').value
        self.stand = self.declare_parameter('stand', False).value
        self.pwm_boost = self.declare_parameter('pwm_boost', 0.0).value
        if not 0.0 <= self.pwm_boost <= 3.0:
            raise ValueError('pwm_boost must be between 0.0 and 3.0 percentage points')
        if self.stand and self.pwm_boost:
            raise ValueError('stand requires pwm_boost:=0.0')
        self.pwm1 = self.pwm2 = None
        self.policy = DirectionPolicy(time.monotonic())
        self.last_cmd_time = None
        self.sent_ns = self.received_ns = self.ready_ns = 0
        self.last_seen_ns = 0
        self.rejected = 0
        self.timing_publisher = self.create_publisher(
            Float64MultiArray, '/balance/motor_timing', LATEST)
        self.requested = 0.0
        self.fault = False
        self.watchdog_active = False
        self.last_log = None
        self.last_log_time = 0.0
        self.raw_command = 0.0
        self.debug_publisher = self.create_publisher(
            Float64MultiArray, '/balance/motor_debug', LATEST)
        try:
            if not self.dry_run:
                self.initialize_hardware()
            self.stop_motors()
            self.subscription = self.create_subscription(
                Vector3Stamped, COMMAND_TOPIC, self.motor_callback, LATEST)
            self.watchdog_timer = self.create_timer(
                CONTROL_PERIOD, self.watchdog_callback)
        except Exception:
            self.close()
            raise
        self.get_logger().info(f'Dry run: {self.dry_run}')
        deadband = '6% start / 4% hold' if self.stand else f'{DEADBAND}%'
        self.get_logger().info(
            f'Limit: {OUTPUT_LIMIT}% | Deadband: {deadband} | '
            f'PWM boost: {self.pwm_boost} pp | '
            f'Reversal delay: {REVERSAL_DEAD_TIME*1000:.0f} ms')
        if not self.dry_run:
            self.get_logger().warn(
                'Hardware PWM enabled. No independent hardware inhibit.')

    def initialize_hardware(self):
        self.pwm1 = SysfsPWM(PWM_ADDRESS, PWM1_CHANNEL)
        self.pwm2 = SysfsPWM(PWM_ADDRESS, PWM2_CHANNEL)

    @staticmethod
    def limit_command(cmd, boost=0.0):
        if not math.isfinite(cmd):
            raise ValueError('Invalid motor command')
        cmd = max(-OUTPUT_LIMIT, min(OUTPUT_LIMIT, cmd))
        magnitude = abs(cmd)
        if magnitude < DEADBAND:
            return 0.0
        if boost == 0.0 or magnitude >= 30.0:
            return cmd
        # Peak compensation at 8% duty, taper to zero by 30%.
        if magnitude < 8.0:
            weight = (magnitude - DEADBAND) / (8.0 - DEADBAND)
        else:
            weight = (30.0 - magnitude) / (30.0 - 8.0)
        return math.copysign(magnitude + boost * weight, cmd)

    def apply_output(self, output, *, stopped=False):
        duty1, duty2, cmd, state = output
        start_ns = time.monotonic_ns()
        if not self.dry_run:
            if not (0 <= duty1 <= OUTPUT_LIMIT and
                    0 <= duty2 <= OUTPUT_LIMIT and
                    (duty1 == 0 or duty2 == 0)):
                raise RuntimeError('Invalid PWM output')
            # Always clear the inactive channel before energizing the other.
            if duty1:
                self.pwm2.set_duty(0)
                self.pwm1.set_duty(duty1)
            else:
                self.pwm1.set_duty(0)
                self.pwm2.set_duty(duty2)
        done_ns = time.monotonic_ns()
        # Start reversal protection after verified zero duty, before logging.
        if stopped:
            self.policy.brake_since = done_ns / 1e9
        self.publish_debug(cmd, duty1, duty2, state)
        if self.sent_ns and self.ready_ns and state not in ('WATCHDOG_STOP', 'FAULT_STOP'):
            sec, ns = divmod(self.sent_ns, 1_000_000_000)
            self.timing_publisher.publish(Float64MultiArray(data=[
                float(sec), float(ns), (self.received_ns - self.sent_ns) / 1e6,
                (self.ready_ns - self.received_ns) / 1e6,
                (start_ns - self.ready_ns) / 1e6, (done_ns - start_ns) / 1e6,
                (done_ns - self.sent_ns) / 1e6, float(self.rejected), cmd,
                float(state == 'REVERSAL_WAIT')]))

    def publish_debug(self, cmd, duty1, duty2, state):
        state_code = {'STOP':0, 'FORWARD':1, 'REVERSE':-1,
                      'REVERSAL_WAIT':2, 'WATCHDOG_STOP':3, 'FAULT_STOP':4}.get(state, 9)
        self.debug_publisher.publish(Float64MultiArray(data=[
            self.raw_command, self.requested, cmd, duty1, duty2,
            float(state_code), float(abs(self.raw_command)>OUTPUT_LIMIT),
            float(self.raw_command != 0 and self.requested == 0)]))
        now = time.monotonic()
        key = state
        if self.last_log is None or (now - self.last_log_time >= 0.5
                                     and (key, cmd) != self.last_log):
            self.get_logger().info(
                f'{state} | CMD: {cmd:+.2f}% | '
                f'Pin 32: {duty1:.2f}% | Pin 33: {duty2:.2f}%')
            self.last_log = (state, cmd)
            self.last_log_time = now

    def stop_motors(self, state='STOP'):
        was_active = self.policy.applied != 0
        self.apply_output(self.policy.stop(time.monotonic(), state), stopped=was_active)

    def motor_callback(self, msg):
        if self.fault:
            return
        try:
            received = time.monotonic_ns()
            sec, ns = msg.vector.y, msg.vector.z
            sent = int(sec) * 1_000_000_000 + int(ns)
            if (not sec.is_integer() or not ns.is_integer() or not 0 <= ns < 1e9
                    or sent <= self.last_seen_ns or not 0 <= received - sent < COMMAND_TIMEOUT_NS):
                self.rejected += 1
                self.last_cmd_time = None
                self.raw_command = self.requested = 0.0
                self.sent_ns = 0
                self.stop_motors('WATCHDOG_STOP')
                self.watchdog_active = True
                self.timing_publisher.publish(Float64MultiArray(data=[
                    sec, ns, (received - sent) / 1e6, math.nan, math.nan,
                    math.nan, math.nan, float(self.rejected), 0.0, 0.0]))
                return
            self.raw_command = -msg.vector.x
            if self.stand:
                self.requested = stand_duty(self.raw_command, self.policy.applied, OUTPUT_LIMIT)
            else:
                self.requested = self.limit_command(self.raw_command, self.pwm_boost)
            self.last_seen_ns = self.sent_ns = sent
            self.received_ns = received
            self.last_cmd_time = received / 1e9
            self.ready_ns = time.monotonic_ns()
            self.watchdog_active = False
        except Exception as e:
            self.handle_fault(e)

    def watchdog_callback(self):
        if self.fault:
            return
        now = time.monotonic()
        try:
            if (self.last_cmd_time is None or
                    time.monotonic_ns() - self.sent_ns >= COMMAND_TIMEOUT_NS or
                    now - self.last_cmd_time > WATCHDOG_TIMEOUT):
                self.requested = 0.0
                if not self.watchdog_active:
                    self.stop_motors('WATCHDOG_STOP')
                    self.watchdog_active = True
                    self.get_logger().warn('Watchdog: output stopped')
                return
            was_active = self.policy.applied != 0
            output = self.policy.update(self.requested, now)
            self.apply_output(output, stopped=was_active and output[2] == 0)
        except Exception as e:
            self.handle_fault(e)

    def handle_fault(self, error):
        self.fault = True
        self.raw_command = 0.0
        self.requested = 0.0
        try:
            self.stop_motors('FAULT_STOP')
        except Exception as e:
            self.close()
            self.get_logger().error(f'Stop failed: {e}')
            # No confirmed duty readback after a failed stop.
            self.publish_debug(math.nan, math.nan, math.nan, 'FAULT_STOP')
        finally:
            self.close()
            self.get_logger().error(f'FAULT LATCHED: {error}')

    def close(self):
        self.requested = 0.0
        # Attempt to stop and release each output independently.
        for pwm in (self.pwm1, self.pwm2):
            if pwm is not None:
                pwm.close()
        self.pwm1 = self.pwm2 = None



def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MotorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


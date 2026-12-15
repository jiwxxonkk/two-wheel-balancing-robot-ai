"""Passive ROS 2 recorder. All event times use local monotonic receipt time."""
import argparse
from bisect import bisect_right
import csv
import math
import os
import time
from collections import Counter
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray

FIELDS = {
    'state': 'stamp_ns angle_deg rate_deg_s dt_s',
    'pid': 'angle_deg rate_deg_s filtered_deg_s dt_s error_deg p i d raw_pct pid_pct kp ki kd target_deg tau_s stamp_sec stamp_nsec age_ms',
    'command': 'motor_cmd_pct',
    'motor': 'inverted_pct limited_pct applied_pct pin32_pct pin33_pct code saturated deadband',
    'timing': ('sent_mono_sec sent_mono_nsec delivery_ms callback_ms timer_wait_ms '
               'pwm_io_ms send_to_tick_end_ms rejected_total applied_pct reversal_wait'),
    'wheel': 'joint rad_s',
}
CODES = {0: 'STOP', 1: 'FORWARD', -1: 'REVERSE', 2: 'REVERSAL_WAIT',
         3: 'WATCHDOG_STOP', 4: 'FAULT_STOP'}


class Log:
    def __init__(self, directory):
        self.path = directory
        directory.mkdir(parents=True)
        self.files = {}
        self.writers = {}
        self.count = Counter()
        self.latest = {}
        self.flags = Counter()
        self.crossings = {}
        self.starts = []
        self.previous = None
        self.wheel_samples = []
        self.motor_times = []
        self.first_timings = {}
        self.io_times = []
        self.commands = []
        self.fast_samples = []
        for key, fields in FIELDS.items():
            file = (directory / (key + '.csv')).open('w', newline='')
            self.files[key] = file
            self.writers[key] = csv.writer(file)
            self.writers[key].writerow(['receipt_s', *fields.split()])
        self.t0 = time.monotonic()

    def record(self, key, values):
        t = time.monotonic() - self.t0
        if len(values) != len(FIELDS[key].split()):
            self.flags['invalid_' + key] += 1
            return
        self.writers[key].writerow([f'{t:.6f}', *values])
        self.count[key] += 1
        self.latest[key] = (t, *values)
        if key == 'fast_timing':
            self.fast_samples.append(values)
        if key == 'timing':
            # A timer can reuse one command. Count only its first observed cycle.
            if values[2] >= 0 and math.isfinite(values[3]):
                self.first_timings.setdefault(tuple(values[:2]), tuple(values[2:7]))
            if math.isfinite(values[5]):
                self.io_times.append(values[5])
        if key == 'pid':
            self.flags['pid_clipped'] += int(values[8] != values[9])
        if key == 'wheel':
            self.wheel_samples.append((t, *values))
        if key != 'motor':
            return
        _, _, cmd, _, _, code, sat, dead = values
        self.flags[CODES.get(code, 'UNKNOWN')] += 1
        self.flags['saturated'] += int(sat == 1)
        self.flags['deadband'] += int(dead == 1)
        self.motor_times.append(t)
        self.commands.append(cmd)
        prev = self.previous
        self.previous = (t, cmd, code)
        if not math.isfinite(cmd):
            return
        # Count only observed transitions from a recent zero command.
        if (cmd and prev and prev[1] == 0 and t - prev[0] <= .05
                and prev[2] in (0, 2)):
            self.starts.append((t, cmd, CODES[prev[2]], *self.context(t)))
        for level in (3, 10, 20, 40, 60, 85):
            if abs(cmd) >= level and level not in self.crossings:
                self.crossings[level] = (t, cmd, *self.context(t))

    def context(self, t):
        state = self.latest.get('state')
        if state and t - state[0] <= .03 and state[4] > 0:
            return state[2], state[3], round(1000 * (t - state[0]), 2)
        return '', '', ''

    def flush(self):
        for file in self.files.values():
            file.flush()

    def finish(self):
        for file in self.files.values():
            file.close()
        with (self.path / 'starts.csv').open('w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow('receipt_s applied_pct from_state angle_deg rate_deg_s state_age_ms'.split())
            writer.writerows(self.starts)
        lines = ['수신 건수 ' + str(dict(self.count)),
                 '모터 출력은 명령값이며 실제 회전이나 전압을 측정한 값이 아닙니다.',
                 '각도는 직전 30ms 이내 수신한 상태값입니다. 시간은 기록 시작 기준입니다.']
        if self.count['pid']:
            kp, ki, kd, target, tau = self.latest['pid'][11:16]
            lines.append(f'Kp={kp} Ki={ki} Kd={kd} 목표={target}° 필터={tau}s')
            lines.append(f"PID 출력 제한 {self.flags['pid_clipped']}/{self.count['pid']}")
        for key in ('state', 'pid', 'command', 'motor'):
            if not self.count[key]:
                lines.append(f'{key} 데이터 없음')
        n = self.count['motor']
        if n:
            for key in ('deadband', 'saturated', 'REVERSAL_WAIT', 'WATCHDOG_STOP', 'FAULT_STOP'):
                lines.append(f'{key}  {self.flags[key]}/{n} ({100*self.flags[key]/n:.1f}%)')
            lines.append(f'0에서 비영 출력으로 전환한 횟수 {len(self.starts)}')
            lines.append('기록 중 절대 출력 기준 첫 관측 시점')
            for level, (t, cmd, angle, rate, age) in self.crossings.items():
                detail = f'{angle:.2f}°, {rate:.2f}°/s, 상태 수신 후 {age}ms' if age != '' else '각도 미확인'
                lines.append(f'{level}% 이상  {t:.4f}s  {cmd:+.2f}%  {detail}')
        if self.fast_samples:
            for label, column in zip(('주기', 'IMU 읽기', 'PD 및 필터', '출력 처리', '읽기 시작~출력 완료'),
                                     zip(*self.fast_samples)):
                samples = sorted(column)
                lines.append(f'{label} ms  p50={samples[len(samples)//2]:.3f} '
                             f'p95={samples[math.ceil(len(samples)*.95)-1]:.3f} '
                             f'max={samples[-1]:.3f} n={len(samples)}')
        if self.count['timing']:
            lines.append(f"수신 시 거부한 명령 누계 {int(self.latest['timing'][8])}")
            lines.append('명령별 첫 관측 주기 기준 (방향 전환 대기 중 0 출력 포함). PWM I/O는 전체 주기 기준.')
            for label, samples in [
                ('전달', [v[0] for v in self.first_timings.values()]),
                ('콜백 처리', [v[1] for v in self.first_timings.values()]),
                ('타이머 대기', [v[2] for v in self.first_timings.values()]),
                ('PWM I/O', self.io_times),
                ('발행~첫 출력 처리 완료', [v[4] for v in self.first_timings.values()]),
            ]:
                if samples:
                    samples.sort()
                    lines.append(f'{label} ms  p50={samples[len(samples)//2]:.3f} '
                                 f'p95={samples[math.ceil(len(samples)*.95)-1]:.3f} '
                                 f'max={samples[-1]:.3f} n={len(samples)}')
        if not self.wheel_samples:
            lines.append('바퀴 속도 데이터 없음. 실제 회전 시작 PWM은 판정할 수 없습니다.')
        else:
            # Require prior standstill and two consecutive moving samples.
            last = {}
            onset = {}
            for t, joint, speed in self.wheel_samples:
                old = last.get(joint)
                if old and t - old[0] <= .1 and abs(speed) >= .1:
                    if abs(old[1]) < .1:
                        onset[joint] = t
                    elif joint in onset:
                        start = onset.pop(joint)
                        idx = bisect_right(self.motor_times, start) - 1
                        pwm = 'PWM 미확인'
                        if idx >= 0 and start - self.motor_times[idx] <= .03:
                            pwm = f'직전 PWM 명령 {self.commands[idx]:+.2f}%'
                        lines.append(f'{joint} 회전 감지(0.1 rad/s 기준) {start:.5f}s  {pwm}')
                else:
                    onset.pop(joint, None)
                last[joint] = (t, speed)
        report = '\n'.join(lines)
        (self.path / 'summary.txt').write_text(report + '\n')
        print(report, '\n저장 위치', self.path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=0, help='0 = Ctrl+C')
    parser.add_argument('--wheel', action='append', default=[], help='joint name in /joint_states')
    parser.add_argument('--pwm-boost', type=float, default=0.0)
    parser.add_argument('--dry-run', default='unknown')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'balance_logs_auto')
    parser.add_argument('--fast', action='store_true')
    args = parser.parse_args()
    if args.fast:
        FIELDS['fast_timing'] = 'period_ms imu_ms compute_ms output_ms sensor_to_output_ms'
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
    log = Log(args.output /
              datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    (log.path / 'run.txt').write_text(f'dry_run={args.dry_run}\npwm_boost={args.pwm_boost}\nROS_DOMAIN_ID={os.environ["ROS_DOMAIN_ID"]}\n')
    if args.fast:
        with (log.path / 'run.txt').open('a') as stream:
            stream.write('controller=balance_fast_node\n')
    log.flush()
    try:
        rclpy.init(args=[])
        node = Node('balance_log')
    except Exception:
        import traceback
        (log.path / 'startup_error.txt').write_text(traceback.format_exc())
        raise
    print('기록 시작', log.path, 'ROS_DOMAIN_ID', os.environ['ROS_DOMAIN_ID'], flush=True)

    def subscribe(kind, topic, callback):
        node.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def state(msg):
        stamp = msg.header.stamp
        v = msg.vector
        log.record('state', [stamp.sec * 10**9 + stamp.nanosec, v.x, v.y, v.z])

    def wheels(msg):
        for name, speed in zip(msg.name, msg.velocity):
            if name in args.wheel or (not args.wheel and 'wheel' in name.lower()):
                if math.isfinite(speed):
                    log.record('wheel', [name, speed])

    if args.fast:
        subscribe(Float64MultiArray, '/balance/fast_timing', lambda m: log.record('fast_timing', m.data))
    subscribe(Vector3Stamped, '/balance/state', state)
    subscribe(Float64MultiArray, '/balance/pid_debug', lambda m: log.record('pid', m.data))
    subscribe(Float64MultiArray, '/balance/motor_debug', lambda m: log.record('motor', m.data))
    subscribe(Float64MultiArray, '/balance/motor_timing', lambda m: log.record('timing', m.data))
    subscribe(Float64, '/motor_cmd', lambda m: log.record('command', [m.data]))
    subscribe(JointState, '/joint_states', wheels)
    node.create_timer(0.5, log.flush)
    node.create_timer(2., lambda: print('누적 수신', dict(log.count), flush=True))
    try:
        while rclpy.ok() and (not args.seconds or time.monotonic() - log.t0 < args.seconds):
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        log.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

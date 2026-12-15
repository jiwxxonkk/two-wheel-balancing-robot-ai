"""Interactive, unloaded wheel threshold measurements. No ROS graph required."""
import argparse
import csv
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
import signal
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/balance_robot'), str(ROOT)]
from hw.limits import MOTOR_MAX_DUTY, STALL_TIMEOUT_S
from balance_robot.motor_node import PWM_ADDRESS, PWM1_CHANNEL, PWM2_CHANNEL, SysfsPWM

LIMIT = min(30, int(100 * MOTOR_MAX_DUTY))
SIDES = {'l': '왼쪽', 'r': '오른쪽'}
MOVING = {'0': '', 'l': 'l', 'r': 'r', 'b': 'lr'}


def interrupt(*_):
    raise KeyboardInterrupt


def ask(prompt, choices):
    while True:
        value = input(prompt + ' (q 종료) > ').strip().lower()
        if value == 'q':
            raise KeyboardInterrupt
        if value in choices:
            return value


def pulse(outputs, direction, boost, duty, sleep=time.sleep):
    """Start from rest, optionally spin up, then observe a constant test level."""
    active, other = outputs if direction == '+' else outputs[::-1]
    try:
        other.set_duty(0)
        if boost:
            active.set_duty(boost)
            sleep(0.6)
        active.set_duty(duty)
        sleep(1.0)
    finally:
        active.set_duty(0)
    sleep(0.6)


def sweep(direction, phase, levels, boost, run, record):
    found = {}
    for duty in levels:
        print(f'\n{direction} {phase}  ' + (f'{boost}% → ' if boost else '') + f'{duty}%')
        while True:
            ask('두 바퀴 완전 정지 확인 후 Enter', [''])
            run(direction, boost, duty)
            result = ask('마지막 1초 끝까지 회전한 바퀴  0 없음 / l 왼쪽 / r 오른쪽 / b 양쪽 / x 재시도',
                         [*MOVING, 'x'])
            if result != 'x':
                break
        moving = MOVING[result]
        record(direction, phase, boost, duty, moving)
        for side in SIDES:
            if (side in moving) == (phase == 'start') and side not in found:
                found[side] = duty
                print(f'{SIDES[side]} {phase} 관측값 {duty}%')
        if len(found) == 2:
            break
    return found


def measure(direction, step, run, record):
    starts = sweep(direction, 'start', range(step, LIMIT + 1, step), 0, run, record)
    if len(starts) != 2:
        print('양쪽 출발을 확인하지 못해 정지 시험 생략')
        return starts, {}
    boost = min(LIMIT, max(starts.values()) + 5)
    print('정지 시험: 처음 0.6초 동안 양쪽이 모두 돌아야 유효함. 아니면 x 또는 q.')
    stops = sweep(direction, 'stop', range(max(starts.values()), -1, -step),
                  boost, run, record)
    return starts, stops


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true', help='실제 PWM 출력')
    parser.add_argument('--step', type=int, choices=[1, 2, 5], default=2)
    args = parser.parse_args()
    if not args.live:
        print('미리보기: PWM 장치 접근 없음. 실제 시험은 --live 옵션으로 시작합니다.')
        for direction in '+-':
            print(direction, '0 →', LIMIT, '% 정지 출발 시험 / 양쪽 출발 확인 후 감속 시험')
        return
    if not sys.stdin.isatty() or STALL_TIMEOUT_S < 1.6:
        raise SystemExit('대화형 터미널과 충분한 시험 시간 한도가 필요합니다.')
    print('balance.launch 종료, 차체 고정, 양쪽 바퀴 공중, 전원 차단 준비. 손을 떼세요.')
    print('각 단계는 Enter로 시작합니다. 구동 중 중단은 Ctrl+C. q는 입력 대기 중에만 동작합니다.')
    ask('준비됐으면 start 입력', ['start'])
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    directory = ROOT / 'balance_logs_auto'
    directory.mkdir(exist_ok=True)
    path = directory / datetime.now().strftime('pwm_%Y%m%d_%H%M%S_%f.csv')
    with ExitStack() as stack:
        outputs = []
        for channel in (PWM1_CHANNEL, PWM2_CHANNEL):
            pwm = SysfsPWM(PWM_ADDRESS, channel)
            stack.callback(pwm.close)
            outputs.append(pwm)
            pwm.set_duty(0)
        log = stack.enter_context(path.open('x', newline=''))
        writer = csv.writer(log)
        writer.writerow(['direction', 'phase', 'boost_pct', 'test_pct', 'left_moving', 'right_moving'])
        print('기록:', path)

        def record(direction, phase, boost, duty, moving):
            writer.writerow([direction, phase, boost, duty, int('l' in moving), int('r' in moving)])
            log.flush()

        def run(direction, boost, duty):
            pulse(outputs, direction, boost, duty)

        for direction in '+-':
            print('정방향 (+)' if direction == '+' else '역방향 (-)')
            starts, stops = measure(direction, args.step, run, record)
            for side, name in SIDES.items():
                print(direction, name, '출발(%)', starts.get(side, '미확인'),
                      '정지(%)', stops.get(side, '미확인'))


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        sys.exit('중단. 바퀴 정지 및 전원 차단을 확인하세요.')
    except (OSError, RuntimeError) as error:
        sys.exit(f'시험 실패: {error}. 전원을 차단하고 PWM 권한 및 다른 실행 노드를 확인하세요.')

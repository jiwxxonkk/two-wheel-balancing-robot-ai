# 단일 노드 PD 비교 실험

기존 4노드 런치는 `balance.launch.py`이며 기준 커밋은 `8dd0247`이다. 새 `balance_fast.launch.py`는 제어 노드 하나와 기록 전용 프로세스를 실행한다. 두 런치가 센서와 PWM, 토픽을 공유하므로 기존 런치와 개별 노드를 먼저 종료한다.

## 실행

워크스페이스에서 최초 설치할 때 다음 명령을 사용한다.

```bash
cd ~/two-wheel-balancing-robot-ai
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select balance_robot
source install/setup.bash
ros2 launch balance_robot balance_fast.launch.py
```

기본 모드에서는 실제 MPU6050을 사용하고 PWM 채널은 열지 않는다. 기존 보정 파일을 읽는다. root 셸에서는 SUDO_USER가 실제 보정 사용자와 일치하는지 확인한다. 출력 확인은 ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1 환경에서 한다.

실제 구동은 PWM 권한과 보정 파일 접근이 가능한 셸에서만 사용한다.

```bash
ros2 launch balance_robot balance_fast.launch.py dry_run:=false
```

시작 후 5초간 출력을 0으로 유지한다. 이후 자동으로 제어가 시작된다. 35° 이상에서는 출력이 정지하며 다시 범위 안으로 들어오면 자동으로 재개된다. 넘어진 차체를 다루기 전에는 모터 전원을 차단한다. 50ms 동안 새 명령이 없으면 별도 스레드가 정지를 시도한다. 프로세스 강제 종료, 운영체제 정지 또는 PWM 쓰기 자체가 멈춘 상황에는 이 소프트웨어 보호만으로 정지를 보장하지 못한다.

## 현재 설정과 초기 비교 조건

`cac3658` 기준 단일 노드는 고정 Kp 4.0, Kd 4.3, D_TAU 0.23초를 사용한다. 모터 출력 한도는 55%, 데드밴드는 4.7%다. 기존 pid_node의 선택적 D 게인 조정은 단일 노드에서 사용하지 않는다. [실험별 설정](../logs/experiments/2026-12-15-control.md)과 [보드 변경 배경](design-history.md)을 참고한다.

### 12월 15일 13시 23분과 29분 비교 당시

- `balance_fast_node.py` 상단의 KP=5.0, KD=1.1, TARGET_DEG=0, D_TAU=0.010, FILTER_TAU=0.49를 사용한다. I항과 가변 게인, PWM 보상은 사용하지 않는다.
- 모터 출력 한도와 데드밴드, 방향 전환 대기는 기존 motor_node.py의 상수를 공유한다. 기준 커밋은 각각 65%, 4%, 20ms다.
- 14바이트 연속 읽기 후 각도와 제어 출력을 계산하고 PWM 처리 후 상태를 발행한다. 관측용 /motor_cmd는 기록하지만 다른 모터 노드를 구동하는 /balance/motor_cmd_stamped는 발행하지 않는다.
- `balance_logs_auto` 아래 run.txt에서 controller와 dry_run을 확인한다. fast_timing.csv에 주기, IMU 읽기, 계산, 출력, 읽기 시작부터 출력 완료까지의 시간이 ms로 기록된다. 첫 주기는 0이며, 기존 분산 제어용 timing.csv는 비어 있다. 200Hz 목표는 period_ms 약 5ms에 해당한다. 모의 구동에는 실제 PWM 쓰기 비용이 포함되지 않는다.
- 손으로 지지한 시간과 실제 자립 시간은 로그만으로 구분할 수 없다. PWM은 실제 바퀴 속도나 이동 거리를 나타내지 않는다.

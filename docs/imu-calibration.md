# MPU6050 수동 영점 보정

AI 워크스페이스에서 `colcon build --symlink-install --packages-select balance_robot`로 빌드하고 새 터미널마다 `source ~/two-wheel-balancing-robot-ai/install/setup.bash`를 적용한다. 기본 ROS 2 환경에 이미 등록했다면 생략한다.

1. 전체 launch를 종료하고 모터 전원을 분리한다. 차체를 수직으로 고정한다.
2. 터미널 1에서 `ros2 run balance_robot imu_node`를 실행한다.
3. 같은 ROS 도메인의 터미널 2에서 일반 사용자로 `ros2 run balance_robot calibration_node`를 실행한다. 약 5초간 움직이지 않고 Saved 로그를 확인한다.
4. 터미널 2에서 `ros2 run balance_robot balance_node`를 실행한다. 별도 터미널에서 `ros2 topic echo /balance/state`로 정지 상태의 x(각도 °), y(각속도 °/s)가 0 근처인지 확인한다.
5. 개별 노드를 모두 종료한 뒤 평소에는 `ros2 launch balance_robot balance.launch.py`를 사용한다. 기본값은 dry_run=true다.

`~/.config/balance_robot/imu_calibration.yaml`에 Y축 바이어스(rad/s)와 수직 오프셋(°)을 저장한다. 장치별 측정값은 Git에 포함하지 않는다. 실패하면 기존 파일을 유지한다. 최소 300개 표본과 연속성, 중력 크기, 흔들림을 검사한다. Y축 바이어스 ±5°/s, 기준각 ±10° 범위는 초기 설정값이며 실제 장치에서 검증이 필요하다. 고정된 기울기나 느린 등속 회전은 자동 판별하기 어려우므로 자세를 직접 확인한다.

첫 실행 전 보정이 필요하다. 파일이 없거나 유효하지 않으면 전체 실행을 중단한다. balance_node는 시작 시 파일을 읽고 첫 가속도 표본으로 현재 자세만 초기화한다. 기존 angle_offset_deg 인수를 지정하면 저장된 각도 대신 그 값을 사용한다. 재보정 후 노드를 재시작한다. 장착 변경이나 온도 변화로 영점이 틀어지면 다시 측정한다.

각 표본의 가속도 크기는 8.5 m/s² 초과, 10.6 m/s² 미만이어야 한다. 5초 평균이 9.80665 m/s²와 0.5 m/s² 넘게 차이 나면 경고와 함께 저장한다. 이 보정은 가속도계 자체의 감도와 축별 오차를 보정하지 않는다. 경고가 나오면 모터 실험 전에 가속도계를 점검한다.

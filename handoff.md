# 인수인계 | 두 바퀴 밸런싱 로봇

2026-12-15 KST 소급 정리함. 코드 기준은 cac3658이며 지속 자립 검증과 학생의 문서 검토가 남아 있음.

## 진행 이력

| 날짜 | 변경과 근거 |
|---|---|
| 12월 14일 | 기존 작업공간에서 D 필터, 출력 제한 및 낙상 방향을 비교함. [실험](logs/experiments/2026-12-14-pd.md) · [논의](docs/meeting-notes/2026-12-14-retro.md) |
| 12월 15일 새벽 | 5cd1ffe와 2413c84에서 [수동 영점 보정](docs/imu-calibration.md)과 가속도 경고를 적용함. PWM 권한 오류와 이전 작업공간 실행 이력을 확인함 |
| 12월 15일 오후 | 8dd0247에 기존 경로를 보존하고 3280abf에 [단일 노드](docs/balance-fast.md)를 추가함. [실험](logs/experiments/2026-12-15-control.md) · [논의](docs/meeting-notes/2026-12-15-retro.md) |
| 12월 15일 저녁 | cac3658에 Kp 4.0, Kd 4.3, D 필터 0.23초, 모터 데드밴드 4.7%를 저장함. 출력 한도는 55%임. 관련 소프트웨어 테스트 33개 통과함 |

[AI 사용 기록](docs/ai-usage.md) · [실행 189건](logs/experiments/run-index.csv) · [작업 규칙](AGENTS.md)

## 환경과 판단 근거

- 초기 Pi의 SSH 접속 문제와 SD 카드 발열로 Jetson Orin Nano를 사용함. 양방향 회전과 PWM 출력은 확인했으나 기존 배선에서 역방향 출력 조절이 복잡해 Pi 4 B로 복귀함. [설계 변경 이력](docs/design-history.md)과 [초기 논의](docs/meeting-notes/early-design-retro.md)를 참고함. 전환일은 미확인임. 이전 Notion 배선을 현재 구성으로 간주하지 않음.
- AI 작업공간 two-wheel-balancing-robot-ai에서 ROS 2 Humble과 balance_robot을 사용함. ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=1임. ros2 pkg prefix balance_robot으로 이전 경로 혼입을 확인함.
- balance.launch.py는 기존 4노드, balance_fast.launch.py는 단일 제어 노드와 기록 프로세스임. 동시에 실행하지 않음. 초기 비교 문서의 게인과 현재 코드 기본값이 다름.
- 정지 영점 확인 후에도 가속도 크기가 약 8.99 m/s²임. 엔코더가 없어 명령 로그로 실제 이동량을 판정할 수 없음. 지지 여부가 불명확한 구간은 자립 성과에서 제외함.

## 다음 작업

1. git fetch origin 후 git status -sb와 git log --oneline cac3658..HEAD로 변경 이력을 확인함.
2. 학생이 AI 사용 기록과 실험 조건을 대조함. 가속도계 편차를 점검하고 현재 장치의 보정 파일과 실행 경로를 확인함.
3. 다음 실험은 실행 전 가설과 판정 기준을 [양식](logs/experiments/TEMPLATE.md)에 기록함. 학생이 실제 실험을 수행하고 영상, 실행 ID, 커밋과 손 지지 구간을 함께 남김.

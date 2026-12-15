# Two-Wheel Self-Balancing Robot 프로젝트 사양서

## 1. 프로젝트 개요

- **프로젝트명:** Two-Wheel Self-Balancing Robot
- **형태:** 2륜 역진자(Inverted Pendulum) 로봇
- **주요 목표**
  - MPU6050 기반 기울기 측정
  - PID 기반 제자리 밸런싱
  - 전진 / 후진 / 좌회전 / 우회전
  - 향후 Bluetooth 원격제어
  - 필요 시 Encoder 기반 속도/위치 제어 확장
  - 필요 시 MCU를 추가하여 실시간 제어 성능 개선

---

## 2. 현재 하드웨어 구성

| 구분 | 현재 사양 | 상태 |
|---|---|---|
| 메인 보드 | Raspberry Pi 3 | 확정 |
| IMU | MPU6050 (GY-521) | 확정 |
| 모터 드라이버 | L298N Dual H-Bridge | 현재 보유 / 사용 예정 |
| 모터 | TT DC Geared Motor × 2 | 확정 |
| 모터 정격 | 3~6V, 200RPM | 확정 |
| Encoder | 없음 | 현재 없음 |
| Wheel | 65mm diameter × 2 | 확정 |
| Battery | 18650 Li-ion × 2 | 확정 |
| Battery Cell | CABICR 18650-2600, 2600mAh | 확인된 사양 |
| RPi용 전원 | 5V 3A USB DC Converter | 확정 |
| 배선 | GPIO Extension Board + Breadboard + Jumper Wire | 사용 예정 |
| 통신 | Raspberry Pi 3 내장 Bluetooth / Wi-Fi | 활용 예정 |

---

## 3. 전체 시스템 구조

```text
                  MPU6050
          Accelerometer + Gyroscope
                     │
                     │ I2C
                     ▼
            ┌─────────────────┐
            │ Raspberry Pi 3  │
            │                 │
            │ Angle Estimate  │
            │       ↓         │
            │      PID        │
            └────────┬────────┘
                     │
              PWM + Direction
                     │
                     ▼
               ┌──────────┐
               │  L298N   │
               └────┬─────┘
                ┌───┴───┐
                ▼       ▼
             Motor A   Motor B
                │       │
             65mm     65mm
             Wheel     Wheel
```

---

## 4. Raspberry Pi GPIO 배선

### 4.1 L298N 연결

```text
Raspberry Pi 3                 L298N

GPIO18 (PWM)  ───────────────> ENA
GPIO17        ───────────────> IN1
GPIO27        ───────────────> IN2

GPIO22        ───────────────> IN3
GPIO23        ───────────────> IN4
GPIO13 (PWM)  ───────────────> ENB

GND           ───────────────> GND
```

### 모터 채널

```text
ENA + IN1 + IN2 → Motor A
ENB + IN3 + IN4 → Motor B
```

> GPIO 번호는 현재 계획 기준이며 실제 구현 전에 코드와 배선도를 한 번 더 대조하는 것을 권장한다.

---

### 4.2 MPU6050 연결

```text
MPU6050         Raspberry Pi 3

VCC   ─────────> 3.3V
GND   ─────────> GND
SDA   ─────────> GPIO2  (SDA)
SCL   ─────────> GPIO3  (SCL)
```

- 통신 방식: **I2C**
- MPU6050은 3축 가속도계 + 3축 자이로를 포함한 6축 IMU이다.

---

## 5. 전원 구성

권장 전원 구조:

```text
                    18650 × 2
                 2S Battery Pack
                       │
             ┌─────────┴─────────┐
             │                   │
             ▼                   ▼
        Motor Driver         DC-DC Converter
           L298N                5V 3A
             │                   │
             ▼                   ▼
        TT Motors          Raspberry Pi 3
```

### 주의사항

- 모터 전원을 Raspberry Pi의 5V 핀에서 직접 공급하지 않는다.
- Raspberry Pi와 모터 드라이버는 **GND를 공통으로 연결**한다.
- 18650 × 2를 직렬로 사용할 경우 **2S 보호회로/BMS 적용을 권장**한다.
- Raspberry Pi에는 안정적인 5V 전원을 공급해야 한다.

---

## 6. 모터 드라이버 평가

### 현재 사용: L298N

#### 장점

- 구하기 쉬움
- 회로가 단순함
- 양방향 DC 모터 제어 가능
- PWM 속도 제어 가능

#### 문제점

1. **발열**
2. **큰 전압 강하(Voltage Drop)**

L298N은 BJT 기반 H-Bridge이므로 모터에 전달되는 실제 전압이 입력 전압보다 상당히 낮아질 수 있다.

예:

```text
5V Motor Supply
      │
      ▼
    L298N
      │
      ├─ 내부 전압 손실
      ▼
약 3V 수준이 모터에 전달될 가능성
```

이로 인해:

- 최대 토크 감소
- 최대 속도 감소
- 저속 PWM 반응 악화
- 밸런싱 복구 순간의 토크 부족 가능

### 향후 교체 후보

- **TB6612FNG**
  - L298N보다 전압 손실과 발열이 적음
  - Self-Balancing Robot 프로젝트에 더 적합

---

## 7. 모터 및 Encoder 평가

### 현재 모터

- TT DC Geared Motor
- 3~6V
- 200RPM
- Encoder 없음
- Wheel diameter: 65mm

65mm 휠과 200RPM 모터의 이론상 무부하 선속도:

```text
약 0.68 m/s
```

실제 속도는 부하, 전원, 모터 드라이버 전압 강하 등에 따라 낮아진다.

### Encoder 없음의 영향

#### 가능한 것

- MPU6050 기반 제자리 밸런싱
- 단순 전진/후진 명령
- 단순 회전

#### 어려운 것

- 정확한 속도 유지
- 정확한 이동거리 측정
- 제자리 위치 유지
- 좌우 모터 속도 차이 정밀 보정
- 안정적인 상위 이동제어

### 향후 개선

Encoder 모터 적용 시:

```text
Position PID
     ↓
Velocity Target
     ↓
Velocity PID
     ↓
Angle Target
     ↓
Balance PID
     ↓
Motor Output
```

와 같은 Cascaded PID 구조로 발전 가능하다.

---

## 8. 제어 구조

### 8.1 1차 목표

```text
MPU6050
   ↓
Angle Estimation
   ↓
Balance PID
   ↓
PWM
   ↓
Motor
```

### 8.2 자세 추정

가속도계와 자이로 값을 함께 사용한다.

권장 방식:

- Complementary Filter
- Kalman Filter
- MPU6050 DLPF 활용

초기 구현에서는 **Complementary Filter**가 구현 난이도와 성능의 균형이 좋다.

---

## 9. Raspberry Pi 기반 실시간 제어 관련 고려사항

Raspberry Pi 3는 Linux 기반이므로 MCU처럼 완전한 실시간 동작을 보장하지 않는다.

예를 들어 목표 제어주기가 100Hz라면:

```text
Target Period = 10ms

실제 예시:
9.8 ms
10.1 ms
9.9 ms
17.5 ms  ← Linux Scheduling Jitter
10.0 ms
```

### 현재 방향

- 초기에는 **Raspberry Pi 3 단독**으로 PID 구현
- 실제 제어주기와 jitter를 측정
- 문제가 크면 MCU 추가 검토

### 향후 MCU 구조

```text
             Raspberry Pi 3
         High-Level Controller
    Bluetooth / UI / Commands
                  │
             UART / I2C
                  │
                  ▼
                 MCU
          Real-Time Control
                  │
       MPU6050 → PID → Motor
```

---

## 10. 프레임 구조

### 현재 설계 방향

- **3층 구조**
- 각 층은 M3 Spacer로 연결
- 최종 재료는 **3T 자작합판**을 우선 추천
- 기존에 보유한 포맥스/판재도 시제품용으로 사용 가능

### 권장 판 크기

| 층 | 권장 크기 |
|---|---|
| 1층 | 약 120 × 100 × 3mm |
| 2층 | 약 120 × 100 × 3mm |
| 3층 | 약 100~120 × 80~100 × 3mm |

전체 치수는 부품 배치에 따라 조정 가능하다.

---

## 11. 프레임 재료 비교

### 11.1 3T 자작합판

- 두께: 3mm
- 장점
  - 가벼움
  - 강성 좋음
  - 충격에 비교적 강함
  - M3 볼트 체결에 적합
  - 직접 절단 및 드릴 가공 가능
- 현재 가장 추천하는 재료

### 11.2 MDF

- 목재 섬유 압축 소재
- 자작합판보다 무거운 편
- 얇은 MDF는 충격 및 볼트 구멍 주변 손상에 상대적으로 취약
- Self-Balancing Robot에는 자작합판보다 우선순위가 낮음

### 11.3 5T 포맥스

- 가공 매우 쉬움
- 커터칼로 절단 가능
- 5mm 두께라면 현재 로봇 크기에서는 사용 가능
- 자작합판보다 강성 및 체결부 내구성이 떨어짐
- M3 체결 시 와셔 사용 권장

### 11.4 10T 판재 / 포맥스 계열

- 강성은 충분 이상
- 프레임 층판으로는 지나치게 두꺼울 수 있음
- 불필요한 질량 증가
- 이미 보유 중이라면 하단 베이스 또는 보강재로 사용 가능
- 새로 구매한다면 3T 자작합판을 우선 추천

---

## 12. 기존 보유 판재

현재 언급된 보유 재료:

- 500 × 50 × 5mm 포맥스
- 500 × 60 × 10mm 판재
- 300 × 60 × 10mm 판재

이 재료들로도 프레임 제작은 가능하지만 통판 규격이 아니라 조합이 필요하다.

예:

```text
5T 포맥스
120 × 50 두 장 결합
        ↓
120 × 100 층판 구성
```

```text
10T 판재
120 × 60 두 장 결합
        ↓
120 × 120 하부 베이스 구성
```

이미 보유한 재료를 반드시 활용해야 하는 상황이 아니라면, 구조 통일성과 무게 절감을 위해 **3T 자작합판 신규 구매가 더 적합**하다.

---

## 13. M3 Spacer 및 체결부

### 기본 구성

- M3 Spacer
- M3 Bolt
- M3 Nut
- M3 Washer

### 3층 구조에서 필요한 Spacer

```text
3층
────────────
 Spacer × 4
────────────
2층
────────────
 Spacer × 4
────────────
1층
```

최소:

```text
4개 × 2구간 = 8개 / 로봇
```

5대 제작 시:

```text
8 × 5 = 40개
```

여유분 포함 약 **50개 구매**가 적절하다.

### Spacer 길이

후보:

- 30mm
- 40mm
- 50mm

현재는 **30~50mm 범위에서 실제 부품 높이에 맞춰 최종 결정**하는 것이 좋다.

---

## 14. 부품 배치안

현재 가장 적절한 배치 후보:

```text
               3층
        ┌──────────────┐
        │ 확장부품     │
        │ 기타 회로    │
        └──────────────┘
              │
          M3 Spacer
              │

               2층
        ┌──────────────┐
        │ Raspberry Pi │
        └──────────────┘
              │
          M3 Spacer
              │

               1층
        ┌──────────────┐
        │ 18650 × 2    │
        │              │
        │ MPU6050      │
        └──────────────┘
        │ L298N/TB6612 │  ← 판 아래쪽
        └──────────────┘

          Motor     Motor
            O───────O
```

---

## 15. MPU6050 위치

센서 위치는 너무 높거나 너무 낮으면 각각 다른 문제가 생길 수 있다.

### 센서가 회전축에서 너무 멀 경우

로봇이 회전할 때 센서 위치에 따라 선형가속도가 증가한다.

```text
a ≈ α × r
```

- `α`: 각가속도
- `r`: 회전축에서 센서까지 거리

따라서 센서가 높을수록 가속도계 값에 회전 운동의 영향이 크게 섞일 수 있다.

### 센서가 모터에 너무 가까울 경우

- TT모터 기어 진동
- 프레임 진동
- PWM 스위칭 노이즈
- 전원 노이즈

등의 영향을 받을 수 있다.

### 권장 위치

- 1층 위쪽
- 좌우 중심선 근처
- 바퀴축과 지나치게 멀지 않은 위치
- 모터와 직접 접촉하지 않는 위치
- 대략 바퀴축에서 수직으로 약 20~50mm 범위를 우선 검토

센서 고정은 지나치게 푹신한 재료보다 **단단하게 고정하되 얇은 고무/양면테이프로 고주파 진동만 완화**하는 것이 적절하다.

---

## 16. 예상 프레임 BOM — 5대 공동 제작

가정:

- 3층
- 3T 자작합판
- M3 Spacer 8개/대
- TT Motor Bracket 2개/대

### 필요 수량

| 부품 | 1대 | 5대 |
|---|---:|---:|
| 3T 자작합판 층판 | 3장 | 15장 |
| M3 Spacer | 8개 | 40개 |
| M3 Bolt | 약 12~20개 | 약 60~100개 |
| M3 Washer | 약 12~20개 | 약 60~100개 |
| TT Motor Bracket | 2개 | 10개 |

여유분까지 고려하면:

- Spacer: 약 50개
- Bolt/Nut/Washer: 100개 단위 구매 권장

5명이 공동 구매할 경우 낱개보다 단가와 배송비를 줄일 수 있다.

---

## 17. 현재 스펙 적합도 평가

### 목표: 제자리 Self-Balancing

| 항목 | 평가 |
|---|---|
| Raspberry Pi 3 | 적합 |
| MPU6050 | 매우 적합 |
| L298N | 사용 가능, 개선 권장 |
| TT 200RPM Motor | 사용 가능 |
| Encoder 없음 | 제자리 밸런싱에는 가능 |
| 65mm Wheel | 적합 |
| 18650 × 2 | 적합 |
| 5V 3A Converter | RPi용으로 적합 |
| 3T 자작합판 | 적합 |
| M3 Spacer 3층 구조 | 적합 |

**종합 평가: 약 8/10**

---

### 목표: 안정적인 이동/속도/위치 제어

현재 약점:

1. Encoder 없음
2. L298N 전압 강하
3. Linux Scheduling Jitter

**종합 평가: 약 5.5~6/10**

### 개선 시

```text
L298N
   ↓
TB6612FNG

Encoder 없는 TT Motor
   ↓
Encoder Geared Motor
```

적합도는 크게 상승할 것으로 예상된다.

---

## 18. 권장 개발 순서

### Step 1. 센서 읽기

- MPU6050 I2C 통신
- Accelerometer / Gyroscope 데이터 확인

### Step 2. 자세 추정

- Gyro bias 보정
- Complementary Filter 구현
- Pitch angle 출력 확인

### Step 3. 모터 단독 제어

- L298N Direction 제어
- PWM 출력 테스트
- 좌우 모터 방향 확인

### Step 4. Balance PID

- P 제어부터 시작
- PD 튜닝
- 필요 시 I 추가
- 제자리 밸런싱 구현

### Step 5. Linux Timing 분석

- 제어주기 측정
- 평균 주기
- 최대/최소 주기
- Scheduling jitter 기록

### Step 6. 이동 제어

현재 Encoder 없는 모터로 단순 전후진/회전을 먼저 시험한다.

### Step 7. Encoder 확장

Encoder Motor로 교체 후:

- Wheel Velocity
- Wheel Position
- 좌우 속도 차이

를 피드백으로 사용한다.

### Step 8. 필요 시 MCU 추가

Linux jitter가 실제 성능 병목으로 확인되면:

- MCU가 실시간 Balance Control 담당
- Raspberry Pi는 Bluetooth / UI / High-Level Control 담당

---

## 19. 현재 결론

현재 프로젝트는 다음 구성으로 **1차 Self-Balancing 구현을 시작하기에 충분한 상태**이다.

```text
Raspberry Pi 3
+
MPU6050
+
L298N
+
3~6V 200RPM TT Motor × 2
+
65mm Wheel × 2
+
18650 × 2
+
5V 3A Converter
+
3T Birch Plywood 3-Layer Frame
+
M3 Spacer
```

다만 최종적으로 **안정적인 이동제어 및 위치제어**까지 목표로 한다면 다음 두 항목을 우선 개선하는 것이 좋다.

1. **Encoder가 있는 모터로 교체**
2. **L298N → TB6612FNG 등 저손실 모터 드라이버로 교체**

Raspberry Pi 3 단독 PID로 먼저 구현하고, 실제 Linux Scheduling Jitter를 측정한 뒤 필요 시 MCU를 추가하는 방식이 프로젝트의 기술적 완성도와 학습 효과 모두에서 적절하다.

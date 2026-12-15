# Term Project - Two wheel balancing robot

[two_wheel_balancing_robot_ws.zip](Term%20Project%20-%20Two%20wheel%20balancing%20robot/two_wheel_balancing_robot_ws.zip)

### **노드 실행 방법**

**터미널 1 — IMU 센서 데이터 수집**

```
sudo -s
source /opt/ros/humble/setup.bash
source /home/jiwon/two_wheel_balancing_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

ros2 run balance_robot imu_node
```

**터미널 2 — 자세 및 기울기 추정**

```
sudo -s
source /opt/ros/humble/setup.bash
source /home/jiwon/two_wheel_balancing_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 run balance_robot balance_node
```

초기 센서 보정 중에는 로봇을 움직이지 말 것

**터미널 3 — PID 제어**

```
sudo -s
source /opt/ros/humble/setup.bash
source /home/jiwon/two_wheel_balancing_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 run balance_robot pid_node
```

**터미널 4 — 실제 PWM 출력**

```
sudo -s
source /opt/ros/humble/setup.bash
source /home/jiwon/two_wheel_balancing_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 run balance_robot motor_node --ros-args -p dry_run:=false
```

- ~~12/11 부품연결 수정 [재부팅 시 해야할 것]~~
    
    그러면 **재부팅 이후 GPIO 초기화 및 PWM 통합 출력 테스트까지 성공**했어. 재부팅 직후 발생했던 PWM 초기화 오류도 수정된 코드로 해결됐어.
    
    ## **1. 현재 확정된 제어 방식**
    
    | Nano Physical Pin | 연결 예정 | 제어 방식 |
    | --- | --- | --- |
    | 32 | M1A | sysfs Hardware PWM |
    | 36 | M1B | Jetson.GPIO |
    | 33 | M2A | sysfs Hardware PWM |
    | 29 | M2B | Jetson.GPIO |
    | 39 | GND | 공통 접지 |
    
    앞으로 재부팅할 때는 GPIO를 사용하기 전에 다음 명령어를 실행해야 해.
    
    ```
    sudo bash ~/gpio_init.sh
    ```
    

<aside>

하드웨어 스펙

1. 배터리
    
    18650 Li-ion 3개 직렬 (3S)
    정격 10.8V, 완충 12.6V, 용량은 3050mAh 
    
2. 모터
    
    JGB37-520
    정격전압 12V, 정격속도 200RPM
    
3. 모터드라이버
    
    MDD3A
    입력전압 4~16V, 채널당 연속 3A, 피크 5A(<5초)
    3S 배터리 10.8~12.6V 사용가능
    
4. 자이로센서
    
    MPU6050
    Raspberry Pi와 I²C, 현재 3.3V로 사용
    
5. 컨버터
    
    5V / 3A USB DC Step-down converter
    
6. 바퀴
    
    지름 65mm 
    
</aside>

### [프레임 제작]

- 1차 설계안 (10/1)
    
    주어진 합판 크기: 20cm x 10cm
    
    https://www.coupang.com/vp/products/6530866789?itemId=14504478006&vendorItemId=81747461367&sourceType=srp_product_ads&clickEventId=78d9bf90-be0b-11f1-9b2c-9b297bf9d210&clickEventId=78d9bf90-be0b-11f1-9b2c-9b297bf9d210&korePlacement=15&korePlacement=15&koreSubPlacement=1&koreSubPlacement=1&q=%EC%95%84%ED%81%AC%EB%A6%B4%ED%8C%90+10cm&searchId=dc06fa142476403&searchRank=0&traceId=muqh81n7
    
    아크릴판 재단까지 해주는 링크
    
    바퀴 지름: 65mm
    
    층수: 3층
    
    | 항목 | 추천 치수 |
    | --- | --- |
    | 바퀴 중심 간 거리 | 160mm |
    | 프레임 가로 (바퀴-바퀴) | 120mm |
    | 프레임 세로 | 100mm |
    | 바퀴 중심에서 최상단까지 높이 | 160mm |
- 2차 설계안 (10/6)
    
    ![image.png](Term%20Project%20-%20Two%20wheel%20balancing%20robot/image.png)
    
    [two_wheel_self_balancing_robot_spec.md](Term%20Project%20-%20Two%20wheel%20balancing%20robot/two_wheel_self_balancing_robot_spec.md)
    
- 3차 설계안 (11/5)
    
    ![image (2).png](Term%20Project%20-%20Two%20wheel%20balancing%20robot/image_(2).png)
    

### [센서 연결]

- ~ 12/11
    1. 배터리 - 모터드라이버
    2. 배터리 - 컨버터 ~~→ **배터리 - 레귤레이터 (LTC3780)**~~
        
        ```
        배터리 +
           ├──→ 모터드라이버 VB+
           └──→ Step-down 컨버터 IN+
        
        배터리 -
           ├──→ 모터드라이버 VB-
           └──→ Step-down 컨버터 IN-
        ```
        
        ```jsx
        LTC3780 입력  ← 배터리
        LTC3780 출력  → 12.0V로 조정
        ```
        
        멀티미터로 위 설정을 맞춘 뒤,
        
        ```
        배터리 +
           ├──→ 모터드라이버 VB+
           └──→ 레귤레이터 IN+
        
        배터리 -
           ├──→ 모터드라이버 VB-
           └──→ 레귤레이터 IN-
        ```
        
    3. 모터드라이버 - 모터
        
        ```
        모터 1
        빨간선 → M1A
        검정선 → M1B
        
        모터 2
        빨간선 → M2A
        검정선 → M2B
        ```
        
    4. ~~컨버터 - 라파이~~
        
        ```
        18650 배터리 3개 직렬
        정격 7.2V / 완충 8.4V
                │
                ├────────→ MDD3A (모터드라이버) → 모터 2개
                │
                └────────→ 레귤레이터
                                 │
                             12.0V로 변환
                                 │
                                 ▼
        	                  Jetson Orin Nano
        ```
        
    5. ~~MPU6050 (자이로센서) - Jetson Orin Nano~~
        
        ```
        MPU6050 VCC → 아래쪽 줄 1번째 핀   = Pin 1
        MPU6050 SDA → 아래쪽 줄 2번째 핀   = Pin 3
        MPU6050 SCL → 아래쪽 줄 3번째 핀   = Pin 5
        MPU6050 GND → 위쪽 줄 3번째 핀     = Pin 6
        ```
        
    6. 모터드라이버 - 나노보드
        
        
        | MDD3A 제어 핀 | Nano |
        | --- | --- |
        | `M1A` | 물리 Pin 32 (PWM 가능) |
        | `M1B` | 물리 Pin 36 (일반 GPIO) |
        | `M2A` | 물리 Pin 33 (PWM 가능) |
        | `M2B` | 물리 Pin 29 (일반 GPIO) |
        | `GND` | Pin 39  |
        - PCA9685 추가하기
            
            ![image.png](Term%20Project%20-%20Two%20wheel%20balancing%20robot/image%201.png)
            
            Orin Nano 내부에는 PWM 컨트롤러가 여러 개 있지만, 40핀 헤더에서 실제 사용하려면 pinmux 설정이 필요하고 Jetson.GPIO가 아무 GPIO를 PWM으로 바꿔주는 건 아니다. 현재 배선 그대로 쓸 수 있는 **저출력 안전 테스트 코드를 만들어서 그걸로 M1/M2 각각 방향만 확인하고, 밸런싱 제어에 충분한지 판단하기.**
            
            PCA9685가 **모터에 전력을 공급하는 게 아니라**, MDD3A에 PWM 제어 신호만 보내는 것.
            
            ---
            
            추가 전 배선 그대로 확인 (11/21)
            
            현재 배선:
            
            ```
            M1A → Pin 32   (PWM 가능)
            M1B → Pin 36   (일반 GPIO)
            
            M2A → Pin 33   (PWM 가능)
            M2B → Pin 38   (일반 GPIO)
            
            GND → Pin 39
            ```
            
            이 상태에서 오늘 확인할 수 있는 건:
            
            ```
            정방향
            M1A = PWM
            M1B = LOW
            
            M2A = PWM
            M2B = LOW
            ```
            
            이라서 **정방향 속도 제어 테스트는 정상적으로 가능.**
            
            반대 방향은:
            
            ```
            M1A = LOW
            M1B = HIGH
            
            M2A = LOW
            M2B = HIGH
            ```
            
            처럼 만들어서 **역회전 자체는 확인 가능**하지만, Pin 36/38이 PWM 핀이 아니기 때문에 역방향 속도를 `10%, 30%, 50%`처럼 세밀하게 조절하는 건 현재 구조에서는 어렵다는 제한
            
        - PCA9685를 실제로 쓰기 전에 MDD3A의 허용 PWM 주파수와 PCA9685의 최대 PWM 주파수가 충분한지 확인
            
            확인은 사실 두 데이터시트만 비교하면 돼. 지금 확인해보면 결론도 꽤 명확해.
            
            MDD3A는 PWM 입력을 최대 20 kHz까지 받을 수 있어. 즉 “PWM 주파수 허용 범위” 자체는 꽤 넓어. [Cytron Technologies](https://www.cytron.io/c-dc-motor/c-motor-driver/p-3amp-4v-16v-dc-motor-driver-2-channels?utm_source=chatgpt.com)
            
            반면 PCA9685는 내부 PWM 주파수가 약 24 Hz ~ 1526 Hz까지야. 최대가 약 1.526 kHz야. [NXP](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf?112=&utm_source=chatgpt.com)
            
            그래서 주파수 호환성만 보면:
            
            ```
            PCA9685 최대 PWM ≈ 1.5 kHz
            MDD3A 허용 PWM ≤ 20 kHz
            ```
            
            이므로,
            
            ```
            1.5 kHz < 20 kHz
            ```
            
            라서 **MDD3A가 PCA9685의 PWM을 받아들이는 것 자체는 문제없어.**
            
            다만 우리가 진짜 확인해야 하는 건 “받아들이냐”뿐만 아니라 **밸런싱 로봇 제어에 충분히 빠르냐**야.
            
            여기서 두 주기를 구분해야 해.
            
            ```
            제어 주기
            = PID를 얼마나 자주 계산하는가
            
            PWM 주기
            = 모터에 전압을 얼마나 빠르게 ON/OFF 하는가
            ```
            
            예를 들어 네 PID가 100 Hz면:
            
            ```
            10 ms마다 새 motor_cmd 계산
            ```
            
            을 해.
            
            PCA9685를 1.5 kHz 정도로 설정하면 PWM 한 주기는:
            
            \[
            T=\frac{1}{1526}
            \]
            
            약:
            
            \[
            0.000655s = 0.655ms
            \]
            
            야.
            
            즉 PID가 한 번 계산되는 10 ms 동안 PWM은 대략:
            
            \[
            10 / 0.655 \approx 15
            \]
            
            번 반복돼.
            
            그래서:
            
            ```
            PID 100 Hz
            ↓
            10 ms마다 새로운 출력 명령
            
            PCA9685 약 1.5 kHz
            ↓
            그 10 ms 동안 PWM 약 15번 반복
            ```
            
            이 정도면 “제어 명령을 표현하지 못할 정도로 느리다”는 수준은 아니야.
            
            다만 DC 모터 PWM은 보통 수 kHz~수십 kHz를 많이 쓰고, 20 kHz 근처를 쓰면 가청 주파수(사람에게 들리는 영역) 밖으로 올릴 수 있어. PCA9685의 1.5 kHz는 이보다 낮아서 모터에서 윙윙거리는 소리가 더 날 수 있고, 전류 리플(전류가 PWM에 따라 출렁이는 정도)도 커질 수 있어.
            
            그래서 내 판단은 이거야.
            
            ```
            PCA9685 + MDD3A
            → 전기적으로 사용 가능
            → 양방향 PWM 제어 가능
            → 100 Hz 정도의 밸런싱 PID에도 시도할 만함
            
            하지만
            → 최적의 모터 PWM 방식은 아님
            → 최대 1.5 kHz라 모터 소음/전류 리플 측면에서는 불리함
            ```
            
            즉 PCA9685를 “쓰면 안 되는 조합”은 아니야. 오히려 네 Jetson에서 PWM 4채널이 필요한 상황에서는 충분히 현실적인 우회 방법이야.
            
            그리고 실제로 쓸 때는 PCA9685를 기본 50~200 Hz 같은 서보용 설정으로 쓰면 안 되고, 가능한 한 높은 쪽인 대략 `1 kHz ~ 1.5 kHz`로 설정하는 게 좋아. PCA9685는 prescaler(내부 클럭을 나눠 PWM 주파수를 결정하는 값)로 이 주파수를 설정해. 데이터시트상 최대는 `PRE_SCALE = 3`일 때 약 1526 Hz야. [NXP](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf?utm_source=chatgpt.com)
            
            그래서 나중에 PCA9685를 가져오면 실험 순서는 이렇게 잡으면 돼.
            
            ```
            PCA9685 → 1.0~1.5 kHz 설정
            ↓
            MDD3A 입력
            ↓
            모터 무부하 테스트
            ↓
            10%, 20%, 30% duty 변화 확인
            ↓
            정/역방향 모두 같은 방식으로 속도 변화 확인
            ↓
            그 다음 PID 연결
            ```
            
            현재 단계에서는 PCA9685가 없으니까, 오늘은 지금 Jetson 직결 상태로 모터가 실제로 반응하는지만 확인하고 넘어가는 게 맞아.
            
        - PCA9685 - Nano, PCA9685 - 모터드라이버 연결
            1. PCA9685 - 나노
                
                VCC → Jetson Pin 17 (3.3V)
                SDA → Jetson Pin 27
                SCL → Jetson Pin 28
                GND → Jetson Pin 9
                OE  → Jetson Pin 14(GND)
                
            2. PCA9685 - 모터드라이버
                
                PCA9685 CH0 Signal → MDD3A M1A
                PCA9685 CH1 Signal → MDD3A M1B
                PCA9685 CH2 Signal → MDD3A M2A
                PCA9685 CH3 Signal → MDD3A M2B
                
        - PCA9685 - Nano, Nano - MPU6080 공통 핀 연결
            
            ### **1. PCA9685 ↔ Nano**
            
            | PCA9685 | Nano 핀 번호 | 역할 |
            | --- | --- | --- |
            | VCC | 17번 | 3.3V 전원 |
            | GND | 9번 | GND |
            | SDA | **3번** | I²C 데이터 |
            | SCL | **5번** | I²C 클럭 |
            | OE | 14번 | GND, PWM 출력 활성화 |
            | V+ | 연결 X | 외부 부하 전원 |
            
            ### **2. MPU6050 ↔ Nano**
            
            | MPU6050 | Nano 핀 번호 | 역할 |
            | --- | --- | --- |
            | VCC | 1번 | 3.3V 전원 |
            | GND | 6번 | GND |
            | SDA | **3번** | I²C 데이터 |
            | SCL | **5번** | I²C 클럭 |
            | 나머지 핀 | 연결 X | 사용하지 않음 |
        
- 12/11~ 수정
    
    

### [소프트웨어 설계]

1. 센서 측정 오차 보정 (캘리브레이션): MPU6050의 측정 오차 보정
2. Complementary Filter: 가속도계와 자이로스코프 데이터 융합해 기울기 추정
3. PID 기반 자세 제어: 목표 기울기와 실제 기울기의 오차를 계산해 모터 출력 결정
4. 전진, 후진 및 회전 제어: 목표 속도에 따라 로봇의 기울기 목표값 변경, 양쪽 모터의 출력 차이 이용해 회전
5. 스마트폰 원격 제어

---

- ~~1차 테스트: 배터리 → 모터드라이버 → 모터~~
    
    배터리 전압 멀티미터로 확인 → 10.8V~12.6V 이면 정상
    
    바퀴를 공중에 띄운 상태로 MDD3A에 있는 **수동 테스트 버튼을 통해 모터 구동**
    
    예상 동작:
    
    ```python
    Motor 1 버튼 A → 모터 1 한 방향 회전
    Motor 1 버튼 B → 모터 1 반대 방향 회전
    
    Motor 2 버튼 A → 모터 2 한 방향 회전
    Motor 2 버튼 B → 모터 2 반대 방향 회전
    ```
    
- 2차 테스트: 라파이 → 모터드라이버 제어입력 → ROS로 모터 구동
    
    ~~라즈베리파이에 ROS 설치 필요~~
    
    **~~Raspberry Pi 3~~ → Ubuntu Server 24.04 64-bit → ROS2 Jazzy `ros-base`**
    
    ROS와 라파이의 역할
    
    ```python
    Nvidia Jetson Orin Nano
    - MPU6050 읽기
    - 자세 추정
    - PID
    - MDD3A 제어
    - 실제 실시간 제어
    
    Ubuntu 노트북
    - 코드 작성
    - SSH 접속
    - ROS 토픽 확인
    - rqt_graph
    - 그래프 확인
    - AI 학습
    ```
    
    ROS node 설계
    
    ```jsx
    imu_node
    → MPU6050 읽기
    → 각가속도/자이로 데이터 publish
    
    balance_node
    → IMU 데이터 받아서
    → 각도 계산
    → PID 계산
    
    motor_node
    → PID 출력 받아서
    → MDD3A PWM/방향 제어
    ```
    
- 3차 테스트: 인공지능 사용
    
    ```python
    MPU6050
       ↓
    현재 각도/각속도
       ↓
    PID
       ↓
    기본 모터 출력
       ↓
    AI
       ↓
    출력 보정
       ↓
    MDD3A
    ```
    
    개발 순서
    
    1. 기존 제어 완성
    2. 데이터 수집
    3. AI 학습용 데이터 만들기
    4. PC에서 모델 학습
        
        라파이에서 직접 학습시키기보다는 노트북에서 Python + PyTorch/TensorFlow로 작은 신경망 학습시키는 것 추천
        
    5. 학습된 모델을 라파이로 옮김
    6. ROS에 넣기
        
        ```python
        /imu/data
            ↓
        balance_node
            ↓
        PID output
            ↓
        ai_compensation_node
            ↓
        /motor_cmd
            ↓
        motor_node
        ```
        

### AI 코딩 에이전트 & Git 관리

https://yongsoojoo.github.io/esd2026-agent-workflow/index.html

```python
Kiro 세션 시작
↓
AGENTS.md + handoff.md 읽기
↓
계획 보고
↓
네 승인
↓
AI가 코드/진단 제안
↓
네가 실제 하드웨어 실험
↓
측정값 전달
↓
AI가 분석
↓
네가 결과 승인
↓
회의록 + handoff + ai-usage
↓
git commit + push
```
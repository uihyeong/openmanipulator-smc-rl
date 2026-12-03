# 9차 인수인계 (우분투 Claude Code용)

이 레포를 우분투에서 clone 한다. 이 파일 이름이 `CLAUDE.md`라서 레포 폴더에서 `claude`를 켜면 자동으로 읽힌다. 윈도우 PC의 원본 폴더는 `w9_ubuntu/`다.

작성: 2026-11-30, 윈도우 PC의 Claude Code 세션에서 정리.

## 1. 프로젝트 한 줄 요약

- 과제: OpenMANIPULATOR-X 로봇팔에서 PID, CTC, SMC(슬라이딩모드 제어)를 비교하고 강화학습으로 SMC 게인을 물체 무게에 맞게 조절한다. 세종창의학기제 2026-2 과제.
- 1∼8차는 모두 MATLAB 시뮬레이션이었다. 9∼10차는 실제 로봇이다.
- 최종 마감은 2026-12-11(금) 16:59이고 늦게 내면 받지 않는다. 9차 보고서 기간은 26.11.30 ∼ 26.12.04, 작성일은 12월 4일이다.

## 2. 지금까지 결과 (9차 비교 기준)

- 목표 궤적: 3초짜리 5차 다항식이다. 시작 자세에서 관절 변화량은 [0.8, 0.4, -0.5, 0.6] rad(약 45.8°, 22.9°, -28.6°, 34.4°)이다.
- 외란 30%에서 평균 각도 오차 (7차, 시뮬레이션):

| 제어기 | 0 g | 100 g | 200 g |
|---|---|---|---|
| PID (중력 보상 + 관절별 게인) | 0.59° | 1.03° | 1.79° |
| SMC | 0.16° | 0.64° | 1.24° |

- 외란이 있는 9개 조건 모두에서 SMC 오차는 PID보다 27∼72% 작았다. 토크 떨림은 SMC가 1.6배 컸다.
- 오차는 대부분 손목(J4)에서 나온다. 원인은 제어기가 물체 무게를 모르는 데 있다.
- 8차: 강화학습이 SMC 게인을 고르게 하자 고정 게인보다 100 g에서 오차가 20%, 200 g에서 40% 줄었다. 0 g에서는 11% 커졌다.
- 시뮬레이션 제어 주기는 0.01초다(논문 설정이자 ROBOTIS 기본값). 실제로 가능한지는 아직 모른다. 9차에서 처음 잰다.

## 3. 9차 계획 (8차 보고서 "내주 계획"에 적은 그대로, 보수적으로 잡음)

모터에 힘을 직접 주는 방식은 계산이 틀리면 로봇이 크게 튈 수 있다. 그래서 낮은 힘부터 한 단계씩 진행한다.

1. 컴퓨터와 로봇을 ROS 2로 연결하고 제조사 위치 제어로 정상적으로 움직이는지 확인한다.
2. 모터가 위치 대신 힘(토크) 명령을 받도록 바꾸고 최대 힘을 낮게 제한한다. 실제로 몇 초 간격으로 힘을 바꿀 수 있는지 재서 0.01초가 가능한지 확인한다.
3. 중력을 버틸 만큼의 힘만 줘서 자세가 유지되는지 본다. 유지되면 힘 계산이 맞다는 뜻이다. 여기까지 되면 느린 움직임으로 PID를 먼저 돌려 본다.

PID와 SMC의 실제 로봇 비교는 10차에 한다.

## 4. 쓸 환경: 캡스톤 설정 재사용

레포: https://github.com/uihyeong/elevator-button-robot (README "설치" 절)

- Ubuntu 22.04, ROS 2 Humble, Python 3.10
- OpenMANIPULATOR-X, U2D2, 12 V 전원
- `~/colcon_ws/src`에 ROBOTIS 패키지 4개(humble 브랜치): DynamixelSDK, open_manipulator, dynamixel_hardware_interface, dynamixel_interfaces
- 위치 제어 실행: `ros2 launch open_manipulator_x_bringup hardware.launch.py`
- 재사용할 코드:
  - `nodes/real_robot/arm_elevator.py`: `/arm_controller/follow_joint_trajectory` 액션으로 관절 목표각을 보낸다. `/joint_states`가 안 들어오면 이동을 멈추는 안전장치가 있다. 시작 자세로 옮기는 부분만 떼어 쓴다.
  - `nodes/real_robot/fsr_effort_logger.py`: `/joint_states`의 위치와 effort를 CSV로 남기는 틀이다.
- 9차에 쓰지 않는 것: 카메라(D435), YOLO, Isaac Sim, MoveIt 패치
- 캡스톤 코드는 위치 명령만 썼다. 토크(전류) 명령 코드는 없어서 새로 만들어야 한다.

## 5. 단계별 절차

### ① 위치 제어 연결

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/local_setup.bash
ros2 pkg list | grep -E "open_manipulator|dynamixel"
ros2 launch open_manipulator_x_bringup hardware.launch.py      # 터미널 1
ros2 topic hz /joint_states                                    # 터미널 2
ros2 topic echo /joint_states --once
ros2 param get /controller_manager update_rate                 # humble 기본 제어 주기 (보고서 근거)
cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer           # 1이 아니면 주기가 16 ms 근처에 묶일 수 있음
```

- 포트 이름(`ttyUSB0`)은 `ls /dev/ttyUSB*`로 확인한다.
- 할 일: 팔을 몇 자세로 움직여 보고 `/joint_states`의 각도 부호와 0점이 MATLAB 모델(URDF)과 같은지 확인한다. 중력 함수에 넣을 각도가 이 값이다.

### ② 전류(토크) 제어와 주기 측정

- `hardware.launch.py`를 끈 뒤에 한다. U2D2 포트는 한 프로그램만 쓸 수 있다.
- DynamixelSDK(Python)로 직접 붙는 스크립트를 새로 만든다. 할 일은 아래와 같다.
  1. 팔 관절 ID 11∼14만 다룬다. 집게(ID 15)는 건드리지 않는다.
  2. 시작 전 위치를 읽어 둔다. Torque Enable을 0으로 하고 Operating Mode를 0(전류 제어)으로 바꾼다. Current Limit은 낮게 둔다.
  3. 반복할 때마다 위치, 속도, 전류를 Sync Read로 한 번에 읽고 Goal Current를 Sync Write로 한 번에 쓴다. 매 반복의 시간 간격을 기록한다.
  4. 처음에는 목표 전류를 0으로 두고 주기만 잰다. 이때 팔은 힘을 잃고 떨어지므로 받쳐 둔다.
  5. 끝나면 Torque Enable을 0으로 하고 Operating Mode를 원래 값(위치 제어)으로 되돌린다. 그래야 `hardware.launch.py`가 다시 정상으로 뜬다.
- 주기를 빠르게 하려면 latency_timer를 1로, Return Delay Time을 0으로 두는 것을 검토한다. 바꾸기 전 원래 값을 기록해 둔다.

### ③ 중력 버티기

- 목표 전류는 `gravity_torque(q)`를 전류로 바꾼 값이다. `omx_gravity.py`를 쓴다(7절).
- 손목(J4)처럼 힘이 작은 관절부터 하고, 나머지 관절은 받친 상태로 시작한다.
- 팔이 천천히 처지거나 올라가면 토크와 전류 사이의 변환값이나 각도 부호가 틀린 것이다. 기록하고 보정한다.
- 자세가 유지되면 느린 움직임으로 PID를 돌린다(4차 PID 구조: 중력 보상 + 관절별 게인). 게인은 낮게 시작한다.

## 6. Dynamixel 메모 (XM430-W350, Protocol 2.0)

ROBOTIS e-Manual에서 다시 확인하고 쓴다. 기억에 의존한 값이다.

| 항목 | 주소 | 크기 | 비고 |
|---|---|---|---|
| Return Delay Time | 9 | 1 | 단위 2 µs |
| Operating Mode | 11 | 1 | 0 = 전류 제어, 3 = 위치 제어, 5 = 전류 기반 위치 제어. EEPROM이라 토크를 끈 상태에서만 바뀜 |
| Current Limit | 38 | 2 | EEPROM |
| Torque Enable | 64 | 1 | |
| Goal Current | 102 | 2 | 부호 있음, 단위 약 2.69 mA |
| Present Current | 126 | 2 | 부호 있음, 단위 약 2.69 mA |
| Present Velocity | 128 | 4 | 단위 약 0.229 rpm |
| Present Position | 132 | 4 | 4096 = 한 바퀴 |

- 토크와 전류 변환: 사양표의 정지 토크 4.1 N·m(12 V, 2.3 A)로 계산하면 약 1.8 N·m/A다. 정확한 값은 아니고 ③에서 보정할 시작값이다.
- 모터가 계속 낼 수 있는 힘은 시뮬레이션에서 0.82 N·m로 잡았다(정지 토크의 약 20%).
- 통신 속도는 OMX 기본 설정을 그대로 쓴다. 캡스톤에서 쓰던 값을 확인한다.

## 7. 중력 토크 함수 (`omx_gravity.py`)

- 윈도우에서 `export_gravity.m`이 5∼8차와 같은 URDF 모델로 만든 파일이다. 직접 고치지 않는다.
- `gravity_torque(q, payload_kg=0.0)`은 관절 4개의 중력 토크 [N·m]를 돌려준다. q는 rad 단위이고 joint1∼joint4 순서다.
- 집게 끝에 단 물체 무게를 `payload_kg`로 넣을 수 있다. 집게 손가락 링크 질량은 시뮬레이션처럼 빠져 있어서 실제보다 조금 작게 나올 수 있다.
- 검증: MATLAB `gravityTorque`와 자세 5개에서 0 g, 200 g 모두 오차 1e-10 이하였다. 우분투에서 다시 확인하려면 아래를 돌린다.

```bash
python3 -c "
from omx_gravity import gravity_torque
for line in open('gravity_check.txt'):
    q, g0, g2 = [list(map(float, p.strip().strip('[]').split())) for p in line.split('|')]
    print(max(abs(a-b) for a, b in zip(gravity_torque(q), g0)), max(abs(a-b) for a, b in zip(gravity_torque(q, 0.2), g2)))
"
```

- 주의: 이 모델의 관절 0점과 부호는 URDF 기준이다. ROS `/joint_states` 값과 같은지는 ①에서 확인해야 한다.

## 8. 9차 보고서용으로 남길 것

- `update_rate` 값, latency_timer 값, 실제 측정한 제어 주기(평균, 최댓값, 0.01초를 넘은 비율)
- ① 위치 제어가 정상 동작했는지와 `/joint_states` 부호 확인 결과
- ② 전류 제어 설정 값(Current Limit 등)과 주기 측정 결과
- ③ 관절별 중력 버티기 결과(처짐 방향, 보정한 변환값). PID를 돌렸다면 오차를 도(°)로 적는다.
- 사진이나 짧은 영상(최종 발표 영상에 씀)
- 학습시간(주 6시간 이상)

## 9. 보고서 작성 규칙 (교수님 피드백)

- 이번 주에 한 일을 쉬운 말로 쓴다. 첫 문장에 이번 주 주제를 쓴다.
- 구성: 목표 → 한 일(소제목 2∼4개) → 표 1개와 그림 1∼2개 → 결과 → 다음 주 계획
- 용어(외란, 관성, 토크 떨림, 발산, 강화학습 등)는 처음 나올 때 괄호로 풀어 쓴다.
- 파일·변수 이름, λ나 K1 같은 기호, RMS, 볼드는 쓰지 않는다. 오차는 rad 대신 도(°)로 쓴다.
- 연결어미(-고, -지만, -서) 뒤에 쉼표를 찍지 않는다. "정리하면", "진짜 원인:" 같은 표현은 쓰지 않는다.
- 학습방법 칸에는 왜 그렇게 했는지를 쓴다. 걸린 시간 같은 진행 사항은 쓰지 않는다.
- 숫자는 실제 기록과 하나하나 대조한다.
- 이 레포의 md 파일에서 범위는 `~` 대신 `∼`(U+223C)나 "에서"로 쓴다. GitHub는 `~` 두 개 사이를 취소선으로 그린다. 코드 블록 안의 `~`(경로 등)는 그대로 둔다.
- 9주차 주간학습보고서 HWP 파일은 윈도우 PC에서만 만들 수 있다(한글 COM 자동화). 우분투에서는 마크다운 초안(`9차_보고서_초안.md`)과 그림, 기록 파일만 만들어 윈도우로 가져온다.

## 9-1. 10차 SMC 준비 (2026-12-02 추가)

- SMC 식과 게인, 실제 로봇용 유효 게인 비교는 `SMC.md`에 있다.
- 동역학은 `omx_dynamics.py`, SMC 법칙은 `smc_law.py`에 있다. 둘 다 MATLAB과 대조해 검증했다.
- 실제 로봇 SMC 스크립트는 `pid_control.py` 구조(전환, 안전장치, 기록)를 그대로 두고 토크 계산 부분만 `smc_law.smc8`로 바꿔 만든다.
- 시뮬레이션 게인을 그대로 쓰지 않는다. 시작 게인은 `SMC.md` 4절을 본다.

## 9-2. 10차 실험 (2026-12-03 추가)

- 순서, 플랜 B, 기록할 것은 `10차_실험_안내.md`에 있다. 먼저 그 파일을 읽는다.
- 실행은 `python3 run10.py main`(필수: 물체 0 / 50 / 100 g에서 PID, SMC)이다. 멈추면 플랜 B를 차례로 제안한다.
- 물체는 가상 물체다(`pid_control.py --payload`, 중력만, 제어기는 모름).
- 결과표는 `python3 run10.py table`로 만든다. 기록은 9차처럼 `10차_기록.md`에 시간순으로 적는다.

## 10. 아직 확인 안 된 것

- humble 브랜치의 `update_rate` 값(jazzy는 100 Hz였음)
- latency_timer 설정 상태
- `/joint_states`와 URDF 모델의 관절 0점·부호가 같은지
- 토크와 전류 사이의 실제 변환값
- 실제로 낼 수 있는 제어 주기

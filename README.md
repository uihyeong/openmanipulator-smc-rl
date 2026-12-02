# OpenMANIPULATOR-X SMC + 강화학습: 실제 로봇 적용 준비 (9차)

시뮬레이션(MATLAB)에서 비교한 PID, SMC, 강화학습 게인 조절 SMC를 실제 OpenMANIPULATOR-X로 옮기기 위한 작업 폴더다.

| 파일 | 내용 |
|---|---|
| `CLAUDE.md` | 9차 작업 인수인계 문서 (계획, 절차, Dynamixel 메모, 보고서 규칙) |
| `omx_gravity.py` | 관절 각도 → 중력 토크 [N·m] 계산 함수 (물체 무게 반영 가능) |
| `gravity_check.txt` | `omx_gravity.py` 검증용 기준값 (MATLAB `gravityTorque`, 0 g / 200 g) |
| `export_gravity.m` | `omx_gravity.py`를 만든 MATLAB 스크립트 (시뮬레이션 프로젝트 폴더에서 실행) |
| `SMC.md` | 시뮬레이션 7차·8차 SMC 식과 게인, 실제 로봇용 유효 게인 비교 |
| `omx_dynamics.py` | M(q), C(q, q̇)q̇ + G(q) 계산 (8차 시뮬레이션과 같은 식) |
| `smc_law.py` | 7차·8차 SMC 제어 법칙 (계산만, 하드웨어 코드 없음) |
| `발표_대본.md` | 최종성과보고 발표 대본 (PPT 13장, 약 6분, 읽는 그대로 적음) |
| `dynamics_check.txt`, `smc_check.txt`, `export_smc_check.m` | 위 두 파일의 MATLAB 검증값과 그것을 만든 스크립트 |

환경: Ubuntu 22.04, ROS 2 Humble, U2D2. 위치 제어 설정은 [elevator-button-robot](https://github.com/uihyeong/elevator-button-robot)의 설치 절을 따른다.

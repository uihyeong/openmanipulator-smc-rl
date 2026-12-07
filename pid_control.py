"""9차/10차: 실제 로봇 PID 와 SMC. 전류(토크) 제어로 직접 돌린다. 두 제어기가 전환·안전장치·기록을 같이 쓴다.

  --ctrl pid (기본): τ = G(q) + Kp·e + Ki·∫e + Kd·ė,   e = q목표 - q
  --ctrl smc       : 8차 SMC (smc_law.smc8 과 같은 식, 관절별 λ·K4 허용, SMC.md)
                     S = ė + λe,  τ_r = M(q)·[K1 tanh S + K2|S|^α tanh S + K3|S|^ξ tanh S + K4 S]
                     τ = M(q)·(q̈목표 + λė) + C(q,q̇)q̇ + G(q) + τ_r
  전류 = τ / kt

  # SMC 로 원래 경로 (예)
  python3 pid_control.py --ctrl smc --joints 11,12,13,14 --delta 0.8,0.4,-0.5,0.6 --T 3 --lam 20,20,20,100 --k4 20,20,20,100

  # 지금 자리를 PID로 붙잡기만 (목표 변화 0)
  python3 pid_control.py --joints 13 --delta 0,0,0,0 --T 0 --hold-before 5 --hold-after 0
  # 아래팔만 0.3 rad를 6초 동안 5차 다항식으로 갔다가 되돌아오기
  python3 pid_control.py --joints 13 --delta 0,0,0.3,0 --T 6

10차 추가 (기본값이면 9차와 똑같이 동작)
  --payload 0.1   가상 물체 [kg]. 물체 무게만큼의 중력 토크를 모터 명령에서 뺀다(팔이 그만큼 무거워진 것과 같음).
                  제어기는 모른다(PID 중력 보상, SMC 모델 모두 0 g). 시작 후 --payload-start 초부터 --payload-ramp 초 동안 서서히 켠다.
                  물체의 관성(무게에 따른 휘청임)은 들어가지 않고 중력만 들어간다.
  --smc-ki        SMC 에 적분 항 Ki·∫e 를 더한다 (관절별, --i-max 로 제한). 마찰·물체 무게로 남는 오차를 줄이는 플랜 B.
  --k123          K1,K2,K3 3개(네 관절 공통) 또는 12개(joint1 의 K1,K2,K3, joint2 의 ..., 관절별). 강화학습 게인용.
  --tag           기록 파일 이름 끝에 붙는 이름 (run10.py 가 결과를 찾을 때 씀)

안전장치
  - 시작 위치에서 바로 PID를 건다(이 스크립트는 위치 제어 이동을 하지 않는다). 자세 맞추기는 current_control.py --move.
  - 전환 순간 Goal Current 를 중력 보상 전류로 미리 써 둔다(처짐 방지).
  - 추종 오차 > --err-guard, 속도 > --vel-guard, 목표 속도와의 차이 > --vel-err-guard, 관절 한계 근처면 즉시 위치 제어로 그 자리를 붙잡고 끝낸다.
  - 끝나도 자동으로 다른 자세로 움직이지 않는다. 토크도 켠 채로 둔다(끄기: current_control.py --release).
  - 적분 항은 --i-max [N·m]로 제한한다.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite

from current_control import (ADDR_CURRENT_LIMIT, ADDR_GOAL_CURRENT, ADDR_OPERATING_MODE,
                             ADDR_PRESENT_CURRENT, ADDR_TORQUE_ENABLE, ARM_IDS, CURRENT_UNIT_MA,
                             JOINT_LIMITS, LOG_DIR, MODE_CURRENT, MODE_POSITION, READ_LEN,
                             VEL_UNIT_RADS, Bus, fmt_stats, hold_position, latency_timer, read_retry, write_retry,
                             ma_to_raw, raw_to_rad, read_q, ros_driver_running, s16, s32, stats_ms)
from omx_dynamics import dyn
from omx_gravity import gravity_torque
from smc_law import ALPHA, XI


def quintic(q0, dq, T, t):
    """0 → dq 를 T 초 동안 5차 다항식(시작·끝 속도·가속도 0)으로. (위치, 속도, 가속도)."""
    if T <= 0:
        return q0 + dq, 0.0, 0.0
    tau = min(max(t / T, 0.0), 1.0)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
    dds = (60 * tau - 180 * tau**2 + 120 * tau**3) / T**2
    return q0 + dq * s, dq * ds, dq * dds


def smc_torque(q, dq, qd, vd, ad, lam, k4, k123, fb=(1.0, 1.0, 1.0, 1.0), decouple=False,
               k2sat=(0.0, 0.0, 0.0, 0.0), phi=(1.0, 1.0, 1.0, 1.0), alpha=ALPHA):
    """8차 SMC (smc_law.smc8 과 같은 식, 토크 한계로 자르지 않음). 관절별 λ·K4 허용.
    fb: 관절별 되먹임 배율 (λė 와 강건항에 곱함, 시작할 때 서서히 키우기용). (토크 4개, τ_r 4개).
    decouple=True: 되먹임(λė + 강건항)에는 M 의 대각 성분만 곱한다 (관절 사이 결합 뺌).
      목표 가속도 항 M·q̈목표 와 C q̇ + G 는 그대로. 관절별 게인이 크게 다를 때 큰 게인 관절의
      오차가 관성 결합으로 다른 관절에 새어 들어가는 것을 막는다 (2026-12-02 SMC B단계, 9차_기록.md).
    k2sat, phi: 7차 경계층 강건항 K2·sat(S/φ) [N·m] (M 을 곱하지 않음). λ = K4 이고 k2sat 를 켜면 7차 SMC 식과 같다
      (smc_law.smc7, 7차는 k1 = λ). 0 이면 꺼짐.
    alpha: K2 항 지수 (기본 0.5 = 최의형 8차, 이동규 8차는 1)."""
    M, h = dyn(q, dq)
    kk = k123 if isinstance(k123[0], (list, tuple)) else [k123] * 4    # 관절별 (K1, K2, K3)
    inner, r, sw = [], [], []
    for k in range(4):
        k1, k2, k3 = kk[k]
        e, de = qd[k] - q[k], vd[k] - dq[k]
        S = de + lam[k] * e
        tS = math.tanh(S)
        r.append(k1 * tS + k2 * abs(S) ** alpha * tS + k3 * abs(S) ** XI * tS + k4[k] * S)
        inner.append(ad[k] + fb[k] * (lam[k] * de + r[k]))
        sw.append(fb[k] * k2sat[k] * max(-1.0, min(1.0, S / phi[k])) if k2sat[k] > 0 else 0.0)
    if decouple:
        fbk = [inner[k] - ad[k] for k in range(4)]
        tau = [sum(M[i][j] * ad[j] for j in range(4)) + M[i][i] * fbk[i] + h[i] + sw[i] for i in range(4)]
        tau_r = [fb[i] * M[i][i] * r[i] + sw[i] for i in range(4)]
        return tau, tau_r
    tau = [sum(M[i][j] * inner[j] for j in range(4)) + h[i] + sw[i] for i in range(4)]
    tau_r = [fb[i] * sum(M[i][j] * r[j] for j in range(4)) + sw[i] for i in range(4)]
    return tau, tau_r


def sched_gains(gsched, gscale, t):
    """--gain-csv 표에서 시각 t 의 행(마지막으로 지난 t_s)을 골라 관절별 배율을 곱한 (λ 4개, K4 4개, (K1,K2,K3) 4개).
    8차 시뮬레이션처럼 0.1초 동안 같은 게인을 쓰다가 다음 행에서 한꺼번에 바꾼다."""
    n = 0
    while n + 1 < len(gsched) and gsched[n + 1][0] <= t + 1e-9:
        n += 1
    _, gl, g1, g2, g3, g4 = gsched[n]
    return ([gscale[k] * gl for k in range(4)], [gscale[k] * g4 for k in range(4)],
            [(gscale[k] * g1, gscale[k] * g2, gscale[k] * g3) for k in range(4)])


def floats(s, n, name):
    v = [float(x) for x in s.split(',')]
    if len(v) != n:
        sys.exit(f'{name} 는 {n}개')
    return v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--joints', default='13', help='PID로 돌릴 ID (쉼표), 나머지는 위치 제어로 붙잡음')
    ap.add_argument('--delta', default='0,0,0,0', help='joint1~4 목표 변화 [rad] (PID 관절만 0 아닌 값 허용)')
    ap.add_argument('--T', type=float, default=6.0, help='가는 데 걸리는 시간 [s] (되돌아올 때도 같음)')
    ap.add_argument('--hold-before', type=float, default=2.0, help='움직이기 전 제자리 PID [s]')
    ap.add_argument('--hold-mid', type=float, default=2.0, help='도착 후 머무는 시간 [s]')
    ap.add_argument('--hold-after', type=float, default=2.0, help='되돌아온 뒤 머무는 시간 [s]')
    ap.add_argument('--no-return', action='store_true', help='되돌아오지 않고 도착 자리에서 끝냄')
    ap.add_argument('--ctrl', choices=['pid', 'smc'], default='pid', help='제어기')
    ap.add_argument('--lam', default='20,20,20,100', help='SMC: joint1~4 λ [1/s] (8차 고정 게인 100, SMC.md 4절)')
    ap.add_argument('--k4', default='20,20,20,100', help='SMC: joint1~4 K4 [1/s] (오차에 비례하는 강건항)')
    ap.add_argument('--decouple', action='store_true',
                    help='SMC: 되먹임에 M 대각 성분만 곱함 (관절별 게인이 다를 때 결합으로 새는 것 방지, 시뮬레이션 식과 다름)')
    ap.add_argument('--k2sat', default='0,0,0,0',
                    help='SMC: joint1~4 7차 경계층 강건항 K2 [N·m] (M 을 곱하지 않음, 0 이면 꺼짐). 9차 측정 마찰: 위팔 약 0.29, 아래팔 약 0.18 N·m')
    ap.add_argument('--phi', default='',
                    help='SMC: joint1~4 경계층 폭 φ [rad/s]. 비우면 7차 설계 규칙 φ = 6·K2·주기 / (경로 위 M_ii 최솟값)')
    ap.add_argument('--k123', default='0,0,0',
                    help='SMC: K1, K2, K3 3개(네 관절 공통, 8차 고정 게인은 0,0,0) 또는 12개(관절별 K1,K2,K3 순서로 joint1∼4)')
    ap.add_argument('--gain-csv', default='',
                    help='SMC: 8차 강화학습이 0.1초마다 고른 게인 표 (rl_gains/rl_gains_<무게>g.csv, 열 t_s,lam,K1,K2,K3,K4). '
                         '시각에 맞는 행을 골라 --gain-scale 을 곱해 쓴다. 주면 --lam, --k4, --k123 은 무시')
    ap.add_argument('--gain-scale', default='0.1,0.2,0.3,1.0',
                    help='--gain-csv 게인에 곱할 joint1∼4 배율 (시뮬레이션 고정 게인 100 → 9차 실제 완주 게인 10/20/30/100)')
    ap.add_argument('--k2-alpha', type=float, default=ALPHA,
                    help='SMC: K2 항 지수 α (K2·|S|^α·tanh S). 기본 0.5 = 최의형 8차, 이동규 8차는 1')
    ap.add_argument('--smc-ki', default='0,0,0,0', help='SMC: joint1∼4 적분 게인 [N·m/(rad·s)] (0 이면 꺼짐, --i-max 로 제한)')
    ap.add_argument('--payload', type=float, default=0.0,
                    help='가상 물체 [kg] (0∼0.2). 물체 중력 토크를 모터 명령에서 뺀다. 제어기는 모른다')
    ap.add_argument('--payload-start', type=float, default=None, help='가상 물체를 켜기 시작하는 시각 [s] (기본: --gain-ramp 값)')
    ap.add_argument('--payload-ramp', type=float, default=0.5, help='가상 물체를 0에서 다 켜기까지 걸리는 시간 [s]')
    ap.add_argument('--tag', default='', help='기록 파일 이름 끝에 붙일 이름 (영문, 숫자, _ 만)')
    ap.add_argument('--kp', default='3,3,3,1.5', help='joint1~4 Kp [N·m/rad]')
    ap.add_argument('--ki', default='2,2,2,1', help='joint1~4 Ki [N·m/(rad·s)]')
    ap.add_argument('--kd', default='0.1,0.1,0.1,0.05', help='joint1~4 Kd [N·m·s/rad]')
    ap.add_argument('--i-max', type=float, default=0.2, help='적분 항 최대 [N·m]')
    ap.add_argument('--kt', type=float, default=1.5, help='토크/전류 변환값 [N·m/A] (9차 측정 약 1.5)')
    ap.add_argument('--no-gravity', action='store_true', help='중력 보상 끄기')
    ap.add_argument('--limit-ma', default='450', help='전류 상한 [mA]: 값 하나(모든 관절) 또는 joint1~4 쉼표 4개')
    ap.add_argument('--err-guard', type=float, default=0.15, help='추종 오차 한계 [rad] (넘으면 정지)')
    ap.add_argument('--vel-guard', type=float, default=1.5, help='절대 속도 한계 [rad/s] (넘으면 정지, 원래 경로 최고 0.5의 3배)')
    ap.add_argument('--vel-err-guard', type=float, default=0.8, help='목표 속도와 실제 속도 차이 한계 [rad/s] (넘으면 정지)')
    ap.add_argument('--vel-filter', type=float, default=0.03,
                    help='미분 항에 쓰는 속도의 저역 통과 시간 상수 [s] (0 이면 안 씀). 속도 값이 계단처럼 바뀌는 것을 부드럽게')
    ap.add_argument('--gain-ramp', type=float, default=1.0,
                    help='시작 후 이 시간 [s] 동안 비례·적분·미분 항을 0에서 서서히 키움 (중력 보상은 처음부터 전부)')
    ap.add_argument('--no-ramp', default='12',
                    help='게인을 처음부터 전부 주는 ID (쉼표). 기본 12: 위팔은 전환 순간 출렁임을 바로 잡아야 함')
    ap.add_argument('--period', type=float, default=0.01)
    ap.add_argument('--yes', action='store_true')
    a = ap.parse_args()

    active = [int(x) for x in a.joints.split(',') if x.strip()]
    no_ramp = {int(x) for x in a.no_ramp.split(',') if x.strip()}
    if not active or any(i not in ARM_IDS for i in active):
        sys.exit('--joints 는 11~14 중에서')
    delta = floats(a.delta, 4, '--delta')
    kp, ki, kd = floats(a.kp, 4, '--kp'), floats(a.ki, 4, '--ki'), floats(a.kd, 4, '--kd')
    for k, i in enumerate(ARM_IDS):
        if i not in active and delta[k] != 0:
            sys.exit(f'joint{k + 1} 은 PID 관절이 아니라 --delta 가 0이어야 한다')
    if max(abs(x) for x in delta) > 0.85:
        sys.exit('--delta 는 관절당 0.85 rad 이하 (원래 경로 최대 0.8 rad)')
    if a.T and max(abs(x) for x in delta) / a.T * 1.875 > 0.5:
        sys.exit('최고 속도가 0.5 rad/s 를 넘는다. --T 를 늘린다')
    lim_ma = [float(x) for x in a.limit_ma.split(',')]
    if len(lim_ma) == 1:
        lim_ma = lim_ma * 4
    # 9차는 450∼650 mA. 10차 물체 조건은 위팔 중력만 0 g 약 410, 100 g 약 610 mA 라서 위팔 900 까지 허용
    if len(lim_ma) != 4 or not all(0 < x <= 1000 for x in lim_ma):
        sys.exit('--limit-ma 는 값 1개 또는 4개, 각각 0 초과 1000 이하')
    lam, k4 = floats(a.lam, 4, '--lam'), floats(a.k4, 4, '--k4')
    k123_flat = [float(x) for x in a.k123.split(',')]
    if len(k123_flat) == 3:
        k123 = tuple(k123_flat)
    elif len(k123_flat) == 12:
        k123 = [tuple(k123_flat[3 * k:3 * k + 3]) for k in range(4)]
    else:
        sys.exit('--k123 는 3개 또는 12개')
    smc_ki = floats(a.smc_ki, 4, '--smc-ki')
    if not 0 < a.k2_alpha <= 1.0:
        sys.exit('--k2-alpha 는 0 초과 1 이하')
    gsched = []     # (t_s, λ, K1, K2, K3, K4) 시뮬레이션 값, 시간순
    gscale = floats(a.gain_scale, 4, '--gain-scale')
    if a.gain_csv:
        if a.ctrl != 'smc':
            sys.exit('--gain-csv 는 --ctrl smc 에서만')
        if (a.hold_before, a.T, a.hold_mid, a.hold_after, a.no_return) != (3.0, 3.0, 2.0, 2.0, False):
            sys.exit('--gain-csv 표는 10차 원래 경로(움직이기 전 3초, 3초 가고 2초 머물고 3초 돌아와 2초)로 만들었다. '
                     '--hold-before 3 --T 3 --hold-mid 2 --hold-after 2 로 돌린다')
        with open(a.gain_csv, newline='') as f:
            for r in csv.DictReader(f):
                gsched.append(tuple(float(r[c]) for c in ('t_s', 'lam', 'K1', 'K2', 'K3', 'K4')))
        ts = [g[0] for g in gsched]
        if not gsched or ts[0] > 0 or any(b <= x for x, b in zip(ts, ts[1:])):
            sys.exit('--gain-csv: t_s 가 0 에서 시작해 커져야 한다')
        if any(not (10 <= g[1] <= 150 and 0 <= min(g[2:5]) and max(g[2:5]) <= 100 and 0 <= g[5] <= 250) for g in gsched):
            sys.exit('--gain-csv: 게인이 8차 강화학습 범위 밖')
        if not all(0 < x <= 1.0 for x in gscale):
            sys.exit('--gain-scale 은 관절별 0 초과 1 이하')

    def gains_at(t):
        return sched_gains(gsched, gscale, t)

    if gsched:
        lam, k4, k123 = gains_at(0.0)
    if a.ctrl == 'pid' and (max(kp) > 20 or max(ki) > 20 or max(kd) > 1):
        sys.exit('게인이 너무 크다 (Kp, Ki ≤ 20, Kd ≤ 1)')
    if a.ctrl == 'smc' and (min(lam) <= 0 or max(lam) > 150 or min(k4) < 0 or max(k4) > 250
                            or min(k123_flat) < 0 or max(k123_flat) > 100 or min(smc_ki) < 0 or max(smc_ki) > 20):
        sys.exit('SMC 게인 범위 밖 (8차 강화학습 범위: λ 10∼150, K1∼K3 0∼100, K4 0∼250 / 적분 0∼20)')
    if not 0 <= a.payload <= 0.2:
        sys.exit('--payload 는 0∼0.2 kg')
    p_start = a.gain_ramp if a.payload_start is None else a.payload_start
    if a.payload > 0 and p_start + a.payload_ramp > a.hold_before:
        sys.exit(f'가상 물체가 움직이기 전에 다 켜지도록 --hold-before 를 {p_start + a.payload_ramp:.1f}초 이상으로')
    if a.tag and not all(c.isalnum() or c == '_' for c in a.tag):
        sys.exit('--tag 는 영문, 숫자, _ 만')
    if ros_driver_running():
        sys.exit('ros2_control_node(hardware.launch.py)가 실행 중이다. 먼저 끈다.')

    bus = Bus()
    for i in ARM_IDS:
        if bus.ping(i) is None:
            bus.close()
            sys.exit(f'ID {i} 응답 없음 (전원/케이블 확인)')
    orig = {i: {'operating_mode': bus.read(i, ADDR_OPERATING_MODE, 1),
                'current_limit': bus.read(i, ADDR_CURRENT_LIMIT, 2),
                'torque_enable': bus.read(i, ADDR_TORQUE_ENABLE, 1)} for i in ARM_IDS}
    q_start = read_q(bus)
    q_goal = [q_start[k] + delta[k] for k in range(4)]
    for k, (lo, hi) in enumerate(JOINT_LIMITS):
        if not (lo <= q_goal[k] <= hi):
            bus.close()
            sys.exit(f'joint{k + 1} 목표 {q_goal[k]:+.3f} rad 가 한계 밖')

    k2sat = floats(a.k2sat, 4, '--k2sat')
    if a.ctrl == 'smc' and (min(k2sat) < 0 or max(k2sat) > 0.4):
        sys.exit('--k2sat 는 관절당 0∼0.4 N·m (9차 측정 마찰 최대 약 0.29 N·m)')
    if a.phi:
        phi = floats(a.phi, 4, '--phi')
    else:   # 7차 설계 규칙 φ = 6·K2·Tc / M_min (Tc = 제어 주기), M_min 은 이번 경로 위 M_ii 최솟값
        m_min = [1e9] * 4
        for n in range(101):
            sn = n / 100
            sn = 10 * sn**3 - 15 * sn**4 + 6 * sn**5
            Mn, _ = dyn([q_start[k] + delta[k] * sn for k in range(4)], [0.0] * 4)
            m_min = [min(m_min[k], Mn[k][k]) for k in range(4)]
        phi = [6 * k2sat[k] * a.period / m_min[k] if k2sat[k] > 0 else 1.0 for k in range(4)]
    if min(phi) <= 0:
        sys.exit('--phi 는 0보다 커야 한다')

    t_go = a.hold_before
    t_arrive = t_go + a.T
    t_back = t_arrive + a.hold_mid
    t_end = t_back + (0 if a.no_return else a.T + a.hold_after)
    if a.no_return:
        t_end = t_arrive + a.hold_mid

    def ref(t):
        """(목표 위치 4개, 목표 속도 4개, 목표 가속도 4개)"""
        qd, vd, ad = [], [], []
        for k in range(4):
            if t < t_go:
                p, v, acc = q_start[k], 0.0, 0.0
            elif t < t_back or a.no_return:
                p, v, acc = quintic(q_start[k], delta[k], a.T, t - t_go)
            else:
                p, v, acc = quintic(q_goal[k], -delta[k], a.T, t - t_back)
            qd.append(p)
            vd.append(v)
            ad.append(acc)
        return qd, vd, ad

    limit_raw = [ma_to_raw(x) for x in lim_ma]
    others = [i for i in ARM_IDS if i not in active]
    print(f'포트 latency_timer={latency_timer()}')
    print('시작 자세 ' + ' '.join(f'{x:+.3f}' for x in q_start) + ' rad')
    print('목표 자세 ' + ' '.join(f'{x:+.3f}' for x in q_goal) + f' rad  (T={a.T}s, 되돌아옴={not a.no_return}, 총 {t_end:.1f}s)')
    if a.ctrl == 'smc':
        Mz, _ = dyn([0.0] * 4, [0.0] * 4)
        print(f'SMC: ID {active}, λ {lam}, K4 {k4}, K1∼K3 {k123}, 결합 뺌 {a.decouple}, K2 지수 {a.k2_alpha:g}, K2·sat {k2sat} N·m, φ {[round(x, 3) for x in phi]}  (0 자세 유효 Kp '
              + str([round(Mz[k][k] * lam[k] * k4[k], 2) for k in range(4)]) + ', 유효 Kd '
              + str([round(Mz[k][k] * (lam[k] + k4[k]), 3) for k in range(4)]) + ')')
    if gsched:
        print(f'강화학습 게인 표 {a.gain_csv}: {len(gsched)}행, 0.1초마다 바뀜, 관절 배율 {gscale}. 위 λ·K 는 0초 값')
    gains_txt = '' if a.ctrl == 'smc' else f'Kp {kp}, Ki {ki}, Kd {kd}, '
    print(f'{a.ctrl.upper()}: ID {active}, {gains_txt}속도 필터 {a.vel_filter}s, 게인 서서히 {a.gain_ramp}s(ID {sorted(no_ramp)} 제외), kt {a.kt}, 중력 보상 {not a.no_gravity}, 상한 {[int(x) for x in lim_ma]} mA')
    if a.ctrl == 'smc' and max(smc_ki) > 0:
        print(f'SMC 적분 항: Ki {smc_ki}, 최대 {a.i_max} N·m')
    if a.payload > 0:
        print(f'가상 물체 {a.payload * 1000:.0f} g: {p_start:.1f}초부터 {a.payload_ramp:.1f}초 동안 켬 (제어기는 모름, 움직이기 시작 {a.hold_before:.1f}초)')
    print(f'위치로 붙잡을 관절: ID {others}. 오차 {math.degrees(a.err_guard):.1f}°, 속도 {a.vel_guard} rad/s, 목표 속도와 차이 {a.vel_err_guard} rad/s 넘으면 정지')
    if not a.yes:
        input('준비되면 Enter (취소는 Ctrl-C)')

    os.makedirs(LOG_DIR, exist_ok=True)
    base = os.path.join(LOG_DIR, f'{a.ctrl}_{time.strftime("%Y%m%d_%H%M%S")}_{"-".join(map(str, active))}'
                        + (f'_{a.tag}' if a.tag else ''))

    def payload_torque(q, t):
        """가상 물체의 중력 토크 [N·m] 4개 (모터 명령에서 뺄 값). 시작 후 서서히 켠다."""
        if a.payload <= 0:
            return [0.0] * 4
        sc = min(1.0, max(0.0, (t - p_start) / a.payload_ramp)) if a.payload_ramp > 0 else float(t >= p_start)
        g1, g0 = gravity_torque(q, a.payload * sc), gravity_torque(q)
        return [g1[k] - g0[k] for k in range(4)]

    def torque_cmd(q, dq, qd, vd, ad, integ, fb=1.0):
        """(토크 4개, 기록용 4개). fb: 되먹임 항에 곱하는 배율 (시작할 때 0 → 1).
        PID 기록용 = 중력 토크, SMC 기록용 = 강건항 τ_r."""
        fbv = fb if isinstance(fb, list) else [fb] * 4
        if a.ctrl == 'smc':
            tau, tau_r = smc_torque(q, dq, qd, vd, ad, lam, k4, k123, fbv, a.decouple, k2sat, phi, a.k2_alpha)
            return [tau[k] + fbv[k] * smc_ki[k] * integ[k] for k in range(4)], tau_r
        g = [0.0] * 4 if a.no_gravity else gravity_torque(q)
        tau = []
        for k in range(4):
            e, de = qd[k] - q[k], vd[k] - dq[k]
            tau.append(g[k] + fbv[k] * (kp[k] * e + ki[k] * integ[k] + kd[k] * de))
        return tau, g

    switched, rows, dts, comms = [], [], [], []
    reason = '끝까지 완료'
    integ = [0.0] * 4
    dq_f = None     # 미분 항용으로 부드럽게 한 속도
    try:
        for i in ARM_IDS:      # 모두 위치 제어로 지금 자리 붙잡기
            if not (orig[i]['operating_mode'] == MODE_POSITION and orig[i]['torque_enable'] == 1):
                hold_position(bus, i, MODE_POSITION)
        q_now = read_q(bus)
        tau0, _ = torque_cmd(q_now, [0.0] * 4, q_now, [0.0] * 4, [0.0] * 4, integ)
        # 위팔(ID 12)은 팔 전체 무게를 버티므로 가장 마지막에 바꿔서 바꾸자마자 바로 되먹임이 붙게 한다
        order = sorted(range(4), key=lambda k: (ARM_IDS[k] in no_ramp, k))
        for k in order:
            i = ARM_IDS[k]
            if i not in active:
                continue
            init_raw = max(-limit_raw[k], min(limit_raw[k], ma_to_raw(tau0[k] / a.kt * 1000)))
            print(f'  ID {i} 전류 제어 시작값 {init_raw * CURRENT_UNIT_MA:+.1f} mA')
            # 응답(status packet)이 빠져도 값을 확인하고 다시 쓴다 (2026-12-07 위팔 Goal Current 쓰기 응답이 빠져 시작 전에 멈춤)
            write_retry(bus, i, ADDR_TORQUE_ENABLE, 1, 0)
            switched.append(i)
            write_retry(bus, i, ADDR_OPERATING_MODE, 1, MODE_CURRENT)
            write_retry(bus, i, ADDR_CURRENT_LIMIT, 2, limit_raw[k])
            write_retry(bus, i, ADDR_GOAL_CURRENT, 2, init_raw)
            write_retry(bus, i, ADDR_TORQUE_ENABLE, 1, 1)

        gsr = GroupSyncRead(bus.port, bus.pk, ADDR_PRESENT_CURRENT, READ_LEN)
        for i in ARM_IDS:
            gsr.addParam(i)
        gsw = GroupSyncWrite(bus.port, bus.pk, ADDR_GOAL_CURRENT, 2)
        for i in active:
            gsw.addParam(i, [0, 0])

        fails = 0
        t0 = time.perf_counter()
        t_next = t0
        t_prev = None
        while True:
            while True:
                rem = t_next - time.perf_counter()
                if rem <= 0:
                    break
                if rem > 0.002:
                    time.sleep(rem - 0.0015)
            t_next += a.period
            t_loop = time.perf_counter()
            t = t_loop - t0
            if t >= t_end:
                break
            dt_s = (t_loop - t_prev) if t_prev is not None else a.period
            if t_prev is not None:
                dts.append(dt_s * 1000)
            t_prev = t_loop

            c0 = time.perf_counter()
            comm = gsr.txRxPacket()
            if comm != COMM_SUCCESS or not all(gsr.isAvailable(i, ADDR_PRESENT_CURRENT, READ_LEN) for i in ARM_IDS):
                fails += 1
                if fails >= 3:
                    reason = f'Sync Read 연속 실패: {bus.pk.getTxRxResult(comm)}'
                    break
                continue
            fails = 0
            cur = [s16(gsr.getData(i, 126, 2)) for i in ARM_IDS]
            dq = [s32(gsr.getData(i, 128, 4)) * VEL_UNIT_RADS for i in ARM_IDS]
            q = [raw_to_rad(s32(gsr.getData(i, 132, 4))) for i in ARM_IDS]
            qd, vd, ad = ref(t)

            for k in range(4):
                kik = ki[k] if a.ctrl == 'pid' else smc_ki[k]
                if ARM_IDS[k] in active and kik > 0:
                    integ[k] += (qd[k] - q[k]) * dt_s
                    lim = a.i_max / kik
                    integ[k] = max(-lim, min(lim, integ[k]))
            if dq_f is None or a.vel_filter <= 0:
                dq_f = list(dq)
            else:
                alpha = dt_s / (a.vel_filter + dt_s)
                dq_f = [dq_f[k] + alpha * (dq[k] - dq_f[k]) for k in range(4)]
            ramp = min(1.0, t / a.gain_ramp) if a.gain_ramp > 0 else 1.0
            fb = [1.0 if ARM_IDS[k] in no_ramp else ramp for k in range(4)]
            if gsched:
                lam, k4, k123 = gains_at(t)
            tau, g = torque_cmd(q, dq_f, qd, vd, ad, integ, fb)
            vp = payload_torque(q, t)
            tau = [tau[k] - vp[k] for k in range(4)]      # 가상 물체: 팔이 그만큼 무거워진 것과 같음
            goal_raw = [0] * 4
            for k, i in enumerate(ARM_IDS):
                if i in active:
                    goal_raw[k] = max(-limit_raw[k], min(limit_raw[k], ma_to_raw(tau[k] / a.kt * 1000)))
                    v = goal_raw[k] & 0xFFFF
                    gsw.changeParam(i, [v & 0xFF, v >> 8])
            gsw.txPacket()
            comms.append((time.perf_counter() - c0) * 1000)
            rows.append([f'{t:.4f}'] + [f'{x:.5f}' for x in qd] + [f'{x:.5f}' for x in q]
                        + [f'{x:.4f}' for x in dq] + [f'{x * CURRENT_UNIT_MA:.1f}' for x in cur]
                        + [f'{x * CURRENT_UNIT_MA:.1f}' for x in goal_raw] + [f'{x:.4f}' for x in g]
                        + [f'{x:.4f}' for x in vp]
                        + ([f'{lam[k]:.3f}' for k in range(4)] + [f'{k4[k]:.3f}' for k in range(4)]
                           + [f'{x:.4f}' for k in range(4) for x in k123[k]] if gsched else []))

            # 안전장치
            for k, i in enumerate(ARM_IDS):
                if i not in active:
                    continue
                lo, hi = JOINT_LIMITS[k]
                if (abs(qd[k] - q[k]) > a.err_guard or abs(dq[k]) > a.vel_guard
                        or abs(dq[k] - vd[k]) > a.vel_err_guard or not (lo < q[k] < hi)):
                    reason = (f'안전장치: ID {i} t={t:.2f}s 오차 {math.degrees(qd[k] - q[k]):+.1f}° '
                              f'속도 {dq[k]:+.2f} rad/s (목표 {vd[k]:+.2f}) 각도 {q[k]:+.3f} rad')
                    break
            if reason != '끝까지 완료':
                break
    except KeyboardInterrupt:
        reason = 'Ctrl-C'
    except Exception as e:
        reason = f'오류: {e}'
    finally:
        for i in switched:
            try:
                bus.write(i, ADDR_GOAL_CURRENT, 2, 0)
            except RuntimeError:
                pass    # 바로 토크를 끄고 위치 제어로 바꾸므로 실패해도 다음으로 간다
            for n in range(3):      # hold_position 이 통째로 실패해도 다시 시도한다
                try:
                    hold_position(bus, i, orig[i]['operating_mode'], orig[i]['current_limit'])
                    break
                except RuntimeError as e:
                    print(f'  [오류] ID {i} 복원 문제 ({n + 1}번째): {e}')
                    if '토크는 켬' in str(e):
                        break
        print(f'\n종료 이유: {reason}')
        # 실제로 붙잡고 있는지 다시 읽어서 확인한다 (2026-12-07 아래팔 토크가 꺼진 채 남은 일 이후)
        bad = []
        for i in switched:
            try:
                te, md = read_retry(bus, i, ADDR_TORQUE_ENABLE, 1), read_retry(bus, i, ADDR_OPERATING_MODE, 1)
                if (te, md) != (1, MODE_POSITION):
                    bad.append(f'ID {i} 토크 {te} 모드 {md}')
            except RuntimeError as e:
                bad.append(f'ID {i} 상태 읽기 실패 ({e})')
        if bad:
            print('  [위험] 붙잡지 못한 관절: ' + ', '.join(bad) + '. 팔을 받치고 상태를 확인한다.')
        else:
            print('모든 관절 위치 제어로 지금 자리를 붙잡고 있음 (토크 켜짐 확인, 자동으로 움직이지 않음)')

    header = (['t'] + [f'qd{j}' for j in range(1, 5)] + [f'q{j}' for j in range(1, 5)]
              + [f'dq{j}' for j in range(1, 5)] + [f'I{j}_mA' for j in range(1, 5)]
              + [f'goal{j}_mA' for j in range(1, 5)]
              + [(f'R{j}' if a.ctrl == 'smc' else f'G{j}') for j in range(1, 5)]
              + [f'V{j}' for j in range(1, 5)]       # V: 가상 물체 중력 토크 (모터 명령에서 뺀 값)
              + ([f'lam{j}' for j in range(1, 5)] + [f'K4_{j}' for j in range(1, 5)]
                 + [f'K{i}_{j}' for j in range(1, 5) for i in (1, 2, 3)] if gsched else []))   # --gain-csv 로 쓴 게인
    with open(base + '.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)

    summary = {'reason': reason, 'loop_dt_ms': stats_ms(dts), 'comm_ms': stats_ms(comms), 'error_deg': {}}
    print(fmt_stats('반복 간격', summary['loop_dt_ms']))
    print(fmt_stats('통신 시간', summary['comm_ms']))
    for k, i in enumerate(ARM_IDS):
        if i in active and rows:
            e = [math.degrees(float(r[1 + k]) - float(r[5 + k])) for r in rows]
            ae = [abs(x) for x in e]
            st = {'mean_abs': sum(ae) / len(ae), 'max_abs': max(ae), 'final': e[-1]}
            # 10차: 움직이는 구간 오차, 전류 명령 한 주기 변화량 평균, 전류 상한에 닿은 비율
            mv = [abs(x) for x, r in zip(e, rows)
                  if t_go <= float(r[0]) < t_arrive or (not a.no_return and t_back <= float(r[0]) < t_back + a.T)]
            gl = [float(r[17 + k]) for r in rows]
            st['moving_mean_abs'] = sum(mv) / len(mv) if mv else None
            st['dcur_mean_ma'] = sum(abs(gl[n] - gl[n - 1]) for n in range(1, len(gl))) / max(1, len(gl) - 1)
            st['sat_ratio'] = sum(abs(x) >= lim_ma[k] - 3 for x in gl) / len(gl)
            summary['error_deg'][f'joint{k + 1}'] = st
            print(f'joint{k + 1} 오차: 평균 {st["mean_abs"]:.2f}°, 최대 {st["max_abs"]:.2f}°, 마지막 {st["final"]:+.2f}°'
                  + (f', 움직이는 구간 {st["moving_mean_abs"]:.2f}°' if mv else '')
                  + f', 전류 변화 {st["dcur_mean_ma"]:.1f} mA/주기, 상한 닿음 {100 * st["sat_ratio"]:.0f}%')
    if summary['error_deg']:
        summary['mean4_deg'] = sum(v['mean_abs'] for v in summary['error_deg'].values()) / len(summary['error_deg'])
        print(f'관절 평균 오차 {summary["mean4_deg"]:.2f}°')
    with open(base + '_settings.json', 'w') as f:
        json.dump({'args': vars(a), 'original': orig, 'q_start': q_start, **summary}, f, indent=1)
    print(f'기록: {base}.csv')
    bus.close()


if __name__ == '__main__':
    main()

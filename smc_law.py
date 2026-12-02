"""시뮬레이션에서 쓴 SMC 제어 법칙 (하드웨어 코드 없음, 계산만). 식과 게인 설명은 SMC.md.

  smc8(...)  8차: 논문(Kashani et al., IFAC 2025) 식 24 구조. 0.01초 주기 기준. 고정 게인 기본값 (λ, K1, K2, K3, K4) = (100, 0, 0, 0, 100)
  smc7(...)  7차: 경계층 SMC. 0.001초 주기 기준으로 설계 (경계층 폭 φ 가 주기에 비례) -> 실제 로봇 0.01초에는 그대로 쓰지 않는다

입력: q, dq (현재 각도·속도), qd, dqd, ddqd (목표 각도·속도·가속도), 모두 joint1~4 [rad, rad/s, rad/s^2]
출력: 관절 토크 [N·m] 4개 (전류 [A] = 토크 / kt, 9차 측정 kt 약 1.5 N·m/A)
검증: smc_check.txt (MATLAB w8_ctrl, 7차 법칙 값) -> check()
"""
from math import tanh

from omx_dynamics import dyn

ALPHA, XI = 0.5, 1.5          # 8차 고정시간 항 지수 (논문에 값이 없어 0 < α < 1 < ξ 대표값)
TAU_LIMIT = 2.05              # 시뮬레이션 토크 한계 [N·m] (실제 로봇은 전류 상한이 더 작음: 650 mA x 1.5 = 약 0.98 N·m)

# 7차 SMC 게인 (w7_out/w7_results.mat, k1 = λ = 60, 제어 주기 0.001초)
SMC7_K1 = 60.0
SMC7_K2 = [0.492, 1.6923788, 1.473, 0.986424]                 # 경계층 항 크기 [N·m]
SMC7_PHI = [0.39441143, 0.72412851, 1.6412192, 16.111002]      # 경계층 폭 (= 6·K2·Tc / M_min, Tc = 0.001초)


def _mv(M, v):
    return [sum(M[r][c] * v[c] for c in range(4)) for r in range(4)]


def _clip(x, lim):
    return [max(-lim, min(lim, v)) for v in x]


def smc8(q, dq, qd, dqd, ddqd, gains=(100.0, 0.0, 0.0, 0.0, 100.0), alpha=ALPHA, xi=XI,
         tau_limit=TAU_LIMIT, rho=1.0, mp=0.0):
    """8차 법칙 (w8_ctrl.m 과 같음). (토크 4개, 강건항 토크 4개) 반환.

    S     = ė + λe,  e = qd - q
    τ_r   = M(q)·[K1 tanh S + K2 |S|^α tanh S + K3 |S|^ξ tanh S + K4 S]
    τ     = M(q)·(q̈d + λė) + C(q,q̇)q̇ + G(q) + τ_r,   ±tau_limit 로 자름
    M, C, G 는 공칭 모델 (rho=1, mp=0: 제어기는 물체 무게를 모른다)
    """
    lam, k1, k2, k3, k4 = gains
    e = [qd[i] - q[i] for i in range(4)]
    de = [dqd[i] - dq[i] for i in range(4)]
    S = [de[i] + lam * e[i] for i in range(4)]
    r = [k1 * tanh(s) + k2 * abs(s) ** alpha * tanh(s) + k3 * abs(s) ** xi * tanh(s) + k4 * s for s in S]
    M, h = dyn(q, dq, rho, mp)
    tau_r = _mv(M, r)
    feed = _mv(M, [ddqd[i] + lam * de[i] for i in range(4)])
    tau = [feed[i] + h[i] + tau_r[i] for i in range(4)]
    return _clip(tau, tau_limit), tau_r


def smc7(q, dq, qd, dqd, ddqd, k1=SMC7_K1, K2=SMC7_K2, phi=SMC7_PHI, tau_limit=TAU_LIMIT):
    """7차 법칙 (OMX_w7_main.m 'ftsmc', λ = k1).

    s = ė + λe
    τ = M(q)·(q̈d + k1·s + λė) + C(q,q̇)q̇ + G(q) + K2·sat(s/φ),   ±tau_limit 로 자름
    """
    lam = k1
    e = [qd[i] - q[i] for i in range(4)]
    de = [dqd[i] - dq[i] for i in range(4)]
    s = [de[i] + lam * e[i] for i in range(4)]
    M, h = dyn(q, dq)
    feed = _mv(M, [ddqd[i] + k1 * s[i] + lam * de[i] for i in range(4)])
    tau = [feed[i] + h[i] + K2[i] * max(-1.0, min(1.0, s[i] / phi[i])) for i in range(4)]
    return _clip(tau, tau_limit)


def check(path="smc_check.txt"):
    """MATLAB 값과 최대 차이 (8차, 7차) [N·m]."""
    e8 = e7 = 0.0
    for line in open(path):
        p = [list(map(float, x.split())) for x in line.split("|")]
        q, dq, qd, dqd, ddqd, g, t8, t7 = p
        a8, _ = smc8(q, dq, qd, dqd, ddqd, tuple(g))
        a7 = smc7(q, dq, qd, dqd, ddqd)
        e8 = max(e8, max(abs(a8[i] - t8[i]) for i in range(4)))
        e7 = max(e7, max(abs(a7[i] - t7[i]) for i in range(4)))
    return e8, e7


if __name__ == "__main__":
    print("max |dτ| 8차 %.2e, 7차 %.2e N·m" % check())

"""10차 실제 로봇 실험 순서대로 돌리기 (플랜 B 포함). 실제 제어는 pid_control.py 가 하고 이 파일은 순서·기록만 맡는다.

  python3 run10.py check            # 로봇 없이: 단계, 게인, 전류 예산, 예상 오차 확인 (먼저 한 번)
  python3 run10.py plan             # 단계별 실제 명령 출력
  python3 run10.py main             # 필수: 물체 0 / 50 / 100 g 에서 PID, SMC (원래 경로 3초)
  python3 run10.py extra            # 선택: 100 g 에서 SMC 적분 항, 강화학습 평균 게인·시간별 게인(rl_gains/*.csv), 7차 강건항(6초)
  python3 run10.py repeat --n 2     # 선택: main 에서 끝까지 간 설정을 n번 더 (반복성)
  python3 run10.py one M100s --variant smc_low --T 6    # 한 단계를 원하는 설정으로 직접
  python3 run10.py one M100p --extra="--limit-ma 450,1000,700,450"   # pid_control.py 인자를 더 붙여서
  python3 run10.py table            # 결과 표 (logs/10차_결과표.md) + 그림 (figures/fig10_*.png)
  python3 run10.py status           # 지금까지 진행 상황

  --from M50p : 그 단계부터 다시 시작 / --yes : 단계마다 묻지 않음 (플랜 B 로 넘어갈 때는 항상 묻는다)

단계마다: 시작 자세(0,0,0,0)로 위치 제어 이동 → pid_control.py 실행 → 기록(_settings.json)을 읽어 판정.
안전장치로 멈추면 그 단계의 플랜 B 를 차례로 보여 주고, Enter 를 누르면 다음 플랜 B 를 실행한다.
진행 상황은 logs/run10_progress.json 에 남아서 중간에 끊겨도 --from 이나 다시 실행으로 이어 갈 수 있다.
가상 물체(--payload)는 물체 중력만 넣는다. 실제 물체를 집게에 달고 할 때는 --real-payload 를 붙이고 무게를 적는다.
"""
import argparse
import glob
import json
import os
import re
import shlex
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(HERE, 'logs')
FIG_DIR = os.path.join(HERE, 'figures')
PROGRESS = os.path.join(LOG_DIR, 'run10_progress.json')
START_POSE = '0,0,0,0'          # 9차 비교 실행의 시작 자세 (q_start 가 0 근처)

# 공통 조건: 9차 원래 경로 + 10차 전류 상한(위팔 900, 아래팔 650) + 가상 물체 켤 시간(움직이기 전 3초)
COMMON = ['--joints', '11,12,13,14', '--delta', '0.8,0.4,-0.5,0.6', '--no-ramp', '12,13',
          '--limit-ma', '450,900,650,450', '--hold-before', '3']

PID9 = ['--ctrl', 'pid', '--kp', '3,8,8,4', '--ki', '2,2,2,1', '--kd', '0.1,0.1,0.1,0.05']
SMC9 = ['--ctrl', 'smc', '--lam', '10,20,30,100', '--k4', '10,20,30,100', '--decouple']
SMC_LOW = ['--ctrl', 'smc', '--lam', '10,15,20,60', '--k4', '10,15,20,60', '--decouple']

# 이름: (설명, pid_control.py 인자)
VARIANTS = {
    'pid':       ('PID 9차 게인 (비례 3/8/8/4, 적분 2/2/2/1, 미분 0.1/0.1/0.1/0.05, 적분 최대 0.2 N·m)', PID9),
    'pid_i4':    ('PID 9차 게인, 적분 최대 0.4 N·m (물체 무게를 적분이 다 메우게)', PID9 + ['--i-max', '0.4']),
    'smc':       ('SMC 9차 완주 게인 (λ = K4 10/20/30/100, 결합 뺌)', SMC9),
    'smc_low':   ('SMC 게인 낮춤 (λ = K4 10/15/20/60): 떨림·튐 줄이기', SMC_LOW),
    'smc_i':     ('SMC 9차 게인 + 적분 항 (2/2/2/1, 최대 0.4 N·m)', SMC9 + ['--smc-ki', '2,2,2,1', '--i-max', '0.4']),
    'smc_low_i': ('SMC 게인 낮춤 + 적분 항', SMC_LOW + ['--smc-ki', '2,2,2,1', '--i-max', '0.4']),
    'smc_i1':    ('SMC 9차 게인 + 약한 적분 항 (1/1/1/0.5, 최대 0.3 N·m)', SMC9 + ['--smc-ki', '1,1,1,0.5', '--i-max', '0.3']),
    'smc_k2':    ('SMC + 7차 경계층 강건항 (K2 0/0.15/0.09/0.03 N·m, 경계층 3배) — 9차에서 6초만 완주',
                  SMC9 + ['--k2sat', '0,0.15,0.09,0.03', '--phi', '1,1.95,3.0,14.7']),
    # smc_rl, smc_rl_low 는 물체 무게에 따라 rl_args() 로 만든다
}

# 8차 강화학습(ddpg_v3) 무게별 평균 게인 (w8_out/w8_eval_log_ddpg_v3.txt, 외란 30%, 시드 1): λ, K1, K2, K3, K4
RL_MEAN = {0.0: (118.6, 0.4, 1.2, 3.3, 74.3), 0.1: (117.5, 3.0, 3.2, 20.4, 69.7), 0.2: (115.7, 10.4, 1.8, 37.9, 60.8)}
SIM_FIXED = 100.0                       # 8차 시뮬레이션 고정 게인 λ = K4 = 100
REAL_FIXED = (10.0, 20.0, 30.0, 100.0)  # 9차 실제 로봇 완주 게인 λ = K4 (관절별)

# 이동규 8차 강화학습(DDPG, 매끄럽게 한 정책) 무게별 평균 게인: λ, K1, K2, K3, K4
# 강화학습은 K2(0∼30), K4(20∼100)만 고르고 λ 40, K1 50, K3 0, K2 지수 1 은 고정.
# Week8_Evaluation_Smoothing.mat 의 외란 30% + 모델 오차 조건, 15초 사인 경로에서 0.1초마다 고른 150개 값의 평균 (최의형 표와 같은 외란 30% 조건)
DK_MEAN = {0.0: (40.0, 50.0, 14.21, 0.0, 78.47), 0.1: (40.0, 50.0, 13.47, 0.0, 79.65), 0.2: (40.0, 50.0, 9.95, 0.0, 76.79)}
DK_ALPHA = 1.0


def rl_gains(payload, scale=1.0, table=None):
    """시뮬레이션 강화학습 평균 게인을 실제 로봇으로 옮김. 관절별 배율 c = 실제 고정 게인 / 시뮬레이션 고정 게인
    (0.1 / 0.2 / 0.3 / 1.0)을 다섯 게인에 모두 곱한다. 시뮬레이션 고정 게인이 9차 실제 완주 게인으로 바뀌는 배율이다.
    무게 사이 값은 직선으로 잇는다. (λ 4개, K4 4개, K1∼K3 12개)"""
    table = RL_MEAN if table is None else table
    ks = sorted(table)
    p = min(max(payload, ks[0]), ks[-1])
    for lo, hi in zip(ks, ks[1:]):
        if lo <= p <= hi:
            w = (p - lo) / (hi - lo)
            g = [table[lo][i] * (1 - w) + table[hi][i] * w for i in range(5)]
            break
    c = [scale * x / SIM_FIXED for x in REAL_FIXED]
    lam = [round(c[j] * g[0], 2) for j in range(4)]
    k4 = [round(c[j] * g[4], 2) for j in range(4)]
    k123 = [round(c[j] * g[i], 3) for j in range(4) for i in (1, 2, 3)]
    return lam, k4, k123


def rl_args(payload, scale=1.0, table=None):
    lam, k4, k123 = rl_gains(payload, scale, table)
    j = lambda v: ','.join(f'{x:g}' for x in v)
    args = ['--ctrl', 'smc', '--lam', j(lam), '--k4', j(k4), '--k123', j(k123), '--decouple']
    if table is DK_MEAN:
        args += ['--k2-alpha', f'{DK_ALPHA:g}']
    return args


def variant(name, payload):
    if name == 'smc_rl':
        return (f'SMC 강화학습 평균 게인 ({payload * 1000:.0f} g 값, 실제 로봇 배율 0.1/0.2/0.3/1)', rl_args(payload))
    if name == 'smc_rl_low':
        return (f'SMC 강화학습 평균 게인 x0.75 ({payload * 1000:.0f} g 값)', rl_args(payload, 0.75))
    if name == 'smc_dk':
        return (f'SMC 이동규 강화학습 평균 게인 ({payload * 1000:.0f} g 값, 실제 로봇 배율 0.1/0.2/0.3/1, K2 지수 1)',
                rl_args(payload, table=DK_MEAN))
    if name == 'smc_dk_low':
        return (f'SMC 이동규 강화학습 평균 게인 x0.75 ({payload * 1000:.0f} g 값)', rl_args(payload, 0.75, DK_MEAN))
    if name in ('smc_rlt', 'smc_rlt_low', 'smc_dkt', 'smc_dkt_low', 'smc_dkj', 'smc_dkj_low'):
        sc = 0.75 if name.endswith('_low') else 1.0
        pre = {'smc_dkt': 'dk_', 'smc_dkj': 'dkj_'}.get(name.replace('_low', ''), '')
        tg = 50 if pre else int(round(payload * 1000))    # 이동규 10차 표는 50 g 표만 있음 (0 g 에서도 50 g 표를 씀)
        csv_path = os.path.join(HERE, 'rl_gains', f'rl_gains_{pre}{tg}g.csv')
        who = {'dk_': '이동규 10차', 'dkj_': '이동규 10차 손목 1000회'}.get(pre, '최의형 8차')
        return (f'SMC {who} 강화학습 시간별 게인 ({tg} g 표, 0.1초마다 바뀜, 배율 x{sc:g})',
                ['--ctrl', 'smc', '--gain-csv', csv_path,
                 '--gain-scale', ','.join(f'{sc * x / SIM_FIXED:g}' for x in REAL_FIXED), '--decouple'])
    return VARIANTS[name]


# ---------------------------------------------------------------- 단계와 플랜 B
# 플랜 B 한 칸: (변형 이름, 경로 시간, 설명). 'again' 은 같은 설정 한 번 더.
FB_SMC = [('again', None, '같은 설정 한 번 더 (9차에서 같은 게인도 실행마다 차이가 있었음)'),
          ('smc_low', None, '게인 낮춤 (붙었다 튀기와 전류 떨림 줄이기)'),
          ('smc', 6.0, '경로를 6초로 (속도 절반). PID 도 6초로 같이 돌려 비교'),
          ('smc_low', 6.0, '게인 낮춤 + 6초')]
FB_PID = [('again', None, '같은 설정 한 번 더'),
          ('pid', 6.0, '경로를 6초로. SMC 도 6초로 같이 돌려 비교')]
FB_SMC_I = [('again', None, '같은 설정 한 번 더'),
            ('smc_i1', None, '적분 항을 절반으로 (적분이 마찰과 싸우며 출렁일 때)'),
            ('smc_low_i', None, '게인 낮춤 + 적분 항'),
            ('smc_i', 6.0, '6초 경로')]
FB_RL = [('again', None, '같은 설정 한 번 더'),
         ('smc_rl_low', None, '강화학습 게인을 0.75배로'),
         ('smc_rl', 6.0, '6초 경로')]
FB_RLT = [('again', None, '같은 설정 한 번 더'),
          ('smc_rlt_low', None, '강화학습 시간별 게인을 0.75배로')]   # 게인 표가 3초 경로용이라 6초 플랜 B 는 없음
FB_DK = [('again', None, '같은 설정 한 번 더'),
         ('smc_dk_low', None, '이동규 강화학습 게인을 0.75배로')]
FB_DKT = [('again', None, '같은 설정 한 번 더'),
          ('smc_dkt_low', None, '이동규 10차 시간별 게인을 0.75배로')]
FB_DKJ = [('again', None, '같은 설정 한 번 더'),
          ('smc_dkj_low', None, '이동규 10차 손목 1000회 게인을 0.75배로')]
FB_K2 = [('again', None, '같은 설정 한 번 더'),
         ('smc', 6.0, '강건항 빼고 6초 (강건항 탓인지 가르기)')]


def S(sid, payload, var, T, fb, note=''):
    return {'id': sid, 'payload': payload, 'variant': var, 'T': T, 'fallbacks': fb, 'note': note}


MAIN = [
    S('M0p', 0.0, 'pid', 3.0, FB_PID, '9차 PID 5단계와 같은 조건 다시 (움직이기 전 3초만 다름)'),
    S('M0s', 0.0, 'smc', 3.0, FB_SMC, '9차 SMC 완주 설정 다시'),
    S('M50p', 0.05, 'pid', 3.0, FB_PID),
    S('M50s', 0.05, 'smc', 3.0, FB_SMC),
    S('M100p', 0.1, 'pid', 3.0, FB_PID),
    S('M100s', 0.1, 'smc', 3.0, FB_SMC, '100 g 이 끝까지 안 되면 50 g 까지만 보고서에 쓴다'),
]


def extra_steps(p):
    t = f'{int(round(p * 1000))}'
    return [
        S(f'E{t}si', p, 'smc_i', 3.0, FB_SMC_I, 'SMC 에 적분 항: 물체 무게로 남는 오차를 줄이는지'),
        S(f'E{t}pi', p, 'pid_i4', 3.0, FB_PID, 'PID 적분 최대를 같은 0.4 N·m 로 (공정 비교)'),
        S('E0rl', 0.0, 'smc_rl', 3.0, FB_RL, '강화학습이 0 g 에서 고른 평균 게인'),
        S('E50rl', 0.05, 'smc_rl', 3.0, FB_RL, '0 g 과 100 g 평균 게인의 중간'),
        S('E100rl', 0.1, 'smc_rl', 3.0, FB_RL, '강화학습이 100 g 에서 고른 평균 게인 (K3 가 0 g 의 약 6배)'),
        S('E0rlt', 0.0, 'smc_rlt', 3.0, FB_RLT, '강화학습이 이 경로에서 0.1초마다 고른 게인 (시뮬레이션 0 g)'),
        S('E50rlt', 0.05, 'smc_rlt', 3.0, FB_RLT, '강화학습 시간별 게인 (시뮬레이션 50 g)'),
        S('E100rlt', 0.1, 'smc_rlt', 3.0, FB_RLT, '강화학습 시간별 게인 (시뮬레이션 100 g)'),
        S('E0dk', 0.0, 'smc_dk', 3.0, FB_DK, '이동규 강화학습이 0 g 에서 고른 평균 게인 (K2 13∼14, K4 약 80)'),
        S('E50dk', 0.05, 'smc_dk', 3.0, FB_DK, '이동규 강화학습 0 g 과 100 g 평균 게인의 중간'),
        S('E0dkt', 0.0, 'smc_dkt', 3.0, FB_DKT, '이동규 10차 50 g 표를 0 g 에서 (0 g 표는 없음, 무게가 학습 때와 다를 때)'),
        S('E50dkt', 0.05, 'smc_dkt', 3.0, FB_DKT, '이동규 10차 강화학습이 이 경로 50 g 에서 0.1초마다 고른 게인 (dg_week10)'),
        S('E50dkj', 0.05, 'smc_dkj', 3.0, FB_DKJ, '이동규 10차 강화학습 (손목, 1000 에피소드) 이 경로 50 g 시간별 게인 (dg_week10/rl_gains_50g_J4_1000ep.csv)'),
        S(f'E{t}k2', p, 'smc_k2', 6.0, FB_K2, '7차 강건항, 6초 경로 (9차에서 3초는 정지)'),
        S(f'E{t}p6', p, 'pid', 6.0, FB_PID, '위 6초 실행과 비교할 PID 6초'),
    ]


# ---------------------------------------------------------------- 실행
def load_progress():
    if os.path.exists(PROGRESS):
        with open(PROGRESS) as f:
            return json.load(f)
    return {}


def save_progress(pg):
    os.makedirs(LOG_DIR, exist_ok=True)
    with open(PROGRESS, 'w') as f:
        json.dump(pg, f, indent=1, ensure_ascii=False)


def build_cmd(step, var, T, extra=(), tag=''):
    desc, args = variant(var, step['payload'])
    cmd = [sys.executable, os.path.join(HERE, 'pid_control.py')] + COMMON + ['--T', f'{T:g}'] + args
    if step['payload'] > 0 and not step.get('real'):
        cmd += ['--payload', f'{step["payload"]:g}']
    if step.get('real'):    # 실제 물체는 처음부터 달려 있으므로 손목도 게인을 처음부터 다 준다 (서서히 키우면 처짐)
        cmd += ['--no-ramp', '12,13,14']
    cmd += list(extra)
    if tag:
        cmd += ['--tag', tag]
    return desc, cmd


def show(cmd):
    return ' '.join(os.path.relpath(c, HERE) if os.path.isabs(c) and c.endswith('.py') else c for c in cmd[1:])


def ask(msg, yes=False):
    """'' (Enter) / 's' / 'q' 중 하나"""
    if yes:
        return ''
    while True:
        r = input(msg).strip().lower()
        if r in ('', 's', 'q'):
            return r


def move_start():
    r = subprocess.run([sys.executable, os.path.join(HERE, 'current_control.py'), '--move', START_POSE], cwd=HERE)
    return r.returncode == 0


def run_once(step, var, T, extra, tag):
    desc, cmd = build_cmd(step, var, T, extra, tag)
    print(f'\n=== {step["id"]} | {desc} | 물체 {step["payload"] * 1000:.0f} g | {T:g}초 ===')
    print('  ' + show(cmd))
    if not move_start():
        print('  [알림] 시작 자세 이동이 끝나지 않음. 팔 상태를 보고 다시 한다.')
        return None
    t0 = time.time()
    subprocess.run(cmd + ['--yes'], cwd=HERE)
    files = [f for f in glob.glob(os.path.join(LOG_DIR, f'*_{tag}_settings.json')) if os.path.getmtime(f) >= t0 - 1]
    if not files:
        print('  [알림] 기록 파일을 찾지 못함 (실행 전에 멈췄을 수 있음)')
        return None
    path = max(files, key=os.path.getmtime)
    with open(path) as f:
        d = json.load(f)
    res = {'variant': var, 'T': T, 'extra': list(extra), 'log': os.path.basename(path).replace('_settings.json', ''),
           'reason': d.get('reason', ''), 'mean4_deg': d.get('mean4_deg'), 'error_deg': d.get('error_deg', {}),
           'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    res['ok'] = res['reason'] == '끝까지 완료'
    return res


def diagnose(res, step):
    """멈춘 이유를 보고 첫 플랜 B 를 바꿀지 정한다. (추가 인자, 설명) 또는 None"""
    hints = []
    for j, st in res.get('error_deg', {}).items():
        if st.get('sat_ratio', 0) > 0.05:
            hints.append(f'{j} 전류 상한에 {100 * st["sat_ratio"]:.0f}% 닿음 → 상한 올리기(--limit-ma, 위팔 최대 1000) 또는 물체 줄이기')
    for h in hints:
        print('  [진단] ' + h)
    m = re.search(r't=([\d.]+)s', res['reason'])
    if m and step['payload'] > 0 and float(m.group(1)) < 3.0:
        print('  [진단] 움직이기 전(가상 물체 켜는 중)에 멈춤 → 물체를 더 천천히 켬')
        return (['--payload-ramp', '2.0', '--hold-before', '4'], '가상 물체를 2초 동안 천천히 켜기 (움직이기 전 4초)')
    return None


def run_step(step, pg, yes=False, var=None, T=None, extra=()):
    """한 단계 실행 + 플랜 B. True 끝까지 감 / False 플랜 B 를 다 씀·오류 / 'skip' / 'quit'"""
    rec = pg.setdefault(step['id'], {'payload': step['payload'], 'tries': []})
    ladder = [(var or step['variant'], T or step['T'], list(extra), '기본 설정')]
    fb_i, first = 0, True
    while ladder:
        v, t, ex, why = ladder.pop(0)
        n = len(rec['tries']) + 1
        r = ask(f'[{step["id"]} #{n}] {why}. Enter 실행 / s 이 단계 건너뜀 / q 끝: ', yes and first)
        first = False
        if r in ('s', 'q'):
            rec['status'] = rec.get('status', 'skipped')
            save_progress(pg)
            return 'skip' if r == 's' else 'quit'
        res = run_once(step, v, t, ex, f'{step["id"]}_{v}_T{int(t)}_{n}')
        if res is None:
            rec['status'] = 'error'
            save_progress(pg)
            return False
        rec['tries'].append(res)
        print(f'  결과: {res["reason"]}' + (f', 관절 평균 오차 {res["mean4_deg"]:.2f}°' if res['mean4_deg'] is not None else ''))
        if res['ok']:
            rec['status'] = 'done'
            rec['final'] = res
            save_progress(pg)
            return True
        rec['status'] = 'failed'
        save_progress(pg)
        d = diagnose(res, step)
        if d and not ex:
            ladder.insert(0, (v, t, d[0], d[1]))
            continue
        if fb_i < len(step['fallbacks']):
            fv, ft, why2 = step['fallbacks'][fb_i]
            fb_i += 1
            fv = v if fv == 'again' else fv
            ladder.append((fv, ft or t, ex, f'플랜 B {fb_i}: {why2}'))
            print('  남은 플랜 B: ' + ' → '.join(f'{x[0]}' + (f'({x[1]:g}초)' if x[1] else '')
                                             for x in step['fallbacks'][fb_i - 1:]))
    print(f'  {step["id"]}: 플랜 B 를 다 썼다. 10차_실험_안내.md 의 "다 안 될 때" 를 본다.')
    return False


def partner_needed(pg, steps):
    """플랜 B 로 6초가 된 단계가 있으면 같은 물체의 다른 제어기도 6초로 돌려야 비교가 된다."""
    out = []
    for s in steps:
        f = pg.get(s['id'], {}).get('final')
        if not f or f['T'] == s['T']:
            continue
        for o in steps:
            if o is s or o['payload'] != s['payload'] or o['variant'][:3] == s['variant'][:3]:
                continue
            pid = o['id'] + f'_T{int(f["T"])}'
            if pg.get(pid, {}).get('status') != 'done':
                out.append(dict(o, id=pid, T=f['T']))
    return out


def run_list(steps, a):
    pg = load_progress()
    started = a.from_ is None
    for s in steps:
        if not started and s['id'] != a.from_:
            continue
        started = True
        if pg.get(s['id'], {}).get('status') == 'done' and not a.redo:
            print(f'{s["id"]}: 이미 끝남 (--redo 로 다시)')
            continue
        if a.real_payload:
            s = dict(s, real=True)
        ok = run_step(s, pg, a.yes)
        if ok == 'quit' or (ok is not True and ask('q 로 끝, Enter 로 다음 단계: ') == 'q'):
            break
    for s in partner_needed(load_progress(), steps):
        print(f'\n{s["id"]}: 같은 물체에서 다른 제어기가 {s["T"]:g}초로 끝났다. 비교용으로 이 제어기도 {s["T"]:g}초로 돌린다.')
        run_step(dict(s, fallbacks=s['fallbacks'][:1]), pg, a.yes)
    print_status(load_progress())


# ---------------------------------------------------------------- 확인·표
def check():
    from omx_dynamics import dyn
    from omx_gravity import gravity_torque
    lim = [450, 900, 650, 450]
    d = [0.8, 0.4, -0.5, 0.6]
    print('1) 경로 위 중력 + 가상 물체 전류 [mA] (kt 1.5, 움직임에 드는 힘 제외) / 전류 상한', lim)
    for m in (0.0, 0.05, 0.1, 0.2):
        pk = [0.0] * 4
        for n in range(101):
            s = n / 100
            s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            g = gravity_torque([d[k] * s for k in range(4)], m)
            pk = [max(pk[k], abs(g[k]) / 1.5 * 1000) for k in range(4)]
        flag = ['  상한 80% 넘음' if pk[k] > 0.8 * lim[k] else '' for k in range(4)]
        print(f'   {m * 1000:5.0f} g: ' + ' / '.join(f'{pk[k]:4.0f}{flag[k]}' for k in range(4)))
    M0, _ = dyn([0.0] * 4, [0.0] * 4)
    print('\n2) SMC 변형별 0 자세 유효 비례 / 미분 게인 (PID 9차: 비례 3/8/8/4, 미분 0.1/0.1/0.1/0.05)')
    for name in ('smc', 'smc_low', 'smc_rl@0', 'smc_rl@50', 'smc_rl@100', 'smc_dk@0', 'smc_dk@50'):
        if '@' in name:
            lam, k4, _ = rl_gains(int(name.split('@')[1]) / 1000, table=DK_MEAN if name.startswith('smc_dk') else None)
        else:
            args = VARIANTS[name][1]
            lam = [float(x) for x in args[args.index('--lam') + 1].split(',')]
            k4 = [float(x) for x in args[args.index('--k4') + 1].split(',')]
        kp = [M0[k][k] * lam[k] * k4[k] for k in range(4)]
        kd = [M0[k][k] * (lam[k] + k4[k]) for k in range(4)]
        print(f'   {name:11s} λ {lam} K4 {k4}\n'
              f'               비례 ' + '/'.join(f'{x:.2f}' for x in kp) + '  미분 ' + '/'.join(f'{x:.3f}' for x in kd))
    print('\n3) 적분 항 없는 SMC 의 예상 남는 오차 [°] (물체 중력 / 유효 비례 게인, 경로 끝 자세)')
    qe = d
    Me, _ = dyn(qe, [0.0] * 4)
    for m in (0.05, 0.1):
        dg = [a_ - b_ for a_, b_ in zip(gravity_torque(qe, m), gravity_torque(qe))]
        for name in ('smc', 'smc_low'):
            args = VARIANTS[name][1]
            lam = [float(x) for x in args[args.index('--lam') + 1].split(',')]
            k4 = [float(x) for x in args[args.index('--k4') + 1].split(',')]
            e = [57.3 * abs(dg[k]) / (Me[k][k] * lam[k] * k4[k]) for k in range(4)]
            print(f'   {m * 1000:3.0f} g {name:8s}: ' + ' / '.join(f'{x:.1f}' for x in e))
    print('   (PID 는 적분 항이 최대 0.2 N·m 까지 메운다. 100 g 위팔은 약 0.3 N·m 라 조금 남는다 → extra 의 pid_i4)')
    print('\n4) 강화학습 평균 게인 → 실제 로봇 (λ, K4, 관절별 K1∼K3)')
    for m in (0.0, 0.05, 0.1):
        lam, k4, k123 = rl_gains(m)
        print(f'   {m * 1000:3.0f} g: λ {lam} K4 {k4} K3 {[k123[3 * j + 2] for j in range(4)]}')
    print('\n5) 단계: main ' + ', '.join(s['id'] for s in MAIN) + ' / extra ' + ', '.join(s['id'] for s in extra_steps(0.1)))


def plan(a):
    for title, steps in (('main (필수)', MAIN), (f'extra (선택, {a.payload * 1000:.0f} g)', extra_steps(a.payload))):
        print(f'## {title}')
        for s in steps:
            desc, cmd = build_cmd(s, s['variant'], s['T'])
            print(f'{s["id"]}: {desc}, 물체 {s["payload"] * 1000:.0f} g, {s["T"]:g}초' + (f'  ({s["note"]})' if s['note'] else ''))
            print('   python3 ' + show(cmd))
            print('   플랜 B: ' + ' → '.join(f'{x[0]}' + (f'({x[1]:g}초)' if x[1] else '') for x in s['fallbacks']))
        print()


def print_status(pg):
    print('\n단계 | 상태 | 시도 | 마지막 결과')
    for sid, r in pg.items():
        last = r['tries'][-1] if r.get('tries') else {}
        m = last.get('mean4_deg')
        print(f'{sid} | {r.get("status", "")} | {len(r.get("tries", []))} | {last.get("variant", "")} {last.get("T", "")}초 '
              f'{last.get("reason", "")}' + (f', {m:.2f}°' if m is not None else ''))


def table():
    pg = load_progress()
    lines = ['# 10차 결과표 (run10.py table 이 만듦)', '',
             '오차는 목표 각도와 실제 각도 차이의 절댓값 평균이다. 전류 변화는 전류 명령이 한 주기(0.01초)에 바뀐 양의 평균이다.', '',
             '| 단계 | 물체 | 설정 | 경로 | 결과 | 관절1 | 관절2 | 관절3 | 관절4 | 관절 평균 | 움직이는 구간 평균 | 전류 변화 위팔/아래팔 [mA] | 기록 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for sid, r in pg.items():
        for i, t in enumerate(r.get('tries', [])):
            e = t.get('error_deg', {})
            cell = lambda j: f'{e[j]["mean_abs"]:.2f} / {e[j]["max_abs"]:.2f}' if j in e else ''
            mv = [e[j]['moving_mean_abs'] for j in e if e[j].get('moving_mean_abs') is not None]
            dc = '/'.join(f'{e[j]["dcur_mean_ma"]:.1f}' for j in ('joint2', 'joint3') if j in e and 'dcur_mean_ma' in e[j])
            res = '완주' if t['reason'] == '끝까지 완료' else t['reason'].replace('|', '/')[:60]
            mark = ' (최종)' if r.get('final') == t else ''
            m4 = f'{t["mean4_deg"]:.2f}' if t.get('mean4_deg') is not None else ''
            mvs = f'{sum(mv) / len(mv):.2f}' if mv else ''
            cfg = (t['variant'] + ' ' + ' '.join(t['extra'])).strip()
            lines.append(f'| {sid}{mark} | {r["payload"] * 1000:.0f} g | {cfg} | {t["T"]:g}초 | {res} | '
                         f'{cell("joint1")} | {cell("joint2")} | {cell("joint3")} | {cell("joint4")} | '
                         f'{m4} | {mvs} | {dc} | {t["log"]} |')
    lines += ['', '관절 칸은 평균 / 최대 [°]. 범위는 "∼"로 쓴다 (GitHub 취소선 방지).']
    out = os.path.join(LOG_DIR, '10차_결과표.md')
    with open(out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'\n저장: {out}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib 없음: 그림은 건너뜀 (pip install matplotlib)')
        return
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    kr = [x for x in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans KR', 'Malgun Gothic') if x in have]
    if kr:
        plt.rcParams['font.family'] = kr[0]
    else:
        print('한글 글꼴 없음: 그림 글자가 깨질 수 있다 (sudo apt install fonts-nanum)')
    pts = {}
    for sid, r in pg.items():
        f = r.get('final')
        if not f or not sid.startswith('M') or f['T'] != 3.0:
            continue
        ctrl = 'PID' if f['variant'].startswith('pid') else 'SMC'
        pts.setdefault(ctrl, []).append((r['payload'] * 1000, f['mean4_deg']))
    if pts:
        os.makedirs(FIG_DIR, exist_ok=True)
        fig, ax = plt.subplots(figsize=(5, 3.4))
        for ctrl, v in sorted(pts.items()):
            v.sort()
            ax.plot([x for x, _ in v], [y for _, y in v], 'o-', label=ctrl)
        ax.set_xlabel('물체 무게 [g]')
        ax.set_ylabel('관절 평균 오차 [°]')
        ax.set_xticks([0, 50, 100])
        ax.grid(alpha=0.3)
        ax.legend()
        fig.tight_layout()
        p = os.path.join(FIG_DIR, 'fig10_payload.png')
        fig.savefig(p, dpi=200)
        print(f'그림: {p}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['check', 'plan', 'main', 'extra', 'repeat', 'one', 'table', 'status'])
    ap.add_argument('step', nargs='?', help='one: 단계 이름 (예: M100s)')
    ap.add_argument('--from', dest='from_', help='이 단계부터')
    ap.add_argument('--yes', action='store_true', help='단계 시작 때 묻지 않음 (플랜 B 는 항상 물음)')
    ap.add_argument('--redo', action='store_true', help='이미 끝난 단계도 다시')
    ap.add_argument('--payload', type=float, default=0.1, help='extra 에 쓸 물체 [kg] (main 에서 100 g 이 안 되면 0.05)')
    ap.add_argument('--real-payload', action='store_true', help='가상 물체 대신 실제 물체를 집게에 달고 함 (--payload 를 안 넘김)')
    ap.add_argument('--variant', help='one: 설정 이름 (' + ', '.join(list(VARIANTS) + ['smc_rl', 'smc_rl_low', 'smc_rlt', 'smc_rlt_low', 'smc_dk', 'smc_dk_low', 'smc_dkt', 'smc_dkt_low', 'smc_dkj', 'smc_dkj_low']) + ')')
    ap.add_argument('--T', type=float, help='one: 경로 시간 [s]')
    ap.add_argument('--n', type=int, default=2, help='repeat: 반복 횟수')
    ap.add_argument('--extra', default='', help='one: pid_control.py 에 더 넘길 인자, 예: --extra="--limit-ma 450,1000,700,450"')
    a = ap.parse_args()

    if a.cmd == 'check':
        check()
    elif a.cmd == 'plan':
        plan(a)
    elif a.cmd == 'status':
        print_status(load_progress())
    elif a.cmd == 'table':
        table()
    elif a.cmd == 'main':
        run_list(MAIN, a)
    elif a.cmd == 'extra':
        run_list(extra_steps(a.payload), a)
    elif a.cmd == 'one':
        steps = {s['id']: s for s in MAIN + extra_steps(a.payload)}
        if a.step not in steps:
            sys.exit('단계 이름: ' + ', '.join(steps))
        s = dict(steps[a.step], real=a.real_payload)
        if a.variant and a.variant not in VARIANTS and a.variant not in ('smc_rl', 'smc_rl_low', 'smc_rlt', 'smc_rlt_low', 'smc_dk', 'smc_dk_low', 'smc_dkt', 'smc_dkt_low', 'smc_dkj', 'smc_dkj_low'):
            sys.exit('--variant 이름이 없다')
        run_step(s, load_progress(), a.yes, a.variant, a.T, shlex.split(a.extra))
    elif a.cmd == 'repeat':
        pg = load_progress()
        for s in MAIN:
            f = pg.get(s['id'], {}).get('final')
            if not f:
                print(f'{s["id"]}: 끝까지 간 기록이 없어 건너뜀')
                continue
            for k in range(a.n):
                rid = f'{s["id"]}_r{k + 1}'
                if pg.get(rid, {}).get('status') == 'done' and not a.redo:
                    continue
                run_step(dict(s, id=rid, fallbacks=[]), pg, a.yes, f['variant'], f['T'], f['extra'])


if __name__ == '__main__':
    main()

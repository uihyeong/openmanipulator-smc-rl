"""9차 보고서 그림 2장을 logs/ 의 측정 기록으로 만든다.

  python3 figures/make_figures.py
  → figures/fig1_joint3_balance.png, figures/fig2_cycle_budget.png
"""
import csv
import glob
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

for _f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',):
    if os.path.exists(_f):
        font_manager.fontManager.addfont(_f)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, 'logs')
OUT = os.path.join(ROOT, 'figures')

plt.rcParams.update({
    'font.family': 'Noto Sans CJK JP',
    'font.size': 10,
    'axes.edgecolor': '#b5b3ad',
    'axes.labelcolor': '#52514e',
    'xtick.color': '#52514e',
    'ytick.color': '#52514e',
    'axes.spines.top': False,
    'axes.spines.right': False,
})
INK = '#0b0b0b'
INK2 = '#52514e'
BLUE = '#2a78d6'      # 범주 1
ORANGE = '#eb6834'    # 범주 2
BAND = '#e9e8e4'


def load(name):
    return list(csv.DictReader(open(os.path.join(LOGS, name))))


def sweep(rows, joint, hold):
    """배율이 바뀌기 시작한 뒤의 (배율, 위로 움직인 각도[°]) 목록."""
    q0 = float(rows[0][f'q{joint}'])
    xs, ys = [], []
    for r in rows:
        if float(r['t']) < hold:
            continue
        xs.append(float(r['scale']))
        ys.append(-(float(r[f'q{joint}']) - q0) * 57.29578)   # + 가 위쪽
    return xs, ys


def fig1():
    down = load('current_20261201_134735_gravity_13.csv')   # 1.0 → 0.3
    up = load('current_20261201_140532_gravity_13.csv')     # 1.0 → 2.0
    xd, yd = sweep(down, 3, 2.0)
    xu, yu = sweep(up, 3, 2.0)
    s_down, s_up = 0.61, 1.83
    s_bal = (s_down + s_up) / 2

    fig, ax = plt.subplots(figsize=(7.2, 3.9), dpi=200)
    ax.axvspan(s_down, s_up, color=BAND, zorder=0)
    ax.text(1.52, 6.9, '마찰로 멈춰 있는 구간', ha='center', va='center', color=INK2, fontsize=9.5)
    ax.axhline(0, color='#cfcdc7', lw=0.8, zorder=1)
    ax.axvline(1.0, color=INK2, lw=1, ls=(0, (2, 2)), zorder=1)
    ax.text(1.0, -7.6, '처음 계산값\n(1.8 N·m/A 가정)', ha='center', va='bottom', color=INK2, fontsize=8.5,
            bbox=dict(fc='white', ec='none', pad=1))
    ax.axvline(s_bal, color=INK, lw=1.2, ls=(0, (4, 2)), zorder=1)
    ax.text(s_bal + 0.03, -5.0, f'균형점 {s_bal:.2f}배\n→ 약 1.5 N·m/A', ha='left', va='bottom', color=INK, fontsize=9)

    ax.plot(xd, yd, color=BLUE, lw=2, zorder=3, solid_capstyle='round')
    ax.plot(xu, yu, color=ORANGE, lw=2, zorder=3, solid_capstyle='round')
    ax.annotate(f'{s_down:.2f}배에서\n처지기 시작', xy=(s_down, -0.6), xytext=(0.36, -3.6),
                color=BLUE, fontsize=9, arrowprops=dict(arrowstyle='-', color=BLUE, lw=0.8))
    ax.annotate(f'{s_up:.2f}배에서\n올라가기 시작', xy=(s_up, 0.6), xytext=(1.88, 3.0),
                color=ORANGE, fontsize=9, arrowprops=dict(arrowstyle='-', color=ORANGE, lw=0.8))
    ax.text(0.80, 0.55, '전류를 줄여 감', color=BLUE, fontsize=9, ha='center')
    ax.text(1.45, 0.55, '전류를 늘려 감', color=ORANGE, fontsize=9, ha='center')

    ax.set_xlim(0.3, 2.1)
    ax.set_ylim(-8, 8)
    ax.set_xlabel('준 전류 / 중력 버티기 계산 전류 (배)')
    ax.set_ylabel('아래팔이 움직인 각도 (°, 위쪽 +)')
    ax.grid(axis='y', color='#eeedea', lw=0.6)
    ax.set_title('아래팔(관절 3)에 주는 전류를 천천히 바꿀 때 움직이기 시작하는 지점',
                 loc='left', color=INK, fontsize=10.5)
    fig.tight_layout()
    p = os.path.join(OUT, 'fig1_joint3_balance.png')
    fig.savefig(p)
    print(p)


def fig2():
    n = 0
    n_dt = 0
    comm_sum = 0.0
    comm_max = 0.0
    dt_max = 0.0
    for f in sorted(glob.glob(os.path.join(LOGS, 'current_*_settings.json'))):
        s = json.load(open(f))
        c, d = s['comm_ms'], s['loop_dt_ms']
        n += c['n']
        n_dt += d['n']
        comm_sum += c['mean'] * c['n']
        comm_max = max(comm_max, c['max'])
        dt_max = max(dt_max, d['max'])
    comm = comm_sum / n
    spare = 10.0 - comm

    fig, ax = plt.subplots(figsize=(7.2, 2.0), dpi=200)
    ax.barh(0, comm, height=0.45, color=BLUE, zorder=2)
    ax.barh(0, spare, left=comm + 0.04, height=0.45, color=BAND, zorder=2)
    ax.text(comm / 2, 0, f'모터와 주고받기  평균 {comm:.1f} ms', ha='center', va='center', color='white', fontsize=9.5)
    ax.text((comm_max + 10.0) / 2, 0, f'남는 시간\n약 {spare:.1f} ms', ha='center', va='center', color=INK, fontsize=9)
    ax.plot([comm_max, comm_max], [-0.33, 0.33], color=INK, lw=1.2, zorder=3)
    ax.text(comm_max, 0.36, f'가장 길 때 {comm_max:.1f} ms', ha='center', va='bottom', color=INK2, fontsize=8.5)
    ax.set_xlim(0, 10)
    ax.set_ylim(-0.5, 0.75)
    ax.set_yticks([])
    ax.spines['left'].set_visible(False)
    ax.set_xticks(range(0, 11, 2))
    ax.set_xlabel('한 번 반복하는 0.01초(10 ms) 안의 시간 (ms)')
    ax.set_title(f'전류 제어 한 번 반복의 시간 구성 (측정 {n_dt:,}회, 반복 간격 최대 {dt_max:.2f} ms)',
                 loc='left', color=INK, fontsize=10.5)
    fig.tight_layout()
    p = os.path.join(OUT, 'fig2_cycle_budget.png')
    fig.savefig(p)
    print(p)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    fig1()
    fig2()

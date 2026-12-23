"""32.6.1(2D 꼬리 — 우리 SOC가 더 긴 경우) 그림. 저장소 최상위에서:

    python3 docs/pictures/32_3d_experiment_results/make_figures.py

data/의 저장된 시나리오에 두 방법을 다시 돌려 그린다(숫자를 손으로 적은 것은 fig01 집계뿐). 칸은 "행·열".
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from analyze_tail import arr, pos, run  # noqa: E402

plt.rcParams['font.family'] = 'NanumGothic'
plt.rcParams['axes.unicode_minus'] = False
C_OURS, C_FULL, C_OLD = '#d1495b', '#2e6fb7', '#8a8a8a'


def save(fig, name):
    fig.savefig(HERE / f'{name}.png', dpi=130, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def fig_breakdown():
    """우리가 더 긴 200개에서 늘어난 4,504스텝이 어디서 왔나(analyze_tail.py 출력)."""
    parts = [('영향받은 로봇이 정말 늦음\n(우회 1,918 + 기다림 366)', 2284, C_OURS),
             ('손대지 않은 로봇\n(전체 재계획이 앞당김)', 1590, C_FULL),
             ('비켜 준 로봇이 늦게 돌아옴\n(Tier 1~2)', 630, '#e0a030')]
    fig, ax = plt.subplots(figsize=(10, 2.5))
    x = 0
    for label, v, c in parts:
        ax.barh(0, v, left=x, color=c, edgecolor='white', linewidth=2, height=0.6)
        ax.text(x + v / 2, 0, f'{v:,}\n({v / 4504:.0%})', ha='center', va='center', color='white', fontsize=12, weight='bold')
        ax.text(x + v / 2, 0.38, label, ha='center', va='bottom', fontsize=10)
        x += v
    ax.set_xlim(0, 4504)
    ax.set_ylim(-0.35, 0.95)
    ax.axis('off')
    ax.set_title('우리 SOC가 더 긴 200개: 늘어난 4,504스텝의 출처', fontsize=13)
    save(fig, 'fig01_tail_breakdown')


def fig_untouched():
    x = run(HERE / 'data/case1_standing64_open_200_4.json')
    r, ts = 143, range(60, 80)
    goal = x['I'][r][-1]
    fig, ax = plt.subplots(figsize=(11, 3.2))
    for row, (key, name) in enumerate((('I', '처음 계획'), ('F', '전체 재계획'), ('O', '우리 방법'))):
        y = 2 - row
        for t in ts:
            on = pos(x[key][r], t) == goal
            ax.add_patch(Rectangle((t, y + 0.1), 1, 0.8, fc='#bfe3c4' if on else C_OURS, ec='white', lw=1.5))
            who = [i for i, p in x[key].items() if i != r and pos(p, t) == goal]
            if who:
                ax.text(t + 0.5, y + 0.5, f'{who[0]}번\n지나감', ha='center', va='center', color='white', fontsize=7.5, weight='bold')
            elif not on:
                ax.text(t + 0.5, y + 0.5, '비킴', ha='center', va='center', color='white', fontsize=8, weight='bold')
        ax.text(59.8, y + 0.5, name, ha='right', va='center', fontsize=11)
        ax.text(80.2, y + 0.5, f'SOC에 {arr(x[key][r])}로 셈', ha='left', va='center', fontsize=11)
    for t in ts:
        ax.text(t + 0.5, -0.12, str(t), ha='center', va='center', fontsize=8)
    ax.text(70, -0.5, '시각(스텝)', ha='center', fontsize=10)
    ax.set_xlim(56, 85)
    ax.set_ylim(-0.6, 3.1)
    ax.axis('off')
    ax.set_title(f'사례 1. {r}번 로봇이 목적지({goal[1]}행 {goal[0]}열)에 서 있나 — 초록 = 서 있음, 빨강 = 한 칸 비켜 있음', fontsize=12)
    save(fig, 'fig02_untouched_robot')


def fig_detour():
    x = run(HERE / 'data/case2_standing32_corridor_40_45.json')
    rows, t0 = x['d']['map'], x['t0']
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.6))
    for ax, key, name, c in ((axes[0], 'F', '전체 재계획', C_FULL), (axes[1], 'O', '우리 방법', C_OURS)):
        for y, line in enumerate(rows):
            for cx, ch in enumerate(line):
                if ch != '.':
                    ax.add_patch(Rectangle((cx - .5, y - .5), 1, 1, fc='#5a5a5a', ec='none'))
        for i, p in x[key].items():
            if i != 1 and arr(p) <= 26 and p[-1][0] <= 24 and p[-1][1] >= 15:
                g = p[-1]
                hot = i == 25
                ax.add_patch(Rectangle((g[0] - .42, g[1] - .42), .84, .84, fc='#f3a712' if hot else '#d9d9d9', ec='#666', lw=.6))
                ax.text(g[0], g[1], str(i), ha='center', va='center', fontsize=7, weight='bold' if hot else 'normal')
        for ox, oy in x['obs']:
            ax.add_patch(Rectangle((ox - .5, oy - .5), 1, 1, fc='black', ec='black'))
            ax.text(ox, oy, 'X', ha='center', va='center', color='white', fontsize=9, weight='bold')
        p = [pos(x[key][1], t) for t in range(t0, arr(x[key][1]) + 1)]
        ax.plot([a for a, _ in p], [b for _, b in p], '-', color=c, lw=3, alpha=.85)
        ax.plot(*p[0], 'o', color=c, ms=11, mec='black')
        ax.plot(*p[-1], '*', color=c, ms=18, mec='black')
        moves = sum(a != b for a, b in zip(p, p[1:]))
        ax.set_title(f'{name}: 1번 로봇 {moves}칸 이동, {arr(x[key][1])}스텝에 도착', fontsize=13, color=c)
        ax.set_xlim(-.5, 24.5)
        ax.set_ylim(31.5, 14.5)
        ax.set_aspect('equal')
        ax.set_xticks(range(0, 25, 2))
        ax.set_yticks(range(15, 32))
        ax.set_xlabel('열')
        ax.set_ylabel('행')
    axes[0].annotate('25번이 1스텝만\n21행 0열로 비킴', (1, 21), (7.2, 19.0), fontsize=10, weight='bold', bbox=dict(fc='white', ec='#f3a712'),
                     arrowprops=dict(arrowstyle='->', lw=1.5))
    axes[1].annotate('25번은 고정\n(부탁하지 않음)', (1, 21), (7.2, 19.0), fontsize=10, weight='bold', bbox=dict(fc='white', ec='#f3a712'),
                     arrowprops=dict(arrowstyle='->', lw=1.5))
    fig.suptitle('사례 2. 진짜 우회 — 동그라미 = 재계획 순간(16스텝), 별 = 목적지, X = 새 장애물, 회색 = 26스텝까지 목적지에 선 로봇', fontsize=12)
    fig.tight_layout()
    save(fig, 'fig03_real_detour')


if __name__ == '__main__':
    fig_breakdown()
    fig_untouched()
    fig_detour()

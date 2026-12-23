"""35장(길을 막는 장애물 수) 그림. 저장소 최상위에서: python3 docs/pictures/35_multi_obstacle/make_figures.py

tools/results/multi_obstacle/의 CSV만 읽는다(손으로 적은 숫자 없음).
"""
import csv
from pathlib import Path
from statistics import mean, median

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
DATA = HERE.parents[2] / 'tools/results/multi_obstacle'
NS = (1, 3, 5, 10)
C_OURS, C_FULL, INK, SUB = '#d1495b', '#2e6fb7', '#222222', '#666666'
KR = {'open': '넓은 맵', 'corridor': '좁은 통로'}
plt.rcParams.update({'font.family': 'NanumGothic', 'axes.unicode_minus': False, 'axes.spines.top': False,
                     'axes.spines.right': False, 'axes.edgecolor': '#bbbbbb', 'xtick.color': SUB, 'ytick.color': SUB,
                     'axes.labelcolor': SUB, 'text.color': INK})


def rows(kind, size, n, m, a):
    return [r for r in csv.DictReader(open(DATA / f'{kind}_{size}_{n}.csv')) if r['map'] == m and int(r['num_agents']) == a]


def panel(ax, full, ours, title, fmt):
    for v, c, name, mk in ((full, C_FULL, '전체 재계획', 's'), (ours, C_OURS, '우리 방법', 'o')):
        ax.plot(NS, v, color=c, lw=2, marker=mk, ms=8, mec='white', mew=1.5, label=name)
    for i in (0, -1):
        up, dn = ((full, ours) if full[i] >= ours[i] else (ours, full))
        ax.annotate(fmt(up[i]), (NS[i], up[i]), xytext=(-7 if i == 0 else 0, 9), textcoords='offset points', ha='center', fontsize=9)
        ax.annotate(fmt(dn[i]), (NS[i], dn[i]), xytext=(0, -17), textcoords='offset points', ha='center', fontsize=9)
    ax.set_title(title, fontsize=11)
    ax.set_xticks(NS)
    ax.set_xlim(0, 11)
    ax.grid(axis='y', color='#eeeeee')
    ax.set_axisbelow(True)


def finish(fig, axes, ylabel, title, name):
    for ax in axes[-1]:
        ax.set_xlabel('길을 막는 장애물 수')
    for r in axes:
        r[0].set_ylabel(ylabel)
    h, lab = axes[0][0].get_legend_handles_labels()
    fig.legend(h, lab, loc='upper right', ncol=2, frameon=False, fontsize=11)
    fig.suptitle(title, fontsize=14, x=0.01, ha='left')
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(HERE / name, dpi=130, facecolor='white')
    plt.close(fig)


def ms(v):
    return f'{v / 1000:.1f}초' if v >= 1000 else f'{v:.0f} ms' if v >= 10 else f'{v:.1f} ms'


def fig_time():
    fig, axes = plt.subplots(2, 4, figsize=(15, 7), sharey=True)
    for i, m in enumerate(KR):
        for j, (s, a) in enumerate(((64, 100), (64, 200), (128, 300), (128, 500))):
            d = [rows('time', s, n, m, a) for n in NS]
            f, o = ([median(float(r[k]) for r in g) for g in d] for k in ('full_replan_ms', 'selective_replan_ms'))
            axes[i][j].set_yscale('log')
            panel(axes[i][j], f, o, f'{KR[m]} {s}×{s}, 로봇 {a}대', ms)
            axes[i][j].set_ylim(0.4, 60000)
    finish(fig, axes, '계산 시간 중앙값 (ms, 로그 눈금)', '재계획 계산 시간', 'fig01_time.png')


def fig_success():
    fig, axes = plt.subplots(1, 4, figsize=(15, 4.2), sharey=True)
    for ax, a in zip(axes, (50, 100, 150, 200)):
        d = [rows('quality', 64, n, 'corridor', a) for n in NS]
        f, o = ([100 * mean(r[k] == '1' for r in g) for g in d] for k in ('full_replan_ok', 'selective_replan_ok'))
        panel(ax, f, o, f'좁은 통로 64×64, 로봇 {a}대', lambda v: f'{v:.0f}')
        ax.set_ylim(55, 106)
    finish(fig, [axes], '성공한 시나리오 (100개 중)', '성공률 (세로축은 55부터)', 'fig02_success.png')


def fig_changed():
    fig, axes = plt.subplots(1, 4, figsize=(15, 4.2))
    for ax, (s, a, m) in zip(axes, ((64, 200, 'open'), (64, 200, 'corridor'), (128, 500, 'open'), (128, 500, 'corridor'))):
        d = [[r for r in rows('quality', s, n, m, a) if r['full_replan_ok'] == r['selective_replan_ok'] == '1'] for n in NS]
        f, o = ([mean(int(r[k]) for r in g) for g in d] for k in ('full_replan_changed', 'selective_replan_changed'))
        panel(ax, f, o, f'{KR[m]} {s}×{s}, 로봇 {a}대', lambda v: f'{v:.1f}')
        ax.set_ylim(-12, 118)
    finish(fig, [axes], '길이 바뀐 로봇 수 (평균)', '길이 바뀐 로봇 수 (두 방법 모두 성공한 시나리오)', 'fig03_changed.png')


if __name__ == '__main__':
    fig_time()
    fig_success()
    fig_changed()

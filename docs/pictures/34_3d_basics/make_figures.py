"""34장(3D 기초 다지기) 그림 만들기. 저장소 최상위에서:

    python3 docs/pictures/34_3d_basics/make_figures.py

- 장난감(tools/study_3d/*.py)을 그대로 불러 그 결과로 그린다 → 장난감 숫자를 바꾸면 그림도 같이 바뀐다.
- 연결도는 graphviz(dot), 지도·시간 그림은 matplotlib. 글꼴 NanumGothic.
- 칸은 "행·열"로 적는다.
"""
import json
import math
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'tools/study_3d'))
import adg_toy  # noqa: E402
import diff_drive_toy as ddt  # noqa: E402
import follow_step_toy as fst  # noqa: E402

FONT = 'NanumGothic'
plt.rcParams['font.family'] = FONT
plt.rcParams['axes.unicode_minus'] = False
CA, CB = '#1f78b5', '#ff800d'
C_EXEC, C_ROS, C_DATA, C_BAD, C_OK = '#e3d7f5', '#cfe3fb', '#fff6c7', '#f8c9c9', '#d4f0d4'
HEAD = (f'graph [fontname="{FONT}", fontsize=13, bgcolor=white, pad=0.3, nodesep=0.35, ranksep=0.45];\n'
        f'node [fontname="{FONT}", fontsize=12, shape=box, style="rounded,filled", fillcolor=white, color="#555555"];\n'
        f'edge [fontname="{FONT}", fontsize=11, color="#444444"];\n')
NL = '\\n'


def dot(name, body, graph_attr='rankdir=TB;'):
    src = 'digraph G {\n' + HEAD + graph_attr + '\n' + body + '\n}\n'
    subprocess.run(['dot', '-Tpng', '-Gdpi=130', '-o', str(HERE / f'{name}.png')], input=src.encode(), check=True)


def node(n, label, fill='white', **kw):
    extra = ''.join(f', {k}="{v}"' for k, v in kw.items())
    return f'{n} [label="{label.replace(chr(10), NL)}", fillcolor="{fill}"{extra}];'


def edge(a, b, label='', **kw):
    extra = ''.join(f', {k}="{v}"' for k, v in kw.items())
    lab = f'label=" {label.replace(chr(10), NL + " ")}"' if label else 'label=""'
    return f'{a} -> {b} [{lab}{extra}];'


def save(fig, name):
    fig.savefig(HERE / f'{name}.png', dpi=130, bbox_inches='tight')
    plt.close(fig)


def grid(ax, rows, cols, title=None):
    for r in range(rows):
        for c in range(cols):
            ax.add_patch(Rectangle((c, -r - 1), 1, 1, fill=False, ec='#999999', lw=1))
            ax.text(c + 0.04, -r - 0.1, f'{r}행{c}열', fontsize=7, color='#888888', va='top')
    ax.set_xlim(-0.1, cols + 0.1)
    ax.set_ylim(-rows - 0.1, 0.1)
    ax.set_aspect('equal')
    ax.axis('off')
    if title:
        ax.set_title(title, fontsize=11)


def ctr(cell):
    r, c = cell
    return c + 0.5, -r - 0.5


def arrow(ax, p, q, color, lw=2.5, rad=0.0, **kw):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle='-|>', mutation_scale=16, color=color, lw=lw,
                                 connectionstyle=f'arc3,rad={rad}', **kw))


# ── 그림 34-1: 장난감 교차로 지도 ─────────────────────────────────────
def fig_toy_map():
    paths = adg_toy.example_cross()
    fig, ax = plt.subplots(figsize=(5.2, 4.2))
    grid(ax, 3, 4, '장난감 교차로: 계획(정수 번호 t)')
    for name, color, dy in (('A', CA, 0.12), ('B', CB, -0.12)):
        p = paths[name]
        for t in range(len(p) - 1):
            if p[t] != p[t + 1]:
                (x0, y0), (x1, y1) = ctr(p[t]), ctr(p[t + 1])
                arrow(ax, (x0, y0), (x1, y1), color)
        # 칸마다 그 칸에 있는 번호들
        cells = {}
        for t, c in enumerate(p):
            cells.setdefault(c, []).append(t)
        for c, ts in cells.items():
            x, y = ctr(c)
            lab = f'{name}: t={ts[0]}' if len(ts) == 1 else f'{name}: t={ts[0]}~{ts[-1]}'
            lx, ly = (x, y - 0.3) if name == 'A' else (x + 0.27, y + 0.22)
            ax.text(lx, ly, lab, ha='center', va='center', fontsize=9, color=color,
                    bbox=dict(boxstyle='round,pad=0.15', fc='white', ec=color, lw=0.8))
    ax.text(2.5, -1.5, '★', ha='center', va='center', fontsize=10, color='#d62629')
    ax.text(0.05, -3.35, '★ 1행2열 = 둘이 함께 쓰는 칸.  계획: A는 t=2→3에 떠나고, B는 0행2열에서 기다리다 t=3→4에 들어감',
            fontsize=8.5, va='top')
    save(fig, 'fig01_toy_map')


# ── 그림 34-2: 시간표 → 동작 → 약속 ───────────────────────────────────
def fig_plan_to_adg():
    paths = adg_toy.example_cross()
    actions = adg_toy.build_actions(paths)
    preds = adg_toy.build_cross_preds(actions)
    L = []
    # 왼쪽: 시간표
    for name, color in (('A', CA), ('B', CB)):
        cells = ' | '.join(f't{t}:{c[0]}행{c[1]}열' for t, c in enumerate(paths[name]))
        L.append(node(f'tt{name}', f'로봇 {name} 시간표\n{cells}', '#ffffff', color=color, fontsize=10, shape='box'))
    # 동작
    for i, A in enumerate(actions):
        color = CA if A['robot'] == 'A' else CB
        L.append(node(f'a{i}', f"{A['robot']}{A['index'] + 1}\n{A['frm'][0]}행{A['frm'][1]}열→{A['to'][0]}행{A['to'][1]}열\n(plan_t={A['plan_t']})",
                      '#ffffff', color=color, penwidth=2))
    L.append(node('w', 'B의 기다림 3번\n(t0→1, 1→2, 2→3)\n→ 동작으로 만들지 않음', '#eeeeee', color='#aaaaaa', fontcolor='#777777', style='rounded,filled,dashed'))
    L.append('{rank=same; a0; a1; a2;}')
    L.append('{rank=same; w; a3; a4;}')
    for name in 'AB':
        ids = [i for i, A in enumerate(actions) if A['robot'] == name]
        L.append(edge(f'tt{name}', f'a{ids[0]}', '1단계', style='dotted', color='#999999'))
        for u, v in zip(ids, ids[1:]):
            L.append(edge(f'a{u}', f'a{v}', '같은 로봇 순서', color=CA if name == 'A' else CB))
    L.append(edge('ttB', 'w', style='dotted', color='#999999'))
    for b, ps in enumerate(preds):
        for a in ps:
            L.append(edge(f'a{a}', f'a{b}', '2단계: 로봇 사이 약속\nA3이 끝나야(A가 1행3열에 도착)\nB1 출발', color='#d62629',
                          penwidth=2.5, fontcolor='#d62629'))
    dot('fig02_plan_to_adg', '\n'.join(L), 'rankdir=TB;')


# ── 그림 34-3: 약속 규칙의 세 경우 (칸 c 하나를 언제 누가 쓰나) ─────────
def fig_rule_cases():
    # (제목, a가 c에 있는 번호들, b가 c에 있는 번호들, [(앞, 뒤, 설명)] 약속, 결론)
    # 로봇 이름은 X·Y로 쓴다. 규칙의 a·b는 "떠나는 동작·들어오는 동작"이라는 자리 이름이라 로봇 이름과 섞이지 않게.
    cases = [
        ('① X가 먼저 쓰고, 떠난 뒤 Y가 들어옴', range(0, 3), range(4, 6),
         [('X', 2, 'Y', 3)], '약속 X → Y\n(a = X의 떠남 t2, b = Y의 들어옴 t3\n2 ≤ 3)'),
        ('② 같은 번호에 X가 빠지고 Y가 들어옴 (따라가기)', range(0, 3), range(3, 6),
         [('X', 2, 'Y', 2)], '약속 X → Y\n(2 ≤ 2, 같아도 약속)\nY는 X가 다음 칸 중심에 닿은 뒤 출발'),
        ('③ Y가 먼저 쓰고, 그 뒤에 X가 씀', range(5, 7), range(2, 4),
         [('Y', 3, 'X', 4)], '두 방향을 다 검사:\n· a=X 떠남 t6, b=Y 들어옴 t1 → 6 ≤ 1 아님, 없음\n· a=Y 떠남 t3, b=X 들어옴 t4 → 3 ≤ 4, 약속 Y → X'),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(14, 3.4))
    for ax, (title, occ_a, occ_b, promises, verdict) in zip(axes, cases):
        for y, occ, color, name in ((1, occ_a, CA, '로봇 X'), (0, occ_b, CB, '로봇 Y')):
            for t in occ:
                ax.add_patch(Rectangle((t, y - 0.3), 1, 0.6, fc=color, alpha=0.8, ec='white'))
            ax.text(-0.2, y, name, ha='right', va='center', fontsize=10, color=color)
        for (who, t_leave, other, t_enter) in promises:
            y0 = 1 if who == 'X' else 0
            y1 = 1 - y0
            # 떠남 = t_leave 칸의 오른쪽 끝, 들어옴 = t_enter 칸의 오른쪽 끝(그 번호에 출발해서 다음 번호에 도착)
            x0, x1 = t_leave + 1, t_enter + 1
            ax.add_patch(FancyArrowPatch((x0, y0 + (-0.32 if y0 else 0.32)), (x1, y1 + (0.32 if y0 else -0.32)),
                                         arrowstyle='-|>', mutation_scale=16, color='#d62629', lw=2.2))
            ax.text(x0, y0 + (0.42 if y0 else -0.45), f'{who} 떠남\n(plan_t={t_leave})', ha='center', fontsize=8,
                    va='bottom' if y0 else 'top', color='#555555')
            ax.text(x1, y1 + (-0.45 if y0 else 0.42), f'{other} 들어옴\n(plan_t={t_enter})', ha='center', fontsize=8,
                    va='top' if y0 else 'bottom', color='#555555')
        ax.set_xlim(-1.6, 8)
        ax.set_ylim(-1.3, 3.3)
        ax.set_xticks(range(0, 8))
        ax.set_xlabel('계획 번호 t  (색칠 = 그 번호에 칸 c에 있음)', fontsize=9)
        ax.set_yticks([])
        for sp in ('left', 'right', 'top'):
            ax.spines[sp].set_visible(False)
        ax.set_title(title, fontsize=10.5)
        ax.text(7.9, 3.25, verdict, ha='right', va='top', fontsize=9, color='#d62629',
                bbox=dict(boxstyle='round,pad=0.3', fc='#fdeaea', ec='none'))
    fig.suptitle('로봇 사이 약속 규칙(모든 동작 쌍을 두 방향으로 검사): 동작 a가 칸 c를 떠나고, 다른 로봇의 동작 b가 c로 들어오고, a.plan_t ≤ b.plan_t → a → b',
                 fontsize=11.5, y=1.05)
    fig.tight_layout()
    save(fig, 'fig03_rule_cases')


# ── 그림 34-4: 동작 하나의 상태 ───────────────────────────────────────
def fig_states():
    L = [
        node('s0', '0 아직\n(실행기만 알고 있음)', '#eeeeee'),
        node('s1', '1 내줌 = 하는 중\n(로봇에게 MOVE/WAIT 보냄)', C_ROS),
        node('s2', '2 끝남\n(로봇이 DONE 보고)', C_OK),
        node('cond', '내줄 수 있는 조건 (releasable)\n① 같은 로봇의 앞 동작이 모두 끝남\n② 그 로봇이 하는 중인 동작이 없음\n③ 들어오는 로봇 사이 약속(cross_preds)이 모두 끝남',
             C_DATA, shape='note'),
        edge('s0', 's1', 'release()'),
        edge('s1', 's2', 'done()\nfollower가 DONE'),
        edge('s1', 's0', 'unrelease()\n곧게 지나가기로 미리 보낸 것을\nfollower가 시작 전 취소(CANCELED)', style='dashed', color='#888888'),
        edge('cond', 's0', '0 → 1 전에 확인', style='dotted', color='#999999'),
    ]
    dot('fig04_states', '\n'.join(L), 'rankdir=LR;')


# ── 그림 34-5: 시계 따라 vs 약속 따라 ─────────────────────────────────
def occupancy(res, robot, cell):
    """robot이 cell을 쓰는 구간들: 그 칸으로 들어가기 시작 ~ 그 칸에서 나가는 동작이 끝날 때"""
    out = []
    acts = [(a, A) for a, A in enumerate(res['actions']) if A['robot'] == robot]
    for k, (a, A) in enumerate(acts):
        if A['to'] == cell:
            leave = next((b for b, B in acts[k + 1:] if B['frm'] == cell), None)
            out.append((res['start'][a], res['end'][leave] if leave is not None else res['t_end']))
    return out


def fig_clock_vs_adg():
    paths = adg_toy.example_cross()
    D = adg_toy.DT_NOM
    runs = [
        ('(가) 시계 따라 실행 (ADG 없음) — A가 계획보다 2배 느림', {'A': 2.0 * D, 'B': 0.6 * D}, 'clock'),
        ('(나) 약속 따라 실행 (ADG) — 같은 속도', {'A': 2.0 * D, 'B': 0.6 * D}, 'adg'),
        ('(다) 약속 따라 실행 (ADG) — A가 계획보다 2배 빠름', {'A': 0.5 * D, 'B': 0.6 * D}, 'adg'),
    ]
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.4), sharex=True)
    star = (1, 2)
    for ax, (title, move_s, mode) in zip(axes, runs):
        res = adg_toy.simulate(paths, move_s, mode)
        for a, A in enumerate(res['actions']):
            y = 1 if A['robot'] == 'A' else 0
            color = CA if A['robot'] == 'A' else CB
            s, e = res['start'][a], res['end'][a]
            ax.barh(y, e - s, left=s, height=0.5, color=color, alpha=0.85, ec='white')
            ax.text((s + e) / 2, y, f"{A['robot']}{A['index'] + 1}", ha='center', va='center', fontsize=9, color='white')
            # 계획 시각(번호 × 3.5초)
            ax.plot([A['plan_t'] * D] * 2, [y - 0.33, y + 0.33], color='#555555', lw=1, ls=':')
        occA, occB = occupancy(res, 'A', star), occupancy(res, 'B', star)
        for (s, e), y in [(o, 1) for o in occA] + [(o, 0) for o in occB]:
            ax.plot([s, e], [y + 0.36] * 2, color='#a07800', lw=3, solid_capstyle='butt')
        for (s1, e1) in occA:
            for (s2, e2) in occB:
                lo, hi = max(s1, s2), min(e1, e2)
                if lo < hi - 0.05:  # 한쪽이 끝나는 순간 다른 쪽이 시작하는 것은 겹침이 아님
                    ax.axvspan(lo, hi, color='#d62629', alpha=0.18)
                    ax.text((lo + hi) / 2, 0.5, '둘 다 1행2열을\n쓰는 중 → 부딪힘', ha='center', va='center', fontsize=9, color='#d62629',
                            bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='none', alpha=0.9))
        d, _ = adg_toy.min_distance(res['track'])
        ax.set_yticks([0, 1])
        ax.set_yticklabels(['로봇 B', '로봇 A'])
        ax.set_ylim(-0.6, 1.6)
        ax.set_title(f'{title}   (가장 가까운 거리 {d:.2f} m)', fontsize=10.5, loc='left')
        ax.grid(axis='x', alpha=0.3)
    axes[-1].set_xlabel('실제 시각 (초)')
    axes[0].plot([], [], color='#555555', ls=':', label='계획 시각 (plan_t × 3.5초)')
    axes[0].plot([], [], color='#a07800', lw=3, label='1행2열을 쓰는 구간')
    axes[0].legend(loc='upper right', fontsize=8.5)
    fig.tight_layout()
    save(fig, 'fig05_clock_vs_adg')


# ── 그림 34-6: 같은 번호 회전 → 약속 고리 ─────────────────────────────
def fig_rotation():
    paths = adg_toy.example_rotation()
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 4.2))
    grid(ax1, 2, 2, '계획: t=0→1에 네 대가 한 칸씩 시계 방향으로')
    colors = {'A': CA, 'B': CB, 'C': '#2ba12b', 'D': '#9466bd'}
    for name, p in paths.items():
        (x0, y0), (x1, y1) = ctr(p[0]), ctr(p[1])
        arrow(ax1, (x0, y0), (x0 + (x1 - x0) * 0.8, y0 + (y1 - y0) * 0.8), colors[name], lw=3)
        ax1.add_patch(plt.Circle((x0, y0), 0.16, color=colors[name]))
        ax1.text(x0, y0, name, ha='center', va='center', color='white', fontsize=11, weight='bold')
    ax1.text(1, -2.25, '같은 칸에 둘(꼭짓점)도, 맞바꿈도 아님\n→ 코어와 plan_check는 통과시킴', ha='center', va='top', fontsize=9.5)
    ax1.set_ylim(-2.9, 0.1)
    # 오른쪽: 약속 고리
    ax2.set_xlim(-1.6, 1.6)
    ax2.set_ylim(-1.7, 1.5)
    ax2.set_aspect('equal')
    ax2.axis('off')
    ax2.set_title('ADG 약속: 넷이 서로를 기다리는 고리 → 아무도 출발 못 함', fontsize=11)
    actions = adg_toy.build_actions(paths)
    preds = adg_toy.build_cross_preds(actions)
    pos = {'A': (0, 1), 'B': (1, 0), 'C': (0, -1), 'D': (-1, 0)}
    for b, ps in enumerate(preds):
        for a in ps:
            p, q = pos[actions[a]['robot']], pos[actions[b]['robot']]
            arrow(ax2, p, q, '#d62629', lw=2.2, rad=-0.3, shrinkA=30, shrinkB=30)
    for name, (x, y) in pos.items():
        ax2.add_patch(plt.Circle((x, y), 0.3, color=colors[name]))
        ax2.text(x, y, f'{name}1', ha='center', va='center', color='white', fontsize=11, weight='bold')
    ax2.text(0, -1.5, '"B1이 끝나야 A1" · "C1이 끝나야 B1" · "D1이 끝나야 C1" · "A1이 끝나야 D1"', ha='center', fontsize=9)
    save(fig, 'fig06_rotation')


# ── 그림 34-7: 실행기 안에서 ADG가 도는 모습 ──────────────────────────
def fig_executive_loop():
    L = [
        node('start', '시작: set_plan(initial_plan)\n→ Adg 만들기 (약속 37개)', C_EXEC),
        node('tick', 'tick()  — 0.05초마다\n(rate_hz 20)', C_ROS),
        node('rel', 'release_ready()\nadg.releasable()의 동작마다', C_ROS),
        node('chk', '장애물 칸으로 가는가?\n재계획 대기 중인가?', '#ffffff', shape='diamond', style='filled'),
        node('pub', 'adg.release(a)\n→ ActionCommand(MOVE/WAIT) 보냄', C_ROS),
        node('fol', 'cell_follower\n(로봇 안에서 움직임)', '#d4f0ea'),
        node('st', 'on_status(DONE)\n→ adg.done(a)', C_ROS),
        node('pt', '곧게 지나가기 켬:\nadg.straight_next(로봇)\n→ 다음 같은 방향 이동을 미리 보냄', C_DATA),
        node('cancel', 'CANCELED\n→ adg.unrelease(b)', '#eeeeee'),
        node('rp', '장애물 확정 → 다 멈추면 do_replan()\n→ 새 계획으로 set_plan → 새 Adg (약속 20개)', C_BAD),
        node('fin', 'adg.finished()\n→ 끝, executive.json', C_OK),
        edge('start', 'tick'),
        edge('tick', 'rel'),
        edge('rel', 'chk'),
        edge('chk', 'pub', '아니오'),
        edge('chk', 'tick', '예: 보류', style='dashed'),
        edge('pub', 'fol', '/robot_k/mapf/action'),
        edge('fol', 'st', '/robot_k/mapf/status'),
        edge('st', 'tick', '다음 tick에\n새로 내줄 수 있는 것이 생김'),
        edge('rel', 'pt', '이어서'),
        edge('pt', 'fol', '미리 보냄', style='dashed'),
        edge('fol', 'cancel', '시작 전 취소', style='dashed'),
        edge('tick', 'rp', '장애물', style='dashed', color='#d62629'),
        edge('rp', 'tick', style='dashed', color='#d62629'),
        edge('tick', 'fin', '모든 동작 끝남'),
    ]
    dot('fig07_executive_loop', '\n'.join(L), 'rankdir=TB;')


# ── 그림 34-8: 화살표를 따라가면 번호가 줄지 않는다 → 고리는 "전부 같은 번호"일 때만 ──
def fig_no_cycle():
    paths = adg_toy.example_cross()
    actions = adg_toy.build_actions(paths)
    preds = adg_toy.build_cross_preds(actions)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 5.2), gridspec_kw=dict(width_ratios=[1.3, 1]))

    def dotlabel(ax, x, y, text, color):
        ax.scatter([x], [y], s=1500, color=color, zorder=3)
        ax.text(x, y, text, ha='center', va='center', color='white', fontsize=12, weight='bold', zorder=4)

    def link(ax, p0, p1, color, ls='-', rad=0.0):
        ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle='-|>', mutation_scale=20, color=color, lw=2.4, ls=ls,
                                     shrinkA=22, shrinkB=22, connectionstyle=f'arc3,rad={rad}', zorder=2))

    # (가) 장난감: 동작을 높이 = 계획 번호에 놓는다
    order = sorted(range(len(actions)), key=lambda a: (actions[a]['plan_t'], actions[a]['robot']))
    pos = {a: (1.3 * i, actions[a]['plan_t']) for i, a in enumerate(order)}
    edges = []
    for name in 'AB':
        ids = [a for a, A in enumerate(actions) if A['robot'] == name]
        edges += [(u, v, CA if name == 'A' else CB) for u, v in zip(ids, ids[1:])]
    edges += [(a, b, '#d62629') for b, ps in enumerate(preds) for a in ps]
    for u, v, color in edges:
        link(ax1, pos[u], pos[v], color)
        (x0, y0), (x1, y1) = pos[u], pos[v]
        ax1.text((x0 + x1) / 2 + 0.12, (y0 + y1) / 2 - 0.12, f'{y0} → {y1}\n오름', fontsize=9, color=color, ha='left', va='top')
    for a, (x, y) in pos.items():
        A = actions[a]
        dotlabel(ax1, x, y, f"{A['robot']}{A['index'] + 1}", CA if A['robot'] == 'A' else CB)
    # 고리를 만들려면 필요한 화살표 B2 → A2 (4 → 1): 규칙이 만들지 않음
    b2 = next(a for a, A in enumerate(actions) if A['robot'] == 'B' and A['index'] == 1)
    a2 = next(a for a, A in enumerate(actions) if A['robot'] == 'A' and A['index'] == 1)
    link(ax1, pos[b2], pos[a2], '#999999', ls='--', rad=0.45)
    ax1.text(2.4, 4.35, 'X', fontsize=26, weight='bold', color='#d62629', ha='center', va='center')
    ax1.text(0.0, 4.75, '처음(A2)으로 돌아가려면 "내려가는" 화살표 B2 → A2(번호 4 → 1)가 필요하다.\n'
             '규칙은 4 ≤ 1이 아니라서 이 화살표를 만들지 않는다 (34.1.4 장난감 표의 아래 줄).',
             fontsize=9.5, color='#555555', ha='left', va='bottom')
    ax1.set_xlim(-0.8, 1.3 * (len(actions) - 1) + 0.8)
    ax1.set_ylim(-0.8, 5.6)
    ax1.set_yticks(range(0, 5))
    ax1.set_ylabel('계획 번호 plan_t (= 높이)')
    ax1.set_xticks([])
    for sp in ('right', 'top', 'bottom'):
        ax1.spines[sp].set_visible(False)
    ax1.set_title('(가) 장난감: 화살표를 따라가면 높이가 오르기만 한다 → 고리 없음', fontsize=11.5, pad=28)

    # (나) 회전: 약속 B1→A1, C1→B1, D1→C1, A1→D1 (앞 = 끝나야, 뒤 = 출발). 화살표 방향대로 늘어놓기
    chain = [('A1', CA), ('D1', '#9466bd'), ('C1', '#2ba12b'), ('B1', CB)]
    xs = [1.3 * k for k in range(4)]
    for k in range(3):
        link(ax2, (xs[k], 0), (xs[k + 1], 0), '#d62629')
        ax2.text((xs[k] + xs[k + 1]) / 2, -0.2, '0 → 0\n같음', fontsize=9, color='#d62629', ha='center', va='top')
    link(ax2, (xs[3], 0), (xs[0], 0), '#d62629', rad=0.45)
    ax2.text((xs[0] + xs[3]) / 2, 1.05, '0 → 0 같음', fontsize=9, color='#d62629', ha='center', va='bottom')
    for x, (n, c) in zip(xs, chain):
        dotlabel(ax2, x, 0, n, c)
    ax2.text((xs[0] + xs[3]) / 2, 3.0, '네 화살표가 모두 0 → 0 (높이 그대로)\n→ 한 바퀴 돌아 제자리로 올 수 있다 = 고리\n= 34.1.8 회전 (확인한 계획 95개에서 0번)',
             fontsize=9.5, color='#555555', ha='center', va='center')
    ax2.set_xlim(-0.8, xs[3] + 0.8)
    ax2.set_ylim(-0.8, 5.6)
    ax2.set_yticks(range(0, 5))
    ax2.set_xticks([])
    for sp in ('right', 'top', 'bottom'):
        ax2.spines[sp].set_visible(False)
    ax2.set_title('(나) 예외: 높이가 한 번도 안 오르면 돌아올 수 있다', fontsize=11.5, pad=28)
    fig.tight_layout()
    save(fig, 'fig08_no_cycle')


# ══ 34.2 차동구동 기초 ═══════════════════════════════════════════════
def _robot_top(ax, x, y, yaw, scale=1.0, color='#555555', wheels=True):
    """버거 몸(위에서 본 모습): 앞뒤 0.178 × 좌우 0.138, 사각형 중심이 회전 중심에서 0.032 m 뒤. 바퀴 사이 0.160."""
    import numpy as np
    c, s_ = math.cos(yaw), math.sin(yaw)
    def tf(px, py):
        return x + scale * (px * c - py * s_), y + scale * (px * s_ + py * c)
    body = [(0.057, 0.069), (-0.121, 0.069), (-0.121, -0.069), (0.057, -0.069)]
    ax.add_patch(plt.Polygon([tf(*q) for q in body], closed=True, fc='#dddddd', ec=color, lw=1.5, zorder=3))
    if wheels:
        for side in (+1, -1):
            wy = side * 0.080
            wpts = [(0.033, wy + 0.009), (-0.033, wy + 0.009), (-0.033, wy - 0.009), (0.033, wy - 0.009)]
            ax.add_patch(plt.Polygon([tf(*q) for q in wpts], closed=True, fc='#333333', ec='#333333', zorder=4))
    hx, hy = tf(0.10, 0.0)
    ax.annotate('', xy=(hx, hy), xytext=(x, y), arrowprops=dict(arrowstyle='-|>', color='#d62629', lw=2), zorder=5)
    ax.plot([x], [y], 'o', color='#d62629', ms=4, zorder=6)


def fig_diff_drive():
    fig = plt.figure(figsize=(14, 5.2))
    # (가) 몸과 바퀴
    ax = fig.add_axes([0.02, 0.08, 0.30, 0.82])
    _robot_top(ax, 0.0, 0.0, math.pi / 2, scale=1.0)
    for xw in (-0.08, 0.08):
        ax.plot([xw, xw], [-0.035, -0.15], color='#1f78b5', lw=0.8, ls='--')
    ax.annotate('', xy=(-0.08, -0.14), xytext=(0.08, -0.14), arrowprops=dict(arrowstyle='<->', color='#1f78b5', lw=1.5))
    ax.text(0.0, -0.148, 'L = 0.160 m (바퀴 사이)', ha='center', va='top', fontsize=9, color='#1f78b5')
    ax.annotate('', xy=(-0.08, 0.06), xytext=(-0.08, -0.0), arrowprops=dict(arrowstyle='-|>', color=CB, lw=2.5))
    ax.text(-0.09, 0.065, 'v_L', ha='right', fontsize=11, color=CB)
    ax.annotate('', xy=(0.08, 0.06), xytext=(0.08, 0.0), arrowprops=dict(arrowstyle='-|>', color=CB, lw=2.5))
    ax.text(0.09, 0.065, 'v_R', ha='left', fontsize=11, color=CB)
    ax.text(0.0, 0.115, 'v (앞으로)', ha='center', fontsize=10, color='#d62629')
    ax.annotate('회전 중심\n(바퀴 축 가운데)', xy=(0.0, 0.0), xytext=(0.13, -0.05), fontsize=8.5, color='#555555',
                arrowprops=dict(arrowstyle='-', color='#888888', lw=0.8))
    ax.add_patch(FancyArrowPatch((-0.05, -0.20), (0.05, -0.20), connectionstyle='arc3,rad=0.5', arrowstyle='-|>',
                                 mutation_scale=14, color='#2ba12b', lw=1.8))
    ax.text(0.0, -0.245, 'ω (+ = 왼쪽으로, 반시계)', ha='center', fontsize=9.5, color='#2ba12b')
    ax.text(0.0, -0.285, 'v = (v_R + v_L) / 2      ω = (v_R - v_L) / L\nv_R = v + ω·L/2      v_L = v - ω·L/2',
            ha='center', va='top', fontsize=10, bbox=dict(boxstyle='round', fc='#fff6c7', ec='none'))
    ax.set_xlim(-0.24, 0.24)
    ax.set_ylim(-0.40, 0.16)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title('(가) 버거를 위에서 본 모습 (위 = 앞)', fontsize=11)
    # (나)~(라) 세 가지 움직임
    cases = [('(나) 직진: v_L = v_R = 0.15', 0.15, 0.15, 2.0),
             ('(다) 제자리 회전: v_L = -0.08, v_R = +0.08', -0.08, 0.08, math.pi / 2),
             ('(라) 원호: v_L = 0.06, v_R = 0.12', 0.06, 0.12, 3.0)]
    for k, (title, vl, vr, secs) in enumerate(cases):
        ax = fig.add_axes([0.35 + k * 0.215, 0.12, 0.20, 0.74])
        v, w = ddt.wheels_to_vw(vl, vr)
        tr = ddt.run((0.0, 0.0, 0.0), [(v, w, secs)])
        xs, ys = [p[1] for p in tr], [p[2] for p in tr]
        ax.plot(xs, ys, color='#1f78b5', lw=2)
        idx = [0, len(tr) - 1] if abs(v) < 1e-9 else [0, len(tr) // 2, len(tr) - 1]
        for i in idx:
            _robot_top(ax, tr[i][1], tr[i][2], tr[i][3], scale=0.8)
        info = f'v = {v:.2f} m/s\nω = {w:.2f} rad/s'
        if abs(w) > 1e-9 and abs(v) > 1e-9:
            info += f'\n반지름 v/ω = {v / w:.2f} m'
        elif abs(v) < 1e-9:
            info += '\n제자리(반지름 0)'
        info += f'\n{secs:.1f}초 뒤 yaw {math.degrees(tr[-1][3]):.0f}°'
        ax.text(0.03, 0.97, info, transform=ax.transAxes, va='top', fontsize=9, bbox=dict(boxstyle='round', fc='white', ec='#cccccc'))
        ax.set_xlim(-0.15, 0.40)
        ax.set_ylim(-0.25, 0.35)
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.set_xlabel('x (m)', fontsize=9)
        ax.set_title(title, fontsize=10)
    save(fig, 'fig09_diff_drive')


def fig_coords():
    H, W = 3, 4  # 장난감 격자: 3행 × 4열
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.0), gridspec_kw=dict(width_ratios=[1.25, 1]))
    for r in range(H):
        for c in range(W):
            x0, y0 = c * 0.5, (H - 1 - r) * 0.5
            ax1.add_patch(Rectangle((x0, y0), 0.5, 0.5, fill=False, ec='#999999'))
            cx, cy = x0 + 0.25, y0 + 0.25
            ax1.text(cx, cy + 0.06, f'{r}행{c}열', ha='center', fontsize=9)
            ax1.text(cx, cy - 0.10, f'({cx:.2f}, {cy:.2f})', ha='center', fontsize=8, color='#1f78b5')
            ax1.plot([cx], [cy], '.', color='#1f78b5')
    ax1.annotate('', xy=(2.25, 0), xytext=(-0.05, 0), arrowprops=dict(arrowstyle='-|>', color='#d62629', lw=2))
    ax1.annotate('', xy=(0, 1.75), xytext=(0, -0.05), arrowprops=dict(arrowstyle='-|>', color='#d62629', lw=2))
    ax1.text(2.27, 0, '월드 x (동)', va='center', fontsize=10, color='#d62629')
    ax1.text(0, 1.78, '월드 y (북)', ha='center', fontsize=10, color='#d62629')
    ax1.text(-0.05, -0.05, '원점 (0, 0)\n= 격자 왼쪽 아래 모서리', ha='right', va='top', fontsize=8.5, color='#d62629')
    for c in range(W):
        ax1.text(c * 0.5 + 0.25, H * 0.5 + 0.05, f'{c}열', ha='center', fontsize=9, color='#555555')
    for r in range(H):
        ax1.text(-0.07, (H - 1 - r) * 0.5 + 0.25, f'{r}행', ha='right', va='center', fontsize=9, color='#555555')
    ax1.text(1.0, -0.42, '행 번호는 아래로 커지고, 월드 y는 위로 커진다 → 중심 y = (행 수 - 1 - 행) × 0.5 + 0.25\n'
             '중심 x = 열 × 0.5 + 0.25   (코드: geometry.hpp cell_center, 파이썬 grid.cell_center)',
             ha='center', va='top', fontsize=9, bbox=dict(boxstyle='round', fc='#fff6c7', ec='none'))
    ax1.set_xlim(-0.75, 2.75)
    ax1.set_ylim(-0.75, 1.85)
    ax1.set_aspect('equal')
    ax1.axis('off')
    ax1.set_title('(가) 칸(행·열) ↔ 월드 좌표(m) — 파란 숫자 = 칸 중심 (x, y) m, 칸 한 변 0.5 m', fontsize=11)
    # (나) yaw 방향
    ax2.set_aspect('equal')
    _robot_top(ax2, 0, 0, 0.0, scale=1.6, wheels=False)
    for ang, lab in [(0, 'yaw 0°\n동 = 오른쪽\n= 열 +1'), (90, 'yaw 90°\n북 = 위\n= 행 -1'), (180, 'yaw 180° (= -180°)\n서 = 왼쪽\n= 열 -1'),
                     (-90, 'yaw -90°\n남 = 아래\n= 행 +1')]:
        a = math.radians(ang)
        ax2.annotate('', xy=(0.42 * math.cos(a), 0.42 * math.sin(a)), xytext=(0.2 * math.cos(a), 0.2 * math.sin(a)),
                     arrowprops=dict(arrowstyle='-|>', color='#1f78b5', lw=2))
        ax2.text(0.62 * math.cos(a), 0.62 * math.sin(a), lab, ha='center', va='center', fontsize=9)
    ax2.add_patch(FancyArrowPatch((0.3, 0.05), (0.05, 0.3), connectionstyle='arc3,rad=0.4', arrowstyle='-|>',
                                  mutation_scale=14, color='#2ba12b', lw=1.8))
    ax2.text(0.28, 0.28, '+ 방향\n(반시계)', fontsize=8.5, color='#2ba12b')
    ax2.set_xlim(-0.95, 0.95)
    ax2.set_ylim(-0.85, 0.85)
    ax2.axis('off')
    ax2.set_title('(나) yaw(바라보는 방향) — 라디안, -180°~+180°로 감아 씀(wrap)', fontsize=11)
    fig.tight_layout()
    save(fig, 'fig10_coords')


RUN_CSV = ROOT / 'ros2/results/7_6/base/corridor10_r6_s2_ob1_ours/run.csv'


def real_turn_go(robot='robot_4', seg=('3.2500', '4.7500', '3.2500', '4.2500')):
    import csv
    rows = [r for r in csv.DictReader(open(RUN_CSV)) if r['robot'] == robot and r['kind'] == 'MOVE'
            and (r['seg_sx'], r['seg_sy'], r['seg_gx'], r['seg_gy']) == seg]
    t = [float(r['t']) for r in rows]
    t0 = t[0]
    t = [v - t0 for v in t]
    yaw = [math.degrees(float(r['yaw'])) for r in rows]
    x0, y0 = float(seg[0]), float(seg[1])
    dist = [math.hypot(float(r['x']) - x0, float(r['y']) - y0) for r in rows]
    t_turn = next(tt for tt, d in zip(t, dist) if d > 0.005)
    return t, yaw, dist, t_turn


def fig_real_turn_go():
    t, yaw, dist, t_turn = real_turn_go()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 5.6), sharex=True)
    for ax in (ax1, ax2):
        ax.axvspan(0, t_turn, color='#2ba12b', alpha=0.12)
        ax.axvspan(t_turn, t[-1], color='#1f78b5', alpha=0.10)
        ax.axvline(3.5, color='#d62629', ls=':', lw=1.5)
        ax.grid(alpha=0.3)
    ax1.plot(t, yaw, color='#2ba12b', lw=2)
    ax1.set_ylabel('yaw (°)')
    ax1.text(t_turn / 2, -20, f'제자리 회전\n약 {t_turn:.1f}초\n(0° → -90°)', ha='center', fontsize=9.5, color='#2ba12b')
    ax1.text(3.55, -45, '계획 한 번호\n= 3.5초', fontsize=9, color='#d62629')
    ax2.plot(t, dist, color='#1f78b5', lw=2)
    ax2.set_ylabel('출발 칸 중심에서\n간 거리 (m)')
    ax2.set_xlabel('동작 시작부터 시간 (초)')
    ax2.text((t_turn + t[-1]) / 2, 0.15, f'직진 0.5 m\n약 {t[-1] - t_turn:.1f}초\n(최고 0.15 m/s, 끝에서 감속)', ha='center',
             fontsize=9.5, color='#1f78b5')
    ax2.text(t[-1], 0.52, f'도착(DONE)\n{t[-1]:.2f}초', ha='right', va='bottom', fontsize=9)
    ax2.set_ylim(-0.03, 0.62)
    fig.suptitle('7-6 s2 우리 방법, robot_4가 0행6열 → 1행6열(남쪽) 한 칸: "돌고 → 가기"의 실제 기록 (run.csv)', fontsize=11)
    fig.tight_layout()
    save(fig, 'fig11_real_turn_go')



# ══ 34.3 follow_step 수식 ════════════════════════════════════════════
def fig_segment_error():
    fig, ax = plt.subplots(figsize=(10, 5.4))
    start, goal = (0.0, 0.0), (0.5, 0.0)
    pose = (0.20, 0.07, math.radians(25))
    along, cross, heading = fst.segment_error(pose, start, goal)
    # 칸 두 개
    for cx in (0.0, 0.5):
        ax.add_patch(Rectangle((cx - 0.25, -0.25), 0.5, 0.5, fill=False, ec='#bbbbbb', lw=1))
    ax.plot([start[0], goal[0]], [0, 0], color='#888888', lw=1.5, ls='--')
    ax.plot(*start, 'o', color='#555555', ms=7)
    ax.plot(*goal, '*', color='#d62629', ms=16)
    ax.text(start[0], -0.04, '출발 칸 중심\n(start)', ha='center', va='top', fontsize=9)
    ax.text(goal[0], -0.04, '목표 칸 중심\n(goal)', ha='center', va='top', fontsize=9, color='#d62629')
    ax.annotate('', xy=(0.13, 0.0), xytext=(0.0, 0.0), arrowprops=dict(arrowstyle='-|>', color='#555555', lw=2))
    ax.text(0.065, 0.015, 'u (구간 방향)', ha='center', fontsize=8.5, color='#555555', va='bottom')
    _robot_top(ax, pose[0], pose[1], pose[2], scale=0.7)
    # along: 로봇을 중심선에 내린 발 → 목표
    foot = (pose[0], 0.0)
    ax.plot([pose[0], foot[0]], [pose[1], foot[1]], color=CB, lw=1, ls=':')
    ax.annotate('', xy=(goal[0], -0.13), xytext=(foot[0], -0.13), arrowprops=dict(arrowstyle='<->', color='#1f78b5', lw=1.8))
    ax.text((foot[0] + goal[0]) / 2, -0.145, f'along = {along:.2f} m\n(목표까지 구간 방향으로 남은 거리)', ha='center', va='top', fontsize=9.5, color='#1f78b5')
    ax.annotate('', xy=(pose[0] - 0.035, pose[1]), xytext=(pose[0] - 0.035, 0.0), arrowprops=dict(arrowstyle='<->', color=CB, lw=1.8))
    ax.text(pose[0] - 0.045, pose[1] / 2, f'cross = +{cross * 100:.0f} cm\n(중심선 왼쪽 +)', ha='right', va='center', fontsize=9.5, color=CB)
    # heading
    r = 0.16
    ax.plot([pose[0], pose[0] + r], [pose[1], pose[1]], color='#2ba12b', lw=1, ls='--')
    ax.add_patch(FancyArrowPatch((pose[0] + r * math.cos(pose[2]), pose[1] + r * math.sin(pose[2])), (pose[0] + r, pose[1]),
                                 connectionstyle='arc3,rad=-0.3', arrowstyle='-|>', mutation_scale=12, color='#2ba12b', lw=1.6))
    ax.text(pose[0] + r + 0.01, pose[1] + 0.035, f'heading = {math.degrees(heading):.0f}°\n(구간 방향 - 로봇 방향,\n- 면 오른쪽으로 돌아야 함)', fontsize=9.5, color='#2ba12b')
    ax.text(-0.24, 0.235, '로봇: (x, y) = (0.20, 0.07) m, yaw = 25°\n구간: (0, 0) → (0.5, 0) (동쪽 한 칸)', fontsize=9, va='top',
            bbox=dict(boxstyle='round', fc='white', ec='#cccccc'))
    ax.set_xlim(-0.27, 0.77)
    ax.set_ylim(-0.27, 0.27)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title('그림 34-12. segment_error: 구간 기준으로 본 지금 위치 — along, cross, heading', fontsize=11)
    save(fig, 'fig12_segment_error')


def fig_rules():
    p = fst.Params(max_linear=0.15, max_angular=1.48)
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15, 4.4))
    # (가) 돌기: |ω| = clamp(2|heading|, 0.15, 1.48), 5° 안이면 가기로
    hd = [i * 0.5 for i in range(0, 181)]
    w = [0.0 if h <= 5 else fst.clamp(p.k_heading * math.radians(h), p.min_angular, p.max_angular) for h in hd]
    ax1.plot(hd, w, color='#2ba12b', lw=2.2)
    ax1.axvspan(0, 5, color='#1f78b5', alpha=0.12)
    ax1.text(2.5, 0.75, '5° 안\n→ 가기', ha='center', fontsize=8.5, color='#1f78b5')
    sat = math.degrees(p.max_angular / p.k_heading)
    ax1.axvline(sat, color='#999999', ls=':', lw=1)
    ax1.text(sat + 2, 0.25, f'{sat:.0f}°보다 크면 최고 {p.max_angular}로 돎\n작으면 2 × 남은 각(rad)으로 줄임', fontsize=8.5)
    ax1.set_xlabel('남은 각 |heading| (°)')
    ax1.set_ylabel('|ω| (rad/s)')
    ax1.set_title('(가) 돌기: |ω| = 2 × |heading|, 0.15 ~ 최고 사이로 자름', fontsize=10)
    ax1.grid(alpha=0.3)
    # (나) 가기 속도: v = clamp(1.2 × along, 0.03, 0.15)
    al = [i * 0.005 for i in range(0, 101)]
    v = [fst.clamp(p.k_dist * a, p.min_linear, p.max_linear) if a > p.stop_along else 0.0 for a in al]
    ax2.plot(al, v, color='#1f78b5', lw=2.2)
    ax2.axvline(p.max_linear / p.k_dist, color='#999999', ls=':', lw=1)
    ax2.text(p.max_linear / p.k_dist + 0.01, 0.06, f'{p.max_linear / p.k_dist:.3f} m보다 멀면 최고 {p.max_linear} m/s\n가까우면 1.2 × along으로 줄임', fontsize=8.5)
    ax2.axvline(p.min_linear / p.k_dist, color='#cccccc', ls=':', lw=1)
    ax2.text(p.min_linear / p.k_dist + 0.004, 0.005, '0.025 m 안은\n최소 0.03 m/s', fontsize=8)
    ax2.set_xlabel('남은 거리 along (m)')
    ax2.set_ylabel('v (m/s)')
    ax2.set_title('(나) 가기 속도: v = 1.2 × along, 0.03 ~ 최고 사이로 자름', fontsize=10)
    ax2.grid(alpha=0.3)
    # (다) 가기 중 방향 고침: ω = 2·heading - 4·cross (heading = 0일 때 cross만)
    cr = [i * 0.001 for i in range(-50, 51)]
    for hdeg, col in ((0, '#d62629'), (3, '#ff800d'), (-3, '#9466bd')):
        ax3.plot([c * 100 for c in cr], [fst.clamp(p.k_heading * math.radians(hdeg) - p.k_cross * c, -p.max_angular, p.max_angular) for c in cr],
                 color=col, lw=2, label=f'heading = {hdeg:+d}°')
    ax3.axhline(0, color='#999999', lw=0.8)
    ax3.axvline(0, color='#999999', lw=0.8)
    ax3.text(-4.9, -0.30, '빨간 선(heading 0°): 왼쪽(+)으로 벗어나면\nω < 0 (오른쪽으로 돎), 오른쪽(-)이면 ω > 0', fontsize=8.5)
    ax3.set_xlabel('옆 오차 cross (cm, 왼쪽 +)')
    ax3.set_ylabel('ω (rad/s)')
    ax3.set_title('(다) 가기 중 방향: ω = 2·heading - 4·cross', fontsize=10)
    ax3.legend(fontsize=8.5)
    ax3.grid(alpha=0.3)
    fig.suptitle('그림 34-13. follow_step의 세 규칙 (robot_4 값: 최고 0.15 m/s, 1.48 rad/s)', fontsize=11.5)
    fig.tight_layout()
    save(fig, 'fig13_rules')


def fig_toy_vs_real():
    t, yaw, dist, t_turn = real_turn_go()
    log = fst.simulate((3.25, 4.75, 0.0), (3.25, 4.75), (3.25, 4.25), fst.Params(max_linear=0.15, max_angular=1.48))
    tt = [r[0] for r in log]
    ty = [math.degrees(r[3]) for r in log]
    td = [math.hypot(r[1] - 3.25, r[2] - 4.75) for r in log]
    tv = [r[4] for r in log]
    tw = [r[5] for r in log]
    t_drive = next(r[0] for r in log if r[6] == 'drive')
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.6), sharex=True)
    ax = axes[0]
    ax.plot(t, yaw, color='#2ba12b', lw=3, alpha=0.45, label='실제 (Gazebo, run.csv)')
    ax.plot(tt, ty, color='#2ba12b', lw=1.5, ls='--', label='장난감 (follow_step_toy.py)')
    ax.set_ylabel('yaw (°)')
    ax.legend(fontsize=9, loc='upper right')
    ax = axes[1]
    ax.plot(t, dist, color='#1f78b5', lw=3, alpha=0.45, label='실제')
    ax.plot(tt, td, color='#1f78b5', lw=1.5, ls='--', label='장난감')
    ax.set_ylabel('간 거리 (m)')
    ax.legend(fontsize=9, loc='lower right')
    ax = axes[2]
    ax.plot(tt, tv, color='#1f78b5', lw=2, label='v (m/s)')
    ax.plot(tt, [-x for x in tw], color='#2ba12b', lw=2, label='-ω (rad/s)  (시계 방향이라 - 를 붙여 위로)')
    ax.set_ylabel('장난감이 낸\n속도 명령')
    ax.set_xlabel('동작 시작부터 시간 (초)')
    ax.legend(fontsize=9, loc='upper right')
    notes = [(0.02, 1.1, '가속 제한\n(0.05초마다\n+0.15 rad/s)', 'left'), (0.62, 1.58, '최고 1.48', 'center'),
             (1.05, 1.05, '42° 안: 2 × 남은 각\n→ 점점 줄어듦', 'left'), (3.2, 0.25, '최고 0.15 m/s', 'center'),
             (4.6, 0.25, '0.125 m 안: 1.2 × 남은 거리', 'left'), (6.3, 0.1, '최소 0.03', 'right')]
    for x, y, txt, ha in notes:
        ax.text(x, y, txt, ha=ha, fontsize=8, va='bottom')
    ax.set_ylim(-0.05, 2.0)
    for a in axes:
        a.axvspan(0, t_drive, color='#2ba12b', alpha=0.08)
        a.grid(alpha=0.3)
    axes[0].set_title(f'그림 34-14. robot_4 한 칸: 장난감 {t_drive:.2f}+{tt[-1] - t_drive:.2f} = {tt[-1]:.2f}초, 실제 {t_turn:.1f}+{t[-1] - t_turn:.2f} = {t[-1]:.2f}초', fontsize=11)
    fig.tight_layout()
    save(fig, 'fig14_toy_vs_real')


def fig_cross_fix():
    start, goal = (0.25, 0.25), (0.75, 0.25)
    pose = (0.25, 0.28, math.radians(4))
    fig, ax = plt.subplots(figsize=(11, 3.8))
    for kc, col, lab in ((4.0, '#1f78b5', 'k_cross = 4 (실제 값): 옆 오차를 줄이며 감'), (0.0, '#d62629', 'k_cross = 0: 방향만 맞춤 → 벗어난 채 평행하게 감')):
        log = fst.simulate(pose, start, goal, fst.Params(max_linear=0.15, max_angular=1.0, k_cross=kc))
        ax.plot([r[1] for r in log], [(r[2] - 0.25) * 100 for r in log], color=col, lw=2.2, label=f'{lab} (끝 옆 오차 {log[-1][8] * 100:.1f} cm)')
    ax.axhline(0, color='#888888', ls='--', lw=1)
    ax.text(0.74, 0.25, '중심선', fontsize=8.5, color='#888888', ha='right', va='bottom')
    ax.plot([0.75], [0], '*', color='#d62629', ms=14)
    ax.set_xlabel('x (m)  — 동쪽 한 칸 0.25 → 0.75')
    ax.set_ylabel('중심선에서 옆 거리 (cm)\n(세로를 크게 늘려 그림)')
    ax.set_title('그림 34-15. 3 cm 왼쪽 · 4° 틀어진 채 출발했을 때 (장난감)', fontsize=11)
    ax.legend(fontsize=9, loc='upper right')
    ax.set_ylim(-0.5, 5.5)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    save(fig, 'fig15_cross_fix')



# ══ 34.4 곧게 지나가기와 CANCEL ══════════════════════════════════════
def real_straight8():
    """7-6 s2 우리 방법 robot_2: 0행5열에서 남쪽으로 돌아 8행5열까지(run.csv). 반환 (t, 간 거리, 속도, 칸 중심 지난 시각)"""
    import csv
    rows = [r for r in csv.DictReader(open(RUN_CSV)) if r['robot'] == 'robot_2']
    i0 = next(i for i, r in enumerate(rows) if r['state'] == 'MOVE' and r['seg_gx'] == '2.7500' and r['seg_gy'] == '4.2500')
    rows = rows[i0:]
    t0 = float(rows[0]['t'])
    t, d = [], []
    for r in rows:
        y = float(r['y'])
        t.append(float(r['t']) - t0)
        d.append(4.75 - y)
        if y <= 0.7505 and r['state'] != 'MOVE':
            break
    k = 5  # 기록 0.05초 간격이지만 odom은 30 Hz라 같은 값이 겹친다 → 앞뒤 0.25초로 기울기
    v = [(d[min(i + k, len(d) - 1)] - d[max(i - k, 0)]) / (t[min(i + k, len(d) - 1)] - t[max(i - k, 0)]) for i in range(len(d))]
    cross = []
    for k in range(1, 9):
        cross.append(next(tt for tt, dd in zip(t, d) if dd >= 0.5 * k - 0.005))
    return t, d, v, cross


def fig_pass_through():
    t, d, v, cross = real_straight8()
    p = fst.Params(max_linear=0.22, max_angular=1.38)
    centers = [(2.75, 4.75 - 0.5 * i) for i in range(9)]
    runs = {}
    for pt in (False, True):
        log, done_t = fst.simulate_path((2.75, 4.75, math.pi), centers, p, pt)
        runs[pt] = ([r[0] for r in log], [4.75 - r[2] for r in log], [r[4] for r in log], done_t)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 6.8), sharex=True)
    ax1.plot(t, v, color='#1f78b5', lw=3, alpha=0.4, label=f'실제 robot_2 (곧게 지나가기 켬): {cross[-1]:.1f}초 (위치 기록에서 0.5초 폭 기울기)')
    ax1.plot(runs[True][0], runs[True][2], color='#1f78b5', lw=1.5, ls='--', label=f'장난감, 곧게 지나가기: {runs[True][3][-1]:.1f}초')
    ax1.plot(runs[False][0], runs[False][2], color='#d62629', lw=1.5, ls=':', label=f'장난감, 칸마다 섬(스위치 끔): {runs[False][3][-1]:.1f}초')
    ax1.set_ylabel('앞으로 가는 속도 v (m/s)')
    ax1.set_ylim(-0.01, 0.30)
    ax1.legend(fontsize=9, loc='upper right')
    ax1.text(1.0, 0.245, '처음 90° 돌기\n(v = 0)', fontsize=8.5, ha='center')
    ax1.text(13, 0.235, '칸 중심에서 안 줄이고 최고 0.22 m/s 유지', fontsize=9, color='#1f78b5', ha='center')
    ax2.plot(t, d, color='#1f78b5', lw=3, alpha=0.4)
    ax2.plot(runs[True][0], runs[True][1], color='#1f78b5', lw=1.5, ls='--')
    ax2.plot(runs[False][0], runs[False][1], color='#d62629', lw=1.5, ls=':')
    for k in range(1, 9):
        ax2.axhline(0.5 * k, color='#dddddd', lw=0.8, zorder=0)
        ax2.text(-0.3, 0.5 * k, f'{k}행5열 중심', fontsize=7.5, ha='right', va='center', color='#777777')
    ax2.plot(cross, [0.5 * k for k in range(1, 9)], 'o', color='#1f78b5', ms=5, label='실제로 칸 중심을 지난 순간(= DONE)')
    gaps = [b - a for a, b in zip(cross[:-1], cross[1:])]
    ax2.text(14, 1.0, '실제 칸 사이 간격: ' + ', '.join(f'{g:.2f}' for g in gaps) + '초\n'
             '(곧게 지나갈 때 한 칸 = 0.5 m ÷ 0.22 m/s = 2.27초)', fontsize=8.5, color='#1f78b5')
    ax2.set_ylabel('0행5열 중심에서 간 거리 (m)')
    ax2.set_xlabel('움직이기 시작부터 시간 (초)')
    ax2.legend(fontsize=9, loc='lower right')
    ax2.set_xlim(-2.2, 35)
    for a in (ax1, ax2):
        a.grid(alpha=0.3)
    fig.suptitle('그림 34-16. 곧게 8칸(7-6 s2 robot_2, 0행5열 → 8행5열): 칸마다 서기 vs 곧게 지나가기', fontsize=11.5)
    fig.tight_layout()
    save(fig, 'fig16_pass_through')


def fig_cancel_flow():
    fig, axes = plt.subplots(1, 2, figsize=(14, 6.2))
    lanes = {'실행기\n(mapf_executive)': 0.0, 'follower\n(cell_follower)': 1.0}

    def lane(ax, title):
        for name, x in lanes.items():
            ax.plot([x, x], [0.2, 9.6], color='#bbbbbb', lw=2, zorder=0)
            ax.text(x, 0.1, name, ha='center', va='bottom', fontsize=10, weight='bold')
        ax.set_xlim(-0.75, 1.75)
        ax.set_ylim(9.9, -1.0)
        ax.axis('off')
        ax.set_title(title, fontsize=11)

    def msg(ax, y, frm, to, text, color='#333333', dashed=False):
        x0, x1 = (0.0, 1.0) if frm == 0 else (1.0, 0.0)
        ax.annotate('', xy=(x1, y + 0.35), xytext=(x0, y), arrowprops=dict(arrowstyle='-|>', color=color, lw=1.8,
                                                                            ls='--' if dashed else '-'))
        ax.text(0.5, y + 0.05, text, ha='center', va='bottom', fontsize=8.8, color=color,
                bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.9))

    def note(ax, y, x, text, fc='#fff6c7'):
        ax.text(x + (-0.06 if x == 0 else 0.06), y, text, ha='right' if x == 0 else 'left', va='center', fontsize=8.3,
                bbox=dict(boxstyle='round', fc=fc, ec='none'))

    ax = axes[0]
    lane(ax, '(가) 곧게 지나가기 — 보통의 경우')
    note(ax, 0.6, 0, 'a 내줌(ADG 상태 1)')
    msg(ax, 0.8, 0, 1, 'MOVE a (seq 7): 0행5열 → 1행5열', CA)
    note(ax, 1.9, 1, 'a 시작(돌기·가기)')
    note(ax, 2.7, 0, 'b = straight_next:\n① a가 하는 중 ② 같은 방향\n③ b의 약속이 다 지켜짐\n→ b도 내줌(상태 1)')
    msg(ax, 3.5, 0, 1, 'MOVE b (seq 8): 1행5열 → 2행5열 (미리)', CA)
    note(ax, 4.6, 1, 'b를 "다음 차례"에 둠\ncarry = 0.5 m → a 끝에서 안 줄임')
    note(ax, 6.0, 1, '1행5열 중심을 지나는 순간(along ≤ 0)\n→ a 끝, 같은 tick에 b를 "가기"로 시작')
    msg(ax, 6.6, 1, 0, 'DONE a (seq 7)', C_OK.replace('#d4f0d4', '#2ba12b'))
    note(ax, 7.8, 0, 'a 끝남(상태 2) → a를 기다리던\n다른 로봇의 약속이 풀림\nactive = b (passes + 1)')
    note(ax, 9.1, 1, '로봇은 한 번도 서지 않음', fc='#d4f0d4')

    ax = axes[1]
    lane(ax, '(나) 미리 보낸 b의 칸에서 장애물 발견 → CANCEL')
    note(ax, 0.6, 0, 'a, b 둘 다 내줌\n(b는 미리 보냄)')
    note(ax, 1.7, 1, 'a를 하는 중, b는 "다음 차례"')
    note(ax, 2.8, 0, 'LiDAR: 2행5열에 무언가!\n(발견, 또는 확정 → 재계획 대기)', fc=C_BAD)
    msg(ax, 3.5, 0, 1, 'CANCEL (seq 8)', '#d62629')
    note(ax, 4.6, 1, 'b 아직 시작 전 → 버림\ncarry = 0 → a 끝에서 줄여 섬', fc='#fff6c7')
    msg(ax, 5.2, 1, 0, 'CANCELED (seq 8)', '#d62629')
    note(ax, 6.3, 0, 'ADG unrelease(b): 상태 1 → 0\n(장애물 칸이 풀리거나 재계획 뒤에 다시)')
    msg(ax, 7.0, 1, 0, 'DONE a (seq 7) — 1행5열 중심에 섬', '#2ba12b')
    note(ax, 8.5, 1, '이미 b를 시작했다면? CANCEL은 무시\n→ 실행기가 "늦은 취소"로 셈\n(7-6 70번 실행: 0번)', fc='#eeeeee')
    fig.suptitle('그림 34-17. 실행기와 follower 사이 메시지 — 미리 보내기와 취소', fontsize=11.5)
    fig.tight_layout()
    save(fig, 'fig17_cancel_flow')


def fig_carry_meaning():
    """사용자 예: 0행0열 → 0행1열 → 0행2열(10×10, x 0.25 → 0.75 → 1.25 m, y 4.75 m). carry = 다음 칸 길이."""
    p = fst.Params(max_linear=0.22, max_angular=1.38)
    centers = [(0.25, 4.75), (0.75, 4.75), (1.25, 4.75)]
    runs = {pt: fst.simulate_path((0.25, 4.75, 0.0), centers, p, pt) for pt in (False, True)}
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7.6), gridspec_kw={'height_ratios': [1.15, 1]})
    # (가) 숫자 줄
    for c in range(3):
        ax1.add_patch(Rectangle((0.5 * c, 0.0), 0.5, 0.5, fill=False, ec='#999999', lw=1.2))
        ax1.text(0.5 * c + 0.25, 0.47, f'0행{c}열', ha='center', va='top', fontsize=10, color='#666666')
        ax1.plot(0.5 * c + 0.25, 0.25, '+', color='#999999', ms=12, mew=1.5)
        ax1.text(0.5 * c + 0.25, 0.03, f'중심 x = {0.5 * c + 0.25:.2f}', ha='center', va='bottom', fontsize=8.5, color='#666666')
    rx = 0.45
    _robot_top(ax1, rx, 0.25, 0.0, scale=0.55, color='#1f78b5')
    ax1.text(rx, 0.31, '로봇 x = 0.45', ha='center', va='bottom', fontsize=8.5, color='#1f78b5')

    def span(x0, x1, y, color, lw=2.2):
        ax1.annotate('', xy=(x1, y), xytext=(x0, y), arrowprops=dict(arrowstyle='<->', color=color, lw=lw))

    span(rx, 0.75, -0.16, CA)
    ax1.text(rx - 0.03, -0.16, 'along = 0.30\n(지금 동작 a의 목표 =\n0행1열 중심까지)', ha='right', va='center', fontsize=9.5, color=CA)
    span(0.75, 1.25, -0.16, CB)
    ax1.text(1.28, -0.16, 'carry = 0.50\n(미리 받은 다음 동작 b = 0행1열 → 0행2열의 길이\n= 0행1열 중심에 닿은 뒤 더 갈 거리)', ha='left', va='center', fontsize=9.5, color=CB)
    span(rx, 1.25, -0.42, '#333333')
    ax1.text(0.85, -0.47, 'along + carry = 0.80 = 실제로 설 곳(0행2열 중심)까지 남은 거리 → 속도는 이 값으로 정함',
             ha='center', va='top', fontsize=9.5, color='#333333')
    ax1.text(0.85, 0.74, 'carry는 "중심을 얼마나 넘어가나(예: 0.1 m)"가 아니다.\n넘어간 뒤 다음 칸 중심까지 이어지는 길이(늘 0.5 m)이고, 로봇은 0행2열 중심에서 선다.',
             ha='center', fontsize=9.5, color='#d62629')
    ax1.set_xlim(-0.45, 2.15)
    ax1.set_ylim(-0.62, 0.92)
    ax1.set_aspect('equal')
    ax1.axis('off')
    ax1.set_title('(가) 칸 두 개를 곧게 가는 중, a를 하는 동안 b를 미리 받아 둠', fontsize=10.5, loc='left')
    # (나) 위치별 속도
    styles = {False: ('#d62629', ':', '칸마다 섬(carry 늘 0)'), True: (CA, '-', '곧게 지나가기(a 동안 carry 0.5, b 동안 0)')}
    for pt, (log, done_t) in runs.items():
        col, ls, lab = styles[pt]
        xs = [r[1] for r in log]
        vs = [r[4] for r in log]
        ax2.plot(xs, vs, color=col, ls=ls, lw=2, label=f'{lab}: {done_t[-1]:.1f}초')
        for td in done_t:
            r = min(log, key=lambda q: abs(q[0] - td))
            ax2.plot(r[1], r[4], 'o', color=col, ms=6)
    for xc in (0.25, 0.75, 1.25):
        ax2.axvline(xc, color='#bbbbbb', lw=1, zorder=0)
    d = 0.22 / p.k_dist
    for xc in (0.75, 1.25):
        ax2.annotate(f'중심 {d:.3f} m 앞부터\n줄이기 시작', xy=(xc - d, 0.22), xytext=(xc - d - 0.13, 0.12), fontsize=8.5,
                     color='#d62629', arrowprops=dict(arrowstyle='->', color='#d62629'))
    ax2.text(0.76, 0.232, 'carry 0.5 → 1.2 × (along + 0.5) ≥ 0.6 → 0.22로 묶임: 안 줄임', fontsize=8.5, color=CA)
    ax2.text(0.66, 0.03, 'a 끝(DONE)\n칸마다 섬: 3.9 mm 앞에서 섬\n지나가기: 중심을 넘는 순간', fontsize=8, ha='right', color='#555555')
    ax2.set_xlabel('로봇 x (m)  — 0행0열 중심 0.25, 0행1열 중심 0.75, 0행2열 중심 1.25')
    ax2.set_ylabel('앞으로 가는 속도 v (m/s)')
    ax2.set_xlim(0.2, 1.32)
    ax2.set_ylim(-0.005, 0.27)
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=9, loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=2)
    ax2.set_title('(나) 위치별 속도(장난감, 최고 0.22 m/s). 점 = 동작이 끝난(DONE) 곳', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-18. carry의 뜻: 0행0열 → 0행1열 → 0행2열', fontsize=12)
    fig.tight_layout()
    save(fig, 'fig18_carry_meaning')


# ── 34.5 odom과 시뮬레이션 시간 ──
CLOCK_RUNS = {'7-6 base s2 ours (보통)': 'ros2/results/7_6/base/corridor10_r6_s2_ob1_ours/bag',
              '7-6 twait0 s13 full (60번 중 가장 느림)': 'ros2/results/7_6/twait0/corridor10_r6_s13_ob1_full/bag'}
CLOCK_CSV = HERE / 'clock_samples.csv'  # 녹화(bag)는 git에 없으므로 /clock 표본을 여기 남김(0.5초마다 한 줄)


def clock_samples():
    """녹화의 /clock: (받은 컴퓨터 시각, 시뮬레이터 시각). 녹화가 있으면 CSV를 새로 만들고, 없으면 CSV를 읽는다."""
    try:  # ROS 환경(source /opt/ros/humble/setup.bash)이 없으면 CSV만 읽는다
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosgraph_msgs.msg import Clock
        have_ros = True
    except ImportError:
        have_ros = False
    if have_ros and all((ROOT / p).exists() for p in CLOCK_RUNS.values()):
        rows = []
        for name, p in CLOCK_RUNS.items():
            rd = rosbag2_py.SequentialReader()
            rd.open(rosbag2_py.StorageOptions(uri=str(ROOT / p), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
            rd.set_filter(rosbag2_py.StorageFilter(topics=['/clock']))
            w0, last = None, -1.0
            while rd.has_next():
                _, data, ts = rd.read_next()
                m = deserialize_message(data, Clock)
                w, sim = ts * 1e-9, m.clock.sec + m.clock.nanosec * 1e-9
                w0 = w if w0 is None else w0
                if sim - last >= 0.5 - 1e-9:
                    rows.append((name, w - w0, sim))
                    last = sim
        with open(CLOCK_CSV, 'w') as f:
            f.write('run,wall_s,sim_s\n' + ''.join(f'{n},{w:.4f},{s:.3f}\n' for n, w, s in rows))
    out = {}
    for line in CLOCK_CSV.read_text().splitlines()[1:]:
        n, w, s = line.split(',')
        out.setdefault(n, []).append((float(w), float(s)))
    return out


def fig_odom_flow():
    g = HEAD
    body = [
        'subgraph cluster_sim { label="7번 Gazebo (지금)"; fontsize=13; style="rounded"; color="#1f78b5";',
        node('phys', 'Gazebo 물리\n1 ms마다 한 걸음\n(로봇의 실제 위치를 앎)', C_ROS),
        node('plug', 'diff drive 플러그인\n① cmd_vel → 바퀴 돌리기\n② 실제 위치를 odom으로 냄', C_ROS),
        node('odom', '/robot_i/odom\n약 30 Hz (34 ms마다)\n= 정답 위치(오차 0)', C_DATA),
        node('clock', '/clock\n100 Hz (10 ms씩)\n시뮬레이터 시각', C_DATA),
        '}',
        'subgraph cluster_real { label="8번 실제 로봇 (나중)"; fontsize=13; style="rounded,dashed"; color="#d62629";',
        node('enc', '바퀴 엔코더 + IMU\n(OpenCR 보드)', '#f3f3f3'),
        node('rodom', 'odom = 바퀴 회전수를\n명목 제원으로 더한 값\n→ 조금씩 어긋남(쌓임)', C_BAD),
        node('loc', '위치 추정으로 다시 맞춤\n(LiDAR+지도, 바닥 마커 …\n31.8, 아직 정하지 않음)', '#f3f3f3'),
        node('wall', '/clock 없음\n컴퓨터 시계\n(use_sim_time = false)', '#f3f3f3'),
        '}',
        node('fol', 'cell_follower (로봇마다)\n가장 최근 odom 하나로\n20 Hz follow_step', C_EXEC),
        node('exe', 'mapf_executive\n로봇마다 최근 3초 odom\n(기록·RViz·스캔 보간)', C_EXEC),
        node('timers', '모든 노드: use_sim_time = true\n타이머·now()가 /clock을 따름', '#eeeeee'),
        edge('phys', 'plug'), edge('plug', 'odom'), edge('phys', 'clock'),
        edge('odom', 'fol'), edge('odom', 'exe'), edge('fol', 'plug', 'cmd_vel (v, ω)', style='dashed', constraint='false'),
        edge('clock', 'timers', style='dashed'),
        edge('enc', 'rodom'), edge('rodom', 'loc'), edge('loc', 'fol', style='dashed', color='#d62629'),
        edge('loc', 'exe', style='dashed', color='#d62629'),
    ]
    dot('fig19_odom_flow', '\n'.join(body), 'rankdir=TB; label="그림 34-19. 위치(odom)와 시계가 오는 길"; labelloc=t; fontsize=14;')


def fig_two_clocks():
    data = clock_samples()
    fig = plt.figure(figsize=(14, 6.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.05], hspace=0.55, wspace=0.18)
    ax1 = fig.add_subplot(gs[:, 0])
    cols = ['#1f78b5', '#d62629']
    for (name, rows), c in zip(data.items(), cols):
        w = [r[0] for r in rows]
        s = [r[1] - rows[0][1] for r in rows]
        k5 = next(i for i, v in enumerate(s) if v >= 5.0)  # 처음 몇 초는 로봇을 띄우느라 느림 → 5초 뒤부터 잼
        rtf = (s[-1] - s[k5]) / (w[-1] - w[k5])
        ax1.plot(w, s, color=c, lw=2, label=f'{name}: RTF {rtf:.2f} (시뮬레이터 5초 뒤부터)')
    m = max(r[0] for rows in data.values() for r in rows)
    ax1.plot([0, m], [0, m], color='#888888', ls='--', lw=1, label='RTF 1 (시뮬레이터 = 실제 시간)')
    ax1.set_xlabel('컴퓨터 시계(초, 녹화가 받은 시각)')
    ax1.set_ylabel('시뮬레이터 시계 /clock (초)')
    ax1.legend(fontsize=8.5, loc='upper left')
    ax1.grid(alpha=0.3)
    ax1.annotate('끝: 컴퓨터 81.4초에 시뮬레이터 78.5초(파랑)\n     컴퓨터 80.0초에 시뮬레이터 74.5초(빨강)\n→ 점선(같은 속도)보다 조금 아래 = 조금 느림', xy=(80, 74.5), xytext=(30, 12),
                 fontsize=9, arrowprops=dict(arrowstyle='->', color='#555555'))
    ax1.set_title('(가) 7-6 녹화의 두 시계: 기울기 = RTF', fontsize=10.5, loc='left')
    # (나) /clock 10 Hz vs 100 Hz에서 "시뮬레이터 0.05초마다" 타이머
    for k, (hz, c) in enumerate([(10, '#d62629'), (100, '#1f78b5')]):
        ax = fig.add_subplot(gs[k, 1])
        wall = [i * 0.001 for i in range(0, 381)]
        sim = [math.floor(t * hz + 1e-9) / hz for t in wall]
        ax.step(wall, sim, where='post', color=c, lw=1.8, label=f'노드가 아는 시뮬레이터 시각(/clock {hz} Hz)')
        fired, next_due = [], 0.05
        for t, s in zip(wall, sim):
            while s >= next_due - 1e-9:
                fired.append((t, s, next_due))
                next_due += 0.05
        for j, (t, s, due) in enumerate(fired):
            n_same = sum(1 for f in fired[:j] if abs(f[1] - s) < 1e-9)
            ax.plot(t + 0.006 * n_same, s + 0.03, 'v', color='black', ms=7)
        if hz == 10:
            ax.annotate('시각이 0 → 0.10으로 한 번에 뜀\n→ 0.05초 차례와 0.10초 차례가\n   둘 다 "시각 0.10"에 연달아 돎',
                        xy=(0.1, 0.15), xytext=(0.008, 0.27), fontsize=8.5, color=c,
                        arrowprops=dict(arrowstyle='->', color=c))
            ax.set_title('(나-1) /clock 10 Hz(31.22 처음): 시각이 100 ms씩 뜀 → 타이머가 두 번씩 몰아서 돎',
                         fontsize=10, loc='left')
        else:
            ax.annotate('시각이 10 ms씩 가니까\n0.05초 차례마다 한 번씩 고르게 돎', xy=(0.15, 0.18), xytext=(0.20, 0.04),
                        fontsize=8.5, color=c, arrowprops=dict(arrowstyle='->', color=c))
            ax.set_title('(나-2) /clock 100 Hz(7-6 설정): 시각이 10 ms씩 감 → 0.05초마다 한 번', fontsize=10, loc='left')
            ax.set_xlabel('컴퓨터 시계(초)')
        ax.plot([], [], 'v', color='black', label='"시뮬레이터 0.05초마다" 타이머가 도는 순간')
        ax.set_ylabel('시뮬레이터 시각(초)', fontsize=9)
        ax.set_xlim(0, 0.38)
        ax.set_ylim(-0.02, 0.42)
        ax.set_yticks([0, 0.1, 0.2, 0.3, 0.4])
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='lower right' if hz == 10 else 'upper left')
    fig.suptitle('그림 34-20. 두 시계 — 컴퓨터 시계와 시뮬레이터 시계(/clock)', fontsize=12)
    save(fig, 'fig20_two_clocks')


def fig_odom_drift():
    import odom_toy as ot
    cases = [('Gazebo(7번): odom = 실제', dict()), ('오른 바퀴 반지름 0.1 mm 큼(0.3%)', dict(right=1.003)),
             ('바퀴 사이 3% 넓음', dict(track=1.03)), ('미끄러짐 평균 1.6%', dict(slip=0.02))]
    fig, axes = plt.subplots(1, 4, figsize=(17, 5.0))
    lap = ot.square_loop()
    for ax, (title, kw) in zip(axes, cases):
        per_lap, log = ot.run(laps=2, **kw)
        for r in range(0, 7):
            for c in range(0, 7):
                x, y = ot.cell_center(r, c)
                ax.add_patch(Rectangle((x - 0.25, y - 0.25), 0.5, 0.5, fill=False, ec='#dddddd', lw=0.8))
        ax.plot([p[0] for p in lap], [p[1] for p in lap], color='#999999', lw=6, alpha=0.35, label='계획(칸 중심을 잇는 선)')
        ax.plot([q[1] for q in log], [q[2] for q in log], color=CA, lw=1.2, label='odom이 믿는 위치')
        ax.plot([q[4] for q in log], [q[5] for q in log], color='#d62629', lw=1.2, ls='--', label='실제 몸 위치')
        d, dyaw, worst = per_lap[-1]
        ax.set_title(f'{title}\n2바퀴(16 m) 뒤 차이 {d * 100:.1f} cm, {dyaw:+.1f}°', fontsize=10)
        ax.set_aspect('equal')
        ax.set_xlim(0.0, 3.5)
        ax.set_ylim(1.5, 5.0)
        ax.set_xticks([])
        ax.set_yticks([])
        x0, y0 = ot.cell_center(1, 1)
        ax.plot(x0, y0, 'k*', ms=10)
    axes[0].text(ot.cell_center(1, 1)[0], ot.cell_center(1, 1)[1] + 0.12, '출발 1행1열', fontsize=8.5, ha='center')
    axes[0].legend(fontsize=8.5, loc='lower left')
    fig.suptitle('그림 34-21. odom이 틀리면: follower는 odom을 계획 선 위에 두지만, 실제 몸은 벗어난다'
                 '(장난감 odom_toy.py, 1행1열 → 1행5열 → 5행5열 → 5행1열 → 1행1열 두 바퀴)', fontsize=11.5)
    fig.tight_layout()
    save(fig, 'fig21_odom_drift')


def fig_scan_odom_time():
    fig, ax = plt.subplots(figsize=(13, 4.6))
    odom_t = [0.034 * k for k in range(0, 8)]
    ts = 0.150
    for t in odom_t:
        ax.plot([t, t], [1.6, 1.9], color=CA, lw=2)
    ax.text(-0.012, 1.75, 'odom\n(34 ms마다)', ha='right', va='center', fontsize=9.5, color=CA)
    ax.plot([ts, ts], [0.6, 0.9], color=CB, lw=3)
    ax.text(-0.012, 0.75, '스캔\n(200 ms마다)', ha='right', va='center', fontsize=9.5, color=CB)
    ax.text(ts, 0.5, f'스캔 시각 ts = {ts:.3f}', ha='center', va='top', fontsize=9, color=CB)
    before = max(t for t in odom_t if t <= ts)
    after = min(t for t in odom_t if t > ts)
    ax.annotate('', xy=(before, 1.55), xytext=(ts, 0.95), arrowprops=dict(arrowstyle='->', color='#d62629', lw=1.8, ls='--'))
    ax.text(0.128, 1.22, f'예전: 스캔이 도착한 순간 가장 최근 odom({before:.3f}) 사용\n→ {1000 * (ts - before):.0f} ms 옛 자세.'
            f' 1.5 rad/s로 도는 중이면 최대 34 ms × 1.5 = 0.05 rad\n→ 2 m 앞 점이 10 cm 옆 칸으로 → 선반 점이 빈칸에 찍힘(오탐 후보)',
            fontsize=9, color='#d62629', va='center', ha='right')
    ax.annotate('', xy=(ts, 1.55), xytext=(before, 1.55), arrowprops=dict(arrowstyle='-', color='#2ba12b', lw=3))
    ax.annotate('', xy=(after, 1.55), xytext=(ts, 1.55), arrowprops=dict(arrowstyle='-', color='#2ba12b', lw=3))
    ax.text(0.178, 1.22, f'지금: 스캔을 모아 두었다가 ts 뒤의 odom({after:.3f})까지 오면\n'
            f'앞뒤 두 odom 사이를 이어(보간) ts의 자세를 구해 처리\n(모든 로봇의 odom이 ts를 넘을 때까지 기다림, 0.5초 넘게 밀리면 그냥 처리)',
            fontsize=9, color='#2ba12b', va='center')
    ax.text(ts + 0.006, 0.75, '스캔 메시지가 odom(0.170)보다\n먼저 도착할 수 있음', fontsize=8.5, color=CB, va='center')
    ax.set_xlim(-0.34, 0.50)
    ax.set_ylim(0.3, 2.1)
    ax.set_xticks([0.0, 0.1, 0.2, 0.3, 0.4])
    ax.set_xlabel('시뮬레이터 시각(초, 메시지의 stamp)')
    ax.set_yticks([])
    for sp in ('left', 'right', 'top'):
        ax.spines[sp].set_visible(False)
    ax.set_title('그림 34-22. 스캔과 odom의 시각 맞추기(31.25에서 겪음) — 실행기 process_scans', fontsize=11.5)
    fig.tight_layout()
    save(fig, 'fig22_scan_odom_time')


def fig_physics_steps():
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 5.0), gridspec_kw=dict(height_ratios=[1, 1.25]))
    # (가) 0~10 ms 확대: 물리 스텝 = 1 ms마다 한 장
    for k in range(0, 11):
        ax1.add_patch(Rectangle((k - 0.4, 0.2), 0.8, 0.6, fc='#eaf2fb', ec=CA, lw=1))
        ax1.text(k, 0.5, f'{k}', ha='center', va='center', fontsize=9)
    ax1.text(5, 1.15, '물리 엔진: 1 ms마다 "1 ms 뒤 모든 물체의 위치·속도"를 한 번 계산 = 물리 스텝 한 번(그림 한 장)', ha='center',
             fontsize=9.5)
    ax1.text(5, -0.25, '그 사이(예: 2.5 ms)의 모습은 계산하지 않는다 → 무엇이든 "몇 번째 장"에서만 일어날 수 있다',
             ha='center', fontsize=9, color='#555555')
    ax1.set_xlim(-0.8, 10.8)
    ax1.set_ylim(-0.5, 1.4)
    ax1.axis('off')
    ax1.set_title('(가) 물리 스텝 = 플립북의 한 장(1 ms) — 0~10 ms 확대', fontsize=10.5, loc='left')
    # (나) odom: 33.3 ms마다 내고 싶지만 1 ms 장 단위로만 → 34 ms마다
    for k in range(0, 106):
        ax2.plot([k, k], [0, 0.25], color='#bbbbbb', lw=0.8)
    want = [100 / 3 * i for i in range(1, 4)]
    last = 0
    got = []
    for k in range(1, 106):
        if k - last >= 100 / 3 - 1e-9:
            got.append(k)
            last = k
    for w in want:
        ax2.plot([w, w], [0.35, 0.9], color='#999999', ls='--', lw=1.2)
        ax2.text(w, 0.95, f'{w:.1f} ms', ha='center', fontsize=8.5, color='#777777')
    prev = 0
    for g_ in got:
        ax2.plot([g_, g_], [-0.05, 0.6], color='#2ca02c', lw=3)
        ax2.text(g_ + 0.6, 0.45, f'{g_} ms', fontsize=9, color='#2ca02c')
        ax2.annotate('', xy=(g_, -0.25), xytext=(prev, -0.25), arrowprops=dict(arrowstyle='<->', color='#2ca02c'))
        ax2.text((g_ + prev) / 2, -0.42, f'{g_ - prev} ms', ha='center', va='top', fontsize=9, color='#2ca02c')
        prev = g_
    ax2.text(0, 1.25, '플러그인은 장마다 "지난번 낸 뒤 33.3 ms 지났나?"를 본다. 33번째 장 = 33 ms → 아직(33 < 33.3). 34번째 장 = 34 ms → 지남 → 냄. 다시 0부터 셈.',
             fontsize=9)
    ax2.plot([], [], color='#999999', ls='--', label='정확히 30 Hz라면 낼 때(33.3 ms마다)')
    ax2.plot([], [], color='#2ca02c', lw=3, label='실제로 낸 때(34 ms마다 = 29.4 Hz)')
    ax2.plot([], [], color='#bbbbbb', label='물리 스텝(1 ms마다 한 장)')
    ax2.legend(fontsize=8.5, loc='lower left', bbox_to_anchor=(0.0, 0.5))
    ax2.set_xlim(-2, 108)
    ax2.set_ylim(-0.7, 1.45)
    ax2.set_yticks([])
    for sp in ('left', 'right', 'top'):
        ax2.spines[sp].set_visible(False)
    ax2.set_xlabel('시뮬레이터 시각(ms)')
    ax2.set_title('(나) odom은 "33.3 ms마다" 내고 싶지만, 장(1 ms) 단위로만 낼 수 있어 34 ms마다 나온다', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-24. 물리 스텝(1 ms)과 odom이 34 ms마다 나오는 이유', fontsize=12)
    fig.tight_layout()
    save(fig, 'fig24_physics_steps')


def fig_who_reads_scan():
    body = [
        'subgraph cluster_robots { label="로봇마다 따로 (각자)"; fontsize=13; style="rounded"; color="#1f78b5";',
        node('r1', 'robot_1\nLiDAR 스캔(200 ms마다)\nodom(34 ms마다)', C_ROS),
        node('dots', '… robot_2, 3, 5 …', '#ffffff'),
        node('r4', 'robot_4\nLiDAR 스캔(200 ms마다)\nodom(34 ms마다)', C_ROS),
        node('r6', 'robot_6\nLiDAR 스캔(200 ms마다)\nodom(34 ms마다)', C_ROS),
        node('fol', 'robot_4의 cell_follower (로봇마다 하나)\n비상 정지: 내 스캔의 정면 0.25 m 안만 봄\n로봇 기준이라 자세가 필요 없음 → 기다리지 않고 바로', C_EXEC),
        '{ rank=same; r1; dots; r4; r6; }',
        '}',
        'subgraph cluster_exec { label="실행기 하나 (6대 것을 한곳에서) — 장애물 발견"; labelloc=b; fontsize=13; style="rounded"; color="#d62629";',
        node('box', '① 스캔 보관함\n6대 스캔이 도착 순서대로 줄 섬', C_DATA),
        node('hist', '로봇마다 최근 3초 odom 기록', C_DATA),
        node('one', '② 스캔 하나 처리 (scan_one)\n· 찍은 로봇의 그 순간 자세 → 점을 지도 위에 놓음\n· 다른 5대의 그 순간 자세 → 로봇 몸에 맞은 점 버림', C_EXEC),
        node('conf', '③ 확정기 하나\n여러 로봇이 본 것을 칸마다 합쳐\n시간 순서대로 셈 → 확정 → 재계획', C_EXEC),
        '{ rank=same; box; hist; }',
        '}',
        edge('r1', 'box', '스캔'), edge('r4', 'box'), edge('r6', 'box'),
        edge('r1', 'hist', 'odom', style='dashed'), edge('r4', 'hist', style='dashed'), edge('r6', 'hist', style='dashed'),
        edge('box', 'one', '맨 앞 스캔: 6대 모두의 odom이\n찍은 시각을 넘었으면 꺼냄'), edge('hist', 'one', '앞뒤 odom 보간', style='dashed'),
        edge('one', 'conf'),
        edge('r4', 'fol', '내 스캔만', color='#888888', constraint='false'),
    ]
    dot('fig25_who_reads_scan', '\n'.join(body),
        'rankdir=TB; label="그림 34-25. 스캔은 누가 읽나 — 비상 정지는 로봇마다 각자, 장애물 발견은 실행기 한곳에서"; labelloc=t; fontsize=14;')


def fig_covered():
    # 53.4 ms(robot_1의 .558을 받은 직후) 순간: 로봇마다 받아 둔 odom 기록이 시뮬레이터 시각으로 어디까지 덮나
    latest = {1: 32.558, 2: 32.554, 3: 32.550, 4: 32.546, 5: 32.543, 6: 32.539}
    prev = {1: 32.524, 2: 32.520, 3: 32.516, 4: 32.512, 5: 32.509, 6: 32.505}
    scans = {1: 32.524, 2: 32.525, 3: 32.526, 4: 32.527, 5: 32.528, 6: 32.529}
    cov = min(latest.values())
    fig, ax = plt.subplots(figsize=(13, 5.2))
    ax.axvspan(32.500, cov, color='#2ca02c', alpha=0.08)
    for rb in range(1, 7):
        y = 7 - rb
        ax.plot([32.500, latest[rb]], [y, y], color=CA, lw=7, alpha=0.35, solid_capstyle='butt')
        ax.plot([prev[rb], latest[rb]], [y, y], 'o', color=CA, ms=7)
        ax.text(latest[rb] + 0.0006, y, f'{latest[rb]:.3f}까지', va='center', fontsize=9, color=CA)
        ax.plot(scans[rb], y, 'D', color=CB, ms=8, mec='black' if rb == 4 else CB)
    ax.axvline(cov, color='#2ca02c', ls='--', lw=1.6)
    ax.text(cov - 0.0004, 6.75, f'covered = {cov:.3f}\n= 여섯 막대 끝 중 가장 짧은 곳(robot_6)', ha='right', va='bottom', fontsize=9.5,
            color='#2ca02c')
    ax.text(32.5005, 0.35, '초록 칠: 6대 모두 기록이 있는 구간\n→ 여기에 찍힌 스캔(◆ 6장)은 6대 모두 앞뒤 odom이 있어 보간 가능 → 처리',
            fontsize=9.5, color='#2ca02c', va='center')
    ex = 32.545
    ax.axvline(ex, color='#d62629', ls=':', lw=1.4)
    ax.text(ex + 0.0004, 0.35, f'만약 {ex:.3f}에 찍힌 스캔이 있다면:\nrobot_6 기록이 {cov:.3f}까지뿐 → 아직 보간 못 함 → 기다림',
            fontsize=9, color='#d62629', va='center')
    ax.set_yticks([7 - r for r in range(1, 7)])
    ax.set_yticklabels([f'robot_{r}' for r in range(1, 7)])
    ax.set_ylim(-0.2, 7.4)
    ax.set_xlim(32.500, 32.566)
    ax.set_xlabel('찍힌 때(stamp, 시뮬레이터 초)')
    ax.plot([], [], color=CA, lw=7, alpha=0.35, label='받아 둔 odom 기록이 덮는 구간(막대 끝 = 가장 최근 odom)')
    ax.plot([], [], 'o', color=CA, label='odom(스캔 앞 것과 가장 최근 것만 표시)')
    ax.plot([], [], 'D', color=CB, label='스캔(찍힌 때)')
    ax.legend(fontsize=8.5, loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=3)
    ax.set_title('그림 34-26. robot_1의 .558을 받은 직후(53.4 ms): 로봇마다 기록이 어디까지 있나 — covered = 가장 짧은 막대의 끝',
                 fontsize=11.5)
    fig.tight_layout()
    save(fig, 'fig26_covered')


def fig_quaternion():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 6.0))
    dirs = [('동', 0, '#1f78b5'), ('북', 90, '#2ca02c'), ('서', 180, '#9467bd'), ('남', -90, '#d62629')]
    # (가) 위에서 본 로봇 방향과 (z, w)
    for name, deg, c in dirs:
        r = math.radians(deg)
        ax1.annotate('', xy=(1.0 * math.cos(r), 1.0 * math.sin(r)), xytext=(0, 0),
                     arrowprops=dict(arrowstyle='-|>', color=c, lw=2.5, mutation_scale=18))
        z, w = math.sin(r / 2), math.cos(r / 2)
        ax1.text(1.28 * math.cos(r), 1.28 * math.sin(r), f'{name}: yaw {deg:+d}°\nz = {z:+.3f}\nw = {w:+.3f}', ha='center', va='center',
                 fontsize=9.5, color=c)
    ax1.add_patch(Circle((0, 0), 0.12, fc='#eeeeee', ec='#555555', zorder=5))
    ax1.text(0.15, -0.22, '로봇(위에서 봄)', ha='left', va='top', fontsize=8.5)
    ax1.text(0, -1.85, '회전축은 늘 "위를 향한 축" → x = 0, y = 0\nz = sin(yaw ÷ 2),  w = cos(yaw ÷ 2)', ha='center', fontsize=10)
    ax1.set_xlim(-1.9, 1.9)
    ax1.set_ylim(-2.1, 1.8)
    ax1.set_aspect('equal')
    ax1.axis('off')
    ax1.set_title('(가) 바닥 로봇: 방향(yaw)마다 (z, w)', fontsize=11, loc='left')
    # (나) (w, z) 원: 원 위 각도 = yaw의 절반
    t = [i / 200 * 2 * math.pi for i in range(201)]
    ax2.plot([math.cos(a) for a in t], [math.sin(a) for a in t], color='#bbbbbb')
    ax2.axhline(0, color='#dddddd', lw=0.8)
    ax2.axvline(0, color='#dddddd', lw=0.8)
    for name, deg, c in dirs:
        h = math.radians(deg) / 2
        ax2.plot(math.cos(h), math.sin(h), 'o', color=c, ms=10)
        ax2.plot(-math.cos(h), -math.sin(h), 'o', color=c, ms=10, mfc='white', mew=2)
        ax2.text(1.2 * math.cos(h), 1.2 * math.sin(h), f'{name}(q)', ha='center', va='center', fontsize=9, color=c)
        ax2.text(-1.2 * math.cos(h), -1.2 * math.sin(h), f'{name}(-q)', ha='center', va='center',
                 fontsize=9, color=c)
    real_w, real_z = -0.7059, 0.7083
    ax2.plot(real_w, real_z, '*', color='black', ms=15)
    ax2.annotate('7-6 녹화 robot_2 실제 값\n(z, w) = (0.708, -0.706)\n= 남(-q) → yaw -90.2°', xy=(real_w, real_z), xytext=(-1.75, 1.25),
                 fontsize=9, arrowprops=dict(arrowstyle='->', color='black'))
    h = math.radians(45) / 2
    arc = [math.radians(i) for i in range(0, 46)]
    ax2.plot([0.35 * math.cos(a) for a in arc], [0.35 * math.sin(a) for a in arc], color='#2ca02c', lw=1.5)
    ax2.plot([0, math.cos(math.radians(45))], [0, math.sin(math.radians(45))], color='#2ca02c', lw=1, ls='--')
    ax2.plot([0, 1], [0, 0], color='#1f78b5', lw=1, ls='--')
    ax2.text(0.40, 0.08, '45°', fontsize=9, color='#2ca02c')
    ax2.text(0.15, -0.30, '북은 yaw 90°인데\n원 위로는 절반인 45°', fontsize=8.5, color='#2ca02c')
    ax2.set_xlabel('w = cos(yaw ÷ 2)')
    ax2.set_ylabel('z = sin(yaw ÷ 2)')
    ax2.set_xlim(-2.0, 1.6)
    ax2.set_ylim(-1.45, 1.6)
    ax2.set_aspect('equal')
    ax2.set_title('(나) (w, z)는 원 위의 점: 원 위 각도 = yaw의 절반\n마주 보는 두 점(q와 -q)은 같은 방향', fontsize=11, loc='left')
    fig.suptitle('그림 34-27. 쿼터니언 — 바닥 로봇은 z와 w만 쓴다(w는 각속도가 아니다)', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig27_quaternion')


def fig_half_angle():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 5.6))
    steps = [(0, '#1f78b5'), (90, '#2ca02c'), (180, '#9467bd'), (270, '#ff7f0e'), (360, '#d62629')]
    t = [i / 200 * 2 * math.pi for i in range(201)]
    for ax in (ax1, ax2):
        ax.plot([math.cos(a) for a in t], [math.sin(a) for a in t], color='#cccccc')
        ax.plot(0, 0, 'o', color='#555555', ms=5)
        ax.set_xlim(-1.75, 1.75)
        ax.set_ylim(-1.6, 1.75)
        ax.set_aspect('equal')
        ax.axis('off')
    for k, (deg, c) in enumerate(steps):
        r = math.radians(deg)
        off = 0.07 * k if deg == 360 else 0.0
        ax1.annotate('', xy=((1 - off) * math.cos(r), (1 - off) * math.sin(r)), xytext=(0, 0),
                     arrowprops=dict(arrowstyle='-|>', color=c, lw=2.2, mutation_scale=15))
        lab = f'{deg}°' if deg != 360 else '360°(한 바퀴)\n= 0°와 같은 쪽'
        ax1.text(1.3 * math.cos(r) + (0 if deg != 360 else 0.05), 1.3 * math.sin(r) + (0 if deg != 360 else -0.3), lab,
                 ha='center', va='center', fontsize=10, color=c)
        h = r / 2
        ax2.plot(math.cos(h), math.sin(h), 'o', color=c, ms=12)
        ax2.plot([0, math.cos(h)], [0, math.sin(h)], color=c, lw=1, ls='--')
        ax2.text(1.33 * math.cos(h), 1.33 * math.sin(h),
                 f'yaw {deg}° →\n점 {deg // 2}°\n(w {math.cos(h):+.2f}, z {math.sin(h):+.2f})', ha='center', va='center',
                 fontsize=9, color=c)
    ax1.set_title('(가) 로봇이 보는 쪽(위에서 봄): 0° → 90° → 180° → 270° → 360°', fontsize=10.5, loc='left')
    ax2.set_title('(나) 쿼터니언의 점 (w, z): 로봇이 도는 각도의 절반만 움직인다', fontsize=10.5, loc='left')
    ax2.text(0, -1.5, '로봇 한 바퀴(360°) = 점은 반 바퀴(180°) → 0°의 반대편 (w = -1)\n→ 그래서 반대편 점(-q)도 같은 방향', ha='center',
             fontsize=9.5)
    fig.suptitle('그림 34-28. 각도의 절반: 로봇이 90° 돌면 (w, z) 점은 45°만 돈다', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig28_half_angle')


# ── 34.6 LiDAR: 실행기(mapf_exec::unknown_cells, ObstacleConfirmer)와 같은 규칙을 파이썬으로 옮겨 7-6 녹화를 다시 계산 ──
# (다시 계산한 발견·확정 시각이 executive.json과 맞는지 확인함: s2 ours 2.197/5.25초 16/16, s3 ours 2.243/10.5초 15/16)
LIDAR_JSON = HERE / 'lidar_samples.json'
LIDAR_RUNS = {'s2': ('base/corridor10_r6_s2_ob1_ours', 4.930), 's3': ('base/corridor10_r6_s3_ob1_ours', 4.890)}  # (녹화, 실행 시작 t0)


def lid_w2c(x, y, h):
    return (int(math.floor(x / 0.5)), h - 1 - int(math.floor(y / 0.5)))


def lid_c2w(c, h):
    return (c[0] * 0.5 + 0.25, (h - 1 - c[1]) * 0.5 + 0.25)


def lid_near_known(q, rows, clr=0.04):
    h, w = len(rows), len(rows[0])
    if q[0] < clr or q[1] < clr or q[0] > w * 0.5 - clr or q[1] > h * 0.5 - clr:
        return True
    c = lid_w2c(q[0], q[1], h)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            g = (c[0] + dx, c[1] + dy)
            if g[0] < 0 or g[1] < 0 or g[0] >= w or g[1] >= h or rows[g[1]][g[0]] != '#':
                continue
            m = lid_c2w(g, h)
            if math.hypot(max(0, abs(q[0] - m[0]) - 0.25), max(0, abs(q[1] - m[1]) - 0.25)) < clr:
                return True
    return False


def lid_classify(pose, scan, others, rows, d_detect=2.0, rf=0.2, push=0.02, minp=3, off=(-0.032, 0.0)):
    """점마다 (x, y, 분류, 칸). 분류: far(2 m 넘음) / invalid / robot(다른 로봇 몸) / known(선반·벽) / count(셈)"""
    x, y, yaw = pose
    c, s_ = math.cos(yaw), math.sin(yaw)
    ox, oy = x + c * off[0] - s_ * off[1], y + s_ * off[0] + c * off[1]
    h, w = len(rows), len(rows[0])
    amin, ainc, rmin, rmax, ranges = scan
    out, count = [], {}
    for k, r in enumerate(ranges):
        a = yaw + amin + k * ainc
        if r is None or not math.isfinite(r) or r < rmin or r >= rmax:
            out.append((None, None, 'invalid', None))
            continue
        hit = (ox + r * math.cos(a), oy + r * math.sin(a))
        if r > d_detect:
            out.append((*hit, 'far', None))
        elif any(math.hypot(hit[0] - q[0], hit[1] - q[1]) < rf for q in others):
            out.append((*hit, 'robot', None))
        elif lid_near_known(hit, rows):
            out.append((*hit, 'known', None))
        else:
            g = lid_w2c(hit[0] + push * math.cos(a), hit[1] + push * math.sin(a), h)
            if g[0] < 0 or g[1] < 0 or g[0] >= w or g[1] >= h or rows[g[1]][g[0]] == '#':
                out.append((*hit, 'known', None))
            else:
                out.append((*hit, 'count', g))
                count[g] = count.get(g, 0) + 1
    return out, {g: n for g, n in count.items() if n >= minp}, (ox, oy)


def lid_pose_at(hist, ts):
    import bisect
    st = [p[0] for p in hist]
    i = bisect.bisect_left(st, ts)
    if i == 0:
        return tuple(hist[0][1:])
    if i >= len(hist):
        return tuple(hist[-1][1:])
    (t0, x0, y0, a0), (t1, x1, y1, a1) = hist[i - 1], hist[i]
    u = (ts - t0) / (t1 - t0) if t1 > t0 else 0.0
    da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
    return (x0 + u * (x1 - x0), y0 + u * (y1 - y0), math.atan2(math.sin(a0 + u * da), math.cos(a0 + u * da)))


def lidar_samples():
    """녹화가 있으면 다시 계산해 JSON으로 저장, 없으면 JSON을 읽음"""
    root = HERE.parents[2] / 'ros2' / 'results' / '7_6'
    if LIDAR_JSON.exists() and not all((root / r / 'bag').exists() for r, _ in LIDAR_RUNS.values()):
        return json.loads(LIDAR_JSON.read_text())
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
    except ImportError:
        return json.loads(LIDAR_JSON.read_text())
    res = {}
    for key, (run, t0) in LIDAR_RUNS.items():
        rd = rosbag2_py.SequentialReader()
        rd.open(rosbag2_py.StorageOptions(uri=str(root / run / 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
        odom, scans = {}, []
        while rd.has_next():
            tp, data, _ = rd.read_next()
            if tp.endswith('/odom'):
                m = deserialize_message(data, Odometry)
                q = m.pose.pose.orientation
                odom.setdefault(tp.split('/')[1], []).append(
                    (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
            elif tp.endswith('/scan'):
                m = deserialize_message(data, LaserScan)
                scans.append((tp.split('/')[1], m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                              (m.angle_min, m.angle_increment, m.range_min, m.range_max, [float(v) for v in m.ranges])))
        rows = [l.rstrip('\n') for l in open(root / run / 'map.txt')]
        scans.sort(key=lambda z: z[1])
        seen_by_time, first = [], None
        stamps = {}
        for rb, st, sc in scans:
            stamps.setdefault(rb, []).append(st)
            if st < t0:
                continue
            me = lid_pose_at(odom[rb], st)
            others = {o: lid_pose_at(odom[o], st) for o in odom if o != rb}
            out, seen, org = lid_classify(me, sc, [p[:2] for p in others.values()], rows)
            if seen:
                if first is None:
                    first = dict(robot=rb, t=st - t0, pose=me, others=others, scan=[sc[0], sc[1], sc[2], sc[3], sc[4]], rows=rows,
                                 seen={f'{g[0]},{g[1]}': n for g, n in seen.items()})
                seen_by_time.append((round(st - t0, 3), rb, {f'{g[0]},{g[1]}': n for g, n in seen.items()}))
            if st - t0 > 20:
                break
        cell = list(first['seen'])[0]
        watcher = first['robot']
        res[key] = dict(run=run, t0=t0, first=first, cell=cell,
                        sightings=[(t, rb, d[cell]) for t, rb, d in seen_by_time if cell in d],
                        watcher_scans=[round(t - t0, 3) for t in stamps[watcher] if t0 + first['t'] - 0.01 <= t <= t0 + 20])
    LIDAR_JSON.write_text(json.dumps(res))
    return res


def lid_confirm(sightings, t_wait=3.0, binw=0.2, ratio=0.9):
    """미끄러지는 창: (확정 시각, 보인 칸 번호들, 확정 때 창 [lo, idx], 보인 수)"""
    n = round(t_wait / binw) + 1
    first, bins = None, []
    for t, rb, cnt in sightings:
        if first is None:
            first = t
        idx = round((t - first) / binw)
        if idx not in bins:
            bins.append(idx)
            bins.sort()
        lo = idx - n + 1
        if lo < 0:
            continue
        hits = sum(1 for b in bins if lo <= b <= idx)
        if hits >= ratio * n - 1e-9:
            return t, first, bins, (lo, idx), hits, n
    return None, first, bins, None, 0, n


def fig_lidar_flow():
    body = [
        node('scan', '① 스캔 한 장 (로봇마다 0.2초마다)\n360개 거리값, 1°마다\n(0.12 ~ 3.5 m)', C_DATA),
        node('pose', '그 순간 로봇 자세\n(odom 앞뒤 보간, 34.5.5)', C_DATA),
        node('pts', '② 점 360개를 지도 위에 놓기\n점 = LiDAR 위치 + 거리 × 방향', C_EXEC),
        node('drop', '③ 버리는 점\n· 2 m보다 멂\n· 다른 로봇 중심 0.2 m 안 (로봇 몸)\n· 아는 선반·벽 면 4 cm 안 (지도에 있는 것)', C_BAD),
        node('cnt', '④ 남은 점 → 2 cm 더 들어간 자리의 칸\n한 칸에 3점 이상 = 이번 스캔에서 보임', C_EXEC),
        node('det', '⑤ 발견 (처음 보임)\n그 칸으로 들어가는 새 동작을 안 내줌 (HOLD)', '#fff3cd'),
        node('conf', '⑥ 확정기 (미끄러지는 창)\n최근 3초(0.2초 칸 16개) 중 90%(15칸) 이상 보임\n→ 확정 → 재계획', C_OK),
        node('dropc', '1초 동안 한 번도 안 보임\n→ 버림 (HOLD 풀림)', '#f3f3f3'),
        edge('scan', 'pts'), edge('pose', 'pts'), edge('pts', 'drop'), edge('drop', 'cnt', '남은 점'), edge('cnt', 'det'),
        edge('det', 'conf', '계속 보이면'), edge('det', 'dropc', '안 보이면', style='dashed'),
    ]
    dot('fig29_lidar_flow', '\n'.join(body),
        'rankdir=TB; label="그림 34-29. LiDAR로 장애물 칸 찾기 — 점 → 칸 → 확정 (실행기 안, mapf_exec::lidar_detect)"; labelloc=t; fontsize=14;')


def fig_lidar_scan():
    d = lidar_samples()['s2']
    f = d['first']
    rows = f['rows']
    h, w = len(rows), len(rows[0])
    sc = f['scan']
    out, seen, org = lid_classify(tuple(f['pose']), sc, [p[:2] for p in f['others'].values()], rows)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6.6), gridspec_kw=dict(width_ratios=[1, 1.25]))
    # (가) 로봇 기준: 앞 = 위쪽으로 그림
    for k, r in enumerate(sc[4]):
        if r is None or not math.isfinite(r) or r >= sc[3]:
            continue
        a = sc[0] + k * sc[1]
        ax1.plot(-r * math.sin(a), r * math.cos(a), '.', color='#555555', ms=3)
    k0 = 336
    r0 = sc[4][k0]
    a0 = sc[0] + k0 * sc[1]
    ax1.plot([0, -r0 * math.sin(a0)], [0, r0 * math.cos(a0)], color='#d62629', lw=1.5)
    ax1.plot(-r0 * math.sin(a0), r0 * math.cos(a0), 'o', color='#d62629', ms=7)
    ax1.text(-r0 * math.sin(a0) + 0.08, r0 * math.cos(a0) + 0.02, f'점 336번: 336° 방향(= 오른쪽 앞 24°)\n거리 {r0:.3f} m', fontsize=9,
             color='#d62629')
    ax1.add_patch(Circle((0, 0), 0.105, fc='#cfe3f7', ec=CA))
    ax1.annotate('', xy=(0, 0.3), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=CA, lw=2))
    ax1.text(0.05, 0.22, '로봇 앞(0°)', fontsize=8.5, color=CA)
    ax1.text(-2.4, 2.25, '360개 거리값을 로봇 기준으로 찍은 것\n(1°마다 하나, 시계 반대 방향으로 0° → 359°)\n로봇은 지도를 모른다: "어느 쪽으로 몇 m에 무언가"뿐',
             fontsize=9, va='top')
    ax1.set_xlim(-2.5, 2.5)
    ax1.set_ylim(-2.5, 2.5)
    ax1.set_aspect('equal')
    ax1.grid(alpha=0.3)
    ax1.set_xlabel('← 로봇 왼쪽   |   로봇 오른쪽 → (m)')
    ax1.set_title(f'(가) LiDAR가 주는 것: robot_5의 스캔 한 장({f["t"]:.2f}초)', fontsize=10.5, loc='left')
    ax1.set_xticks([-2, -1, 0, 1, 2])
    ax1.set_xticklabels(['2\n(왼쪽)', '1', '0', '1', '2\n(오른쪽)'])
    # (나) 지도 위
    for r_ in range(h):
        for c_ in range(w):
            x0, y0 = c_ * 0.5, (h - 1 - r_) * 0.5
            ax2.add_patch(Rectangle((x0, y0), 0.5, 0.5, fc='#7f7f7f' if rows[r_][c_] == '#' else 'white', ec='#dddddd', lw=0.6))
    for g in seen:
        x0, y0 = g[0] * 0.5, (h - 1 - g[1]) * 0.5
        ax2.add_patch(Rectangle((x0, y0), 0.5, 0.5, fc='#ffd6d6', ec='#d62629', lw=2))
        ax2.add_patch(Rectangle((x0 + 0.05, y0 + 0.05), 0.4, 0.4, fc='none', ec='#8c1a1a', lw=1.2, ls='--'))
        ax2.text(x0 + 0.62, y0 + 0.25, f'← {g[1]}행{g[0]}열: {seen[g]}점 ≥ 3\n   → "이번 스캔에서 보임"', ha='left', va='center',
                 fontsize=8.5, color='#d62629')
    colors = {'far': ('#bbbbbb', '2 m보다 멂 → 버림'), 'robot': ('#9467bd', '다른 로봇 몸(중심 0.2 m 안) → 버림'),
              'known': ('#1f78b5', '아는 선반·벽 면 4 cm 안 → 버림'), 'count': ('#d62629', '남은 점 → 칸으로 셈')}
    from collections import Counter
    cnt = Counter(o[2] for o in out)
    for kind, (c, lab) in colors.items():
        xs = [o[0] for o in out if o[2] == kind]
        ys = [o[1] for o in out if o[2] == kind]
        ax2.plot(xs, ys, '.', color=c, ms=4, label=f'{lab} ({cnt.get(kind, 0)}점)')
    px, py, pyaw = f['pose']
    ax2.add_patch(Circle((px, py), 0.105, fc='#cfe3f7', ec=CA, zorder=5))
    ax2.annotate('', xy=(px + 0.3 * math.cos(pyaw), py + 0.3 * math.sin(pyaw)), xytext=(px, py),
                 arrowprops=dict(arrowstyle='-|>', color=CA, lw=2), zorder=6)
    rr, cc = lid_w2c(px, py, h)[1], lid_w2c(px, py, h)[0]
    ax2.text(px - 0.2, py + 0.02, f'robot_5 ({rr}행{cc}열, 동쪽 봄)', ha='right', va='center', fontsize=8.5, color=CA)
    for name, p in f['others'].items():
        ax2.add_patch(Circle((p[0], p[1]), 0.105, fc='#eeeeee', ec='#555555'))
        ax2.add_patch(Circle((p[0], p[1]), 0.2, fc='none', ec='#9467bd', ls=':', lw=1))
        ax2.text(p[0], p[1] - 0.28, name, ha='center', fontsize=7.5)
    circ = [i / 100 * 2 * math.pi for i in range(101)]
    ax2.plot([org[0] + 2.0 * math.cos(a) for a in circ], [org[1] + 2.0 * math.sin(a) for a in circ], color='#888888', ls='--', lw=1)
    ax2.text(org[0] + 0.3, org[1] - 2.15, 'd_detect 2 m(이 원 밖의 점은 버림)', fontsize=8.5, color='#777777')
    ax2.set_xlim(0, w * 0.5)
    ax2.set_ylim(0, h * 0.5)
    ax2.set_aspect('equal')
    ax2.set_xticks([c_ * 0.5 + 0.25 for c_ in range(w)])
    ax2.set_xticklabels([f'{c_}열' for c_ in range(w)], fontsize=8)
    ax2.set_yticks([(h - 1 - r_) * 0.5 + 0.25 for r_ in range(h)])
    ax2.set_yticklabels([f'{r_}행' for r_ in range(h)], fontsize=8)
    ax2.legend(fontsize=8.5, loc='upper left', bbox_to_anchor=(1.01, 1.0))
    ax2.set_title('(나) 같은 점을 지도 위에: 버릴 점을 버리고, 남은 점을 칸으로 셈 (빨간 점선 = 실제 상자 0.4 m)', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-30. 스캔 한 장 → "이 칸에 무언가 있다" (7-6 base s2 ours, 상자가 생긴 뒤 첫 발견 스캔을 다시 계산)', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig30_lidar_scan')


def fig_lidar_push():
    """질문 정리 34.6.4-1: 점을 광선 방향으로 2 cm 더 밀어 칸을 정하는 이유 — 표면이 칸 경계에 있을 때"""
    import random
    rng = random.Random(7)
    n, sigma, push = 48, 0.01, 0.02
    noise = [rng.gauss(0, sigma) for _ in range(n)]
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.6))
    cases = [(axes[0], 3.05, '(가) 우리 상자(0.4 m): 앞면이 칸 경계에서 5 cm 안쪽'),
             (axes[1], 3.00, '(나) 칸을 꽉 채운 물체: 앞면이 칸 경계와 같은 자리')]
    for ax, surf, title in cases:
        ax.add_patch(Rectangle((2.75, 0), 0.25, 2.2, fc='#ffffff', ec='none'))
        ax.add_patch(Rectangle((surf, 0.02), 3.35 - surf, 2.16, fc='#d9d9d9', ec='#555555', hatch='//', lw=1.2))
        ax.axvline(3.0, color='#d62629', lw=2.2, ls='--')
        ax.text(2.995, 2.27, '칸 경계 (x = 3.00)', color='#d62629', ha='right', fontsize=10)
        ax.text(2.875, 2.08, '앞 칸 (빈 칸)', ha='center', fontsize=11)
        ax.text(3.2, 2.08, '물체 칸', ha='center', fontsize=11, bbox=dict(fc='white', ec='none', pad=1))
        ax.annotate('', xy=(2.95, 1.62), xytext=(2.76, 1.62), arrowprops=dict(arrowstyle='->', color='#ff800d', lw=2))
        ax.text(2.765, 1.68, '광선 (왼쪽 로봇에서)', color='#ff800d', fontsize=9)
        for band, (y0, lab, d) in enumerate([(1.15, '안 밀면', 0.0), (0.35, '2 cm 밀면', push)]):
            xs = [surf + e + d for e in noise]
            ys = [y0 + 0.5 * (k / (n - 1) - 0.5) for k in range(n)]
            inside = [x >= 3.0 for x in xs]
            ax.scatter([x for x, ok in zip(xs, inside) if ok], [y for y, ok in zip(ys, inside) if ok], s=16, c='#2ca02c', zorder=5)
            ax.scatter([x for x, ok in zip(xs, inside) if not ok], [y for y, ok in zip(ys, inside) if not ok], s=26, c='#d62629',
                       marker='x', zorder=5)
            k = sum(inside)
            ax.text(3.37, y0, f'{lab}:\n물체 칸 {k}점\n앞 칸 {n - k}점', va='center', fontsize=10,
                    color='#2ca02c' if n - k < 3 else '#d62629')
        ax.text(surf + 0.012, 0.06, f'앞면 x = {surf:.2f}', fontsize=9, color='#333333', bbox=dict(fc='white', ec='none', pad=1))
        ax.set_xlim(2.75, 3.55)
        ax.set_ylim(0, 2.4)
        ax.set_yticks([])
        ax.set_xlabel('x (m) — 광선 방향')
        ax.set_title(title, fontsize=11, loc='left')
    fig.suptitle('그림 34-32. 왜 2 cm 더 밀어 칸을 세나 — 점은 표면에 맞고, 잡음(1 cm) 때문에 앞뒤로 흩어진다 (점 48개, 초록 = 물체 칸, × = 앞 칸)',
                 fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    save(fig, 'fig32_lidar_push')


def fig_success_checks():
    """질문 정리 34.6.5-2: 3D 실험의 '성공' = 재계획 성공이 아니라 실행 전체가 바르게 끝남"""
    body = '\n'.join([
        node('run', '실행 한 번 (로봇 6대, 장애물 1개)', C_DATA),
        node('c1', '① 모두 목적지 도착', C_OK),
        node('c2', '② 계획 검사 위반 0\n(재계획한 계획이 규칙에 맞나)', C_OK),
        node('c3', '③ 접촉 0 (Gazebo 충돌)', C_OK),
        node('c4', '④ 순서 어김 0 (ADG 약속)', C_OK),
        node('c5', '⑤ 비상 정지 0', C_OK),
        node('c6', '⑥ 늦은 취소 0', C_OK),
        node('c7', '⑦ 오탐 확정 0\n(없는 장애물을 확정하지 않음)', C_BAD),
        node('ok', '모두 통과 = 성공\n하나라도 어기면 = 실패', 'white', penwidth='2'),
        node('rp', '재계획 자체가 답을 못 찾음\n→ ①이 안 됨 → 실패', C_EXEC),
        edge('run', 'c1'), edge('run', 'c2'), edge('run', 'c3'), edge('run', 'c4'), edge('run', 'c5'), edge('run', 'c6'), edge('run', 'c7'),
        edge('c1', 'ok'), edge('c2', 'ok'), edge('c3', 'ok'), edge('c4', 'ok'), edge('c5', 'ok'), edge('c6', 'ok'), edge('c7', 'ok'),
        edge('rp', 'c1', style='dashed'),
        'labelloc=t; label="그림 34-33. 3D 실험의 성공 = 실행 전체가 바르게 끝남 (재계획은 그중 한 부분). 빨강 = 감지(눈)가 맞았나를 보는 검사";',
    ])
    dot('fig33_success_checks', body, 'rankdir=TB;')


def fig_push_topdown():
    """질문 정리 34.6.4-1: 위에서 본 그림 — 칸을 꽉 채운 물체, 안 밀면/2 cm 밀면, 우리 상자"""
    import random
    rng = random.Random(0)  # 흔한 경우(밀면 앞 칸 1점). 앞 칸 3점 이상이 나올 확률은 한 스캔에 약 4.5%
    lid = (2.25 - 0.032, 2.25)
    angs = [math.radians(d) for d in range(-17, 18)]  # 1°마다, 칸 앞면(x = 3.0, y 2.0~2.5)에 맞는 광선
    noise = [rng.gauss(0, 0.01) for _ in angs]

    def hits(face):
        out = []
        for a, e in zip(angs, noise):
            r = (face - lid[0]) / math.cos(a) + e
            out.append((a, lid[0] + r * math.cos(a), lid[1] + r * math.sin(a)))
        return out

    fig = plt.figure(figsize=(15, 10))
    gs = fig.add_gridspec(2, 3, height_ratios=[1, 1.15])
    ax = fig.add_subplot(gs[0, :])
    for col in range(3, 8):
        for row in range(4, 7):
            x0, y0 = col * 0.5, (9 - row) * 0.5
            ax.add_patch(Rectangle((x0, y0), 0.5, 0.5, fc='white', ec='#999999', lw=1))
            ax.text(x0 + 0.02, y0 + 0.46, f'{row}행{col}열', fontsize=8, color='#777777', va='top')
    ax.add_patch(Rectangle((3.0, 2.0), 0.5, 0.5, fc='#d9d9d9', ec='#333333', hatch='//', lw=1.5))
    ax.text(3.25, 2.25, '물체\n(칸을 꽉 채움)', ha='center', va='center', fontsize=10, bbox=dict(fc='white', ec='none', pad=1))
    ax.add_patch(Rectangle((2.5, 2.0), 0.5, 0.5, fc='#fde0e0', ec='#d62629', lw=2))
    ax.text(2.75, 2.06, '앞 칸 (빈 칸)', ha='center', fontsize=10, color='#d62629')
    ax.add_patch(Circle((2.25, 2.25), 0.105, fc='#cfe3fb', ec='#1f78b5', lw=1.5))
    ax.text(2.25, 2.25, '로봇', ha='center', va='center', fontsize=9)
    for a, x, y in hits(3.0):
        ax.plot([lid[0], x], [lid[1], y], color='#ff800d', lw=0.5, alpha=0.6)
    ax.add_patch(Rectangle((2.93, 1.97), 0.14, 0.56, fc='none', ec='#1f78b5', lw=1.5, ls='--'))
    ax.text(2.93, 2.56, '아래에서 크게 확대', color='#1f78b5', fontsize=9)
    ax.set_xlim(1.5, 4.0)
    ax.set_ylim(1.5, 3.0)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title('(가) 위에서 본 지도: 로봇(5행4열)이 동쪽을 보고, 광선 35개(1°마다)가 물체 앞면 = 5행5열과 5행6열의 경계(x = 3.00)에 맞는다', fontsize=11,
                 loc='left')

    panels = [(gs[1, 0], 3.0, 0.0, '(나) 칸을 꽉 채운 물체, 안 밀면'), (gs[1, 1], 3.0, 0.02, '(다) 칸을 꽉 채운 물체, 2 cm 밀면'),
              (gs[1, 2], 3.05, 0.0, '(라) 우리 상자(0.4 m, 앞면 x = 3.05), 안 밀어도')]
    for spec, face, push, title in panels:
        a2 = fig.add_subplot(spec)
        a2.add_patch(Rectangle((2.90, 2.0), 0.10, 0.5, fc='#fde0e0', ec='none'))
        a2.add_patch(Rectangle((face, 2.0), 3.12 - face, 0.5, fc='#d9d9d9', ec='#333333', hatch='//', lw=1))
        a2.axvline(3.0, color='#d62629', lw=2, ls='--')
        a2.text(2.995, 2.515, '칸 경계', color='#d62629', ha='right', fontsize=9)
        a2.text(2.91, 2.46, '앞 칸\n5행5열', fontsize=9, color='#d62629', va='top')
        a2.text(3.11, 2.46, '물체 칸\n5행6열', fontsize=9, ha='right', va='top', bbox=dict(fc='white', ec='none', pad=1))
        front = 0
        for a, x, y in hits(face):
            px, py = x + push * math.cos(a), y + push * math.sin(a)
            if push:
                a2.plot([x, px], [y, py], color='#888888', lw=0.8)
                a2.scatter([x], [y], s=10, facecolors='none', edgecolors='#888888', zorder=4)
            ok = px >= 3.0
            front += not ok
            a2.scatter([px], [py], s=22 if ok else 34, c='#2ca02c' if ok else '#d62629', marker='o' if ok else 'x', zorder=5)
        n = len(angs)
        verdict = (f'앞 칸 {front}점 ≥ 3 → 앞 칸도 "보임"\n→ 스캔마다 이러니 3초 뒤 빈 칸이 확정 = 오탐' if front >= 3
                   else f'앞 칸 {front}점 < 3 → 앞 칸은 안 보임\n물체 칸 {n - front}점 → 바르게 5행6열만')
        a2.text(2.905, 2.02, f'물체 칸 {n - front}점 / 앞 칸 {front}점\n' + verdict, fontsize=9,
                color='#d62629' if front >= 3 else '#2ca02c', bbox=dict(fc='white', ec='#cccccc', pad=3))
        a2.set_xlim(2.90, 3.12)
        a2.set_ylim(1.98, 2.54)
        a2.set_yticks([])
        a2.set_xticks([2.95, 3.0, 3.05, 3.1])
        a2.set_xlabel('x (m)')
        a2.set_title(title, fontsize=10, loc='left')
    fig.suptitle('그림 34-34. 위에서 본 2 cm 밀기 — 점은 물체 겉면에 찍히고 잡음(1 cm)으로 앞뒤로 흩어진다. 회색 ○ = 찍힌 자리, 선 = 2 cm 밀기',
                 fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig34_push_topdown')


def fig_time_vs_map():
    """질문 정리 34.6.6-1: '16칸 중 15칸'의 칸 = 시간 칸(0.2초), 지도 칸이 아님"""
    fig = plt.figure(figsize=(15, 8.2))
    gs = fig.add_gridspec(2, 1, height_ratios=[1.25, 1])
    ax = fig.add_subplot(gs[0])
    for col in range(2, 9):
        for row in range(4, 7):
            x0, y0 = col * 0.5, (9 - row) * 0.5
            ax.add_patch(Rectangle((x0, y0), 0.5, 0.5, fc='white', ec='#999999', lw=1))
            ax.text(x0 + 0.02, y0 + 0.47, f'{row}행{col}열', fontsize=7, color='#999999', va='top')
    ax.add_patch(Rectangle((3.0, 2.0), 0.5, 0.5, fc='#fff6c7', ec='#d62629', lw=2.5))
    ax.add_patch(Rectangle((3.05, 2.05), 0.4, 0.4, fc='#c0392b', ec='none'))
    ax.text(3.25, 2.53, '지도 칸 5행6열 (0.5 m × 0.5 m)', ha='center', fontsize=10, color='#d62629')
    ax.text(3.25, 1.96, '상자', ha='center', va='top', fontsize=9, color='#c0392b')
    ax.add_patch(Circle((2.25, 2.25), 0.105, fc='#cfe3fb', ec='#1f78b5', lw=1.5))
    ax.text(2.25, 2.25, 'r5', ha='center', va='center', fontsize=9)
    ax.add_patch(Circle((4.25, 2.75), 0.105, fc='#ffe0c0', ec='#ff800d', lw=1.5))
    ax.text(4.25, 2.75, 'r2', ha='center', va='center', fontsize=9)
    ax.annotate('', xy=(3.02, 2.25), xytext=(2.37, 2.25), arrowprops=dict(arrowstyle='->', color='#1f78b5', lw=1.5))
    ax.annotate('', xy=(3.48, 2.4), xytext=(4.14, 2.7), arrowprops=dict(arrowstyle='->', color='#ff800d', lw=1.5))
    ax.text(4.65, 2.25, '어느 로봇이 보든 같은 지도 칸의 기록에 더한다\n(r5가 보든 r2가 보든 "5행6열이 보였다")', fontsize=11, va='center',
            clip_on=False)
    ax.set_xlim(1.0, 4.6)
    ax.set_ylim(1.5, 3.0)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title('(가) 지도 칸: 장애물이 "어디" 있나 — 확정기는 이 칸 하나마다 따로 기록장을 만든다', fontsize=11, loc='left')
    b = fig.add_subplot(gs[1])
    for k in range(16):
        b.add_patch(Rectangle((k + 0.05, 0), 0.9, 1, fc='#2ca02c', ec='#1b7a1b', alpha=0.85))
        b.text(k + 0.5, 0.5, f'{k}', ha='center', va='center', color='white', fontsize=11, fontweight='bold')
        b.text(k + 0.5, -0.18, f'{k * 0.2:.1f}초', ha='center', va='top', fontsize=8)
    b.text(0.5, 1.12, '처음 본 순간', ha='center', fontsize=9)
    b.annotate('', xy=(16, 1.45), xytext=(0, 1.45), arrowprops=dict(arrowstyle='<->', color='#1f78b5', lw=1.5))
    b.text(8, 1.55, '창 = 시간 칸 16개 = 0.0초 ~ 3.0초 (T_wait 3초 ÷ 0.2 + 1)', ha='center', fontsize=10, color='#1f78b5')
    b.text(16.3, 0.5, '← 시간 칸 하나 = 0.2초\n   = LiDAR 한 장 간격(5 Hz)\n   초록 = 그 0.2초 동안 어떤 로봇이든\n   5행6열을 3점 이상으로 봄', va='center',
           fontsize=9)
    b.set_xlim(-0.3, 21.5)
    b.set_ylim(-0.6, 1.9)
    b.axis('off')
    b.set_title('(나) 시간 칸: 그 지도 칸이 "언제" 보였나 — "16칸 중 15칸"의 칸은 이것이다 (지도 칸이 아님)', fontsize=11, loc='left')
    fig.suptitle('그림 34-35. 확정기의 칸은 두 종류다 — 지도 칸(어디) 하나마다 시간 칸(언제) 줄이 하나씩 붙는다', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig35_time_vs_map')


def fig_confirm_slide():
    """질문 정리 34.6.6-1: 미끄러지는 창을 한 칸씩 — 예: 3·7·8번 시간 칸이 빠짐(스캔 빠짐 등)"""
    n, miss, last = 16, {3, 7, 8}, 24
    checks = [14, 15, 19, 22, 23]
    fig, axes = plt.subplots(len(checks) + 1, 1, figsize=(15, 10.5))
    for ax, now in zip(axes, checks):
        for k in range(last + 1):
            if k > now:
                ax.add_patch(Rectangle((k + 0.05, 0), 0.9, 1, fc='#f2f2f2', ec='#dddddd'))
                continue
            ok = k not in miss
            ax.add_patch(Rectangle((k + 0.05, 0), 0.9, 1, fc='#2ca02c' if ok else 'white', ec='#1b7a1b' if ok else '#d62629', alpha=0.85))
            ax.text(k + 0.5, 0.5, f'{k}' if ok else '×', ha='center', va='center', color='white' if ok else '#d62629', fontsize=10)
        lo = now - n + 1
        if lo < 0:
            ax.add_patch(Rectangle((0, -0.12), now + 1, 1.24, fc='none', ec='#999999', lw=2, ls='--'))
            msg = f'지금 {now}번({now * 0.2:.1f}초): 창이 아직 16칸이 안 됨({now + 1}칸) → 판단 안 함'
            col = '#777777'
        else:
            hits = sum(1 for k in range(lo, now + 1) if k not in miss)
            good = hits >= 0.9 * n - 1e-9
            col = '#1f78b5' if good else '#d62629'
            ax.add_patch(Rectangle((lo, -0.12), n, 1.24, fc='none', ec=col, lw=2.5))
            msg = (f'지금 {now}번({now * 0.2:.1f}초): 창 = {lo}~{now}번, 보인 칸 {hits}/16 '
                   + ('≥ 15 → 확정!' if good else '< 15 → 아직'))
        ax.text(last + 1.4, 0.5, msg, va='center', fontsize=10, color=col)
        ax.set_xlim(-0.3, last + 16)
        ax.set_ylim(-0.3, 1.3)
        ax.axis('off')
    ax = axes[-1]
    for k in range(8):
        seen = k in (0, 1)
        ax.add_patch(Rectangle((k + 0.05, 0), 0.9, 1, fc='#2ca02c' if seen else 'white', ec='#1b7a1b' if seen else '#d62629', alpha=0.85))
        ax.text(k + 0.5, 0.5, f'{k}' if seen else '×', ha='center', va='center', color='white' if seen else '#d62629', fontsize=10)
    ax.annotate('', xy=(7, 1.2), xytext=(2, 1.2), arrowprops=dict(arrowstyle='<->', color='#ff800d', lw=1.5))
    ax.text(4.5, 1.3, '1초 넘게 한 번도 안 보임', ha='center', fontsize=9, color='#ff800d')
    ax.text(last + 1.4, 0.5, '버림 예: 0·1번에만 보이고 그 뒤 1초 넘게 안 보임 → 버림(HOLD 풀림)', va='center', fontsize=10, color='#ff800d')
    ax.set_xlim(-0.3, last + 16)
    ax.set_ylim(-0.3, 1.6)
    ax.axis('off')
    fig.suptitle('그림 34-36. 미끄러지는 창을 한 칸씩 (T_wait 3초 = 시간 칸 16개, 15개 이상이면 확정). 예: 3·7·8번 시간 칸에 안 보임(×)\n'
                 '창(네모)은 늘 "지금부터 거꾸로 16칸"이다. 새 칸이 오면 한 칸 오른쪽으로 미끄러지고, 맨 왼쪽(오래된) 칸이 빠진다', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    save(fig, 'fig36_confirm_slide')


def fig_bin_number():
    """질문 정리 34.6.6-2: 시간 칸 번호 = 반올림((스캔 시각 - 처음 본 시각) / 0.2) — 7-6 s2 실제 스캔으로"""
    d = lidar_samples()['s2']
    first = d['first'] if isinstance(d['first'], (int, float)) else d['sightings'][0][0]
    sg = [(t - first, rb) for t, rb, _ in d['sightings'] if t - first < 2.15]
    fig, ax = plt.subplots(figsize=(15, 5.6))
    for k in range(11):
        ax.axvspan(k * 0.2 - 0.1, k * 0.2 + 0.1, color='#2ca02c' if k % 2 == 0 else '#98df8a', alpha=0.18, lw=0)
        ax.text(k * 0.2, 2.55, f'{k}번', ha='center', fontsize=11, fontweight='bold', color='#1b7a1b')
        ax.text(k * 0.2, 2.33, f'{k * 0.2 - 0.1:.1f}~{k * 0.2 + 0.1:.1f}초', ha='center', fontsize=7.5, color='#555555')
        ax.axvline(k * 0.2 - 0.1, color='#999999', lw=0.8, ls=':')
    rows = {'robot_5': 1.5, 'robot_1': 0.6}
    for name, y in rows.items():
        ax.text(-0.13, y, name, ha='right', va='center', fontsize=11)
    for dt, rb in sg:
        y = rows.get(rb)
        if y is None:
            continue
        k = round(dt / 0.2)
        ax.scatter([dt], [y], s=60, c=CA if rb == 'robot_5' else CB, zorder=5)
        ax.annotate(f'{dt:.3f}초\n÷0.2={dt / 0.2:.3f}\n→ {k}번', (dt, y), xytext=(0, -38 if rb == 'robot_5' else 14),
                    textcoords='offset points', ha='center', fontsize=7, color='#333333')
    dt1 = sg[1][0]
    ax.annotate(f'예 ①: 두 번째 스캔은 0.2초가 아니라 {dt1:.3f}초 뒤에 왔다 → {dt1 / 0.2:.3f}\n'
                f'반올림 → 1번(맞음).  내림이었다면 0번 → 1번 칸이 비어 "안 보임"으로 잘못 셈',
                (dt1, 1.5), xytext=(0.32, 2.05), fontsize=9.5, color='#d62629',
                arrowprops=dict(arrowstyle='->', color='#d62629'))
    pair = [(dt, rb) for dt, rb in sg if 1.55 < dt < 1.65]
    if len(pair) >= 2:
        ax.annotate('예 ②: 두 로봇이 3 ms 차이로 봄 → 둘 다 8번 → 한 칸으로 셈', (pair[0][0], 0.6), xytext=(1.0, 0.1), fontsize=9.5,
                    color='#1f78b5', arrowprops=dict(arrowstyle='->', color='#1f78b5'))
    ax.set_xlim(-0.45, 2.12)
    ax.set_ylim(-0.05, 2.75)
    ax.set_yticks([])
    ax.set_xlabel('처음 본 뒤 지난 시간 (초)  — 처음 본 순간 = 7-6 base s2 ours, 5행6열, robot_5의 2.197초 스캔')
    ax.set_title('그림 34-37. 시간 칸 번호 = 반올림((스캔 시각 - 처음 본 시각) ÷ 0.2) — 칸 k는 "k×0.2초 앞뒤 0.1초" 구간 (7-6 실제 스캔)',
                 fontsize=12, loc='left')
    fig.tight_layout()
    save(fig, 'fig37_bin_number')


def fig_scan_drop():
    """질문 정리 34.6.7-1: 스캔이 빠지는 원인 — Gazebo가 LiDAR 6개를 한 줄로 차례차례 갱신"""
    gaps = json.loads((HERE / 'scan_drop_stats.json').read_text())
    fig = plt.figure(figsize=(15, 9.5))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.25, 1], width_ratios=[1.5, 1])
    ax = fig.add_subplot(gs[0, :])
    step = 0.83
    for k in range(6):
        y = 5 - k
        ax.text(-0.7, y, f'센서 순서 {k + 1}', ha='right', va='center', fontsize=10)
        # 지난 번 갱신 시각
        ax.scatter([k * step], [y], s=70, c='#2ca02c', zorder=5)
        # 이번 검사 시각: 앞 센서들이 계산하는 동안 시간이 흐름(흔들림)
        jitter = [0, 0.1, -0.15, -0.35, 0.2, -0.1][k]
        tc = 200 + k * step + jitter
        need = 200 + k * step
        ok = tc >= need
        ax.plot([k * step, k * step], [y, y], color='#2ca02c')
        ax.scatter([tc - 200 + 6.5], [y], s=90, c='#2ca02c' if ok else '#d62629', marker='o' if ok else 'X', zorder=5)
        ax.plot([need - 200 + 6.5, need - 200 + 6.5], [y - 0.3, y + 0.3], color='#555555', lw=1.5)
        ax.text(13.6, y, (f'지난 갱신 뒤 {tc - k * step:.2f} ms ≥ 200 → 갱신' if ok else
                          f'지난 갱신 뒤 {tc - k * step:.2f} ms < 200 → 이번 차례 건너뜀 → 0.4초 뒤에야 다음 스캔'),
                va='center', fontsize=9.5, color='#2ca02c' if ok else '#d62629')
    ax.axvline(5.9, color='#cccccc', lw=8)
    ax.text(5.9, 5.75, '… 약 200 ms 쉼 …', ha='center', fontsize=9, color='#777777')
    ax.set_xticks([0, step * 2, step * 5, 6.5, 6.5 + step * 2, 6.5 + step * 5])
    ax.set_xticklabels(['0', f'{step * 2:.1f}', f'{step * 5:.1f}', '200', f'{200 + step * 2:.1f}', f'{200 + step * 5:.1f}'])
    ax.set_xlim(-4.2, 24)
    ax.set_ylim(-0.6, 6.1)
    ax.set_yticks([])
    ax.set_xlabel('시뮬레이션 시간 (ms) — 왼쪽: 지난 번 차례, 오른쪽: 다음 차례 (세로 막대 = 정확히 200 ms 지난 시각)')
    ax.set_title('(가) Gazebo의 LiDAR 스레드 하나가 6개를 차례로 갱신한다. 그동안에도 물리 시간이 흘러 센서마다 약 0.8 ms씩 늦게 찍힌다.\n'
                 '    다음 차례에 "200 ms 지났나?"를 볼 때 뒤 순서 센서는 흔들림 때문에 1 ms도 안 되게 모자랄 수 있다 → 한 주기 통째로 건너뜀',
                 fontsize=10.5, loc='left')
    b = fig.add_subplot(gs[1, 0])
    ranks = gaps['rank_miss_pct']
    b.bar(range(1, 7), ranks, color=['#2ca02c'] + ['#d62629'] * 5)
    for k, v in enumerate(ranks):
        b.text(k + 1, v + 0.1, f'{v:.2f}%', ha='center', fontsize=9)
    b.set_xticks(range(1, 7))
    b.set_xlabel('센서 순서 (스캔 시각이 이른 순, 실행마다)')
    b.set_ylabel('빠진 스캔 비율')
    b.set_title(f'(나) 7-6 {gaps["runs"]}개 실행: 순서 1번은 {gaps["runs"]}개 모두 0번 빠짐', fontsize=10.5, loc='left')
    c = fig.add_subplot(gs[1, 1])
    c.bar([0, 1], [gaps['rtf_nomiss'], gaps['rtf_miss']], color=['#2ca02c', '#d62629'], width=0.5)
    for x, v, n in [(0, gaps['rtf_nomiss'], gaps['n_nomiss']), (1, gaps['rtf_miss'], gaps['n_miss'])]:
        c.text(x, v + 0.01, f'{v:.3f}\n({n}개 실행)', ha='center', fontsize=9)
    c.set_xticks([0, 1])
    c.set_xticklabels(['빠짐 없는 실행', '빠짐 있는 실행'])
    c.set_ylim(0, 1.15)
    c.set_ylabel('실시간 비율 (RTF)')
    c.set_title('(다) 컴퓨터가 바빠서가 아니다: RTF가 같다', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-38. 7-6에서 스캔이 빠진 원인 — 컴퓨터 과부하도 통신 손실도 아니고, Gazebo가 센서 6개를 한 줄로 차례차례 갱신하는 방식', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig38_scan_drop')


def fig_lockstep():
    """질문 정리 34.6.7-4: lockstep이 우리 LiDAR에 하는 일 (Gazebo 11.10.2 소스 Sensor.cc)"""
    fig = plt.figure(figsize=(15, 10.5))
    gs = fig.add_gridspec(3, 2, height_ratios=[1, 1, 1.35])
    G, R, GR = '#2ca02c', '#d62629', '#777777'

    def lane(ax, wakes, scans, notes, title):
        for w, extra in wakes:
            ax.annotate('', xy=(w, 0.55), xytext=(w, 1.25),
                        arrowprops=dict(arrowstyle='->', color=R if extra else GR, lw=1.8))
            if extra:
                ax.text(w + 8, 1.32, '새 로봇이 떠서 여분으로 깨움\n(실제로는 몇 ms 뒤, 그림은 넓힘)', ha='left', va='bottom', fontsize=8.5, color=R)
            else:
                ax.text(w, 1.32, '0.2초마다 깨움', ha='center' if w != 200 or len(wakes) == 3 else 'right', va='bottom', fontsize=8.5, color=GR)
        for t, ok in scans:
            ax.scatter([t], [0.3], s=130, c=G if ok else R, marker='o' if ok else 'X', zorder=5)
        for t, txt, col in notes:
            ax.text(t, -0.15, txt, ha='center', va='top', fontsize=8.8, color=col)
        ax.axhline(0.3, color='#dddddd', lw=1, zorder=1)
        ax.set_xlim(-30, 470)
        ax.set_ylim(-0.75, 2.0)
        ax.set_yticks([])
        ax.set_xticks([0, 200, 400])
        ax.set_xticklabels(['0', '200', '400 ms'])
        ax.set_title(title, fontsize=10.5, loc='left')

    a = fig.add_subplot(gs[0, 0])
    lane(a, [(0, False), (200, False), (400, False)], [(0, True), (200, False), (400, True)],
         [(0, '스캔', G), (200, '"지난 갱신 뒤 199.9 ms < 200"\n→ 건너뜀(빠짐)', R), (400, '스캔\n(0.4초 만에)', G)],
         '(가) lockstep 끔 — 평소: 뒤 순서 센서가 1 ms도 안 되게 모자라 한 번 빠짐')
    b = fig.add_subplot(gs[0, 1])
    lane(b, [(0, False), (200, False), (400, False)], [(0, True), (200, True), (400, True)],
         [(0, '스캔', G), (200, '검사 없이 스캔', G), (400, '스캔', G)],
         '(나) lockstep 켬 — 평소: 깰 때마다 검사 없이 모두 스캔 → 빠짐 0')
    c = fig.add_subplot(gs[1, 0])
    lane(c, [(0, False), (200, False), (230, True), (400, False)], [(0, True), (200, True), (230, False), (400, True)],
         [(0, '스캔', G), (170, '스캔', G), (280, '"5 ms < 200"\n→ 건너뜀(걸러짐)', R), (400, '스캔', G)],
         '(다) lockstep 끔 — 새 로봇이 뜸: 여분으로 깨도 검사가 걸러 낸다')
    d = fig.add_subplot(gs[1, 1])
    lane(d, [(0, False), (200, False), (230, True), (400, False)], [(0, True), (200, True), (230, True), (400, True)],
         [(0, '스캔', G), (170, '스캔', G), (280, '검사 없이\n한 번 더 스캔', R), (400, '스캔', G)],
         '(라) lockstep 켬 — 새 로봇이 뜸: 걸러 내지 않아 5 ms 사이 두 번 스캔(34.6.7-3)')
    t = fig.add_subplot(gs[2, :])
    t.axis('off')
    rows = [
        ['LiDAR 스레드가 깨는 때', '0.2초(시뮬)마다 + 새 센서가 생길 때 한 번', '같음'],
        ['깨어나서 LiDAR마다 하는 일', '"지난 갱신 뒤 0.2초 지났나?" 검사 → 모자라면 이번 차례 건너뜀', '검사 없이 모두 갱신(스캔)'],
        ['스캔 빠짐', '가끔 — 뒤 순서 센서(7-6: 60개 실행에서 5,187번)', '0 (70개 실행)'],
        ['여분으로 깼을 때', '검사가 걸러 냄 → 스캔 없음', '한 번 더 스캔(두 번 스캔) — 확정기는 한 번만 셈'],
        ['물리가 센서를 기다리나', '아니오', '카메라 종류(IMAGE)만 기다림. 우리 LiDAR(RAY)는 아니오 → RTF 그대로'],
    ]
    tb = t.table(cellText=rows, colLabels=['', 'lockstep 끔 (7-6)', 'lockstep 켬 (우리 Gazebo 11.10.2)'],
                 cellLoc='left', colWidths=[0.2, 0.4, 0.4], loc='center')
    tb.auto_set_font_size(False)
    tb.set_fontsize(10)
    tb.scale(1, 2.0)
    for (r, cidx), cell in tb.get_celld().items():
        if r == 0 or cidx == 0:
            cell.set_facecolor('#eeeeee')
    t.set_title('(마) 정리 — 차이는 "깨어났을 때 0.2초 검사를 하느냐" 하나다', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-40. lockstep이 우리 LiDAR에 하는 일 — 점 = 한 LiDAR의 스캔(초록 = 나옴, 빨강 X = 안 나옴)', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    save(fig, 'fig40_lockstep')


def fig_lockstep_easy():
    """질문 정리 34.6.7-4 3-2: 사진사 비유 — 센서 6개를 한 줄로 찍는 스레드, 6번 센서의 숫자"""
    fig, axes = plt.subplots(2, 1, figsize=(15, 8.6))
    G, R, GR = '#2ca02c', '#d62629', '#777777'
    # 순서대로 찍는 시각(ms, 종이 울린 뒤): 1회차는 앞 손님이 느림, 2회차는 빠름, 3회차 보통
    offs = [[0, 0.8, 1.7, 2.5, 3.4, 4.2], [0, 0.7, 1.5, 2.3, 3.2, 4.1], [0, 0.8, 1.7, 2.5, 3.4, 4.2]]
    for ax, on in zip(axes, [False, True]):
        last6 = None
        for rnd, bell in enumerate([0, 200, 400]):
            ax.axvline(bell, color='#bbbbbb', lw=1, ls='--')
            ax.text(bell, 6.75, f'종 {bell} ms\n(스레드가 깸)', ha='center', fontsize=9, color=GR)
            for k in range(6):
                t = bell + offs[rnd][k]
                x = bell + k * 12  # 보기 좋게 옆으로 벌림(실제 간격은 약 0.8 ms)
                y = 5 - k
                if k < 5:
                    ax.add_patch(plt.Rectangle((x - 5, y - 0.3), 10, 0.6, color='#cfe8cf'))
                    continue
                if last6 is None:
                    take = True
                    txt = f'{t:.1f} ms에 찍음\n(기록: {t:.1f})'
                else:
                    gap = t - last6
                    take = on or gap >= 200 - 1e-9
                    if on:
                        txt = f'{t:.1f} ms — 묻지 않고 찍음'
                    else:
                        txt = (f'{t:.1f} - {last6:.1f} = {gap:.1f} ms\n' + ('≥ 200 → 찍음' if take else '< 200 → "아직" → 안 찍음'))
                ax.add_patch(plt.Rectangle((x - 5, y - 0.3), 10, 0.6, color=G if take else '#ffffff', ec=G if take else R,
                                           lw=2, ls='-' if take else '--'))
                if not take:
                    ax.text(x, y, '없음', ha='center', va='center', fontsize=8, color=R)
                ax.text(x + 8, y, txt, va='center', fontsize=9.5, color=G if take else R)
                if take:
                    last6 = t
        for k in range(6):
            ax.text(-12, 5 - k, f'로봇 {k + 1} LiDAR' + (' (맨 뒤)' if k == 5 else ''), ha='right', va='center', fontsize=9.5,
                    color='#000000' if k == 5 else GR)
        ax.set_xlim(-60, 560)
        ax.set_ylim(-0.7, 7.4)
        ax.set_yticks([])
        ax.set_xticks([0, 200, 400])
        ax.set_xticklabels(['0', '200', '400 ms'])
        ax.set_title(('(나) lockstep 켬: 규칙 = "종이 울리면 묻지 말고 모두 찍는다" → 맨 뒤 LiDAR도 매번 찍힘(간격은 종이 정하므로 여전히 약 0.2초)'
                      if on else
                      '(가) lockstep 끔: 규칙 = "이 LiDAR를 마지막으로 찍은 지 200 ms가 안 됐으면 이번엔 건너뛴다"\n'
                      '     2회차는 앞 LiDAR들이 0.1 ms 빨리 끝나서 맨 뒤 차례가 0.1 ms 일찍 옴 → 199.9 ms → 안 찍음 → 다음 사진은 3회차(0.4초 공백)'),
                     fontsize=10.5, loc='left')
    fig.suptitle('그림 34-41. 사진사 비유 — Gazebo의 LiDAR 스레드 = 종이 울릴 때마다 줄 선 6명을 차례로 찍는 사진사 한 명\n'
                 '(칸 사이를 보기 좋게 벌렸다. 실제로 6개를 다 찍는 데는 약 4 ms. 초록 칸 = 사진(스캔)이 만들어짐, 빨간 점선 칸 = 안 만들어짐)', fontsize=11.5)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    save(fig, 'fig41_lockstep_easy')


def fig_rtf():
    """질문 정리 34.6.7-2: RTF = 시뮬레이터 시계가 컴퓨터 시계를 얼마나 따라가나"""
    fig = plt.figure(figsize=(15, 9.8))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.1, 1])
    ax = fig.add_subplot(gs[0, :])
    cases = [(3.2, 1.00, '목표(RTF 1.0)', '#2ca02c'), (2.2, 0.97, '7-6 실제(RTF 약 0.97)', '#1f78b5'),
             (1.2, 0.50, '아주 느린 컴퓨터라면(RTF 0.5)', '#d62629')]
    ax.add_patch(Rectangle((0, 4.0), 10, 0.45, fc='#dddddd', ec='#555555'))
    for k in range(11):
        ax.plot([k, k], [4.0, 4.45], color='#555555', lw=1)
        ax.text(k, 4.55, f'{k}초', ha='center', fontsize=9)
    ax.text(-0.15, 4.22, '컴퓨터 시계\n(벽시계)', ha='right', va='center', fontsize=10)
    for y, rtf, lab, col in cases:
        ax.add_patch(Rectangle((0, y), 10 * rtf, 0.45, fc=col, alpha=0.75, ec=col))
        ax.text(-0.15, y + 0.22, '시뮬레이터 시계\n(/clock)', ha='right', va='center', fontsize=9)
        ax.text(10 * rtf + 0.1, y + 0.22, f'{lab}: 컴퓨터 10초 동안 시뮬레이터 {10 * rtf:.1f}초\n'
                f'= 물리 걸음(1 ms) {int(10000 * rtf):,}개 계산', va='center', fontsize=9.5, color=col)
    ax.set_xlim(-2.2, 16)
    ax.set_ylim(0.9, 4.9)
    ax.axis('off')
    ax.set_title('(가) RTF = 시뮬레이터 시간 ÷ 컴퓨터 시간. Gazebo는 1 ms 물리 걸음을 계산할 때마다 시뮬레이터 시계를 1 ms 넘긴다.\n'
                 '    컴퓨터 1초에 1000걸음을 다 계산하면 RTF 1.0, 970걸음만 하면 0.97. 목표는 1.0이고 더 빨리 가지는 않는다(실시간 맞춤)',
                 fontsize=10.5, loc='left')
    b = fig.add_subplot(gs[1, 0])
    gaps = json.loads((HERE / 'scan_drop_stats.json').read_text())
    rt = sorted(r['rtf'] for r in gaps['per_run'])
    b.hist(rt, bins=[0.90 + 0.005 * k for k in range(19)], color='#1f78b5', alpha=0.8)
    b.set_xlabel('RTF (실행 하나 전체: 첫 스캔 ~ 마지막 스캔)')
    b.set_ylabel('실행 수')
    b.set_title(f'(나) 7-6 {len(rt)}개 실행의 RTF: {rt[0]:.2f} ~ {rt[-1]:.2f}', fontsize=10.5, loc='left')
    c = fig.add_subplot(gs[1, 1])
    rows = [('로봇 속도 0.15 m/s', '시뮬레이터 1초에 0.15 m', '컴퓨터로는 1.03초에 0.15 m'),
            ('작업 3.5초', '시뮬레이터 3.5초', '컴퓨터로는 약 3.6초'),
            ('LiDAR 5 Hz', '시뮬레이터 0.2초마다', '컴퓨터로는 약 0.206초마다'),
            ('재계획 계산 시간(ms)', '(재지 않음)', '컴퓨터 시계로 잼 — 실제 계산 속도')]
    c.axis('off')
    tb = c.table(cellText=[r[1:] for r in rows], rowLabels=[r[0] for r in rows], colLabels=['시뮬레이터 시계로', 'RTF 0.97이면 컴퓨터 시계로'],
                 loc='center', cellLoc='center')
    tb.auto_set_font_size(False)
    tb.set_fontsize(9.5)
    tb.scale(1, 2.0)
    for cell in tb.get_celld().values():
        cell.get_text().set_fontfamily(FONT)
    c.set_title('(다) 로봇은 시뮬레이터 시계를 따른다 → RTF가 1보다 작아도 결과(초)는 같다', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-39. RTF(real time factor, 실시간 비율) — 시뮬레이터 시계가 컴퓨터 시계를 얼마나 따라가나', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save(fig, 'fig39_rtf')


def fig_lidar_confirm():
    data = lidar_samples()
    fig, axes = plt.subplots(2, 1, figsize=(14, 6.4))
    for ax, key, title in [(axes[0], 's2', '(가) 보통: 7-6 base s2 ours — 스캔이 빠짐없이 옴 → 처음 본 뒤 3.0초에 확정(16/16)'),
                           (axes[1], 's3', '(나) 늦음: 7-6 base s3 ours — 스캔이 가끔 통째로 빠짐(0.4초 간격) → 8.2초에 확정(15/16)')]:
        d = data[key]
        tc, first, bins, win, hits, n = lid_confirm(d['sightings'])
        last = win[1] + 1
        cell = tuple(int(v) for v in d['cell'].split(','))
        for b in range(0, last):
            ok = b in bins
            ax.add_patch(Rectangle((b - 0.45, 0), 0.9, 1, fc='#2ca02c' if ok else '#ffffff', ec='#2ca02c' if ok else '#d62629',
                                   lw=1.2, alpha=0.85 if ok else 1))
            if not ok and b <= win[1]:
                ax.text(b, 0.5, '×', ha='center', va='center', color='#d62629', fontsize=12)
        lo, idx = win
        ax.add_patch(Rectangle((lo - 0.5, -0.15), idx - lo + 1, 1.3, fc='none', ec='#1f78b5', lw=2.2))
        ax.text(idx + 0.7, 0.5, f'← 확정 순간의 창: 최근 {n}칸 중 {hits}칸 보임 ≥ 90%({math.ceil(0.9 * n)}칸)\n   = 처음 본 뒤 {tc - first:.1f}초', va='center',
                fontsize=9, color='#1f78b5')
        ax.set_xlim(-1, max(last, idx + 1) + 11)
        ax.set_ylim(-0.4, 1.5)
        ax.set_yticks([])
        ax.set_xticks(range(0, last + 1, 5))
        ax.set_xticklabels([f'{b}\n({b * 0.2:.1f}초)' for b in range(0, last + 1, 5)], fontsize=8)
        ax.set_title(title + f'   [{cell[1]}행{cell[0]}열]', fontsize=10, loc='left')
    axes[1].set_xlabel('0.2초 칸 번호 (처음 본 순간 = 0)   초록 = 그 칸 시간에 보임, × = 안 보임(스캔이 없었음)')
    fig.suptitle('그림 34-31. 확정기의 미끄러지는 창 — 최근 3초(16칸) 중 15칸 이상 보이면 확정 (녹화를 다시 계산, 기록과 같음)', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    save(fig, 'fig31_lidar_confirm')


# 7-6 base s2 ours 녹화에서 꺼낸 실제 값(recv = 녹화가 받은 컴퓨터 시각, 첫 메시지 기준 ms). ROS 없이도 다시 그릴 수 있게 적어 둠.
WAIT_EVENTS = [(0.0, 6, 'odom', 32.505), (4.0, 5, 'odom', 32.509), (7.0, 4, 'odom', 32.512), (11.0, 3, 'odom', 32.516),
               (15.3, 2, 'odom', 32.520), (19.0, 1, 'odom', 32.524), (20.0, 1, 'scan', 32.524), (21.0, 2, 'scan', 32.525),
               (22.0, 3, 'scan', 32.526), (22.8, 4, 'scan', 32.527), (23.5, 5, 'scan', 32.528), (24.4, 6, 'scan', 32.529),
               (34.2, 6, 'odom', 32.539), (38.2, 5, 'odom', 32.543), (41.1, 4, 'odom', 32.546), (45.6, 3, 'odom', 32.550),
               (49.4, 2, 'odom', 32.554), (53.4, 1, 'odom', 32.558)]
ROBOT4_YAW = [(32.512, -30.838), (32.546, -33.741)]  # robot_4 odom(1행9열에서 제자리 회전 중), 도(°)


def fig_scan_wait_example():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 5.4), gridspec_kw=dict(width_ratios=[1.45, 1]))
    ts = 32.527
    for t, rb, kind, st in WAIT_EVENTS:
        y = 7 - rb
        if kind == 'odom':
            passed = st >= ts
            ax1.plot([t, t], [y - 0.3, y + 0.3], color='#2ca02c' if passed else CA, lw=3)
            ax1.text(t, y + 0.36, f'{st:.3f}', ha='center', fontsize=7.5, color='#2ca02c' if passed else CA)
        else:
            hl = rb == 4
            ax1.plot(t, y, marker='D', color=CB, ms=9 if hl else 6, mec='black' if hl else CB)
            if hl:
                ax1.annotate(f'robot_4 스캔(stamp {st:.3f}) 도착\n→ 이 시각의 자세를 아직 모름 → 보관', xy=(t, y - 0.12),
                             xytext=(23.5, -0.55), fontsize=8.5, color=CB, arrowprops=dict(arrowstyle='->', color=CB))
    ax1.axvspan(22.8, 53.4, color='#ff7f0e', alpha=0.08)
    ax1.text(38.1, 6.55, '보관(기다림) 30.6 ms', ha='center', fontsize=9, color='#c25a00')
    ax1.axvline(53.4, color='#2ca02c', ls='--', lw=1.2)
    ax1.text(53.9, -0.55, '기다림이 끝나는 때: robot_4 스캔(32.527)은\n6대 모두 32.527 뒤의 odom이 와야 처리\n→ 마지막 robot_1(.558)이 옴 → 다음 tick에 처리\n(다른 스캔은 자기 찍힌 시각이 기준)', fontsize=8.5, color='#2ca02c', va='bottom')
    ax1.set_yticks([7 - r for r in range(1, 7)])
    ax1.set_yticklabels([f'robot_{r}' for r in range(1, 7)])
    ax1.set_ylim(-0.7, 7.9)
    ax1.set_xlim(-2, 84)
    ax1.set_xlabel('가로축 = 받은 때(실행기·녹화가 받은 컴퓨터 시각, ms)   /   막대 위 숫자 = 찍힌 때(메시지 안의 stamp, 시뮬레이터 초)')
    ax1.plot([], [], color=CA, lw=3, label='odom (stamp < 32.527)')
    ax1.plot([], [], color='#2ca02c', lw=3, label='odom (stamp ≥ 32.527: 스캔 시각을 넘음)')
    ax1.plot([], [], 'D', color=CB, label='스캔')
    ax1.legend(fontsize=8.5, loc='upper center', ncol=3)
    ax1.set_title('(가) 실제 도착 순서(7-6 base s2 ours, 시뮬레이터 32.5초 무렵)', fontsize=10.5, loc='left')
    # (나) 보간
    (t0, y0), (t1, y1) = ROBOT4_YAW
    u = (ts - t0) / (t1 - t0)
    yi = y0 + u * (y1 - y0)
    ax2.plot([t0, t1], [y0, y1], color=CA, lw=1.2, ls=':')
    ax2.plot([t0, t1], [y0, y1], 'o', color=CA, ms=9)
    ax2.text(t0, y0 + 0.25, f'odom {t0:.3f}\nyaw {y0:.2f}°', ha='center', fontsize=8.5, color=CA)
    ax2.text(t1, y1 - 0.25, f'odom {t1:.3f}\nyaw {y1:.2f}°', ha='center', va='top', fontsize=8.5, color=CA)
    ax2.axvline(ts, color=CB, lw=1.5)
    ax2.text(ts + 0.0005, -34.9, f'스캔 시각 {ts:.3f}', color=CB, fontsize=8.5)
    ax2.plot(ts, yi, 'o', color='#2ca02c', ms=10)
    ax2.text(ts - 0.001, yi - 0.12, f'지금: 보간 {yi:.2f}°\nu = (32.527 - 32.512) ÷ 0.034 = {u:.2f}', fontsize=8.5,
             color='#2ca02c', va='top', ha='right')
    ax2.plot(ts, y0, 's', color='#d62629', ms=8)
    ax2.text(ts + 0.0012, y0, '예전: 받은 순간의 최근 odom\n그대로 ' + f'{y0:.2f}°', fontsize=8.5, color='#d62629',
             va='center')
    d = abs(yi - y0)
    ax2.annotate('', xy=(ts + 0.0003, yi), xytext=(ts + 0.0003, y0), arrowprops=dict(arrowstyle='<->', color='#555555'))
    ax2.text(ts + 0.0012, (y0 + yi) / 2 + 0.05, f'차이 {d:.2f}° = {math.radians(d):.3f} rad\n→ 2 m 앞 점이 {math.radians(d) * 200:.1f} cm 옆에 찍힘',
             fontsize=8.5, color='#555555', va='center')
    ax2.set_xlim(32.508, 32.552)
    ax2.set_ylim(-35.2, -29.8)
    ax2.set_xlabel('stamp(시뮬레이터 초)')
    ax2.set_ylabel('robot_4 방향 yaw(°)')
    ax2.grid(alpha=0.3)
    ax2.set_title('(나) 스캔 시각의 자세 = 앞뒤 odom 사이를 잇기(보간)', fontsize=10.5, loc='left')
    fig.suptitle('그림 34-23. 스캔을 바로 쓰지 않고 기다리는 이유 — 실제 녹화의 한 장면(robot_4가 1행9열에서 제자리 회전 중)',
                 fontsize=12)
    fig.tight_layout()
    save(fig, 'fig23_scan_wait_example')


# ── 34.7 retime ──
S2 = ROOT / 'ros2/results/7_6_lockstep/base/corridor10_r6_s2_ob1_ours'
RC = ['#1f78b5', '#7a4fa3', '#e07b1a', '#4c9a4c', '#c23b4e', '#6b6b6b']


def rc(c):
    return f'{c[1]}행{c[0]}열'


def s2_retime():
    """7-6 lockstep s2 우리 방법: 옛 계획, 재계획 순간의 옛 번호, retime 결과, 약속 없이 그냥 붙인 것(로봇 번호 0~5)."""
    r = json.loads((S2 / 'replan_0.json').read_text())
    e = json.loads((S2 / 'executive.json').read_text())
    sc = json.loads((ROOT / 'ros2/mapf_gazebo/scenarios/corridor10_r6_s2_ob1.json').read_text())
    new = {int(k): [tuple(c[:2]) for c in p] for k, p in r['previous_paths'].items()}
    old = {int(k): [tuple(c[:2]) for c in p] for k, p in sc['initial_plan'].items()}
    at_old = {}
    for a in e['action_log']:
        if a['plan_epoch'] == 0:
            i = int(a['robot'][-1]) - 1
            at_old[i] = max(at_old.get(i, 0), a['plan_t'] + 1)
    naive = {}
    for i, p in new.items():
        q = [p[0]]
        for c in p[1:]:
            if c != q[-1]:
                q.append(c)
        naive[i] = q
    return dict(map=r['map'], obs=tuple(r['new_obstacles'][0]), old=old, at_old=at_old, new=new, naive=naive)


def fig_retime_moment():
    d = s2_retime()
    fig, ax = plt.subplots(figsize=(7.6, 7.2))
    for y, row in enumerate(d['map']):
        for x, ch in enumerate(row):
            ax.add_patch(Rectangle((x - .5, y - .5), 1, 1, fc='white' if ch == '.' else '#8c8c8c', ec='#dddddd', lw=.8))
    ox, oy = d['obs']
    ax.add_patch(Rectangle((ox - .4, oy - .4), .8, .8, fc='#c0392b', ec='black'))
    ax.text(ox, oy, '장애물', color='white', ha='center', va='center', fontsize=9, weight='bold')
    for i, p in d['new'].items():
        x, y = p[0]
        k = d['at_old'][i]
        assert d['old'][i][k] == (x, y)  # 옛 계획의 k번 칸 = 지금 칸
        ax.add_patch(Circle((x, y), .36, fc=RC[i], ec='black', zorder=3))
        ax.text(x, y, f'R{i + 1}', color='white', ha='center', va='center', fontsize=11, weight='bold', zorder=4)
        ax.text(x, y + .62, f'옛 {k}번', ha='center', va='center', fontsize=10, zorder=5,
                color='#c23b4e' if k != 2 else 'black', weight='bold',
                bbox=dict(fc='white', ec='#c23b4e' if k != 2 else '#999999', pad=1.5))
    ax.set_xlim(-.5, 9.5)
    ax.set_ylim(9.5, -.5)
    ax.set_xticks(range(10))
    ax.set_yticks(range(10))
    ax.set_xlabel('열')
    ax.set_ylabel('행')
    ax.set_aspect('equal')
    ax.set_title('재계획 순간(11.95초): 로봇마다 옛 계획의 몇 번째에 있나', fontsize=13)
    save(fig, 'fig42_retime_moment')


def fig_retime_table():
    d = s2_retime()
    order, hot, n = [0, 2, 4, 1], (5, 5), 14
    fig, axes = plt.subplots(2, 1, figsize=(14, 6.6))
    for ax, key, title in ((axes[0], 'naive', '(가) 순서를 무시하고 한 칸씩 붙이면 — 새 4번에 R1·R3·R5, 새 7번에 R5·R2가 같은 칸 = 충돌'),
                           (axes[1], 'new', '(나) retime — 앞 로봇이 떠난 다음 스텝에 들어감: 5행5열을 R1 → R3 → R5 → R2 → R5 순서로 씀')):
        at = {i: [d[key][i][min(t, len(d[key][i]) - 1)] for t in range(n)] for i in order}
        for row, i in enumerate(order):
            for t in range(n):
                c = at[i][t]
                wait = t > 0 and at[i][t - 1] == c
                clash = any(j != i and at[j][t] == c for j in order)
                fc = '#c0392b' if clash else '#ffe08a' if c == hot else '#eeeeee' if wait else 'white'
                ax.add_patch(Rectangle((t, 3 - row), 1, 1, fc=fc, ec='#888888', lw=.8))
                ax.text(t + .5, 3 - row + .5, ('충돌\n' if clash else '') + rc(c), ha='center', va='center', fontsize=8.5,
                        color='white' if clash else '#999999' if wait and c != hot else 'black', weight='bold' if clash or c == hot else 'normal')
            ax.text(-.15, 3 - row + .5, f'R{i + 1}', ha='right', va='center', fontsize=12, weight='bold', color=RC[i])
        for t in range(n):
            ax.text(t + .5, 4.18, str(t), ha='center', va='bottom', fontsize=10)
        ax.text(-.15, 4.18, '새 번호', ha='right', va='bottom', fontsize=10)
        ax.set_xlim(-1.1, n)
        ax.set_ylim(-.05, 4.6)
        ax.axis('off')
        ax.set_title(title, fontsize=12.5, loc='left')
    fig.text(.5, .02, '노랑 = 5행5열에 있음, 회색 = 제자리(기다림 또는 도착), 빨강 = 충돌. R4·R6은 5행5열을 안 지나가서 뺐다.', ha='center', fontsize=10.5)
    save(fig, 'fig43_retime_table')


# ── 34.8 안전 세 겹과 비상 정지 ──
EST_MAX, EST_FRONT, EST_MARGIN, LIDAR_BACK = .25, .089, .10, .032  # cell_follower 파라미터, LiDAR는 회전 중심 뒤 0.032 m


def estop_limit(rem, v2=True):
    return min(EST_MAX, max(0., rem) + EST_FRONT + EST_MARGIN) if v2 else EST_MAX


def fig_safety_layers():
    body = [
        node('a', '(가) 계획 안전\n같은 칸·같은 번호 없음, 맞바꾸기 없음,\n선반·장애물 칸 안 밟음', C_DATA),
        node('b', '(나) 순서 안전 — ADG\n한 칸은 한 번에 한 로봇만 가짐', C_EXEC),
        node('c', '(다) 몸 안전 — 돌고-가기\n몸이 가진 칸 밖으로 안 나감', C_ROS),
        node('ok', '몸끼리 닿을 수 없음', C_OK),
        node('d', '마지막 방어선: 비상 정지\n정면 LiDAR에 무언가 있으면 섬\n(발동 = 앞의 무언가가 뚫림 → 실패로 셈)', C_BAD),
        node('ca', '확인: check_plan()\n재계획마다, 어기면 실행 안 함', 'white', style='dashed'),
        node('cb', '확인: 칸 사용 순서 = 계획\n(order_mismatches)', 'white', style='dashed'),
        node('cc', '확인: 칸 이탈 0, 몸 겹침 0, 접촉 0\n(analyze_run, Gazebo 센서)', 'white', style='dashed'),
        node('cd', '확인: 비상 정지 0', 'white', style='dashed'),
        edge('a', 'b'), edge('b', 'c'), edge('c', 'ok', '셋 다 맞으면'), edge('c', 'd', '하나라도 틀리면', color='#c0392b'),
        edge('a', 'ca', style='dashed', arrowhead='none'), edge('b', 'cb', style='dashed', arrowhead='none'),
        edge('c', 'cc', style='dashed', arrowhead='none'), edge('d', 'cd', style='dashed', arrowhead='none'),
        '{rank=same; a; ca} {rank=same; b; cb} {rank=same; c; cc} {rank=same; d; cd}',
    ]
    dot('fig44_safety_layers', '\n'.join(body))


def _estop_scene(ax, rem, title, wall):
    """로봇이 동쪽(오른쪽)을 보고 감. 목표 칸 중심 = x 0. wall: 벽 앞면 x(없으면 None)."""
    from matplotlib.patches import Wedge
    x = -rem
    lx = x - LIDAR_BACK
    for cx in (-.5, 0):
        ax.add_patch(Rectangle((cx - .25, -.25), .5, .5, fc='white', ec='#bbbbbb', lw=1))
    if wall is not None:
        ax.add_patch(Rectangle((wall, -.25), .1, .5, fc='#8c8c8c', ec='black'))
        ax.text(wall + .05, 0, '벽', ha='center', va='center', color='white', fontsize=11, weight='bold')
    ax.add_patch(Wedge((lx, 0), EST_MAX, -30, 30, fc='#f8c9c9', ec='#c0392b', lw=1.5, ls='--', alpha=.6, zorder=2))
    ax.add_patch(Wedge((lx, 0), estop_limit(rem), -30, 30, fc='#8fd19e', ec='#2e7d32', lw=1.8, alpha=.75, zorder=3))
    ax.add_patch(Rectangle((lx - .089, -.069), .178, .138, fc='#cfe3fb', ec='#1f78b5', lw=1.5, zorder=4))
    ax.plot([lx], [0], 'o', color='black', ms=6, zorder=6)
    ax.plot([0], [0], '+', color='#ff800d', ms=16, mew=2.5, zorder=6)
    ax.text(0, -.215, '목표 칸 중심(+)', ha='center', fontsize=9.5, color='#c25e00', zorder=7)
    ax.set_xlim(-.78, .4)
    ax.set_ylim(-.3, .3)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title(title, fontsize=11.5)


def fig_estop_limit():
    fig = plt.figure(figsize=(13.5, 8.6))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.25])
    _estop_scene(fig.add_subplot(gs[0, 0]), .30, '(가) 아직 30 cm 남음: 두 규칙이 같음(0.25 m)', .25)
    ax = fig.add_subplot(gs[0, 1])
    _estop_scene(ax, .006, '(나) 0.6 cm 남음: v1은 0.25 m(빨강), v2는 0.195 m(초록)', .25)
    ax.plot([-.006 - LIDAR_BACK + .248], [.012], '*', color='#c0392b', ms=15, zorder=8)
    ax.annotate('잡음으로 짧게 나온 점\n0.248 m', (-.006 - LIDAR_BACK + .248, .02), (.02, .235), fontsize=9.5, color='#c0392b', ha='center', zorder=9,
                arrowprops=dict(arrowstyle='->', color='#c0392b'))
    ax = fig.add_subplot(gs[1, :])
    r = [i / 1000 for i in range(0, 201)]
    ax.plot([v * 100 for v in r], [EST_MAX + LIDAR_BACK + v for v in r], color='#555555', lw=2.5, label='LiDAR에서 앞 벽까지 실제 거리 = 0.282 + 남은 거리')
    ax.plot([v * 100 for v in r], [EST_MAX for _ in r], '--', color='#c0392b', lw=2.2, label='v1 기준: 늘 0.25 m')
    ax.plot([v * 100 for v in r], [estop_limit(v) for v in r], color='#2e7d32', lw=3, label='v2 기준: min(0.25, 남은 거리 + 0.089 + 0.10)')
    ax.plot([.6], [.248], '*', color='#c0392b', ms=17, zorder=5)
    ax.annotate('실제로 겪은 점(0.6 cm 남음, 0.248 m)\nv1: 기준 아래 → 거짓 정지 / v2: 기준 위 → 통과', (.6, .248), (6.6, .195), fontsize=11,
                arrowprops=dict(arrowstyle='->', color='#c0392b'), color='#c0392b')
    ax.annotate('', (.06, .25), (.06, .282), arrowprops=dict(arrowstyle='<->', color='black'))
    ax.text(.25, .268, 'v1 여유 3.2 cm', fontsize=10, va='center')
    ax.annotate('', (6.1, .25), (6.1, .343), arrowprops=dict(arrowstyle='<->', color='black'))
    ax.text(6.3, .295, 'v2 여유 9.3 cm\n(6.1 cm보다 가까우면 늘 9.3 cm)', fontsize=10, va='center')
    ax.set_xlim(0, 20)
    ax.set_ylim(.17, .5)
    ax.set_xlabel('목표 칸 중심까지 남은 거리 (cm)')
    ax.set_ylabel('LiDAR에서 잰 거리 (m)')
    ax.grid(alpha=.3)
    ax.legend(loc='upper left', fontsize=11)
    ax.set_title('(다) 벽 앞 칸으로 들어갈 때: 선 아래에 점이 찍히면 섬', fontsize=12)
    fig.tight_layout()
    save(fig, 'fig45_estop_limit')


def fig_estop_budget():
    v, scan, tick, acc = .22, .2, .05, 1.0
    parts = [('스캔이 묵은 시간\n최대 0.2초', v * scan, '#ffb74d'), ('follower 주기\n최대 0.05초', v * tick, '#fff176'),
             ('바퀴가 줄어드는 거리\n0.22² ÷ (2 × 1.0)', v * v / (2 * acc), '#ff8a65')]
    gap = EST_MAX - EST_FRONT
    left = gap - sum(p[1] for p in parts)
    fig, ax = plt.subplots(figsize=(12, 3.4))
    x = 0
    for k, (name, d, c) in enumerate(parts + [('남는 여유', left, '#a5d6a7')]):
        ax.barh(0, d * 100, left=x * 100, color=c, ec='black', height=.55)
        ax.text((x + d / 2) * 100, 0, f'{d * 100:.1f}', ha='center', va='center', fontsize=12, weight='bold')
        up = k % 2 == 0
        ax.annotate(name, ((x + d / 2) * 100, .28 if up else -.28), ((x + d / 2) * 100, .62 if up else -.62), ha='center',
                    va='bottom' if up else 'top', fontsize=10.5, arrowprops=dict(arrowstyle='-', color='#777777'))
        x += d
    ax.set_xlim(0, gap * 100)
    ax.set_ylim(-1.25, 1.25)
    ax.set_yticks([])
    ax.set_xlabel('기준에 막 걸린 순간의 몸 앞면(0)에서 앞으로 (cm). 오른쪽 끝 16.1 cm = 서 있는 물체')
    for sp in ('top', 'left', 'right'):
        ax.spines[sp].set_visible(False)
    ax.set_title(f'가장 빠른 로봇(0.22 m/s), 최악의 경우: 16.1 cm 중 {(gap - left) * 100:.1f} cm를 더 가고 {left * 100:.1f} cm 남기고 섬', fontsize=12.5)
    save(fig, 'fig46_estop_budget')


if __name__ == '__main__':
    fig_toy_map()
    fig_plan_to_adg()
    fig_rule_cases()
    fig_states()
    fig_clock_vs_adg()
    fig_rotation()
    fig_executive_loop()
    fig_no_cycle()
    fig_diff_drive()
    fig_coords()
    fig_real_turn_go()
    fig_segment_error()
    fig_rules()
    fig_toy_vs_real()
    fig_cross_fix()
    fig_pass_through()
    fig_cancel_flow()
    fig_carry_meaning()
    fig_odom_flow()
    fig_two_clocks()
    fig_odom_drift()
    fig_scan_odom_time()
    fig_scan_wait_example()
    fig_physics_steps()
    fig_who_reads_scan()
    fig_covered()
    fig_quaternion()
    fig_half_angle()
    fig_lidar_flow()
    fig_lidar_scan()
    fig_lidar_confirm()
    fig_lidar_push()
    fig_success_checks()
    fig_push_topdown()
    fig_time_vs_map()
    fig_confirm_slide()
    fig_bin_number()
    fig_scan_drop()
    fig_rtf()
    fig_lockstep()
    fig_lockstep_easy()
    fig_retime_moment()
    fig_retime_table()
    print('그림 저장:', HERE)
    fig_safety_layers()
    fig_estop_limit()
    fig_estop_budget()

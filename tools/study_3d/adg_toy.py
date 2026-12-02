#!/usr/bin/env python3
"""ADG 장난감 (docs/34 34.1) — Gazebo 없이 몇 초 만에 ADG가 하는 일을 눈으로 본다.

ros2/mapf_exec/src/adg.cpp 와 **같은 규칙**을 파이썬으로 옮긴 공부용 장난감이다(실험에는 안 쓴다).
  1단계: 시간표 → 동작 목록 (칸이 바뀌는 순간만 이동 동작, 제자리 기다림은 버림)
  2단계: 약속(화살표) — 같은 로봇은 순서대로 / 로봇 사이는
         "a가 칸 c를 떠나고, b가 c로 들어가고, a.plan_t <= b.plan_t 이면 a → b (b는 a가 끝난 뒤 출발)"
  3단계: 내주기 — 로봇의 다음 동작은 (앞 동작 끝남) 그리고 (들어오는 화살표가 모두 끝남)일 때만 출발

로봇마다 "한 칸 걸리는 시간"을 바꿔서, 두 가지 실행을 비교한다.
  시계 따라 : 계획 번호 t를 그대로 시각(t × 3.5초)으로 보고 그때 출발 (ADG 없이)
  약속 따라 : ADG (우리 3D 실행기가 하는 방식)

칸은 사람이 읽기 쉽게 (행, 열)로 적는다. 행 = 위에서 0부터, 열 = 왼쪽에서 0부터.

예:
  python3 tools/study_3d/adg_toy.py                       # 기본: 교차로, A 느림
  python3 tools/study_3d/adg_toy.py --slow-a 0.5          # A가 빠르면? (B가 계획보다 일찍 출발)
  python3 tools/study_3d/adg_toy.py --example rotation    # 같은 번호 2×2 회전 → 약속 고리(교착)
  python3 tools/study_3d/adg_toy.py --count ros2/mapf_gazebo/scenarios/corridor10_r6_s2_ob1.json
"""
import argparse
import json
import math

DT_NOM = 3.5  # 계획 한 번호 = 3.5초로 볼 때(시계 따라 실행에서만 씀)
CELL = 0.5    # 칸 크기(m)


# ── 1단계: 시간표 → 동작 목록 ─────────────────────────────────────────
def build_actions(paths):
    """paths: {로봇 이름: [(행, 열), ...]} (i번째 = 번호 i의 칸).
    반환: 동작 목록. 동작 = dict(robot, index, frm, to, plan_t)"""
    actions = []
    for robot, path in paths.items():
        k = 0
        for t in range(len(path) - 1):
            if path[t] != path[t + 1]:  # 칸이 바뀌는 번호만 이동 동작. 같으면 기다림 → 버림
                actions.append(dict(robot=robot, index=k, frm=path[t], to=path[t + 1], plan_t=t))
                k += 1
    return actions


# ── 2단계: 약속(화살표) ─────────────────────────────────────────────────
def build_cross_preds(actions):
    """cross_preds[b] = b보다 먼저 끝나야 하는 다른 로봇 동작들 (adg.cpp 생성자의 마지막 이중 for와 같음)"""
    preds = [[] for _ in actions]
    for b, B in enumerate(actions):
        for a, A in enumerate(actions):
            if A['robot'] != B['robot'] and A['frm'] == B['to'] and A['plan_t'] <= B['plan_t']:
                preds[b].append(a)
    return preds


# ── 3단계: 내줄 수 있는 동작 (Adg::releasable와 같음) ─────────────────────
def releasable(actions, preds, state):
    """state[a]: 0 아직, 1 내줌(하는 중), 2 끝남"""
    out = []
    robots = dict.fromkeys(A['robot'] for A in actions)
    for robot in robots:
        for a, A in enumerate(actions):
            if A['robot'] != robot or state[a] == 2:
                continue
            if state[a] == 1:
                break  # 하는 중인 동작이 있으면 다음 것은 아직
            if all(state[p] == 2 for p in preds[a]):
                out.append(a)
            break  # 로봇마다 "다음 동작" 하나만 본다
    return out


# ── 실행 흉내 ───────────────────────────────────────────────────────────
def xy(cell):
    """(행, 열) → 미터. 그림 그리기 편하게 행이 아래로 갈수록 y가 작아지게."""
    r, c = cell
    return c * CELL + CELL / 2, -(r * CELL + CELL / 2)


def simulate(paths, move_s, mode, dt=0.01, t_max=200.0):
    """move_s: {로봇: 한 칸 걸리는 초}. mode: 'clock'(시계 따라) | 'adg'(약속 따라).
    반환: dict(events=[(동작, 시작, 끝, 기다린 대상)], track={로봇: [(t, x, y)]}, deadlock=bool)"""
    actions = build_actions(paths)
    preds = build_cross_preds(actions)
    state = [0] * len(actions)
    start = [None] * len(actions)
    end = [None] * len(actions)
    track = {r: [] for r in paths}
    t = 0.0
    while t <= t_max:
        # 끝난 동작 처리
        for a, A in enumerate(actions):
            if state[a] == 1 and t >= end[a] - 1e-9:
                state[a] = 2
        # 출발
        if mode == 'adg':
            ready = releasable(actions, preds, state)
        else:  # 시계 따라: 같은 로봇 앞 동작이 끝났고, 계획 시각이 되었으면 출발(다른 로봇은 안 봄)
            ready = []
            for robot in paths:
                for a, A in enumerate(actions):
                    if A['robot'] != robot or state[a] == 2:
                        continue
                    if state[a] == 0 and t >= A['plan_t'] * DT_NOM - 1e-9:
                        ready.append(a)
                    break
        for a in ready:
            state[a] = 1
            start[a] = t
            end[a] = t + move_s[actions[a]['robot']]
        # 위치 기록
        for robot, path in paths.items():
            pos = xy(path[0])
            for a, A in enumerate(actions):
                if A['robot'] != robot:
                    continue
                if state[a] == 2:
                    pos = xy(A['to'])
                elif state[a] == 1:
                    s = min(1.0, (t - start[a]) / (end[a] - start[a]))
                    (x0, y0), (x1, y1) = xy(A['frm']), xy(A['to'])
                    pos = (x0 + (x1 - x0) * s, y0 + (y1 - y0) * s)
                    break
                else:
                    break
            track[robot].append((t, *pos))
        if all(s == 2 for s in state):
            break
        if mode == 'adg' and not any(s == 1 for s in state) and not releasable(actions, preds, state):
            return dict(actions=actions, preds=preds, start=start, end=end, track=track, deadlock=True, t_end=t)
        t += dt
    return dict(actions=actions, preds=preds, start=start, end=end, track=track, deadlock=False, t_end=t)


def min_distance(track):
    robots = list(track)
    best = (math.inf, None)
    for i in range(len(robots)):
        for j in range(i + 1, len(robots)):
            for (t, x1, y1), (_, x2, y2) in zip(track[robots[i]], track[robots[j]]):
                d = math.hypot(x1 - x2, y1 - y2)
                if d < best[0]:
                    best = (d, (robots[i], robots[j], t))
    return best


# ── 예제 ───────────────────────────────────────────────────────────────
def example_cross():
    """교차로: A는 1행을 왼쪽→오른쪽, B는 2열을 위→아래. 계획은 A가 1행2열을 먼저 지나가고 B는 0행2열에서 3번 기다림."""
    return {
        'A': [(1, 0), (1, 1), (1, 2), (1, 3)],
        'B': [(0, 2), (0, 2), (0, 2), (0, 2), (1, 2), (2, 2)],
    }


def example_rotation():
    """2×2 칸에서 네 로봇이 같은 번호(0→1)에 한 칸씩 시계 방향으로 돈다 — 코어(꼭짓점·맞바꿈만 막음)는 허락한다."""
    return {
        'A': [(0, 0), (0, 1)],
        'B': [(0, 1), (1, 1)],
        'C': [(1, 1), (1, 0)],
        'D': [(1, 0), (0, 0)],
    }


def name_of(A):
    return f"{A['robot']}{A['index'] + 1}: {A['frm'][0]}행{A['frm'][1]}열→{A['to'][0]}행{A['to'][1]}열 (계획 번호 {A['plan_t']})"


def print_graph(paths):
    actions = build_actions(paths)
    preds = build_cross_preds(actions)
    print('── 1단계: 동작 목록 (기다림은 버림) ──')
    for robot, path in paths.items():
        waits = sum(1 for t in range(len(path) - 1) if path[t] == path[t + 1])
        print(f'  로봇 {robot}: 시간표 {len(path)}칸, 기다림 {waits}번 버림')
    for A in actions:
        print('   ', name_of(A))
    print('── 2단계: 로봇 사이 약속 ──')
    n = 0
    for b, ps in enumerate(preds):
        for a in ps:
            n += 1
            print(f'   {name_of(actions[a])}\n      → 끝나야 {name_of(actions[b])} 출발')
    print(f'   (약속 {n}개)')
    return actions, preds


def report(paths, move_s, mode):
    res = simulate(paths, move_s, mode)
    title = '시계 따라 (계획 번호 × 3.5초에 출발, ADG 없음)' if mode == 'clock' else '약속 따라 (ADG)'
    print(f'── 실행: {title} ──')
    if res['deadlock']:
        print('   내줄 수 있는 동작이 하나도 없음 → 모두 서로를 기다림(교착)')
        return res
    for a, A in enumerate(res['actions']):
        plan_s = A['plan_t'] * DT_NOM
        print(f"   {name_of(A):45s}  출발 {res['start'][a]:6.2f}초 (계획 시각 {plan_s:5.1f}초)  도착 {res['end'][a]:6.2f}초")
    d, who = min_distance(res['track'])
    mark = '  ← 몸이 닿음(버거 몸 지름 약 0.2m)!' if d < 0.2 else ''
    print(f'   가장 가까웠던 거리: {d:.2f} m ({who[0]}·{who[1]}, {who[2]:.1f}초){mark}')
    return res


def count_edges(scenario_json):
    d = json.load(open(scenario_json))
    paths = {}
    for k, v in d['initial_plan'].items():
        p = [None] * (max(t for _, _, t in v) + 1)
        for x, y, t in v:
            p[t] = (y, x)  # JSON은 [열, 행] → (행, 열)
        for i in range(len(p)):
            if p[i] is None:
                p[i] = p[i - 1]
        paths[d['robots'][int(k)]['name']] = p
    actions = build_actions(paths)
    preds = build_cross_preds(actions)
    print(f"{d['name']}: 이동 동작 {len(actions)}개, 로봇 사이 약속 {sum(map(len, preds))}개")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--example', choices=['cross', 'rotation'], default='cross')
    ap.add_argument('--slow-a', type=float, default=2.0, help='A가 한 칸에 걸리는 시간 = 3.5초 × 이 값 (기본 2.0 = 느림)')
    ap.add_argument('--slow-b', type=float, default=0.6, help='B가 한 칸에 걸리는 시간 = 3.5초 × 이 값 (기본 0.6 = 빠름)')
    ap.add_argument('--count', help='시나리오 JSON의 초기 계획에서 약속 개수만 센다')
    a = ap.parse_args()
    if a.count:
        count_edges(a.count)
        return
    paths = example_cross() if a.example == 'cross' else example_rotation()
    move_s = {r: DT_NOM for r in paths}
    move_s['A'] = DT_NOM * a.slow_a
    if 'B' in move_s:
        move_s['B'] = DT_NOM * a.slow_b
    print(f"한 칸 걸리는 시간: " + ', '.join(f'{r} {s:.2f}초' for r, s in move_s.items()))
    print_graph(paths)
    if a.example == 'cross':
        report(paths, move_s, 'clock')
    report(paths, move_s, 'adg')


if __name__ == '__main__':
    main()

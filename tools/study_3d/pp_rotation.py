#!/usr/bin/env python3
"""우리 PP 코어가 같은 번호 회전(약속 고리)을 스스로 만드는지 확인 (docs/34 34.1.8, 2026-12-18).

네 로봇이 2×2 안에서 시계 방향으로 한 칸씩 가야 하는 문제를 지도 크기만 바꿔 풀어 본다.
코어는 꼭짓점·맞바꿈만 막으므로, 회전이 가장 짧으면 회전 계획을 낸다 → ADG 고리 → 처음 내줄 수 있는 동작 0개.
같은 상태에서 같은 로봇들을 다시 계획해도(선택적 재계획) 입력이 같으니 같은 회전이 다시 나온다.

    python3 tools/study_3d/pp_rotation.py     (저장소 최상위, 코어 빌드 필요: mapf_py)
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'python'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _pathsetup import add_mapf_py_to_path  # noqa: E402

add_mapf_py_to_path()
import mapf_py  # noqa: E402
import adg_toy  # noqa: E402

C = mapf_py.Cell
def run(rows, starts, goals, title):
    m = mapf_py.Map(rows)
    ag = [mapf_py.Agent(i, C(*s), C(*g)) for i, (s, g) in enumerate(zip(starts, goals))]
    res = mapf_py.PrioritizedPlanner(m).plan(ag)
    print('==', title)
    if res is None:
        print('  계획 실패'); return
    paths = {}
    for k, p in res.items():
        T = max(c.t for c in p); q = [None]*(T+1)
        for c in p: q[c.t] = (c.y, c.x)
        paths[k] = q
        print(f'  로봇{k}:', ' → '.join(f'{r}행{c}열' for r, c in q))
    acts = adg_toy.build_actions(paths); preds = adg_toy.build_cross_preds(acts)
    st = [0]*len(acts)
    print('  처음 내줄 수 있는 동작 수:', len(adg_toy.releasable(acts, preds, st)), '/ 약속', sum(map(len, preds)))


# x=열, y=행. 시계 방향: (0행0열)->(0행1열)->(1행1열)->(1행0열)->(0행0열)
s = [(0,0),(1,0),(1,1),(0,1)]; g = [(1,0),(1,1),(0,1),(0,0)]
run(['..','..'], s, g, '2x2 꽉 참')
run(['...','...'], s, g, '2x3 (2열이 비어 있음)')
run(['...','...','...'], s, g, '3x3')

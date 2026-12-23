"""32.6.1: 둘 다 성공했는데 우리 SOC(끝난 시각 합)가 더 긴 경우, 늘어난 스텝이 어느 로봇에서 왔는지 나눈다.

벤치마크의 --dump-failures는 안전망·실패만 저장한다. 모든 시나리오가 필요하므로 benchmark.cpp의 임시 복사본에서
저장 조건을 `if (!g_dump_dir.empty())`로 바꿔 돌린 결과(CSV + 폴더)를 쓴다(저장소 코드는 그대로 둠).

    python3 tools/analyze_tail.py 이름 [이름 ...]     # 이름.csv 와 이름/<지도>_<로봇수>_<번호>.json

로봇 구분: affected = 장애물이 옛길을 막음 / rescued = Tier·안전망이 불러온 로봇 / untouched = 우리가 손대지 않음.
"""
import collections
import csv
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_failures import load, mapf_py  # noqa: E402

PP = mapf_py.PrioritizedPlanner


def ours_config():
    c = mapf_py.ReplanConfig()
    c.order = mapf_py.ReplanOrder.FIXED_FIRST
    c.check_reachability = True
    c.rescue_selection = mapf_py.RescueSelection.SHORTEST_PATH_CONFLICTS
    c.max_escalation_tiers = 2
    c.order_restarts = 3
    return c


def pos(p, t):
    return p[t] if t < len(p) else p[-1]


def arr(p):
    """도착 시각 = 마지막으로 목적지에 들어온 시각(benchmark.cpp arrival_time과 같음)."""
    i = len(p) - 1
    while i > 0 and p[i - 1] == p[-1]:
        i -= 1
    return i


def run(path):
    """저장된 시나리오에 두 방법을 돌린다. I/F/O = 처음/전체/우리 경로 {id: [(열, 행), ...]}(번호 = 시각)."""
    d, m, agents, paths, obs, t0 = load(str(path))
    sched = mapf_py.schedule_from_plan(agents, paths)
    full = PP(m).full_replan(agents, paths, sched, obs, t0)
    ours = PP(m, mapf_py.AStarConfig(), ours_config()).replan(agents, paths, sched, obs, t0)
    xy = lambda ps: {k: [(c.x, c.y) for c in v] for k, v in ps.items()}  # noqa: E731
    return dict(d=d, t0=t0, obs=[(c.x, c.y) for c in obs], I=xy(paths), F=xy(full), O=xy(ours.paths), r=ours,
                aff={a.id for a in agents if PP.path_hits_obstacle(paths[a.id], obs, t0)})


def moves(p, t0):
    return sum(p[t] != p[t - 1] for t in range(t0 + 1, arr(p) + 1))


def one(job):
    path, soc_diff = job
    x, c = run(path), collections.Counter()
    for i in x['I']:
        dd = arr(x['O'][i]) - arr(x['F'][i])
        kind = 'affected' if i in x['aff'] else 'rescued' if i in x['r'].rescued_ids else 'untouched'
        c[kind] += dd
        if kind == 'affected':
            extra = moves(x['O'][i], x['t0']) - moves(x['F'][i], x['t0'])
            c['affected_moves'] += extra
            c['affected_waits'] += dd - extra
            c['affected_robots'] += 1
            for k in (1, 10, 20, 30):
                c[f'affected_late>={k}'] += dd >= k
    assert c['affected'] + c['rescued'] + c['untouched'] == soc_diff, path  # 벤치마크 CSV와 같은 결과인지
    return soc_diff, c


def main():
    jobs = []
    for name in sys.argv[1:]:
        for r in csv.DictReader(open(name + '.csv')):
            if r['full_replan_ok'] == '1' and r['selective_replan_ok'] == '1':
                jobs.append((f"{name}/{r['map']}_{r['num_agents']}_{r['trial']}.json",
                             int(r['selective_replan_soc']) - int(r['full_replan_soc'])))
    with Pool() as pool:
        res = pool.map(one, jobs, 8)
    for label, sel in (('전체', res), ('우리가 더 긴 것만', [z for z in res if z[0] > 0])):
        total = collections.Counter()
        for _, c in sel:
            total.update(c)
        dom = collections.Counter(max(('affected', 'rescued', 'untouched'), key=lambda k: c[k]) for _, c in sel)
        print(f'== {label}: {len(sel)}개, SOC 차이 합 {sum(z[0] for z in sel)}')
        print('  ', dict(total))
        if sel is not res:
            print('   가장 큰 몫:', dict(dom))


if __name__ == '__main__':
    main()

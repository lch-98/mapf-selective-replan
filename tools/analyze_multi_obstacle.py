"""길을 막는 장애물 수(1·3·5·10개) 실험 요약(35장). 저장소 최상위에서: python3 tools/analyze_multi_obstacle.py

time_*.csv(스레드 1)에서 계산 시간, quality_*.csv(스레드 10)에서 성공률·바뀐 로봇·목적지 밖 시간을 표로 낸다.
짝 비교(바뀐 로봇, 목적지 밖 시간)는 두 방법이 모두 성공한 시나리오만 쓴다.
"""
import csv
import os
from statistics import mean, median

R = 'tools/results/multi_obstacle'
NS = (1, 3, 5, 10)


def load(kind, size):
    out = {}
    for n in NS:
        p = f'{R}/{kind}_{size}_{n}.csv'
        if os.path.exists(p) and os.path.getsize(p):
            out[n] = [r for r in csv.DictReader(open(p)) if r['plan_ok'] == '1']
    return out


def groups(rows):
    g = {}
    for r in rows:
        g.setdefault((r['map'], int(r['num_agents'])), []).append(r)
    return g


def main():
    kr = {'open': '넓은 맵', 'corridor': '좁은 통로'}
    for size in (64, 128):
        print(f'\n## {size}×{size} 계산 시간 (스레드 1개)\n')
        print('| 맵 | 로봇 | 장애물 | 시나리오 | 전체 중앙값 ms | 우리 중앙값 ms | 배수(시나리오별 중앙값) | 우리 최대 ms |\n|---|---|---|---|---|---|---|---|')
        for n, rows in load('time', size).items():
            for (m, a), g in groups(rows).items():
                f, s = [float(r['full_replan_ms']) for r in g], [float(r['selective_replan_ms']) for r in g]
                print(f'| {kr[m]} | {a} | {n} | {len(g)} | {median(f):.1f} | {median(s):.2f} | {median(x / y for x, y in zip(f, s)):.0f} | {max(s):.1f} |')
        print(f'\n## {size}×{size} 성공률과 경로 (스레드 10개, 시간은 안 봄)\n')
        print('| 맵 | 로봇 | 장애물 | 시나리오 | 길 끊김 | 전체 성공 | 우리 성공 | 우리 스스로 | 걸린 로봇 | 바뀐 로봇 전체 | 바뀐 로봇 우리 | '
              '목적지 밖 시간 차이(우리−전체, %) | 우리가 긴/같은/짧은 | 검산 오류 |\n' + '|---' * 14 + '|')
        for n, rows in load('quality', size).items():
            for (m, a), g in groups(rows).items():
                both = [r for r in g if r['full_replan_ok'] == '1' and r['selective_replan_ok'] == '1']
                fa, sa = [int(r['full_replan_away']) for r in both], [int(r['selective_away']) for r in both]
                bad = sum(int(r[k]) > 0 for r in g for k in ('full_bad', 'selective_bad'))
                own = sum(r['selective_replan_ok'] == '1' and r['escalation_tier'] != '-1' for r in g)
                print(f"| {kr[m]} | {a} | {n} | {len(g)} | {sum(int(r['cut_off_n']) > 0 for r in g)} | "
                      f"{sum(r['full_replan_ok'] == '1' for r in g)} | {sum(r['selective_replan_ok'] == '1' for r in g)} | {own} | "
                      f"{mean(int(r['affected_n']) for r in g):.1f} | {mean(int(r['full_replan_changed']) for r in both):.1f} | "
                      f"{mean(int(r['selective_replan_changed']) for r in both):.1f} | {100 * (sum(sa) - sum(fa)) / max(1, sum(fa)):+.2f} | "
                      f"{sum(x > y for x, y in zip(sa, fa))}/{sum(x == y for x, y in zip(sa, fa))}/{sum(x < y for x, y in zip(sa, fa))} | {bad} |")


if __name__ == '__main__':
    main()

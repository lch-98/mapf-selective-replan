#!/usr/bin/env python3
"""odom 장난감 (docs/34 34.5) — follower는 "odom이 말하는 위치"를 보고 고친다. odom이 틀리면 실제 몸은 어디로 가나?

Gazebo(7번): diff drive 플러그인이 시뮬레이터의 정답 위치를 odom으로 낸다 → odom = 실제(오차 0, 31.18).
실제 로봇(8번): odom = 바퀴가 몇 바퀴 돌았나(엔코더)를 "명목 제원"(바퀴 반지름 0.033, 바퀴 사이 0.160)으로 더한 값.
  실제 바퀴가 명목과 조금만 달라도(타이어 마모, 짐 무게) 또는 미끄러지면 odom과 실제가 갈라지고, 그 차이는 쌓인다.

모형(0.05초마다, cell_follower와 같은 순서)
  1) follow_step(odom 위치) → v, ω  (follower는 실제 위치를 모른다)
  2) 로봇 펌웨어: 명목 제원으로 바퀴 회전 속도를 정함  φ_L = (v − ω·L₀/2)/r₀,  φ_R = (v + ω·L₀/2)/r₀
  3) 실제 몸: 실제 바퀴 반지름 r_L, r_R과 실제 바퀴 사이 L로 움직임(+ 미끄러짐 잡음)
  4) odom: 엔코더가 잰 φ를 다시 명목 제원으로 바꿔 더함 → odom은 늘 "명령대로 갔다"고 믿는다

예:
  python3 tools/study_3d/odom_toy.py                        # 네 가지(Gazebo / 오른 바퀴 0.1 mm 큼 / 바퀴 사이 3% 넓음 / 미끄러짐 2%) 비교
  python3 tools/study_3d/odom_toy.py --right 1.01 --laps 5  # 직접: 오른 바퀴 반지름 배율, 바퀴 돌 횟수
  python3 tools/study_3d/odom_toy.py --track 1.03 --slip 0.02 --seed 3
"""
import argparse
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import follow_step_toy as fst  # noqa: E402

R0, L0 = 0.033, 0.160  # 명목 제원(m)
H = 10  # 10×10 지도
MARGIN = 0.25 - 0.139  # 칸 반 폭 − 몸이 쓸고 가는 반지름(34.2) = 0.111 m (몸이 칸 밖으로 안 나가는 여유)


def cell_center(row, col):
    return (col * 0.5 + 0.25, (H - 1 - row) * 0.5 + 0.25)


def square_loop(n=4, r0=1, c0=1):
    """r0행c0열에서 시작해 동 → 남 → 서 → 북으로 n칸씩(한 바퀴 = 4n칸 = 2n m)"""
    cells = [(r0, c0 + k) for k in range(n)] + [(r0 + k, c0 + n) for k in range(n)] + \
            [(r0 + n, c0 + n - k) for k in range(n)] + [(r0 + n - k, c0) for k in range(n)] + [(r0, c0)]
    return [cell_center(r, c) for r, c in cells]


def dist_to_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / (ax * ax + ay * ay)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def run(laps=3, right=1.0, left=1.0, track=1.0, slip=0.0, seed=1, p=None, n=4):
    """반환: 바퀴마다 [(odom과 실제 위치 차 m, 방향 차 °, 실제 몸이 계획 선에서 벗어난 최대 m)], 기록"""
    p = p or fst.Params(max_linear=0.22, max_angular=1.38)
    rng = random.Random(seed)
    lap = square_loop(n)
    centers = lap + lap[1:] * (laps - 1)
    segs = list(zip(centers[:-1], centers[1:]))
    yaw0 = 0.0  # 동쪽을 보고 출발
    odom = (centers[0][0], centers[0][1], yaw0)
    true = odom
    k, phase, v, w, t = 0, 'rotate', 0.0, 0.0, 0.0
    per_lap, worst, log = [], 0.0, []
    seg_per_lap = 4 * n
    while k < len(segs) and t < 2000:
        v_cmd = w_cmd = 0.0
        for _ in range(2):  # simulate_path와 같은 tick 순서(곧게 지나가기 켬)
            nxt = segs[k + 1] if k + 1 < len(segs) else None
            carry = math.dist(*nxt) if (nxt and fst.continues_straight(segs[k], nxt)) else 0.0
            vc, wc, phase = fst.follow_step(odom, *segs[k], phase, p, carry)
            if phase == 'done':
                k += 1
                if k % seg_per_lap == 0:
                    dyaw = math.degrees(fst.wrap(odom[2] - true[2]))
                    per_lap.append((math.dist(odom[:2], true[:2]), dyaw, worst))
                phase = 'drive' if carry > 0 else 'rotate'
                if carry > 0 and k < len(segs):
                    continue
            else:
                v_cmd, w_cmd = vc, wc
            break
        if v_cmd == 0.0 and w_cmd == 0.0:
            v = w = 0.0
        else:
            v += fst.clamp(v_cmd - v, -fst.LIN_ACCEL * fst.DT, fst.LIN_ACCEL * fst.DT)
            w += fst.clamp(w_cmd - w, -fst.ANG_ACCEL * fst.DT, fst.ANG_ACCEL * fst.DT)
        # 2) 펌웨어: 명목 제원으로 바퀴 회전 속도
        phi_l, phi_r = (v - w * L0 / 2) / R0, (v + w * L0 / 2) / R0
        # 3) 실제 몸: 실제 반지름·바퀴 사이 + 미끄러짐(바닥을 덜 밂)
        sl = 1.0 - abs(rng.gauss(0.0, slip)) if slip > 0 else 1.0
        sr = 1.0 - abs(rng.gauss(0.0, slip)) if slip > 0 else 1.0
        vl_t, vr_t = phi_l * R0 * left * sl, phi_r * R0 * right * sr
        v_t, w_t = (vr_t + vl_t) / 2, (vr_t - vl_t) / (L0 * track)
        # 4) odom: 엔코더 φ를 명목 제원으로 → 명령한 v, ω 그대로
        v_o, w_o = (phi_r + phi_l) * R0 / 2, (phi_r - phi_l) * R0 / L0
        x, y, th = true
        true = (x + v_t * math.cos(th) * fst.DT, y + v_t * math.sin(th) * fst.DT, fst.wrap(th + w_t * fst.DT))
        x, y, th = odom
        odom = (x + v_o * math.cos(th) * fst.DT, y + v_o * math.sin(th) * fst.DT, fst.wrap(th + w_o * fst.DT))
        if k < len(segs):
            worst = max(worst, dist_to_segment(true[:2], *segs[k]))
        log.append((t, *odom, *true))
        t += fst.DT
    return per_lap, log


CASES = [
    ('Gazebo(7번): odom = 정답 위치', dict()),
    ('오른 바퀴 반지름 0.1 mm 큼(0.0331 m, 0.3%)', dict(right=1.003)),
    ('바퀴 사이 3% 넓음(0.165 m)', dict(track=1.03)),
    ('미끄러짐 평균 1.6%(잡음 2%)', dict(slip=0.02)),
]


def show(title, laps, **kw):
    per_lap, _ = run(laps=laps, **kw)
    print(f'── {title} ──')
    for i, (d, dyaw, worst) in enumerate(per_lap, 1):
        flag = '  ← 여유 11.1 cm 넘음: 몸이 칸 밖으로 나갈 수 있음' if worst > MARGIN else ''
        print(f'  {i}바퀴({8 * i} m) 뒤: odom과 실제 위치 차 {d * 100:5.1f} cm, 방향 차 {dyaw:+5.1f}°, '
              f'실제 몸이 계획 선에서 벗어난 최대 {worst * 100:5.1f} cm{flag}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--laps', type=int, default=3, help='1행1열에서 시작하는 2 m × 2 m 사각형(16칸 = 8 m)을 몇 바퀴')
    ap.add_argument('--right', type=float, help='오른 바퀴 실제 반지름 ÷ 명목')
    ap.add_argument('--left', type=float, help='왼 바퀴 실제 반지름 ÷ 명목')
    ap.add_argument('--track', type=float, help='실제 바퀴 사이 ÷ 명목')
    ap.add_argument('--slip', type=float, help='미끄러짐 잡음 크기(표준편차, 예 0.02)')
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    print(f'1행1열 → 1행5열 → 5행5열 → 5행1열 → 1행1열 사각형(한 바퀴 16칸 = 8 m, 꺾기 4번), 최고 0.22 m/s, 곧게 지나가기 켬')
    print(f'follower는 odom 위치만 보고 고친다. 여유 = 칸 반 폭 0.25 − 몸 반지름 0.139 = {MARGIN * 100:.1f} cm')
    if any(x is not None for x in (a.right, a.left, a.track, a.slip)):
        kw = {k: getattr(a, k) for k in ('right', 'left', 'track', 'slip') if getattr(a, k) is not None}
        show('직접 준 값 ' + str(kw), a.laps, seed=a.seed, **kw)
    else:
        for title, kw in CASES:
            show(title, a.laps, seed=a.seed, **kw)
        print('→ odom 차이는 바퀴 수만큼 쌓인다. follower는 odom만 보므로 이 차이를 못 고친다(odom 위에서는 늘 계획 선 위에 있음).')
        print('  8번(실제 로봇)에서는 odom 말고 바깥 기준(LiDAR + 지도, 바닥 마커 등)으로 위치를 다시 맞춰야 한다(31.8).')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""follow_step 장난감 (docs/34 34.3) — follower가 0.05초마다 v, ω를 어떻게 정하는지 식 하나씩 본다.

ros2/mapf_exec/src/follower_control.cpp 의 segment_error, follow_step 과
ros2/mapf_ros/src/cell_follower.cpp 의 가속 제한을 **같은 식**으로 파이썬에 옮긴 공부용이다(실험에는 안 쓴다).
움직임은 34.2의 x' = v·cos(yaw), y' = v·sin(yaw), yaw' = ω 를 0.05초씩 더한다(gtest의 simulate와 같은 방식).
Gazebo의 실제 바퀴·마찰은 없으므로, 실제 기록과 비슷하지만 똑같지는 않다.

예:
  python3 tools/study_3d/follow_step_toy.py                      # 7-6 s2 robot_4: 0행6열 → 1행6열(동쪽 보다가 남쪽으로)
  python3 tools/study_3d/follow_step_toy.py --example offset     # 중심선에서 3 cm 왼쪽, 4° 틀어진 채 출발 → 고쳐 가는 모습
  python3 tools/study_3d/follow_step_toy.py --example offset --k-cross 0   # 옆 오차 고치기를 끄면?
  python3 tools/study_3d/follow_step_toy.py --yaw0 180 --vmax 0.22 --wmax 1.5   # 뒤돌아 가기, 빠른 로봇
  python3 tools/study_3d/follow_step_toy.py --example straight8  # 곧게 8칸: 칸마다 서기 vs 곧게 지나가기(34.4)
  python3 tools/study_3d/follow_step_toy.py --example carry      # carry 값을 일부러 바꿔 봄: 서는 곳은 그대로, 속도만 달라짐(34.4.3-1)
  python3 tools/study_3d/follow_step_toy.py --selftest           # C++ gtest와 같은 답이 나오는지
"""
import argparse
import math
from dataclasses import dataclass, replace

DT = 0.05  # cell_follower rate_hz 20
LIN_ACCEL = 0.5  # m/s²   (cell_follower linear_accel)
ANG_ACCEL = 3.0  # rad/s² (cell_follower angular_accel)


@dataclass
class Params:  # FollowerParams 기본값과 같음
    max_linear: float = 0.15
    max_angular: float = 1.0
    heading_tol: float = 0.0873  # 5°
    rotate_again: float = 0.5236  # 30°
    k_heading: float = 2.0
    k_cross: float = 4.0
    k_dist: float = 1.2
    min_linear: float = 0.03
    min_angular: float = 0.15
    stop_along: float = 0.005


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def segment_error(pose, start, goal):
    """반환 (along, cross, heading). follower_control.cpp segment_error와 같은 식."""
    x, y, yaw = pose
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    length = math.hypot(dx, dy)
    ux, uy = dx / length, dy / length                     # 구간 방향 단위 벡터 u
    rx, ry = goal[0] - x, goal[1] - y                     # 로봇 → 목표
    sx, sy = x - start[0], y - start[1]                   # 출발 → 로봇
    along = rx * ux + ry * uy                             # 목표까지 남은 거리(구간 방향으로 잰 것). 지나치면 음수
    cross = ux * sy - uy * sx                             # 중심선에서 왼쪽(+)/오른쪽(−)으로 벗어난 거리
    heading = wrap(math.atan2(uy, ux) - yaw)              # 구간 방향 − 로봇 방향. + 면 왼쪽으로 돌아야 함
    return along, cross, heading


def follow_step(pose, start, goal, phase, p, carry=0.0):
    """반환 (v, w, phase). phase: 'rotate' | 'drive' | 'done'. follower_control.cpp follow_step과 같은 순서."""
    if math.hypot(goal[0] - start[0], goal[1] - start[1]) < 1e-9 or phase == 'done':
        return 0.0, 0.0, 'done'
    along, cross, heading = segment_error(pose, start, goal)
    passing = carry > 0.0
    if along <= (0.0 if passing else p.stop_along):                     # ① 다 왔나
        return 0.0, 0.0, 'done'
    if phase == 'drive' and abs(heading) > p.rotate_again:              # ② 가다가 30° 넘게 틀어지면 다시 돌기
        phase = 'rotate'
    if phase == 'rotate':
        if abs(heading) <= p.heading_tol:                               # ③ 5° 안이면 가기로
            phase = 'drive'
        else:                                                           # ④ 제자리 회전
            w = clamp(p.k_heading * abs(heading), p.min_angular, p.max_angular)
            return 0.0, math.copysign(w, heading), 'rotate'
    # ⑤ 가기: 방향 차이와 옆 오차를 함께 줄이며, 남은 거리에 비례해 감속
    w = clamp(p.k_heading * heading - p.k_cross * cross, -p.max_angular, p.max_angular)
    v = clamp(p.k_dist * (along + (carry if passing else 0.0)), p.min_linear, p.max_linear)
    return v, w, 'drive'


def simulate(pose, start, goal, p, t_max=30.0):
    """cell_follower tick(가속 제한) + 움직임 식. 반환: 기록 [(t, x, y, yaw, v, w, phase, along, cross, heading)]"""
    v = w = 0.0
    phase = 'rotate'
    t = 0.0
    log = []
    while t <= t_max:
        v_cmd, w_cmd, phase = follow_step(pose, start, goal, phase, p)
        along, cross, heading = segment_error(pose, start, goal)
        if phase == 'done':
            log.append((t, *pose, 0.0, 0.0, phase, along, cross, heading))
            break
        if v_cmd == 0.0 and w_cmd == 0.0:
            v = w = 0.0
        else:  # 0.05초마다 속도를 많아야 0.025 m/s, 0.15 rad/s만 바꾼다
            v += clamp(v_cmd - v, -LIN_ACCEL * DT, LIN_ACCEL * DT)
            w += clamp(w_cmd - w, -ANG_ACCEL * DT, ANG_ACCEL * DT)
        log.append((t, *pose, v, w, phase, along, cross, heading))
        x, y, yaw = pose
        pose = (x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT, wrap(yaw + w * DT))
        t += DT
    return log


def continues_straight(cur, nxt, tol=0.01):
    """follower_control.cpp continues_straight: next 출발 = cur 목표, 두 구간 방향이 1° 안에서 같음"""
    (cs, cg), (ns, ng) = cur, nxt
    lc, ln = math.dist(cs, cg), math.dist(ns, ng)
    if lc < 1e-9 or ln < 1e-9 or math.dist(ns, cg) > tol:
        return False
    dot = ((cg[0] - cs[0]) * (ng[0] - ns[0]) + (cg[1] - cs[1]) * (ng[1] - ns[1])) / (lc * ln)
    return dot > math.cos(math.radians(1.0))


def simulate_path(pose, centers, p, pass_through, t_max=120.0):
    """칸 중심 여러 개를 차례로 간다(34.4). cell_follower tick과 같은 순서.
    pass_through=True: 다음 동작을 미리 받아 둔 것으로 본다(약속은 다 지켜졌다고 가정). 곧게 이어지면 carry = 다음 칸 길이.
    pass_through=False: 칸마다 끝(DONE) → 그 tick은 0을 보내고, 다음 tick에 다음 동작을 '돌기'부터 시작.
    반환: (기록 [(t, x, y, yaw, v, w, 동작 번호)], DONE 시각 목록)"""
    segs = list(zip(centers[:-1], centers[1:]))
    k, phase = 0, 'rotate'
    v = w = 0.0
    t = 0.0
    log, done_t = [], []
    while t <= t_max and k < len(segs):
        v_cmd = w_cmd = 0.0
        for _ in range(2):  # 한 tick 안에서 지금 동작이 끝나면 다음을 바로 시작(곧게 이어질 때만 같은 tick에 속도 계산)
            nxt = segs[k + 1] if k + 1 < len(segs) else None
            carry = math.dist(*nxt) if (pass_through and nxt and continues_straight(segs[k], nxt)) else 0.0
            vc, wc, phase = follow_step(pose, *segs[k], phase, p, carry)
            if phase == 'done':
                done_t.append(t)
                k += 1
                phase = 'drive' if carry > 0 else 'rotate'
                if carry > 0 and k < len(segs):
                    continue
            else:
                v_cmd, w_cmd = vc, wc
            break
        if v_cmd == 0.0 and w_cmd == 0.0:
            v = w = 0.0
        else:
            v += clamp(v_cmd - v, -LIN_ACCEL * DT, LIN_ACCEL * DT)
            w += clamp(w_cmd - w, -ANG_ACCEL * DT, ANG_ACCEL * DT)
        log.append((t, *pose, v, w, k))
        x, y, yaw = pose
        pose = (x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT, wrap(yaw + w * DT))
        t += DT
    return log, done_t


def report(log, every=0.25):
    print('   시각   단계    v(m/s)  ω(rad/s)  남은거리 along  옆오차 cross  방향차 heading')
    last_phase, last_t = None, -1e9
    for t, x, y, yaw, v, w, ph, along, cross, heading in log:
        if ph != last_phase or t - last_t >= every - 1e-9 or ph == 'done':
            mark = ' ←' if ph != last_phase and last_phase is not None else ''
            print(f'  {t:5.2f}  {ph:6s}  {v:6.3f}  {w:+7.3f}   {along:7.3f} m     {cross * 100:+6.2f} cm    '
                  f'{math.degrees(heading):+7.2f}°{mark}')
            last_phase, last_t = ph, t
    t_drive = next((r[0] for r in log if r[6] == 'drive'), None)
    t_end = log[-1][0]
    if t_drive is not None:
        print(f'  → 돌기 {t_drive:.2f}초 + 가기 {t_end - t_drive:.2f}초 = {t_end:.2f}초 (계획 한 번호 3.5초)')
    max_cross = max(abs(r[8]) for r in log)
    print(f'  → 끝 위치 오차 {math.hypot(log[-1][7], log[-1][8]) * 100:.2f} cm, 가장 크게 벗어난 옆 오차 {max_cross * 100:.2f} cm')


def selftest():
    """test_follower_control.cpp 의 기대값 몇 개를 그대로 확인"""
    p = Params()
    east = ((0.25, 0.25), (0.75, 0.25))
    v, w, ph = follow_step((0.25, 0.25, math.pi / 2), *east, 'rotate', p)
    assert ph == 'rotate' and v == 0.0 and w < 0.0, '북쪽을 보면 오른쪽으로 제자리 회전'
    v, w, ph = follow_step((0.25, 0.25, 0.0), *east, 'rotate', p)
    assert ph == 'drive' and 0.0 < v <= p.max_linear, '방향이 맞으면 가기'
    v, w, ph = follow_step((0.40, 0.28, 0.0), *east, 'drive', p)
    assert w < 0.0, '왼쪽으로 3 cm 벗어나면 오른쪽으로'
    assert follow_step((0.749, 0.25, 0.0), *east, 'drive', p)[2] == 'done'
    assert follow_step((0.80, 0.25, 0.0), *east, 'drive', p)[2] == 'done'
    assert follow_step((0.40, 0.25, 0.8), *east, 'drive', p)[2] == 'rotate', '46° 틀어지면 다시 돌기'
    p22 = replace(p, max_linear=0.22)
    assert abs(follow_step((0.65, 0.25, 0.0), *east, 'drive', p22)[0] - 0.12) < 1e-9, '10 cm 남으면 1.2 × 0.1'
    assert abs(follow_step((0.65, 0.25, 0.0), *east, 'drive', p22, 0.5)[0] - 0.22) < 1e-9, '지나가기면 최고 속도'
    assert follow_step((0.747, 0.25, 0.0), *east, 'drive', p22, 0.5)[2] == 'drive'
    for vmax, wmax in ((0.12, 0.8), (0.22, 1.5)):  # 닫힌 고리: 3 cm 안 도착, 옆 0.11 m 안
        for yaw0 in (0.0, math.pi / 2, -math.pi / 2, math.pi):
            log = simulate((0.25, 0.27, yaw0 + 0.05), *east, replace(p, max_linear=vmax, max_angular=wmax))
            t, x, y = log[-1][:3]
            assert math.hypot(0.75 - x, 0.25 - y) < 0.03 and max(abs(r[8]) for r in log) < 0.11
    log, done_t = simulate_path((0.25, 0.25, 0.0), [(0.25, 0.25), (0.75, 0.25), (1.25, 0.25)], p22, True)
    v_at_first = next(r[4] for r in log if r[6] == 1)
    assert v_at_first > 0.9 * 0.22 and abs(log[-1][1] - 1.25) < 0.03, '두 칸 이어서: 첫 중심을 90% 넘는 속도로 지나고 둘째에서 3 cm 안'
    print('selftest 통과: C++ gtest(test_follower_control.cpp)의 기대값과 같다')


def carry_values(p, values=(0.5, 0.6, 0.3, 0.1, 0.02)):
    """0행0열 → 0행1열(a) → 0행2열(b), 동쪽 곧게. a를 하는 동안 carry를 일부러 다른 값으로 줘 본다(34.4.3-1).
    실제 cell_follower는 carry = b의 길이(칸 중심 사이 = 늘 0.5 m)만 쓴다. 서는 곳은 b의 목표 좌표가 정한다."""
    segs = [((0.25, 4.75), (0.75, 4.75)), ((0.75, 4.75), (1.25, 4.75))]
    print('0행0열(x 0.25) → 0행1열(x 0.75) → 0행2열(x 1.25), a 동안만 carry를 바꿔 봄(b 동안은 0), 최고 %.2f m/s' % p.max_linear)
    for carry_a in values:
        pose, v, phase, k, t, v_pass = (0.25, 4.75, 0.0), 0.0, 'drive', 0, 0.0, None
        while k < 2 and t < 60:
            c = carry_a if k == 0 else 0.0
            vc, wc, phase = follow_step(pose, *segs[k], phase, p, c)
            if phase == 'done':
                if k == 0:
                    v_pass = v
                k, phase = k + 1, 'drive'
                if k < 2:
                    continue
                break
            v = 0.0 if (vc == 0.0 and wc == 0.0) else v + clamp(vc - v, -LIN_ACCEL * DT, LIN_ACCEL * DT)
            pose = (pose[0] + v * DT, pose[1], pose[2])
            t += DT
        note = '(실제로 쓰는 값)' if carry_a == 0.5 else ''
        print(f'  carry = {carry_a:4.2f}{note:12s}: 0행1열 중심을 {v_pass:.3f} m/s로 지남, 선 곳 x = {pose[0]:.4f}, {t:.2f}초')
    print(f'  → 서는 곳은 늘 0행2열 중심(1.25) 근처: carry가 아니라 b의 목표 좌표가 정한다.')
    print(f'  → carry가 최고속도 ÷ 1.2 = {p.max_linear / p.k_dist:.3f} m 이상이면 중심을 최고 속도로 지난다(0.5든 0.6이든 같음).')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--example', choices=['robot4', 'offset', 'straight8', 'carry'], default='robot4')
    ap.add_argument('--vmax', type=float)
    ap.add_argument('--wmax', type=float)
    ap.add_argument('--yaw0', type=float, help='출발 방향(°)')
    ap.add_argument('--k-cross', type=float)
    ap.add_argument('--k-heading', type=float)
    ap.add_argument('--k-dist', type=float)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        selftest()
        return
    if a.example == 'straight8':
        # 7-6 s2 robot_2: 0행5열에서 서쪽(180°)을 보다가 남쪽으로 돌아 8행5열까지 곧게 8칸, 최고 0.22 m/s · 1.38 rad/s (34.4)
        p = Params(max_linear=a.vmax or 0.22, max_angular=a.wmax or 1.38)
        centers = [(2.75, 4.75 - 0.5 * i) for i in range(9)]
        print('7-6 s2 robot_2: 0행5열 → 8행5열 곧게 8칸(처음에 서쪽에서 남쪽으로 90° 돎), 최고 %.2f m/s · %.2f rad/s' % (p.max_linear, p.max_angular))
        for pt in (False, True):
            log, done_t = simulate_path((2.75, 4.75, math.pi), centers, p, pt)
            gaps = [b - a_ for a_, b in zip([0.0] + done_t, done_t)]
            print(f"  {'곧게 지나가기' if pt else '칸마다 섬   '}: 다 가는 데 {done_t[-1]:5.2f}초 | 칸마다 DONE 간격 " + ' '.join(f'{g:.2f}' for g in gaps))
        return
    if a.example == 'carry':
        carry_values(Params(max_linear=a.vmax or 0.22, max_angular=a.wmax or 1.38))
        return
    if a.example == 'robot4':
        # 7-6 s2 robot_4: 0행6열 (3.25, 4.75) → 1행6열 (3.25, 4.25), 처음 동쪽(0°)을 봄, 최고 0.15 m/s · 1.48 rad/s
        start, goal = (3.25, 4.75), (3.25, 4.25)
        pose = (3.25, 4.75, 0.0)
        p = Params(max_linear=0.15, max_angular=1.48)
        print('7-6 s2 robot_4: 0행6열 → 1행6열 (남쪽 한 칸), 처음 동쪽(0°)을 봄, 최고 0.15 m/s · 1.48 rad/s')
    else:
        # 동쪽 한 칸, 중심선보다 3 cm 왼쪽(북쪽)에서 4° 왼쪽으로 틀어진 채 출발(5° 안이라 바로 "가기")
        start, goal = (0.25, 0.25), (0.75, 0.25)
        pose = (0.25, 0.28, math.radians(4))
        p = Params(max_linear=0.15, max_angular=1.0)
        print('동쪽 한 칸, 3 cm 왼쪽 · 4° 왼쪽으로 틀어진 채 출발')
    if a.yaw0 is not None:
        pose = (pose[0], pose[1], math.radians(a.yaw0))
    p = replace(p, **{k: v for k, v in dict(max_linear=a.vmax, max_angular=a.wmax, k_cross=a.k_cross,
                                             k_heading=a.k_heading, k_dist=a.k_dist).items() if v is not None})
    print(f'  k_heading={p.k_heading}, k_cross={p.k_cross}, k_dist={p.k_dist}, 최고 {p.max_linear} m/s · {p.max_angular} rad/s')
    report(simulate(pose, start, goal, p))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""차동구동 장난감 (docs/34 34.2) — 바퀴 두 개로 어떻게 가고 도는지 숫자로 본다.

TurtleBot3 Burger 제원(Gazebo 모델 turtlebot3_burger/model.sdf와 같음):
  바퀴 사이 거리 L = 0.160 m, 바퀴 반지름 r = 0.033 m

핵심 식 두 쌍
  (1) 바퀴 → 로봇:  v = (v_R + v_L) / 2,      ω = (v_R − v_L) / L
  (2) 로봇 → 바퀴:  v_R = v + ω·L/2,          v_L = v − ω·L/2
  (3) 움직임:       x' = v·cos(yaw),  y' = v·sin(yaw),  yaw' = ω      (옆으로 가는 항이 없다)

  v = 앞으로 가는 속도(m/s), ω = 왼쪽(반시계)으로 도는 속도(rad/s), v_R·v_L = 오른쪽·왼쪽 바퀴가 바닥을 미는 속도(m/s)
  yaw 0 = 월드 +x(동, 화면 오른쪽), 90° = +y(북, 화면 위 = 행 번호가 작아지는 쪽)

예:
  python3 tools/study_3d/diff_drive_toy.py                         # 네 가지 예(직진, 제자리 회전, 원호, 옆 칸 가기)
  python3 tools/study_3d/diff_drive_toy.py --left 0.06 --right 0.12 --time 3   # 바퀴 속도를 직접
  python3 tools/study_3d/diff_drive_toy.py --v 0.15 --w 0.5 --time 4           # v, ω를 직접
"""
import argparse
import math

L = 0.160  # 바퀴 사이 거리(m)
R_WHEEL = 0.033  # 바퀴 반지름(m)
DT = 0.05  # cell_follower가 20 Hz로 명령을 내므로 0.05초


def wheels_to_vw(v_left, v_right):
    """(1) 바퀴 → 로봇"""
    return (v_right + v_left) / 2.0, (v_right - v_left) / L


def vw_to_wheels(v, w):
    """(2) 로봇 → 바퀴. 반환 (v_L, v_R)"""
    return v - w * L / 2.0, v + w * L / 2.0


def rpm(v_wheel):
    """바퀴가 바닥을 미는 속도(m/s) → 바퀴 회전수(분당). 바퀴 둘레 = 2πr"""
    return v_wheel / (2 * math.pi * R_WHEEL) * 60.0


def step(pose, v, w, dt=DT):
    """(3) 움직임 식을 dt만큼 적분. 원호를 정확히 따라가는 식(ω가 0이면 직선)."""
    x, y, yaw = pose
    if abs(w) < 1e-12:
        return x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw
    yaw2 = yaw + w * dt
    return x + v / w * (math.sin(yaw2) - math.sin(yaw)), y - v / w * (math.cos(yaw2) - math.cos(yaw)), yaw2


def run(pose, commands):
    """commands: [(v, w, 초), ...] 차례로. 반환: [(t, x, y, yaw)]"""
    t = 0.0
    track = [(t, *pose)]
    for v, w, secs in commands:
        n = int(round(secs / DT))
        for _ in range(n):
            pose = step(pose, v, w)
            t += DT
            track.append((t, *pose))
    return track


def deg(a):
    return math.degrees(a)


def show(title, start, commands, every=1.0):
    print(f'── {title} ──')
    for v, w, secs in commands:
        vl, vr = vw_to_wheels(v, w)
        rad = '직선(반지름 ∞)' if abs(w) < 1e-12 else ('제자리(반지름 0)' if abs(v) < 1e-12 else f'반지름 v/ω = {v / w:.3f} m')
        print(f'  명령 v={v:+.3f} m/s, ω={w:+.3f} rad/s ({deg(w):+.1f}°/s) {secs:.1f}초 → '
              f'왼 바퀴 {vl:+.3f} m/s({rpm(vl):+.1f} rpm), 오른 바퀴 {vr:+.3f} m/s({rpm(vr):+.1f} rpm), {rad}')
    tr = run(start, commands)
    last = -1e9
    for t, x, y, yaw in tr:
        if t - last >= every - 1e-9 or (t, x, y, yaw) == tr[-1]:
            print(f'    {t:4.1f}초  x={x:+.3f} m  y={y:+.3f} m  yaw={deg(yaw):+7.1f}°')
            last = t
    return tr


def examples():
    s = (0.0, 0.0, 0.0)  # 원점, 동쪽을 봄
    show('① 직진: 두 바퀴 같은 속도', s, [(0.15, 0.0, 2.0)])
    show('② 제자리 회전: 두 바퀴 반대 방향 같은 크기 (v = 0)', s, [(0.0, 1.0, math.pi / 2)], every=0.5)
    show('③ 원호: 오른 바퀴가 더 빠름 → 왼쪽으로 휘며 감', s, [(0.09, 0.375, 3.0)], every=0.5)
    print('── ④ 바로 왼쪽(북쪽) 칸 중심(0.5 m 위)으로 가기 ──')
    print('  (3)식에는 옆으로 가는 항이 없다. yaw=0(동쪽)일 때 y\' = v·sin 0 = 0 이라서 어떤 v를 줘도 y가 안 변한다.')
    tr = run(s, [(0.15, 0.0, 1.0)])
    print(f'  시험: v=0.15로 1초 → y = {tr[-1][2]:+.3f} m (그대로), x = {tr[-1][1]:+.3f} m (앞으로만 감)')
    tr = show('  해결: 먼저 제자리에서 90° 돌고 → 직진 0.5 m ("돌고-가기")', s,
              [(0.0, 1.0, math.pi / 2), (0.15, 0.0, 0.5 / 0.15)], every=0.5)
    err = 90.0 - deg(tr[-1][3])
    print(f'  주의: 0.05초 단위로 끊어 돌다 보니 90°에 {err:.1f}° 모자랐다. 그 상태로 0.5 m 가면 옆으로 '
          f'0.5 × sin({err:.1f}°) = {0.5 * math.sin(math.radians(err)) * 100:.1f} cm 벗어난다 (위 x 값).')
    print('        실제 follower(follow_step)는 직진하면서도 방향과 옆 오차를 계속 고친다 → 34.3')
    print('── 한계(Burger 공식 제원: 직진 0.22 m/s, 회전 2.84 rad/s) ──')
    vl, vr = vw_to_wheels(0.22, 0.0)
    print(f'  직진 0.22 m/s: 두 바퀴 {vr:.3f} m/s = {rpm(vr):.1f} rpm')
    vl, vr = vw_to_wheels(0.0, 2.84)
    print(f'  제자리 2.84 rad/s: 바퀴 {vl:+.3f} / {vr:+.3f} m/s = {rpm(vr):.1f} rpm → 직진 최고 때와 바퀴 속도가 거의 같다')
    vl, vr = vw_to_wheels(0.22, 1.0)
    print(f'  0.22 m/s로 가면서 1.0 rad/s로 돌기: 바깥(오른) 바퀴 {vr:.3f} m/s = {rpm(vr):.1f} rpm → 직진 최고보다 빨라야 함(실물은 못 낼 수 있음)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--left', type=float, help='왼 바퀴 속도 m/s')
    ap.add_argument('--right', type=float, help='오른 바퀴 속도 m/s')
    ap.add_argument('--v', type=float, help='선속도 m/s')
    ap.add_argument('--w', type=float, help='각속도 rad/s (+ = 왼쪽으로)')
    ap.add_argument('--time', type=float, default=3.0)
    a = ap.parse_args()
    if a.left is not None or a.right is not None:
        v, w = wheels_to_vw(a.left or 0.0, a.right or 0.0)
        print(f'바퀴 왼 {a.left or 0.0:+.3f}, 오른 {a.right or 0.0:+.3f} m/s → v = {v:+.3f} m/s, ω = {w:+.3f} rad/s')
        show('직접 준 바퀴 속도', (0.0, 0.0, 0.0), [(v, w, a.time)])
    elif a.v is not None or a.w is not None:
        show('직접 준 v, ω', (0.0, 0.0, 0.0), [(a.v or 0.0, a.w or 0.0, a.time)])
    else:
        examples()


if __name__ == '__main__':
    main()

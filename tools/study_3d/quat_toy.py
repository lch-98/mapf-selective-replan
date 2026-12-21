#!/usr/bin/env python3
"""쿼터니언 장난감 (docs/34 34.5.1-2) — 방향(쿼터니언) ↔ yaw, 그리고 로봇이 기울면 x, y가 왜 생기나.

쿼터니언 (x, y, z, w) = "어느 축으로(축 방향 a), 몇 도(θ) 돌았나"를 숫자 넷으로 쓴 것
  x = a_x·sin(θ/2),  y = a_y·sin(θ/2),  z = a_z·sin(θ/2),  w = cos(θ/2)
바닥 로봇은 위를 향한 축(0, 0, 1)으로만 돈다 → x = y = 0, z = sin(yaw/2), w = cos(yaw/2).
w는 각속도가 아니다(각속도는 odom의 twist.angular.z). w는 "얼마나 돌았나"의 반각 cos일 뿐이다.

예:
  python3 tools/study_3d/quat_toy.py                 # 동·북·서·남 + 7-6 녹화의 실제 값 + 기울기 예
  python3 tools/study_3d/quat_toy.py --yaw 30        # yaw 30° → 쿼터니언
  python3 tools/study_3d/quat_toy.py --q 0 0 0.7083 -0.7059   # 쿼터니언 → yaw
"""
import argparse
import math


def from_axis_angle(axis, deg):
    n = math.sqrt(sum(a * a for a in axis))
    h = math.radians(deg) / 2
    return tuple(a / n * math.sin(h) for a in axis) + (math.cos(h),)


def from_yaw(deg):
    return from_axis_angle((0, 0, 1), deg)


def yaw_of(q):
    x, y, z, w = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))  # cell_follower.cpp와 같은 식


def mul(a, b):  # 두 회전 합치기: a·b = a만큼 돈 몸을 "몸 기준으로" b만큼 더 돌림
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def fmt(q):
    return '(' + ', '.join(f'{v:+.4f}' for v in q) + ')'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--yaw', type=float, help='yaw(도) → 쿼터니언')
    ap.add_argument('--q', type=float, nargs=4, metavar=('X', 'Y', 'Z', 'W'), help='쿼터니언 → yaw')
    a = ap.parse_args()
    if a.yaw is not None:
        print(f'yaw {a.yaw}° → (x, y, z, w) = {fmt(from_yaw(a.yaw))}')
        return
    if a.q:
        print(f'{fmt(a.q)} → yaw {yaw_of(a.q):+.1f}°  (간단식 2·atan2(z, w) = {math.degrees(2 * math.atan2(a.q[2], a.q[3])):+.1f}°, '
              f'±360° 차이는 같은 방향)')
        return
    print('① 바닥 로봇: 위를 향한 축으로만 돈다 → x = y = 0')
    for name, deg in [('동(오른쪽)', 0), ('북(위)', 90), ('서(왼쪽)', 180), ('남(아래)', -90), ('북동', 45)]:
        q = from_yaw(deg)
        print(f'  {name:8s} yaw {deg:+5.0f}° → (x, y, z, w) = {fmt(q)}   되돌리기: {yaw_of(q):+.1f}°')
    print('② 부호를 모두 바꿔도 같은 방향 (q와 -q)')
    q = from_yaw(-90)
    nq = tuple(-v for v in q)
    print(f'  {fmt(q)} → {yaw_of(q):+.1f}°,  {fmt(nq)} → {yaw_of(nq):+.1f}°')
    print('  한 바퀴(360°) 돌면 θ/2 = 180° → w = cos 180° = -1: 부호만 바뀌고 방향은 처음과 같다')
    print(f'  yaw 0° → {fmt(from_yaw(0))},  yaw 360° → {fmt(from_yaw(360))}')
    print('③ 7-6 녹화의 실제 값(robot_2, 29.46초)')
    real = (-0.0010, -0.0016, 0.7083, -0.7059)
    print(f'  {fmt(real)} → yaw {yaw_of(real):+.1f}° (남쪽)')
    print('④ 왜 실제 값은 x, y가 0이 아닌가: 몸이 아주 조금 기울었기 때문')
    for pitch in (0.0, 0.2, 2.0, 10.0):
        q = mul(from_yaw(-90), from_axis_angle((0, 1, 0), pitch))  # 남쪽을 보고, 몸 기준 옆 축으로 pitch만큼 앞으로 숙임
        print(f'  남쪽을 보며 앞으로 {pitch:4.1f}° 숙임 → {fmt(q)}  yaw {yaw_of(q):+.1f}°')
    print('  → 0.2° 숙이면 x, y가 0.001 정도: 실제 값(-0.0010, -0.0016)과 같은 크기. 가속·감속할 때 몸이 살짝 끄덕인다.')


if __name__ == '__main__':
    main()

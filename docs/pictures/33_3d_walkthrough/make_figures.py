"""33장(3D 동작 원리) 그림 만들기. 저장소 최상위에서:

    python3 docs/pictures/33_3d_walkthrough/make_figures.py

- 연결도(흐름·파일·토픽·ADG·follower·LiDAR)는 graphviz(dot), 지도·시간 그림은 matplotlib.
- 숫자는 7-6 본 실험 기록(ros2/results/7_6/base/corridor10_r6_s2_ob1_ours/)과 시나리오 JSON에서 그대로 읽는다.
- 칸은 "행·열"로 적는다(JSON의 [x, y] = [열, 행]).
"""
import csv
import json
import math
import subprocess
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SC = ROOT / 'ros2/mapf_gazebo/scenarios/corridor10_r6_s2_ob1.json'
RUN = ROOT / 'ros2/results/7_6/base/corridor10_r6_s2_ob1_ours'
FONT = 'NanumGothic'
plt.rcParams['font.family'] = FONT
plt.rcParams['axes.unicode_minus'] = False

# RViz 마커와 같은 색(mapf_executive.cpp robot_color, state_color)
ROBOT_C = ['#1f78b5', '#ff800d', '#2ba12b', '#d62629', '#9466bd', '#8c564a']
STATE_C = {'MOVE': '#3380ff', 'WORK': '#1a1a1a', 'YIELD': '#ff9900', 'HOLD': '#e61a1a', 'STOP': '#9933cc',
           'DONE': '#33bf33', 'ESTOP': '#ff00ff', 'IDLE': '#b3b3b3'}
STATE_KO = {'MOVE': '이동', 'YIELD': '양보(약속 기다림)', 'STOP': '재계획 대기', 'DONE': '끝', 'HOLD': '보류', 'WORK': '작업'}

C_CORE, C_EXEC, C_ROS, C_PY, C_GZ, C_DATA, C_MSG = '#fde2c4', '#e3d7f5', '#cfe3fb', '#d4f0ea', '#e6e6e6', '#fff6c7', '#f6d5e0'
HEAD = (f'graph [fontname="{FONT}", fontsize=13, bgcolor=white, pad=0.3, nodesep=0.35, ranksep=0.45];\n'
        f'node [fontname="{FONT}", fontsize=12, shape=box, style="rounded,filled", fillcolor=white, color="#555555"];\n'
        f'edge [fontname="{FONT}", fontsize=11, color="#444444"];\n')
NL = '\\n'  # dot 글자 안의 줄바꿈


def rc(c):
    """[열, 행] → '5행6열'"""
    return f'{c[1]}행{c[0]}열'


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


def cluster(name, label, fill, color, lines, **kw):
    extra = ''.join(f' {k}="{v}";' for k, v in kw.items())
    return (f'subgraph cluster_{name} {{ label="{label}"; style="rounded,filled"; fillcolor="{fill}"; color="{color}";{extra}\n'
            + '\n'.join(lines) + '\n}')


# ───────────────────────── graphviz 그림 ─────────────────────────
def fig_overview():
    A = cluster('A', 'A 준비 (실행 전에 한 번)', '#fbfbfb', '#999999', [
        node('core', '코어 plan()\n(core/, 2D와 같은 C++)', C_CORE),
        node('mk', 'make_scenario\n지도·로봇 배치·속도', C_PY),
        node('json1', '시나리오 JSON\n지도, 로봇, initial_plan', C_DATA, shape='note'),
        node('addob', 'add_obstacle\n로봇이 많이 지나가는 칸 고르기', C_PY),
        node('json2', '..._ob1.json\n+ 장애물 칸·생성 시각', C_DATA, shape='note'),
        edge('mk', 'core', '부름'), edge('mk', 'json1'), edge('json1', 'addob'), edge('addob', 'json2')])
    B = cluster('B', 'B 띄우기  (scenario.launch.py)', '#fbfbfb', '#999999', [
        node('launch', 'scenario.launch.py', C_PY),
        node('gz', 'Gazebo\n선반·벽 월드 + TurtleBot3 6대', C_GZ),
        node('fol', 'cell_follower × 6\n(로봇마다 운전기사)', C_ROS),
        node('rviz', 'RViz2', C_GZ),
        edge('launch', 'gz'), edge('launch', 'fol'), edge('launch', 'rviz')])
    C = cluster('C', 'C 실행  (mapf_executive = 관제탑, 20 Hz)', '#f3f8ff', '#6a8fc7', [
        node('rd', '① JSON 읽기', C_ROS),
        node('chk', '② 계획 검사 (가)\ncheck_plan', C_EXEC),
        node('adg', '③ ADG: 시간표 → 순서 약속', C_EXEC),
        node('rel', '④ 약속이 지켜진 동작만 내줌\n(+ 곧게 지나가기: 다음 동작 미리)', C_ROS),
        node('lid', 'LiDAR 점 → 지도에 없는 칸\n발견(그 칸으로 들어가기 보류)\n→ T_wait 동안 계속 보이면 확정', C_EXEC),
        node('stop', '새 동작 금지\n이동 중인 로봇이 칸 중심에 다 설 때까지', C_ROS),
        node('rt', '번호 다시 붙이기 (retime)\n지금 모습 = 새 0번', C_EXEC),
        node('rp', '코어 replan() / full_replan()\n(2D와 같은 엔진)', C_CORE),
        node('chk2', '새 계획 검사 → 새 ADG', C_EXEC),
        edge('rd', 'chk'), edge('chk', 'adg'), edge('adg', 'rel'), edge('lid', 'stop'), edge('stop', 'rt'),
        edge('rt', 'rp'), edge('rp', 'chk2'), edge('chk2', 'rel', '다시 실행', constraint='false'),
        'rel -> lid [style=invis];'])
    D = cluster('D', 'D 채점  (run_7_3)', '#fbfbfb', '#999999', [
        node('ana', 'analyze_run(run.csv)\n몸 겹침·칸 이탈·선반 겹침', C_EXEC),
        node('sm', '11개 검사 → summary.json', C_DATA, shape='note'), edge('ana', 'sm')])
    dot('fig01_overview', '\n'.join([A, B, C, D,
        'json2 -> launch [lhead=cluster_B];', edge('json2', 'rd'),
        edge('rel', 'fol', '가라(action)', color='#1f5fbf', fontcolor='#1f5fbf'),
        edge('fol', 'rel', '끝(status)', color='#2a8a2a', fontcolor='#2a8a2a'),
        edge('fol', 'gz', 'cmd_vel'), edge('gz', 'lid', 'scan', style='dashed'),
        'chk2 -> ana [label=" 끝나면 기록", style=dashed, ltail=cluster_C];']), 'rankdir=TB; compound=true;')


def fig_layers():
    GZ = cluster('gz', 'ros2/mapf_gazebo  — 파이썬 도구 + launch + 시나리오 JSON', C_PY, '#3c9e8a', [
        node('st', 'scenario_tools/\nmake_scenario · add_obstacle\ngrid_to_world · draw_scenario'),
        node('ln', 'launch/\nscenario · replay · multi_tb3(7-0)'),
        node('rn', 'runs/\nrun_7_2 · run_7_3 · run_batch'),
        node('al', 'analysis/\nsummarize_runs · same_input_compare\ncheck_replan_input · plot_run'),
        node('cm', '공용\ngrid · scenario_io · core\nspawn · rviz_config')])
    ROS = cluster('ros', '③ ros2/mapf_ros  — ROS 노드 2개', C_ROS, '#4d82c4', [
        node('ex', 'mapf_executive\n관제탑 (전체 1개)', penwidth='2'),
        node('cf', 'cell_follower\n운전기사 (로봇마다)', penwidth='2')])
    MSG = cluster('msg', 'ros2/mapf_ros_msgs  — 메시지 2개', C_MSG, '#c0587e', [
        node('m1', 'ActionCommand\nMOVE · WAIT · CANCEL'),
        node('m2', 'ActionStatus\nACTIVE · DONE · ESTOP · CANCELED')])
    EX = cluster('exec', '② ros2/mapf_exec  — 실행 계산 라이브러리 (ROS 모름 · 입출력 없음 · gtest 59개)', C_EXEC, '#8a6bc2', [
        node('pc', 'plan_check\n계획 검사 (가)'), node('ad', 'adg\n순서 약속'), node('re', 'retime\n번호 다시 붙이기'),
        node('ld', 'lidar_detect\n점 → 장애물 칸, 확정'), node('geo', 'geometry\n칸↔미터, 몸 사각형'),
        node('fc', 'follower_control\nfollow_step'), node('an', 'tools/analyze_run\n주행 기록 채점(프로그램)')])
    CORE = cluster('core', '① core/  — 2D 연구 코드 그대로 (C++)', C_CORE, '#c98a3c', [
        node('pp', 'PrioritizedPlanner (PP + 시공간 A*)\nplan · replan · full_replan · update_schedule', penwidth='2'),
        node('mpy', 'mapf_py  (파이썬 모듈, bindings/)'),
        edge('pp', 'mpy', 'pybind', style='dashed')])
    dot('fig02_layers', '\n'.join([GZ, ROS, MSG, EX, CORE,
        edge('rn', 'ex', '실행'), edge('ln', 'cf', '띄움'),
        edge('ex', 'm1', '보냄', color='#1f5fbf', fontcolor='#1f5fbf'), edge('cf', 'm2', '보냄', color='#2a8a2a', fontcolor='#2a8a2a'),
        'ex -> ad [lhead=cluster_exec, label=" plan_check · adg · retime\\n lidar_detect · geometry"];',
        edge('cf', 'fc', 'follow_step'), edge('rn', 'an', '채점', style='dashed'),
        edge('ex', 'pp', 'C++ 링크 (복사 없음)\nreplan / full_replan', color='#c98a3c', fontcolor='#a06a20', penwidth='2'),
        edge('st', 'mpy', 'plan()', color='#c98a3c', fontcolor='#a06a20', style='dashed'),
        edge('al', 'mpy', '2D로 다시 풀기', color='#c98a3c', fontcolor='#a06a20', style='dashed')]),
        'rankdir=TB; compound=true; ranksep=0.7; nodesep=0.25;')


def fig_calls():
    """파일이 파일을 부르거나 만드는 관계만(토픽 주고받기는 그림 4)."""
    S0 = cluster('s0', '준비 (한 번)', '#fbfbfb', '#999999', [
        node('mk', 'scenario_tools/\nmake_scenario.py', C_PY), node('ao', 'scenario_tools/\nadd_obstacle.py', C_PY),
        node('sj', 'scenarios/*.json\n지도 · 로봇 · initial_plan\n· obstacles', C_DATA, shape='note'),
        edge('mk', 'sj', '만듦'), edge('ao', 'sj', '장애물 넣기')])
    S1 = cluster('s1', '① 띄우기', '#fbfbfb', '#999999', [
        node('ln', 'launch/\nscenario.launch.py', C_PY, penwidth='2'),
        node('gw', 'grid_to_world\n.world_xml', C_PY), node('sp', 'spawn\n.robot_actions', C_PY), node('rvc', 'rviz_config', C_PY),
        node('cf', 'cell_follower × 6\n(mapf_ros)', C_ROS, penwidth='2'),
        node('gz', 'Gazebo\n월드 + TB3 6대', C_GZ), node('rv', 'RViz2', C_GZ),
        node('fs', 'mapf_exec\nfollow_step', C_EXEC),
        edge('ln', 'gw'), edge('ln', 'sp'), edge('ln', 'rvc'), edge('ln', 'cf', '로봇마다'),
        edge('gw', 'gz', '.world'), edge('sp', 'gz', '로봇 생성'), edge('rvc', 'rv'), edge('cf', 'fs', '부름')])
    S2 = cluster('s2', '② 실행', '#f3f8ff', '#6a8fc7', [
        node('r73', 'runs/run_7_3.py', C_PY), node('ex', 'mapf_executive\n(mapf_ros)', C_ROS, penwidth='2'),
        node('me', 'mapf_exec\nplan_check · Adg · retime\nunknown_cells\nObstacleConfirmer', C_EXEC),
        node('core', 'core/\nPrioritizedPlanner\nreplan · full_replan', C_CORE),
        edge('r73', 'ex', 'subprocess'), edge('ex', 'me', '부름'), edge('ex', 'core', '재계획\n(C++ 링크)')])
    S3 = cluster('s3', '③ 채점 · 확인', '#fbfbfb', '#999999', [
        node('out', 'executive.json\nrun.csv\nreplan_<n>.json', C_DATA, shape='note'),
        node('an', 'mapf_exec/tools\nanalyze_run', C_EXEC), node('sm', 'summary.json\n(11개 검사)', C_DATA, shape='note'),
        node('cri', 'analysis/\ncheck_replan_input.py', C_PY),
        edge('out', 'an', 'run.csv'), edge('an', 'sm'), edge('out', 'cri', 'replan_<n>.json')])
    dot('fig03_file_flow', '\n'.join([
        node('rb', 'runs/run_batch.py\n시나리오:방법 목록을 차례로', C_PY, penwidth='2'),
        S0, S1, S2, S3,
        node('mpy', 'mapf_py (코어를 파이썬에서 부르는 모듈)', '#f7ead9'),
        edge('rb', 'ln', '① launch 띄움\n(새 프로세스 그룹)'), edge('rb', 'r73', '② 8초 뒤 실행'),
        edge('sj', 'ln', '지도 · 로봇'), edge('sj', 'ex', 'initial_plan · 장애물'),
        edge('ex', 'out', '기록'), edge('r73', 'an', '③ 끝나면 채점', style='dashed'),
        edge('mk', 'mpy', 'plan()', color='#c98a3c', fontcolor='#a06a20', style='dashed'),
        edge('cri', 'mpy', '같은 입력을 2D로', color='#c98a3c', fontcolor='#a06a20', style='dashed')]),
        'rankdir=LR; compound=true; ranksep=0.6; nodesep=0.3;')


def fig_topics():
    dot('fig04_topics', '\n'.join([
        node('ex', 'mapf_executive\n(전체 1개)', C_ROS, penwidth='2', width='2.2', height='1.2'),
        node('cf', 'cell_follower\n(/robot_i 안에, 로봇마다)', C_ROS, penwidth='2', width='2.2', height='1.2'),
        node('gz', 'Gazebo\n(TurtleBot3 /robot_i)', C_GZ, width='2.2', height='1.2'), node('rv', 'RViz2', C_GZ),
        edge('ex', 'cf', '/robot_i/mapf/action\nActionCommand: MOVE·WAIT·CANCEL', color='#1f5fbf', fontcolor='#1f5fbf', penwidth='1.6'),
        edge('cf', 'ex', '/robot_i/mapf/status\nActionStatus: ACTIVE·DONE·ESTOP·CANCELED', color='#2a8a2a', fontcolor='#2a8a2a', penwidth='1.6'),
        edge('cf', 'gz', '/robot_i/cmd_vel  (v, w)'),
        edge('gz', 'cf', '/robot_i/odom (위치)\n/robot_i/scan (비상 정지용)'),
        edge('gz', 'ex', '/robot_i/odom, /robot_i/scan (장애물 발견)\n/robot_i/bumper_states (접촉)'),
        edge('ex', 'gz', '/spawn_entity (서비스)\n장애물 상자 생성', style='dashed'),
        edge('ex', 'rv', '/mapf/markers', style='dashed'), edge('gz', 'rv', '/tf, /robot_i/scan', style='dashed'),
        '{rank=same; ex; rv}']), 'rankdir=LR; ranksep=1.3; nodesep=0.6;')


def fig_adg():
    sc = json.loads(SC.read_text())
    plan = sc['initial_plan']
    keep = [('3', 'robot_4'), ('1', 'robot_2'), ('5', 'robot_6')]  # 0행을 지나는 순서대로
    acts = []
    for rid, name in keep:
        cells = [(c[0], c[1]) for c in plan[rid]]
        k = 0
        for t in range(len(cells) - 1):
            if cells[t] != cells[t + 1]:
                acts.append(dict(rid=rid, name=name, i=k, a=cells[t], b=cells[t + 1], t=t))
                k += 1
    row0 = [a for a in acts if a['a'][1] == 0 or a['b'][1] == 0]
    lines = []
    for rid, name in keep:
        mine = [a for a in row0 if a['rid'] == rid]
        col = ROBOT_C[int(rid)]
        v = next(r for r in sc['robots'] if r['id'] == int(rid))['max_linear']
        body = [f'a{rid}_{a["i"]} [label="#{a["i"]}  {rc(a["a"])} → {rc(a["b"])}{NL}계획 번호 {a["t"]}에 출발", color="{col}"];'
                for a in mine]
        body += [f'a{rid}_{x["i"]} -> a{rid}_{y["i"]} [color="{col}", penwidth=2];' for x, y in zip(mine, mine[1:])]
        lines.append(f'subgraph cluster_{rid} {{ label="{name} (최고 {v:.2f} m/s)"; style="rounded"; color="{col}"; '
                     f'fontcolor="{col}"; penwidth=2; labeljust=l;\n' + '\n'.join(body) + '\n}')
    for b in row0:
        preds = [a for a in row0 if a['rid'] != b['rid'] and a['a'] == b['b'] and a['t'] <= b['t']]
        for a in sorted(preds, key=lambda a: -a['t'])[:1]:  # 그 칸을 바로 앞에 떠나는 로봇만
            lines.append(f'a{a["rid"]}_{a["i"]} -> a{b["rid"]}_{b["i"]} [color="#d62629", style=dashed, penwidth=1.6, '
                         f'label=" {rc(a["a"])}", fontcolor="#d62629", constraint=false];')
    cap = ('실선 = 같은 로봇의 순서 / 빨간 점선(칸 이름) = 로봇 사이 약속: 앞 로봇이 그 칸을 떠나 다음 칸 중심에 도착(DONE)해야 '
           '뒤 로봇이 그 칸으로 출발' + NL + '0행을 지나는 동작만 그림. 같은 칸의 더 이른 약속(예: robot_4 → robot_6, 0행6열)은 '
           '바로 앞 약속에 이미 들어 있어 생략')
    dot('fig06_adg_row0', '\n'.join(lines) + f'\nlabel="{cap}"; labelloc=b; fontsize=12;',
        'rankdir=LR; nodesep=0.5; ranksep=0.35; newrank=true;')


def fig_follower():
    T = cluster('t', 'cell_follower.tick()  — 1초에 20번', C_ROS, '#4d82c4', [
        node('od', 'odom: 지금 위치·방향'),
        node('fs', 'follow_step(위치, 구간, 단계, 로봇 성질, carry)\n→ v, w, 단계', C_EXEC, penwidth='2'),
        node('q1', '단계 = 끝?', shape='diamond', style='filled'),
        node('done', 'DONE 보고(도착 오차)\n줄 선 다음 동작 시작\n(곧게 이어지면 같은 틱에 돌기 없이)'),
        node('q2', '가는 중 + 정면 막힘?\n(비상 정지 v2)', shape='diamond', style='filled'),
        node('es', 'ESTOP 보고 → 실행 실패', '#f8c9c9'),
        node('acc', '가속 제한\n직진 0.5 m/s², 회전 3 rad/s²'), node('cv', 'cmd_vel → 바퀴', C_GZ),
        edge('od', 'fs'), edge('fs', 'q1'), edge('q1', 'done', '예'), edge('q1', 'q2', '아니오'),
        edge('q2', 'es', '예'), edge('q2', 'acc', '아니오'), edge('acc', 'cv')])
    S = cluster('s', 'follow_step의 세 단계 (mapf_exec/follower_control.cpp)', C_EXEC, '#8a6bc2', [
        node('R', '돌기 Rotate\nv = 0\nw = 2×|방향 차이| (0.15 ~ 최고 각속도)'),
        node('D', '가기 Drive\nv = 1.2×(남은 거리 + carry) (0.03 ~ 최고 속도)\nw = 2×방향 차이 − 4×옆 오차'),
        node('E', '끝 Done\n남은 거리 ≤ 0.5 cm\n(지나가기면 ≤ 0: 중심을 지나는 순간)'),
        edge('R', 'D', '방향 차이 ≤ 5°'), edge('D', 'R', '30° 넘게 틀어짐'), edge('D', 'E', '도착')])
    dot('fig07_follower', '\n'.join([T, S, 'fs -> D [lhead=cluster_s, style=dashed, label=" 안에서"];']),
        'rankdir=TB; compound=true;')


def fig_lidar():
    U = cluster('u', 'mapf_exec::unknown_cells  — 광선 하나마다', C_EXEC, '#8a6bc2', [
        node('f1', '거리 > d_detect(2 m)?  → 버림'),
        node('f2', '점 = 센서(바퀴축 3.2 cm 뒤) + 거리 × 방향'),
        node('f3', '다른 로봇 중심에서 0.2 m 안?  → 버림 (로봇 몸)'),
        node('f4', '알려진 면(선반·벽·확정된 장애물)에서 4 cm 안?  → 버림'),
        node('f5', '광선 방향으로 2 cm 밀어 넣어 칸 정함 / 격자 밖·선반 칸 → 버림'),
        node('f6', "칸마다 점 세기 → 3개 이상인 칸만 '지도에 없는 물체 칸'", penwidth='2'),
        edge('f1', 'f2'), edge('f2', 'f3'), edge('f3', 'f4'), edge('f4', 'f5'), edge('f5', 'f6')])
    Cf = cluster('c', 'mapf_exec::ObstacleConfirmer', C_EXEC, '#8a6bc2', [
        node('det', '처음 보임 → 발견\n실행기: 그 칸으로 들어가는 동작 보류(HOLD), 미리 보낸 것 CANCEL', '#ffe9c7'),
        node('win', '0.2초 칸으로 나눔. 최근 T_wait의 칸 16개(3.0/0.2+1) 중 90%(15개) 이상 보임?'),
        node('conf', '확정 → 재계획 절차', '#f8c9c9', penwidth='2'),
        node('drop', '1초 넘게 안 보임 → 후보 버림'),
        edge('det', 'win'), edge('win', 'conf', '예'), edge('win', 'drop', '안 보이게 됨')])
    dot('fig09_lidar', '\n'.join([
        node('scan', '/robot_i/scan  (로봇마다 5 Hz, 광선 360개)', C_GZ),
        node('buf', 'on_scan: 바로 안 쓰고 쌓아 둠\nprocess_scans: 6대 odom이 그 스캔 시각을 넘을 때까지 기다림(최대 0.5초)\n'
             '— 스캔이 odom보다 먼저 오면 돌던 로봇의 옛 방향으로 점을 놓아 선반 점이 빈칸에 찍혔다(31.25)', C_ROS),
        node('pose', 'pose_at: 스캔 시각의 내 자세 + 다른 로봇 위치 (odom 기록 사이를 이음)', C_ROS),
        U, node('use', '로봇이 가진 칸이면 버림(장애물은 로봇 칸에 안 생김)', C_ROS), Cf,
        edge('scan', 'buf'), edge('buf', 'pose'), edge('pose', 'f1'), edge('f6', 'use'), edge('use', 'det')]),
        'rankdir=TB; nodesep=0.25; ranksep=0.3;')


# ───────────────────────── matplotlib 그림 ─────────────────────────
def draw_map(ax, rows, title=None):
    h, w = len(rows), len(rows[0])
    for y in range(h):
        for x in range(w):
            ax.add_patch(Rectangle((x - 0.5, y - 0.5), 1, 1, facecolor='#c98a3c' if rows[y][x] == '#' else 'white',
                                   edgecolor='#cccccc', lw=0.8))
    ax.set_xlim(-0.5, w - 0.5)
    ax.set_ylim(h - 0.5, -0.5)
    ax.set_xticks(range(w))
    ax.set_xticklabels([f'{x}열' for x in range(w)], fontsize=9)
    ax.set_yticks(range(h))
    ax.set_yticklabels([f'{y}행' for y in range(h)], fontsize=9)
    ax.xaxis.tick_top()
    ax.set_aspect('equal')
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    if title:
        ax.text(0.5, 1.07, title, transform=ax.transAxes, ha='center', va='bottom', fontsize=12)


def draw_path(ax, cells, color, off, lw=2.6, alpha=0.9, ls='-'):
    xs = [c[0] + off for c in cells]
    ys = [c[1] + off for c in cells]
    ax.plot(xs, ys, color=color, lw=lw, alpha=alpha, ls=ls, solid_capstyle='round', zorder=3)
    if len(cells) > 1 and cells[-1] != cells[-2]:
        ax.annotate('', xy=(xs[-1], ys[-1]), xytext=(xs[-2], ys[-2]),
                    arrowprops=dict(arrowstyle='-|>', color=color, lw=lw, alpha=alpha, mutation_scale=18), zorder=3)


def dedup(cells):
    out = []
    for c in cells:
        if not out or out[-1] != c:
            out.append(c)
    return out


def arrive(p):
    """도착 번호: 마지막 칸에 들어와 그대로 머무는 첫 번호"""
    k = len(p) - 1
    while k > 0 and p[k - 1] == p[-1]:
        k -= 1
    return k


def fig_map():
    sc = json.loads(SC.read_text())
    fig, ax = plt.subplots(figsize=(8.6, 8.4))
    draw_map(ax, sc['map'])
    offs = [-0.22, -0.13, -0.04, 0.05, 0.14, 0.23]
    for r in sc['robots']:
        i = r['id']
        draw_path(ax, dedup([(c[0], c[1]) for c in sc['initial_plan'][str(i)]]), ROBOT_C[i], offs[i], lw=2.4, alpha=0.8)
    for r in sc['robots']:
        i = r['id']
        sx, sy = r['start']
        gx, gy = r['goal']
        ax.add_patch(plt.Circle((sx, sy), 0.3, color=ROBOT_C[i], zorder=5))
        ax.text(sx, sy, f'S{i + 1}', ha='center', va='center', color='white', fontsize=10, weight='bold', zorder=6)
        ax.add_patch(Rectangle((gx - 0.32, gy - 0.32), 0.64, 0.64, facecolor='white', alpha=0.85, ec=ROBOT_C[i], lw=2.5, zorder=5))
        ax.text(gx, gy + 0.02, f'G{i + 1}', ha='center', va='center', color=ROBOT_C[i], fontsize=10, weight='bold', zorder=6)
    ox, oy = sc['obstacles'][0]['cell']
    ax.add_patch(Rectangle((ox - 0.4, oy - 0.4), 0.8, 0.8, facecolor='#e8262a', alpha=0.85, zorder=4))
    ax.text(ox, oy, 'X', ha='center', va='center', color='white', fontsize=14, weight='bold', zorder=6)
    hand = [plt.Line2D([], [], color=ROBOT_C[r['id']], lw=3,
                       label=f"robot_{r['id'] + 1}: {rc(r['start'])} → {rc(r['goal'])}, {r['max_linear']:.2f} m/s") for r in sc['robots']]
    hand += [Rectangle((0, 0), 1, 1, facecolor='#c98a3c', label='선반(#)'),
             Rectangle((0, 0), 1, 1, facecolor='#e8262a', label='장애물 5행6열 (2.0초에 생김)')]
    ax.legend(handles=hand, loc='upper center', bbox_to_anchor=(0.5, -0.01), ncol=2, fontsize=9, frameon=False)
    ax.text(0.5, 1.07, 'corridor10_r6_s2_ob1 — 출발(S)·목적지(G)와 처음 계획(initial_plan)\n'
            '장애물 칸 5행6열은 robot_1(번호 5)·robot_3(번호 8)·robot_5(번호 9)가 지나가는 칸',
            transform=ax.transAxes, ha='center', va='bottom', fontsize=12)
    fig.tight_layout()
    fig.savefig(HERE / 'fig05_scenario_map.png', dpi=130)
    plt.close(fig)


def load_run():
    rows = list(csv.DictReader(open(RUN / 'run.csv')))
    t0 = float(rows[0]['t'])
    for r in rows:
        r['rt'] = float(r['t']) - t0
    return rows


def fig_robot5(rows):
    """robot_5의 두 번째 동작(5행5열 → 6행5열): 방향과 속도. run.csv 위치에서 계산."""
    ex = json.loads((RUN / 'executive.json').read_text())
    a0 = next(a for a in ex['action_log'] if a['robot'] == 'robot_5' and a['plan_epoch'] == 0 and a['index'] == 0)['done_s']
    a1 = next(a for a in ex['action_log'] if a['robot'] == 'robot_5' and a['plan_epoch'] == 0 and a['index'] == 1)['done_s']
    r5 = [r for r in rows if r['robot'] == 'robot_5' and a0 - 0.5 <= r['rt'] <= a1 + 0.5]
    t = [r['rt'] for r in r5]
    yaw = [math.degrees(float(r['yaw'])) for r in r5]
    sp = [0.0]
    for p, q in zip(r5, r5[1:]):
        dt = q['rt'] - p['rt']
        sp.append(math.hypot(float(q['x']) - float(p['x']), float(q['y']) - float(p['y'])) / dt if dt > 0 else sp[-1])
    k = 3
    sps = [sum(sp[max(0, i - k):i + k + 1]) / len(sp[max(0, i - k):i + k + 1]) for i in range(len(sp))]
    t_drive = next(tt for tt, y in zip(t, yaw) if tt > a0 and y < -85)  # 방향 차이 5° 안 = 돌기 → 가기
    fig, (a1x, a2x) = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True)
    a1x.plot(t, yaw, color=ROBOT_C[4], lw=2.2)
    a1x.axhline(-90, color='#888888', ls=':', lw=1)
    a1x.set_ylabel('방향 (도)\n0 = 동, -90 = 남')
    a2x.plot(t, sps, color=ROBOT_C[4], lw=2.2)
    a2x.axhline(0.19, color='#888888', ls=':', lw=1)
    a2x.text(t[-1], 0.192, '최고 0.19 m/s', ha='right', va='bottom', fontsize=9, color='#666666')
    a2x.set_ylabel('직진 속도 (m/s)\n(위치 변화로 계산)')
    a2x.set_xlabel('실행 시작부터 초')
    for ax in (a1x, a2x):
        ax.axvspan(a0, t_drive, color='#ffcf8a', alpha=0.35, lw=0)
        ax.axvspan(t_drive, a1, color='#9ec5ff', alpha=0.3, lw=0)
        ax.axvline(a0, color='#333333', lw=1)
        ax.axvline(a1, color='#333333', lw=1)
        ax.grid(alpha=0.3)
    a1x.text((a0 + t_drive) / 2, -20, f'돌기 {t_drive - a0:.1f}초\n(오른쪽 90°)', ha='center', fontsize=10)
    a1x.text((t_drive + a1) / 2, -40, f'가기 {a1 - t_drive:.1f}초\n(남쪽으로 0.5 m)', ha='center', fontsize=10)
    a2x.annotate('남은 거리가 0.16 m보다 짧아지면\n1.2 × 남은 거리 < 0.19 → 감속\n(곧게 지나가기면 이 꼬리가 없음)',
                 xy=(a1 - 1.2, 0.08), xytext=(a1 - 4.6, 0.12), fontsize=9, arrowprops=dict(arrowstyle='->', color='#444444'))
    a1x.set_title(f'robot_5의 두 번째 동작 5행5열 → 6행5열: {a0:.2f}초 시작 → {a1:.2f}초 끝 (한 칸에 {a1 - a0:.1f}초)', fontsize=12)
    fig.tight_layout()
    fig.savefig(HERE / 'fig08_robot5_one_cell.png', dpi=130)
    plt.close(fig)


def fig_timeline(rows):
    ex = json.loads((RUN / 'executive.json').read_text())
    ob = ex['obstacles'][0]
    t_end = ex['makespan_s'] + 6
    names = [f'robot_{i}' for i in range(1, 7)]
    fig, ax = plt.subplots(figsize=(13, 5.8))
    for k, n in enumerate(names):
        rr = [r for r in rows if r['robot'] == n]
        start, cur = rr[0]['rt'], rr[0]['state']
        for p, q in zip(rr, rr[1:] + [None]):
            if q is None or q['state'] != cur:
                end = q['rt'] if q else p['rt']
                ax.barh(k, end - start, left=start, height=0.6, color=STATE_C.get(cur, '#cccccc'), edgecolor='white', lw=0.5)
                if q:
                    start, cur = q['rt'], q['state']
        fin = ex['robots'][n]['finish_s']
        ax.text(fin - 0.4, k, f'{fin:.1f}초 끝', va='center', ha='right', fontsize=9, color='white', weight='bold')
    ev = [(ob['spawn_s'], '상자 생성 2.0초', '#666666'),
          (ob['detect_s'], f"LiDAR 발견 {ob['detect_s']:.2f}초 ({ob['detected_by']})", '#b01e20'),
          (ob['confirm_s'], f"확정 {ob['confirm_s']:.2f}초 ({ob['bins_seen']}/{ob['bins_total']}칸)", '#b01e20'),
          (ob['replan_s'], f"재계획 {ob['replan_s']:.2f}초 (계산 {ob['compute_ms']:.2f} ms)", '#b01e20')]
    for i, (t, lab, col) in enumerate(ev):
        ax.axvline(t, color=col, lw=1.3, ls='--')
        ax.text(t + 0.3, -2.95 + 0.55 * i, lab, fontsize=9.5, va='center', color=col)
    ax.annotate('', xy=(ob['replan_s'], 5.62), xytext=(ob['confirm_s'], 5.62), arrowprops=dict(arrowstyle='<->', color='#6a2c91', lw=1.5))
    ax.text(ob['replan_s'] + 0.4, 5.62, f"확정 → 재계획 {ob['replan_s'] - ob['confirm_s']:.1f}초: 이동 중인 로봇이 칸 중심에 다 설 때까지 기다림",
            ha='left', va='center', fontsize=9.5, color='#6a2c91')
    ax.set_yticks(range(6))
    ax.set_yticklabels(names)
    ax.set_ylim(5.95, -3.3)
    ax.set_xlim(0, t_end)
    ax.set_xlabel('실행 시작부터 초')
    hand = [Rectangle((0, 0), 1, 1, color=STATE_C[s], label=f'{s} {STATE_KO[s]}') for s in ('MOVE', 'YIELD', 'STOP', 'DONE')]
    ax.legend(handles=hand, loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=4, fontsize=10, frameon=False)
    ax.set_title('로봇 상태 시간표 (run.csv) — 확정되면 새 동작을 멈추고, 가장 느린 robot_6이 선 뒤 재계획. robot_1은 긴 우회로 가장 늦게 끝남',
                 fontsize=12)
    ax.grid(axis='x', alpha=0.3)
    fig.tight_layout()
    fig.savefig(HERE / 'fig10_timeline.png', dpi=130)
    plt.close(fig)


def fig_replan():
    d = json.loads((RUN / 'replan_0.json').read_text())
    rows = d['map']
    ox, oy = d['new_obstacles'][0]
    changed = {0, 2, 4}
    fig, axes = plt.subplots(1, 2, figsize=(14, 8.2))
    for ax, key, title in ((axes[0], 'previous', '① 번호 다시 붙인 지금 길 (retime, 11.90초 = 새 0번)'),
                           (axes[1], 'result', '② 우리 방법 replan(): Tier 0 — robot_1·3·5만 다시, 나머지는 그대로')):
        draw_map(ax, rows, title)
        paths = d['previous_paths'] if key == 'previous' else d['result']['paths']
        for rid in sorted(paths, key=int):
            i = int(rid)
            cells = dedup([(c[0], c[1]) for c in paths[rid]])
            off = [-0.2, -0.12, -0.04, 0.04, 0.12, 0.2][i]
            if i in changed:
                draw_path(ax, cells, ROBOT_C[i], off, lw=3.0, alpha=0.95)
            else:
                draw_path(ax, cells, ROBOT_C[i], off, lw=1.4, alpha=0.45, ls='--')
            sx, sy = cells[0]
            ax.add_patch(plt.Circle((sx + off, sy + off), 0.2, color=ROBOT_C[i], zorder=5))
            ax.text(sx + off, sy + off, str(i + 1), ha='center', va='center', color='white', fontsize=9, weight='bold', zorder=6)
        ax.add_patch(Rectangle((ox - 0.4, oy - 0.4), 0.8, 0.8, facecolor='#e8262a', alpha=0.85, zorder=4))
        ax.text(ox, oy, 'X', ha='center', va='center', color='white', fontsize=14, weight='bold', zorder=6)
    lines = []
    for i in (0, 2, 4):
        a = [tuple(c[:2]) for c in d['previous_paths'][str(i)]]
        b = [tuple(c[:2]) for c in d['result']['paths'][str(i)]]
        lines.append(f'robot_{i + 1}: 도착 번호 {arrive(a)} → {arrive(b)}')
    hand = [plt.Line2D([], [], color=ROBOT_C[i], lw=3 if i in changed else 1.4, ls='-' if i in changed else '--',
                       label=f'robot_{i + 1}' + (' (다시 계획)' if i in changed else ' (고정)')) for i in range(6)]
    fig.legend(handles=hand, loc='lower center', ncol=6, fontsize=10, frameon=False)
    fig.text(0.5, 0.055, '   ·   '.join(lines) + '   (robot_1은 5행을 못 지나가 9열 → 9행 → 1열로 크게 돌아감)', ha='center', fontsize=10.5)
    fig.tight_layout(rect=(0, 0.08, 1, 0.96))
    fig.savefig(HERE / 'fig11_replan_paths.png', dpi=130)
    plt.close(fig)


if __name__ == '__main__':
    fig_overview()
    fig_layers()
    fig_calls()
    fig_topics()
    fig_adg()
    fig_follower()
    fig_lidar()
    fig_map()
    rows = load_run()
    fig_robot5(rows)
    fig_timeline(rows)
    fig_replan()
    print('그림 저장:', HERE)

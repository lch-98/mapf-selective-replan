"""시나리오 JSON대로 월드를 만들고, 로봇을 출발 칸에 띄운다 — 7-1 (docs/31 31.12, 31.19).

    ros2 launch mapf_gazebo scenario.launch.py scenario:=corridor10_r6_s1 gui:=true

- scenario: 파일 경로, 또는 패키지 scenarios/ 안의 이름(.json 생략 가능)
- 월드: grid_to_world.world_xml로 임시 폴더에 만들어 띄운다(손으로 고친 .world 없음 → 2D와 3D 지도가 항상 같음)
- 로봇: robot_{id+1}을 출발 칸 중심(grid.cell_center)에, 처음 이동 방향(start_yaw_deg)을 보게
- rviz:=true: RViz2 한 창(31.23), record:=<폴더>: 녹화(다시 보기는 replay.launch.py)
- followers:=true(기본): 로봇마다 cell_follower(돌고-가기 노드, 7-2)를 같이 띄운다
- lockstep:=true: Gazebo lockstep — 센서 갱신 주기를 정확히 지킴(LiDAR 스캔 빠짐 막기, docs/34 34.6.7-1). 기본 false
- debug_no_flip:=true 는 변이 검사용: 세로를 안 뒤집은 "틀린" 월드를 띄워 check_7_1이 잡는지 본다(기본 false)
"""
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mapf_gazebo import scenario_io
from mapf_gazebo.grid import cell_center
from mapf_gazebo.scenario_tools.grid_to_world import world_xml
from launch.actions import ExecuteProcess

from mapf_gazebo.rviz_config import make_rviz
from mapf_gazebo.spawn import robot_actions, world_odom_tf


def _setup(context):
    sc = scenario_io.load(LaunchConfiguration('scenario').perform(context))
    flip = LaunchConfiguration('debug_no_flip').perform(context).lower() != 'true'
    world_path = os.path.join(tempfile.mkdtemp(prefix='mapf_world_'), sc['name'] + '.world')
    with open(world_path, 'w') as f:
        f.write(world_xml(sc, flip_y=flip))

    # Gazebo가 /clock을 내보내는 빈도(기본 10 Hz). 낮으면 20 Hz 제어·기록 타이머가 같은 시뮬레이터 시각에 두 번씩 돈다(31.22).
    params_path = os.path.join(os.path.dirname(world_path), 'gazebo_params.yaml')
    with open(params_path, 'w') as f:
        f.write(f"gazebo:\n  ros__parameters:\n    publish_rate: {float(LaunchConfiguration('clock_hz').perform(context))}\n")

    gazebo_ros = get_package_share_directory('gazebo_ros')
    gz_args = {'world': world_path, 'params_file': params_path}
    # lockstep(34.6.7-1): 꺼짐이면 아무것도 안 넘겨 예전과 똑같은 gzserver 명령이 된다
    if LaunchConfiguration('lockstep').perform(context).lower() == 'true':
        gz_args['lockstep'] = 'true'
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments=gz_args.items())]
    if LaunchConfiguration('gui').perform(context).lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py'))))

    h, cell = len(sc['map']), sc['cell_size']
    poses = []
    for r in sc['robots']:
        x, y = cell_center(r['start'][0], r['start'][1], h, cell)
        poses.append((r['name'], x, y, math.radians(r['start_yaw_deg'])))
    delay = float(LaunchConfiguration('spawn_delay').perform(context))
    actions += robot_actions(poses, delay)
    # 로봇마다 cell_follower(돌고-가기, 31.7) — 로봇별 최고 속도는 시나리오 JSON 값(31.13 D11)
    robust_estop = LaunchConfiguration('robust_estop').perform(context).lower() == 'true'
    if LaunchConfiguration('followers').perform(context).lower() == 'true':
        for r in sc['robots']:
            actions.append(Node(package='mapf_ros', executable='cell_follower', namespace=r['name'], output='log',
                                parameters=[{'use_sim_time': True, 'max_linear': float(r['max_linear']),
                                             'max_angular': float(r['max_angular']),
                                             'estop_distance': float(LaunchConfiguration('estop_distance').perform(context)),
                                             'estop_path_aware': robust_estop,
                                             'estop_min_points': 2 if robust_estop else 1}]))
    names = [r['name'] for r in sc['robots']]
    actions += world_odom_tf(names)
    # RViz2 한 창(31.23): 로봇 모델·LiDAR·실행기 마커(상태). Gazebo 화면 없이 이것만 봐도 됨
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        rviz_path = os.path.join(os.path.dirname(world_path), 'mapf.rviz')
        with open(rviz_path, 'w') as f:
            f.write(make_rviz(names, len(sc['map'][0]) * cell, h * cell))
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_path], output='log',
                            parameters=[{'use_sim_time': True}]))
    # 녹화(다시 보기용): record:=<폴더>
    rec = LaunchConfiguration('record').perform(context)
    if rec:
        topics = ['/clock', '/tf', '/tf_static', '/mapf/markers']
        for n in names:
            topics += [f'/{n}/scan', f'/{n}/joint_states', f'/{n}/odom']
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', rec] + topics, output='log'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='corridor10_r6_s1'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('spawn_delay', default_value='0.5'),
        DeclareLaunchArgument('followers', default_value='true', description='로봇마다 cell_follower 노드(7-2)'),
        DeclareLaunchArgument('clock_hz', default_value='100.0', description='Gazebo /clock 빈도(Hz)'),
        DeclareLaunchArgument('rviz', default_value='false', description='true면 RViz2 한 창(로봇·LiDAR·상태 표시)'),
        DeclareLaunchArgument('record', default_value='', description='폴더 이름을 주면 ros2 bag으로 녹화(다시 보기: replay.launch.py)'),
        DeclareLaunchArgument('estop_distance', default_value='0.25', description='비상 정지 거리(m). 0이면 끔 — 변이 검사용, 실험에 쓰지 말 것'),
        DeclareLaunchArgument('robust_estop', default_value='false',
                              description='비상 정지 v2(31.24 보충): 앞으로 갈 거리 안의 물체만 + 광선 2개 이상'),
        DeclareLaunchArgument('lockstep', default_value='false',
                              description='Gazebo lockstep: 센서 갱신 주기를 정확히 지킴(LiDAR 스캔 빠짐 막기, docs/34 34.6.7-1)'),
        DeclareLaunchArgument('debug_no_flip', default_value='false', description='변이 검사용(틀린 월드). 실험에 쓰지 말 것'),
        OpaqueFunction(function=_setup),
    ])

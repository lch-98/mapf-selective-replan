# 33. 3D 동작 원리 — 시나리오 하나를 처음부터 끝까지 따라가기 (2026-12-01)

> 사용자 요청: "한 시나리오를 통해 코드가 어떻게 계획되고 실행되는지 전부, 매우 자세하고 쉽게. 자세한 흐름과 파일 연관도."
> 31장(설계)·32장(결과)은 단계별로 쓰여 있어 "한 번의 실행이 어느 파일의 어느 함수를 어떤 순서로 지나가는지"가 한눈에 안 보인다. 이 장은 **실제 실행 기록 하나**를
> 시간 순서로 따라가며 그 길을 모두 보여 준다. 숫자는 모두 기록에서 꺼낸 실제 값이다.

**따라갈 실행**: 7-6 본 실험의 `corridor10_r6_s2_ob1`, 우리 방법(`ours`), 7-6 설정(곧게 지나가기 + 비상 정지 v2 + LiDAR 발견, T_wait 3초, d_detect 2 m).
기록: [ros2/results/7_6/base/corridor10_r6_s2_ob1_ours/](../ros2/results/7_6/base/corridor10_r6_s2_ob1_ours/) — `executive.json`, `run.csv`, `replan_0.json`, `summary.json`(녹화 `bag/`은 이 컴퓨터에만).
RViz로 다시 보기(`ros2/`에서): 터미널 1 `ros2 launch mapf_gazebo replay.launch.py scenario:=corridor10_r6_s2_ob1`,
터미널 2 `ros2 bag play results/7_6/base/corridor10_r6_s2_ob1_ours/bag`(스페이스 = 멈춤/계속).

**좌표 읽는 법(CLAUDE.md)**: 말은 "5행 6열"(행 먼저). 코드·JSON은 `[x, y]` = **[열, 행]**이라 거꾸로다. 이 장에서 JSON을 옮길 때는 모두 "행·열"로 바꿔 적는다.

---

## 33.0 한 장 요약

```
[A 준비: 한 번만]  make_scenario ──(코어 plan())──▶ 시나리오 JSON(지도, 로봇, initial_plan) ──add_obstacle──▶ ..._ob1.json(장애물 칸·시각)
                                                                                                       │
[B 띄우기]         scenario.launch.py: JSON → 월드 파일 → Gazebo, 로봇 6대 생성, 로봇마다 cell_follower, RViz        │
                                                                                                       │
[C 실행]           mapf_executive: JSON 읽기 → 계획 검사 → ADG(순서 약속) → 20 Hz로 "약속이 지켜진 동작"만 내줌 ◀──┘
                        │  ▲                              │
              "가라"(action)│  │"끝"(status)            LiDAR 점 → 장애물 칸 → 발견(보류) → T_wait → 확정
                        ▼  │                              │
                   cell_follower ×6: follow_step → 가속 제한 → 비상 정지 → cmd_vel → Gazebo 바퀴
                                                          ▼
                                       이동 중인 로봇이 다 서면: 번호 다시 붙이기(retime) → 코어 replan() → 검사 → 새 ADG → 다시 C
[D 채점]           run_7_3: executive.json + analyze_run(run.csv) → 11개 검사 → summary.json
```

한 문장으로: **계획은 미리 만들어 JSON에 저장하고, 실행 중에는 "시간표"가 아니라 "순서 약속"만 지키며 로봇을 움직이고, 장애물이 확정되면 모두 칸 중심에
세운 뒤 지금 모습을 새 시간표로 옮겨 적어(번호 다시 붙이기) 2D와 똑같은 코어 엔진으로 다시 계획한다.**

---

## 33.1 파일 연관도

### 층 세 개

```
mapf-selective-replan/
├─ core/                    ① 코어(2D 연구 코드 그대로). PrioritizedPlanner = PP + 시공간 A*, plan(), replan(), full_replan()
├─ bindings/ → build/bindings/mapf_py*.so    ①을 파이썬에서 부르는 모듈(mapf_py). 시나리오 만들 때·2D 확인할 때 씀
└─ ros2/
   ├─ mapf_exec/            ② 실행 계산 라이브러리(ROS 모름, 입출력 없음, 시간은 남이 알려 줌) + gtest
   ├─ mapf_ros_msgs/        메시지 2개: ActionCommand(가라), ActionStatus(끝/비상 정지/취소됨)
   ├─ mapf_ros/             ③ ROS 노드 2개: mapf_executive(관제탑, 1개), cell_follower(운전기사, 로봇마다)
   └─ mapf_gazebo/          파이썬: 시나리오 만들기·launch·실행·분석 도구, 시나리오 JSON
```

### 누가 누구를 부르나

```
                         ┌──────────────── core/ (C++) ────────────────┐
                         │ PrioritizedPlanner.plan / replan / full_replan│
                         └───▲──────────────────────────────▲───────────┘
            pybind(mapf_py)  │                              │ C++ 링크 (mapf_ros/CMakeLists.txt: add_subdirectory(../../core))
                             │                              │
 mapf_gazebo/scenario_tools/ │                              │
   make_scenario.py ─────────┘ plan()                       │
   add_obstacle.py   (JSON만 읽고 씀)                        │
        │ 시나리오 JSON (mapf_gazebo/scenarios/*.json)        │
        ▼                                                   │
 launch/scenario.launch.py ── grid_to_world.world_xml ─▶ Gazebo(gzserver)
        │                ── spawn.robot_actions ─────▶ TurtleBot3 ×6 (/robot_i/odom, scan, cmd_vel, bumper_states)
        │                ── cell_follower ×6 (mapf_ros)
        │                ── rviz_config.make_rviz ───▶ RViz2
        ▼
 runs/run_batch.py ── launch를 띄움 → runs/run_7_3.py ── subprocess ─▶ mapf_executive (mapf_ros) ──▶ core replan()
                                          │                                  │
                                          │                                  └─ mapf_exec: plan_check, Adg, retime,
                                          │                                     unknown_cells, ObstacleConfirmer, geometry
                                          └─ subprocess ─▶ analyze_run (mapf_exec/tools) : run.csv 채점

 cell_follower ─▶ mapf_exec: follow_step, continues_straight, segment_length
 analysis/check_replan_input.py ─ replan_<n>.json을 mapf_py(①)로 다시 풀어 3D와 같은지 확인
```

### 토픽(실제 코드 기준)

| 토픽/서비스 | 보내는 쪽 → 받는 쪽 | 내용 |
|---|---|---|
| `/robot_i/mapf/action` | executive → follower | `ActionCommand`: MOVE(출발·목표 칸 중심, 월드 m) / WAIT(초) / CANCEL(미리 보낸 동작 취소) |
| `/robot_i/mapf/status` | follower → executive | `ActionStatus`: ACTIVE / DONE(+도착 오차) / ESTOP / CANCELED |
| `/robot_i/cmd_vel` | follower → Gazebo | 바퀴 명령(선속도 v, 각속도 w) |
| `/robot_i/odom` | Gazebo → follower, executive | 위치·방향(Gazebo에서는 월드 좌표 정답, 31.18) |
| `/robot_i/scan` | Gazebo → follower(비상 정지), executive(장애물 발견) | LiDAR 360개 광선, 5 Hz |
| `/robot_i/bumper_states` | Gazebo → executive | 몸이 무언가에 닿음(접촉 = 실패) |
| `/spawn_entity`(서비스) | executive → Gazebo | 정해진 시각에 장애물 상자 생성 |
| `/mapf/markers` | executive → RViz | 선반, 장애물, 가진 칸, 남은 경로, 상태 원판·글자 |
| `/clock` | Gazebo → 모두 | 시뮬레이터 시계 100 Hz(모든 노드가 `use_sim_time`) |

---

## 33.2 예시 시나리오 — `corridor10_r6_s2_ob1`

10×10 "좁은 통로" 지도, 로봇 6대, 장애물 1개. 칸 크기 0.5 m → 바닥 5 m × 5 m.

```
        0열 1열 2열 3열 4열 5열 6열 7열 8열 9열
 0행     .   .   .   .   .  S4   .   .   .  S2
 1행     .  G1   .  S3  G6   .   .   .   .   .
 2행     .   .   #   #   #   .   #   #   #  S6
 3행     .   .   #   #   #   .   #   #   #   .
 4행     .   .   #   #   #   .   #   #   #   .
 5행     .   .   .   .  S5  G5   X   .  G3   .        X = 장애물(2.0초에 생김)
 6행     .   .   #   #   #   .   #   #   #  G4
 7행     .   .   #   #   #   .   #   #   #  S1
 8행     .   .   #   #   #  G2   #   #   #   .
 9행     .   .   .   .   .   .   .   .   .   .
   # = 선반(지나갈 수 없음), Sk = robot_k 출발, Gk = robot_k 목적지
```

| 로봇(코드 id) | 출발 | 목적지 | 처음 방향 | 최고 선속도 / 각속도 |
|---|---|---|---|---|
| robot_1 (0) | 7행 9열 | 1행 1열 | 북 | 0.20 m/s / 1.24 rad/s |
| robot_2 (1) | 0행 9열 | 8행 5열 | 서 | 0.22 / 1.38 |
| robot_3 (2) | 1행 3열 | 5행 8열 | 동 | 0.22 / 1.38 |
| robot_4 (3) | 0행 5열 | 6행 9열 | 동 | **0.15** / 1.48 |
| robot_5 (4) | 5행 4열 | 5행 5열 | 동 | 0.19 / 1.12 |
| robot_6 (5) | 2행 9열 | 1행 4열 | 북 | **0.14** / 0.81 |

로봇마다 속도가 다르다(31.13 D11: 0.12~0.22 m/s에서 무작위). **그래서 시간표대로는 못 움직이고, 순서 약속(ADG)이 필요하다**(33.5).

---

## 33.3 [A] 시나리오 만들기 — 실행 전에 한 번

### A-1. `make_scenario` — 지도, 로봇 배치, 처음 계획
[scenario_tools/make_scenario.py](../ros2/mapf_gazebo/mapf_gazebo/scenario_tools/make_scenario.py)

```
ros2 run mapf_gazebo make_scenario --map corridor --size 10 --robots 6 --seed 2 --out corridor10_r6_s2.json
```

1. **지도**: `grid.make_map_rows("corridor", 10)` — 2D 벤치마크와 같은 규칙으로 위 그림의 문자열 10줄을 만든다.
2. **배치**: 빈칸 목록을 시드(`"2-place"`)로 섞어 앞에서 6개를 출발, 따로 섞어 6개를 목적지로. 출발끼리·목적지끼리 겹치지 않는다.
3. **처음 계획**: `mapf_py.PrioritizedPlanner(m).plan(agents)` — **2D에서 쓰는 C++ 코어를 파이썬으로 부른다**. 실패하면 배치를 다시 뽑는다(이 시나리오는 1번 만에 성공).
4. **로봇 성질**: 시드(`"2-robot"`)로 최고 속도·각속도, 작업 시간 흔들림 배율을 뽑는다.
5. **처음 방향**: 처음 계획의 첫 이동 방향을 보게(robot_1은 첫 이동이 위쪽이라 "북").
6. JSON 저장. 가장 중요한 칸은 `initial_plan`: 로봇마다 `[열, 행, 번호]` 목록.

예: robot_1의 `initial_plan`(행·열로 바꿈, 괄호 안은 계획 번호):
```
7행9열(0) → 6행9열(1) → 5행9열(2) → 5행8열(3) → 5행7열(4) → 5행6열(5) → 5행5열(6) → 5행4열(7)
 → 5행3열(8) → 5행2열(9) → 5행1열(10) → 4행1열(11) → 3행1열(12) → 2행1열(13) → 1행1열(14)
```
**계획 번호는 초가 아니다.** "몇 번째 칸인지"를 뜻하는 추상적인 스텝이다. 실제 초로 바꾸는 일은 없다(작업 시간 환산에만 `dt_nom_s` 3.5초를 씀).
그래서 실행 중에는 처음 계획을 다시 만들지 않고(31.6 "실행 중 plan()을 부르지 않음"), 저장된 이 칸 순서를 그대로 쓴다.

### A-2. `add_obstacle` — 장애물 칸 고르기
[scenario_tools/add_obstacle.py](../ros2/mapf_gazebo/mapf_gazebo/scenario_tools/add_obstacle.py) `pick()`

규칙(2D의 "길 위 장애물"과 같은 뜻, 31.5):
- 처음 계획에서 누군가 지나가는 칸, 단 **어느 로봇의 출발·목적지 칸도 아님**
- 그 칸에 처음 들어오는 번호가 **3 이상**(생길 때 로봇이 그 칸에 있지 않게)
- 그중 **지나가는 로봇이 가장 많은 칸**

5행 6열은 robot_1(번호 5), robot_3(번호 8), robot_5(번호 9) **세 대**가 지나간다 → 선택. 생성 시각 2.0초. 결과는 `obstacles: [{"cell": [6, 5], "spawn_time_s": 2.0}]`.

> 장애물이 "언제·어디에 생기는지"는 시나리오가 정하지만, **실행기는 그것을 미리 알고 이용하지 않는다**. 상자를 Gazebo에 놓는 일만 하고,
> 발견은 LiDAR 점으로만 한다(LiDAR 모드). 시나리오에 없는 칸이 확정되면 "오탐"으로 세고 그래도 재계획한다.

---

## 33.4 [B] 띄우기 — `scenario.launch.py`

[launch/scenario.launch.py](../ros2/mapf_gazebo/launch/scenario.launch.py) `_setup()`. 7-6에서는 `run_batch`가 이 launch를 새 프로세스 그룹으로 띄우고 8초 기다린다.

1. **JSON 읽기**: `scenario_io.load` — 이름만 주면 패키지의 `scenarios/`에서 찾는다.
2. **월드 파일 만들기**: `grid_to_world.world_xml(sc)` — `#` 칸마다 칸을 꽉 채우는 상자(0.5 × 0.5 × 높이 0.5 m), 바깥 테두리 벽, 바닥, 해.
   임시 폴더에 쓰고 Gazebo(gzserver)에 넘긴다. **손으로 만든 .world가 없어서 2D 지도와 3D 월드가 항상 같다.**
3. **시계**: Gazebo가 `/clock`을 100 Hz로 내보내게(기본 10 Hz면 20 Hz 제어가 같은 시각에 두 번 돌았다, 31.22).
4. **로봇 6대 생성**: `spawn.robot_actions` — TurtleBot3 모델 파일을 고쳐(네임스페이스 `robot_i`, 프레임 이름, **접촉 센서** 추가) 출발 칸 중심에 놓는다.
   칸 → 미터는 한 곳(`grid.cell_center`)에서만:
   ```
   x = 열 × 0.5 + 0.25          y = (10 − 1 − 행) × 0.5 + 0.25      ← 행은 위→아래, 월드 y는 아래→위라 뒤집음
   robot_1 출발 7행 9열 → x = 4.75, y = 1.25 m        장애물 5행 6열 → x = 3.25, y = 2.25 m
   ```
5. **로봇마다 `cell_follower`**: 그 로봇의 최고 속도·각속도를 파라미터로. 7-6은 `robust_estop:=true`라 비상 정지 v2.
6. **고정 TF** world → robot_i/odom(Gazebo의 odom이 월드 좌표 그대로라 항등), **RViz2**, 녹화(`record`).

이때 follower 6개는 떠 있지만 할 일이 없어 `cmd_vel`도 안 보낸다. **실행기가 아직 없다.**

---

## 33.5 [C] 실행기 시작 — 계획 읽기, 검사, 순서 약속(ADG)

`run_batch` → `run_7_3`(= `run_7_4`) → `ros2 run mapf_ros mapf_executive -p scenario:=... -p method:=ours -p pass_through:=true -p detection:=lidar ...`
코드: [mapf_ros/src/mapf_executive.cpp](../ros2/mapf_ros/src/mapf_executive.cpp)

### C-1. 생성자(한 번)
1. JSON에서 지도, 로봇(목적지, 작업 스텝, 흔들림 배율), `initial_plan`, 장애물(칸, 시각)을 읽는다.
   번호가 0부터 1씩이 아니면 거부한다.
2. **계획 검사 (가)** `mapf_exec::check_plan(rows, paths)` — 코어와 **따로 짠** 검사기로 다음을 확인한다.
   빈 경로, 격자 밖, 선반 칸, 한 번에 두 칸 이상, 같은 번호에 같은 칸, 맞바꾸기.
   하나라도 걸리면 실행하지 않는다(코어가 틀려도 여기서 잡히게).
3. **ADG 만들기** `set_plan()` → `mapf_exec::Adg` (33.5 C-2).
4. 로봇마다 토픽을 연결한다(33.1 표), 장애물 상자용 `/spawn_entity` 클라이언트, `run.csv`·`map.txt`를 연다.
5. **20 Hz 타이머** `tick()` 시작(시뮬레이터 시계).

### C-2. ADG — 시간표를 "순서 약속"으로 바꾸기
[mapf_exec/adg.hpp](../ros2/mapf_exec/include/mapf_exec/adg.hpp)

**왜 필요한가**: 계획은 "robot_4가 번호 1에 0행 6열을 떠나고, robot_2가 번호 2에 0행 6열로 들어간다"는 **시간표**다.
그런데 robot_4는 0.15 m/s, robot_2는 0.22 m/s다. 시간표의 순간을 실제 초로 맞추려 하면 빠른 robot_2가 먼저 와서 부딪힌다.
그래서 시각은 버리고 **"robot_2의 0행 6열 들어가기는 robot_4의 0행 6열 떠나기가 끝난 뒤에"라는 순서만** 남긴다.
이 순서만 지키면 속도가 아무리 달라도 같은 칸에 두 몸이 동시에 있을 수 없다.

**만드는 규칙**:
1. **동작 목록**: 로봇마다 칸이 바뀌는 순간만 이동 동작으로 만든다. 제자리 대기는 버린다(기다림은 약속이 만들어 준다).
   목적지 작업은 작업 동작 하나로 만든다.
   예: robot_5 계획 `5행4열(0) → 5행5열(1~5) → 6행5열(6~7) → 5행5열(8) → 5행6열(9) → 5행5열(10)`
   → 동작 5개: `#0 5행4열→5행5열(plan_t 0)`, `#1 5행5열→6행5열(5)`, `#2 6행5열→5행5열(7)`, `#3 5행5열→5행6열(8)`, `#4 5행6열→5행5열(9)`.
   `plan_t` = 그 이동을 시작하는 계획 번호.
2. **같은 로봇**: 동작 순서대로.
3. **로봇 사이 약속(화살표)**: 동작 a가 칸 c를 **떠나고**, 다른 로봇의 동작 b가 c로 **들어오며**, `a.plan_t ≤ b.plan_t`이면 a → b.
   "b는 a가 끝난 뒤(= 앞 로봇이 다음 칸 중심에 도착한 뒤)에 시작".

**0행에서 생기는 약속 줄(실제 계획)**:
```
robot_4: 0행5열 → 0행6열 → 1행6열 ...            robot_2: 0행9열 → 0행8열 → 0행7열 → 0행6열 → 0행5열 → 1행5열 ...
robot_6: 2행9열 → 1행9열 → 1행8열 → 0행8열 → 0행7열 → 0행6열 → 0행5열 → 0행4열 → 1행4열

  robot_4 "0행5열 떠남"(t0)      ──▶ robot_2 "0행5열 들어감"(t3)
  robot_4 "0행6열 떠남"(t1)      ──▶ robot_2 "0행6열 들어감"(t2)
  robot_2 "0행6열 떠남"(t3)      ──▶ robot_6 "0행6열 들어감"(t4)
  robot_2 "0행5열 떠남"(t4)      ──▶ robot_6 "0행5열 들어감"(t5)      ... (0행8열·0행7열도 같은 식)
```
세 로봇이 같은 줄을 기차처럼 따라가는 장면이다. 이 처음 계획에서 로봇 사이 약속은 모두 **37개**다(같은 규칙으로 센 값).
재계획 뒤 새 ADG에는 20개가 생겼다(`executive.json`의 `cross_edges`는 끝날 때의 ADG 값이라 20).

**교착이 없는 이유**: 계획이 충돌 없음(검사 (가) 통과)이면 화살표가 늘 "계획상 먼저 → 나중"이라 고리가 생기지 않는다.

### C-3. 시작 조건
`tick()`은 `ready()`가 참이 될 때까지 기다린다. 조건은 **6대 모두 odom이 오고, 6대 모두 follower가 `mapf/action`을 구독 중**이어야 한다.
참이 되는 순간이 **t = 0**이다(이 장의 모든 초는 여기서부터).

### C-4. 매 틱(20 Hz)에 하는 일 — `tick()`
```
1. update_obstacles()       상자 생성 시각이면 Gazebo에 놓기 / LiDAR 스캔 처리 → 발견·확정 사건
2. cancel_into_obstacles()  미리 보낸 동작이 발견된 장애물 칸으로 가거나, 재계획 대기 중이면 CANCEL
3. 재계획 대기 중이고 이동 중인 로봇이 없으면 → do_replan()
4. release_ready()          약속이 다 지켜진 동작을 follower에게 보냄 (+ 곧게 지나가기: 같은 방향 다음 동작 미리)
5. update_states()          로봇 상태: MOVE / WORK / YIELD(약속 때문에 기다림) / HOLD(장애물 앞 보류) / STOP(재계획 대기) / DONE / ESTOP
6. log_row()                run.csv 한 줄(로봇마다: 위치, 가진 칸, 구간, 상태, 누구를 기다리는지)
7. publish_markers()        2틱마다 RViz 마커
8. 모두 끝났나? → stop(true) / 30분 넘음 → stop(false)
```

### C-5. 동작 내주기 — `release_ready()`
`adg_->releasable()`이 "같은 로봇의 앞 동작이 끝났고, 그 로봇이 하는 동작이 없고, 들어오는 화살표가 모두 끝난 동작"을 돌려준다. 그중
- 재계획 대기 중이면 하나도 안 내준다,
- 그 동작이 **발견된 장애물 칸으로 들어가면 안 내준다**(= HOLD, 보류),
- 나머지는 `ActionCommand`로 보낸다.

  ```
  seq = 로봇마다 0부터 늘어나는 번호(재계획 뒤에도 계속 늘어남 — follower는 더 큰 seq만 받음)
  kind = MOVE,  cell_x/cell_y = 목표 칸(기록용),  from_x/from_y = 출발 칸 중심(m),  target_x/target_y = 목표 칸 중심(m)
  (작업이면 kind = WAIT, duration_s = 작업 스텝 × 3.5초 × 흔들림 배율)
  ```

**곧게 지나가기**(`pass_through`, 31.24): 이어서 이동 중인 로봇마다 `adg_->straight_next(id)`를 묻는다. 조건은 셋이다.
지금 하는 이동의 바로 다음 동작이 ① 이동이고, ② **같은 방향**이고, ③ **그 약속이 이미 다 지켜졌으면** 미리 보낸다(한 칸 앞까지만).

t = 0에 6대 모두 첫 동작을 받는다(첫 동작에 걸린 약속이 없음). 곧은 길이 이어지는 robot_1(7행9열→6행9열→5행9열, 북쪽 직진),
robot_2(0행9열→0행8열→0행7열, 서쪽), robot_3(1행3열→1행4열→1행5열, 동쪽)은 **두 번째 동작도 바로 미리 받는다**.

---

## 33.6 [C] 로봇 한 대가 움직이는 원리 — `cell_follower` + `follow_step`

### 6-1. follower가 동작을 받으면 — `on_action()`
[mapf_ros/src/cell_follower.cpp](../ros2/mapf_ros/src/cell_follower.cpp)
- CANCEL이면: 줄 서 있던(아직 시작 안 한) 그 seq를 버리고 CANCELED로 답한다. 이미 시작했으면 무시한다.
- 이미 받은 seq 이하면 무시한다.
- 하는 중인 동작이 있으면 **다음 차례(`next_`, 하나)**로 줄 세운다. 없으면 바로 시작해 **ACTIVE**를 보낸다.

### 6-2. 20 Hz마다 — `tick()`
```
odom 위치 ─▶ follow_step(위치, 구간, 단계, 로봇 성질, carry) ─▶ (v, w, 단계)
                                                   │
   단계가 Done → DONE 보고(도착 오차 포함) → 줄 선 다음 동작이 있으면 시작(곧게 이어지면 같은 틱에 바로)
   단계가 Drive이고 정면이 막힘(front_blocked) → ESTOP 보고, 줄 선 동작 버림
   그 밖 → 가속 제한(직진 0.5 m/s², 회전 3 rad/s²) → cmd_vel
할 동작이 없으면 cmd_vel을 안 보냄(멈춘 직후 0을 한 번만) — 사람이 teleop으로 움직일 때 싸우지 않게
```

### 6-3. `follow_step` — 계산 규칙
[mapf_exec/src/follower_control.cpp:33](../ros2/mapf_exec/src/follower_control.cpp#L33). 먼저 `segment_error`가 세 값을 잰다.
- **along**: 목표 칸 중심까지 길 방향으로 남은 거리(지나치면 음수)
- **cross**: 중심선에서 옆으로 벗어난 거리(왼쪽 +)
- **heading**: 길 방향 − 로봇 방향

| 단계 | 조건 | v(직진) | w(회전) |
|---|---|---|---|
| 돌기(Rotate) | \|heading\| > 5° | 0 | 2 × \|heading\|을 0.15~최고 각속도로 자르고, 부호는 heading 쪽 |
| 가기(Drive) | 방향이 맞음 | 1.2 × (along + carry)를 0.03~최고 속도로 자름 | 2 × heading − 4 × cross (최고 각속도로 자름) |
| 끝(Done) | along ≤ 0.5 cm (지나가기면 along ≤ 0) | 0 | 0 |

가는 중에 30° 넘게 틀어지면 다시 돌기로 돌아간다. **칸 중심에서만 돌고 중심선 위로만 가므로** 몸이 "가진 칸"(지금 칸 + 다음 칸) 밖으로 안 나간다(31.4 (다)).
회전할 때 몸이 쓸고 가는 원은 반지름 0.139 m라 칸 절반 0.25 m 안에 들어간다.

### 6-4. 실제 예 ① — robot_5의 두 번째 동작 "5행5열 → 6행5열"(오른쪽으로 꺾어 남쪽)
- 4.12초: robot_5가 첫 동작(5행4열→5행5열, 동쪽 직진)을 끝냄. 도착 오차 0.38 cm. DONE을 보냄.
  실행기는 `adg_->done()` 처리 후, 같은 틱의 `release_ready()`에서 두 번째 동작을 보냄.
  이 동작은 6행5열로 들어가는데, 그 칸을 먼저 떠나야 하는 로봇이 없어 약속이 없다.
- **돌기**: 로봇은 동쪽(0°), 길은 남쪽(−90°) → heading = −1.571 rad. w = 2 × 1.571 = 3.14 → 최고 1.12로 잘림 → **−1.12 rad/s(오른쪽)**.
  회전 가속 제한 3 rad/s²라 0.37초에 최고 각속도. heading이 32°보다 작아지면 2 × |heading|이 1.12보다 작아져 저절로 느려지고, 5° 안에 들어오면 가기로 바뀐다.
- **가기**: along = 0.5 → v = 1.2 × 0.5 = 0.6 → **0.19 m/s**(최고)로 잘림. 직진 가속 제한 0.5 m/s²라 0.38초 걸려 도달.
  along이 0.158 m보다 작아지면 1.2 × along < 0.19라 **감속**이 시작된다. 남은 거리에 비례해 줄어 끝에서는 최소 0.03 m/s.
- 10.22초: along ≤ 0.5 cm → 끝. 도착 오차 0.50 cm. **한 칸에 6.1초**(돌기 약 1.8초 + 직진 + 끝 감속).

  이것이 칸마다 서면 느린 이유다. 감속 꼬리가 길다.

### 6-5. 실제 예 ② — robot_1의 곧게 지나가기 "7행9열 → 6행9열 → 5행9열"
- t = 0: robot_1이 `#0 7행9열→6행9열`을 받아 시작. 같은 틱에 실행기가 `#1 6행9열→5행9열`(같은 북쪽, 약속 없음)을 미리 보냄 → follower의 다음 차례.
- follower의 `carry()`: 다음 차례가 곧게 이어지므로 carry = 0.5 m. follow_step의 v = 1.2 × (along + 0.5)라 **6행9열 중심 앞에서 감속하지 않는다.**
- 2.77초: along ≤ 0(중심을 지남) → `#0` DONE(중심에서 0.58 cm 지난 곳). **같은 틱에 `#1`을 돌기 없이 이어 감.**
  실행기는 DONE을 받자 "미리 보낸 `#1`이 이미 시작됐다"로 바꿔 적는다(`passes`). 기록 `passed_through: true`.
- 6.52초: `#1` 끝. 다음(5행9열→5행8열)은 서쪽으로 꺾는 동작이라 미리 안 보냄 → 여기서는 선다.
- 이 실행 전체에서 이동 68번 중 **38번**이 칸 중심에서 서지 않고 지나갔다.

**안전이 그대로인 이유**: 미리 보내는 조건(약속이 이미 다 지켜짐)이 원래 "들어가도 된다"는 조건과 같다. 다른 로봇에게 나가는 "떠났다"(DONE)도
여전히 "다음 칸 중심에 왔을 때"다. **들어가는 시각만 당겨진다.**

### 6-6. 비상 정지(안전의 마지막 겹)
follower는 직진(Drive) 중에만 LiDAR 정면 ±30°를 본다.
- 7-6 설정(v2): 기준 거리 = min(0.25 m, 앞으로 더 갈 거리 + 센서→몸 앞 0.089 m + 여유 0.10 m). 그 안에 광선이 **2개 이상**이면 바로 서고 ESTOP을 보낸다.
- 실행기는 ESTOP을 받으면 **실행 전체를 실패로 끝낸다**(31.4: 비상 정지가 걸렸다는 것 = 앞의 두 겹이 뚫렸다는 뜻).
- 이 실행에서는 0번.

---

## 33.7 [C] 실행 중 — 누가 누구를 기다리나

`update_states()`가 매 틱 로봇마다 상태를 정한다. 판단은 위에서부터 차례로 한다.
1. 비상 정지면 ESTOP
2. 작업 중이면 WORK
3. 이동 동작을 하는 중이면 MOVE
4. 남은 동작이 없으면 DONE
5. 재계획 대기 중이면 STOP
6. 다음 동작이 발견된 장애물 칸으로 들어가면 HOLD
7. 다음 동작의 약속 중 안 끝난 것이 있으면 YIELD(+ 누구를 기다리는지)

RViz에서는 로봇 위 원판 색과 글자(예: `R3 YIELD>R4`), 주황 화살표(기다리는 로봇 → 기다리게 하는 로봇)로 보인다.

재계획 뒤 실제 예(11.9~22.6초, 1행에서 생긴 기차):
```
11.90  robot_3 YIELD → robot_4   robot_3 "1행5열→1행6열"이 robot_4 "1행6열 떠남"을 기다림
18.32  robot_4가 1행7열 도착(DONE) → 18.35 robot_3 출발(MOVE)
18.10  robot_2 YIELD → robot_3   robot_2 "0행5열→1행5열"이 robot_3 "1행5열 떠남"을 기다림
22.22  robot_3이 1행6열 도착 → 22.25 robot_2 출발,  같은 순간 robot_3은 다시 YIELD → robot_4(1행7열이 아직 안 비었음)
22.52  robot_4가 1행8열 도착 → 22.55 robot_3 출발
```
**기다림이 끝나는 시점은 언제나 앞 로봇의 DONE이 오는 틱(0.05초 안)이다.** 시간표의 번호는 전혀 쓰이지 않는다.

---

## 33.8 [C] 장애물 — 생성, 발견, 확정

### 8-1. 생성(2.0초) — `update_obstacles()`
시나리오의 `spawn_time_s`가 지나면 실행기가 `/spawn_entity`로 0.4 × 0.4 × 0.4 m 빨간 상자를 5행6열 중심에 놓는다.
그 칸을 누가 쓰고 있으면(`cell_in_use`: 서 있는 칸, 하는 중인 이동의 출발·목표 칸, 미리 보낸 동작의 목표 칸) 비워질 때까지 미룬다.
2.0초에는 아무도 안 써서 바로 생겼다.

> 상자 놓기는 **시뮬레이션이라서만** 하는 일이다(실제 로봇에서는 사람이 놓음). 실행기의 "판단" 쪽은 이 시각을 모른다.

### 8-2. LiDAR 점 → 장애물 칸 (매 스캔, 로봇마다 5 Hz)
```
/robot_i/scan ─▶ on_scan(): 바로 안 쓰고 쌓아 둠(pending_scans_)
                 process_scans(): 6대 모두의 odom이 그 스캔 시각을 넘어설 때까지 기다림(최대 0.5초)
                   → 스캔이 odom보다 먼저 오면 돌던 로봇의 옛 방향으로 점을 놓아 선반 점이 빈칸에 찍혔다(31.25, 실제로 겪음)
                 scan_one():
                   ① pose_at(): 스캔 시각의 내 자세, 다른 로봇 위치(odom 기록 사이를 이어서)
                   ② mapf_exec::unknown_cells(): 광선마다
                        - d_detect(2 m)보다 멀면 버림
                        - 점 = 센서 위치(바퀴축에서 뒤로 3.2 cm) + 거리 × 방향
                        - 다른 로봇 중심에서 0.2 m 안이면 버림(로봇 몸)
                        - 알려진 면(선반·테두리 벽, 확정된 장애물)에서 4 cm 안이면 버림
                        - 광선 방향으로 2 cm 밀어 넣어 그 점이 속한 칸을 정함(면 위의 점이 어느 칸인지 애매하지 않게)
                        - 격자 밖·선반 칸이면 버림
                      칸마다 점을 세어 3개 이상인 칸만 "지도에 없는 물체가 있는 칸"
                   ③ 로봇이 가진 칸이면 버림(장애물은 로봇이 있는 칸에 생길 수 없음) — 세기만 함, 이 실행 0번
                   ④ ObstacleConfirmer.observe(시각, 칸들, 로봇 이름)
```

### 8-3. 발견(2.197초) → 확정(5.25초) — `ObstacleConfirmer`
[mapf_exec/lidar_detect.hpp](../ros2/mapf_exec/include/mapf_exec/lidar_detect.hpp)
- **발견**: 어떤 칸이 처음 보이면 후보가 된다. 2.197초에 robot_5가 5행6열을 처음 봤다.
  이때 robot_5는 5행4열에서 5행5열로 가는 중(x ≈ 2.6 m)이었고, 상자 중심(x = 3.25 m)까지 약 0.65 m, 상자 앞면까지 약 0.45 m였다.
  흉내 규칙(7-4, "d_detect 안 + 선반에 안 가림")이었다면 2.0초에 robot_5가 발견 → **LiDAR가 0.2초 늦음**(스캔이 5 Hz라서).
- **발견 직후 효과**: 그 칸으로 **들어가는** 동작을 내주지 않는다(`release_ready`의 HOLD 검사).
  그 칸으로 가는 미리 보낸 동작이 있으면 CANCEL한다. 이 실행에서는 그 사이 5행6열로 들어갈 차례인 로봇이 없어 HOLD 상태는 안 나왔다(HOLD 장면은 `*_hold` 시나리오, 31.25).
- **확정 규칙(미끄러지는 창)**: 처음 본 시각부터 0.2초 칸으로 나눈다. **최근 T_wait 동안의 칸 16개**(3.0 / 0.2 + 1) 중 **90% 이상(15개)**에서 보이면 확정한다.
  1초 넘게 안 보이면 후보를 버린다(깜빡이는 잡음 거르기).
- 이 실행: **5.25초에 16/16칸**으로 확정(가장 빠른 경우 = 발견 + 3.0초).

  > 같은 장면을 폴더 정리 뒤 다시 돌렸을 때(`ros2/my_after_move/`, git에 없음)는 **10.45초에 15/16**으로 늦게 확정됐다. 가능성이 높은 설명은 이렇다.
  > robot_5가 6행5열로 내려가면 6행6열 선반 모서리에 상자가 가려진다. 그 뒤 robot_1이 6.6초에 5행9열에 와서 5행을 따라 상자를 보기 시작했고, 거기서 3.2초 창이 다시 찼다.
  > **녹화로 확인할 일**로 남긴다(다음 단계 7-6 분석).

### 8-4. 확정 → 모두 세우기(5.25 → 11.90초)
확정되면 `replanning_ = 이 장애물`.
- `release_ready()`가 **새 동작을 하나도 안 내준다.**
- `cancel_into_obstacles()`가 미리 보낸 동작을 모두 취소해 로봇이 지금 목표 칸에서 서게 한다(이 실행에는 미리 보낸 것이 없었음).
- **하는 중인 이동은 끝까지 하게 둔다**(칸 사이에서 세우지 않음). 31.6 ①에 따라 모든 로봇이 칸 중심에 있어야 "지금 = 새 0번"을 칸으로 적을 수 있기 때문이다.

| 초 | 로봇 | 일 |
|---|---|---|
| 6.17 / 6.22 / 6.52 | robot_3 / robot_2 / robot_1 | 하던 이동을 마치고 STOP |
| 10.22 | robot_5 | 6행5열 도착(6-4의 그 이동) → STOP |
| 10.97 | robot_4 | 1행6열 도착(0.15 m/s, 남쪽으로 꺾음) → STOP |
| **11.87** | robot_6 | 1행8열 도착(0.14 m/s, 0.81 rad/s — 가장 느림) → STOP |
| **11.90** | — | 이동 중인 로봇 없음 → `do_replan()` |

**확정 뒤 재계획까지 6.6초**가 걸렸다. 대부분 느린 로봇(robot_6)이 꺾는 이동을 마치기를 기다린 시간이다.
위의 10.45초 확정 실행은 재계획이 12.55초였다. **확정이 5초 늦어도 재계획은 0.65초만 늦었다** — 기다리는 동안 이동이 거의 다 끝나 있었기 때문이다.

---

## 33.9 [C] 재계획 — `do_replan()` (11.90초, 계산 0.49 ms)

### ① 지금 모습
로봇마다 지금 칸(`r.at`)과, 작업 중이면 남은 작업 스텝(남은 초 ÷ 3.5, 올림)을 모은다.
robot_1 5행9열, robot_2 0행7열, robot_3 1행5열, robot_4 1행6열, robot_5 6행5열, robot_6 1행8열. 작업은 없음.

### ② 번호 다시 붙이기 — `mapf_exec::retime()`
[mapf_exec/retime.hpp](../ros2/mapf_exec/include/mapf_exec/retime.hpp)

**왜**: 코어 `replan()`은 2D 벤치마크와 같은 입력을 받는다. "번호 0 = 지금"인 시간표와 새 장애물이다.
그런데 실행은 ADG로 순서만 지키며 흘러와서 처음 계획의 번호와 맞지 않는다.
그래서 **남은 동작을 ADG 약속대로 한 스텝씩 흉내 내어** "지금 = 0번"인 시간표로 옮겨 적는다.
- 길(칸 순서)은 그대로 두고 번호만 새로 붙인다.
- 약속(누가 먼저)도 그대로다.
- 재계획 알고리즘이 아니라 **통역**이다. 우리 방법과 전체 재계획이 똑같이 거친다.

결과(`replan_0.json`의 `previous_paths`, 일부):
```
robot_1: 5행9열(0) → 5행8열(1) → 5행7열(2) → 5행6열(3) → 5행5열(4) → ... → 1행1열(12)        ← 5행6열(장애물)을 밟음
robot_3: 1행5열(0) → 2행5열(1) → 3행5열(2) → 4행5열(3~5 기다림) → 5행5열(6) → 5행6열(7) → 5행7열(8) → 5행8열(9)   ← 밟음
robot_5: 6행5열(0~7 기다림) → 5행5열(8) → 5행6열(9~11) → 5행5열(12)                           ← 밟음
robot_2: 0행7열(0) → 0행6열(1) → 0행5열(2) → 1행5열(3) → 2행5열(4) → 3행5열(5~6) → 4행5열(7~9) → 5행5열(10) → ... → 8행5열(13)
```
장애물 칸을 밟는 길도 그대로 적는다. 그 판단은 다음의 `replan()`이 한다.

### ③ 코어 입력 만들기
- 지도: 선반 + 앞서 재계획을 마친 장애물(이번 것은 아직 넣지 않음, "새 장애물"로 따로 줌)
- 로봇: 출발 = 지금 칸, 목적지, 작업 스텝
- 지난 시간표(②), 근무표(작업 시작·끝 번호, 작업이 없으면 도착 번호)
- 새 장애물: 5행6열
- 설정: **우리 방법**(CLAUDE.md) — 고정 먼저, 도달 확인, 길 위 로봇 구조, Tier 2까지, 안전망 ② 3번

### ④ 코어 호출 — 우리 방법과 전체 재계획이 갈리는 **유일한 곳**
```cpp
if (method_ == "ours") res = planner.replan(agents, prev, schedule, new_obs, 0);   // 영향받은 로봇만(Tier 0부터)
else                   paths = planner.full_replan(agents, prev, schedule, new_obs, 0);   // 모두 다시
```
`planner`는 [core/](../core/)의 `PrioritizedPlanner`, **2D 벤치마크와 같은 C++ 코드**다. 복사본이 아니라 링크로 쓴다.

**우리 방법이 한 일(Tier 0에서 바로 성공)**:
- 영향받은 로봇 = 남은 길이 5행6열을 밟는 로봇 = robot_1, robot_3, robot_5 (`replanned_ids [0, 2, 4]`)
- 나머지 robot_2, robot_4, robot_6은 **②의 길 그대로 고정**하고, 셋만 PP + 시공간 A*로 다시 계획했다.

```
robot_1: 5행9열(0) → 6행9열 → 7행9열 → 8행9열 → 9행9열(4) → 9행8열 → ... → 9행1열(12) → 8행1열 → ... → 1행1열(20)
         (5행을 못 지나가니 9열로 내려가 맨 아래 9행을 따라 서쪽, 1열로 올라감 — 12 → 20, +8스텝)
robot_3: 1행5열(0) → 1행6열 → 1행7열 → 1행8열 → 1행9열(4) → 2행9열 → 3행9열 → 4행9열 → 5행9열(8) → 5행8열(9)
         (1행을 따라 동쪽, 9열로 내려와 목적지 — 도착 번호 9로 그대로)
robot_5: 6행5열(0) → 5행5열(1) → ... 기다림 ... → 5행4열(10) → 5행5열(11)
         (목적지에 먼저 올라가 있다가, robot_2가 5열을 따라 내려갈 때 5행4열로 비켜 줌 — 12 → 11)
```

### ⑤ 입력·결과 저장 — `replan_0.json`
위 입력과 결과를 그대로 적는다. `ros2 run mapf_gazebo check_replan_input`이 같은 입력을 **2D 파이썬(mapf_py)**으로 다시 풀어 같은 결과인지 본다.
7-6의 70개 모두 같았다(**3D의 재계획 = 2D의 재계획**). `same_input_compare`는 같은 입력에서 두 방법을 비교한다(32.4).

### ⑥ 새 계획 검사 (가)
이번 장애물까지 막힌 지도로 `check_plan`을 돌린다. 통과하지 못하면 실행 실패. 이 실행은 위반 0.
"길이 바뀐 로봇"(제자리 대기를 뺀 칸 순서가 ②와 다른 로봇)을 센다: robot_1, robot_3, robot_5 = **3대**.

### ⑦ 새 ADG
새 계획으로 `set_plan()` → ADG를 새로 만든다(`plan_epoch` 1). 작업 중이던 로봇이 있으면 그 작업은 옛 동작으로 끝까지 하게 한다(`legacy_seq`).
`replanning_ = -1` → **다음 틱부터 `release_ready()`가 새 ADG의 동작을 내준다.** 11.90초에 6대 모두 다시 움직인다(robot_3만 YIELD, 33.7).

---

## 33.10 [C] 끝까지

| 로봇 | 끝난 시각 | 비고 |
|---|---|---|
| robot_2 | 43.9초 | 5열을 따라 8행5열까지(길 그대로) |
| robot_6 | 44.0초 | 0행을 따라 1행4열(길 그대로) |
| robot_5 | 45.5초 | robot_2에게 비켜 준 뒤 5행5열 |
| robot_4 | 46.65초 | 1행 → 9열 → 6행9열(길 그대로) |
| robot_3 | 56.35초 | robot_4 뒤를 따라 1행 → 9열(약속 때문에 기다림 14.7초) |
| **robot_1** | **73.45초** | 9행을 도는 긴 우회 — **다 끝난 시간(makespan)** |

참고: 처음 계획은 14스텝 × 3.5초 = 49초였다.
robot_1 혼자 늦는 모습이 31.23 **해석 3**("바뀐 로봇은 적은데 가끔 끝나는 시간이 길다")의 실제 장면이다. 32.6에서 논문 처리를 결정한다.

**모두 끝남 판정**(`tick()` 끝): 다음 셋이 모두 맞으면 `stop(true)`.
- ADG의 모든 동작이 끝남
- 옛 작업이 남지 않음
- 발견된 장애물은 모두 재계획까지 마침

---

## 33.11 [D] 채점

### 실행기 `stop()` → `executive.json`
동작마다 끝난 시각과 지나갔는지, 로봇별 상태 시간·기다린 시간·접촉·비상 정지, 장애물 사건(생성·발견·확정·재계획 시각, 계산 ms, 바뀐 로봇, Tier), 그리고 **칸 사용 순서**를 적는다.
칸 사용 순서는 칸마다 실제로 들어간 순서가 계획의 순서(재계획마다 새 계획을 이어 붙인 것)의 부분열인지로 확인한다.

### `run_7_3` → `analyze_run` → `summary.json`
[mapf_exec/tools/analyze_run.cpp](../ros2/mapf_exec/tools/analyze_run.cpp)는 `run.csv`(0.05초마다 로봇 위치)를 읽어 **몸 사각형**으로 다시 잰다.
잰 값은 칸 이탈, 옆 오차, 지나침, 선반/벽 겹침, 로봇 쌍마다 몸 겹침과 최소 거리다. 그다음 11개 검사를 한다.

| 검사 | 이 실행 |
|---|---|
| 모든 동작 완료 / 계획 검사 (가) 통과 | ✓ / ✓ |
| 몸 겹침 0(기록) / 접촉 0(Gazebo 센서) | ✓(최소 거리 28.6 cm) / ✓ |
| 칸 이탈 0 / 선반·벽 겹침 0 | ✓ / ✓ |
| 비상 정지 0 / 칸 사용 순서 = 계획 | ✓ / ✓ |
| 늦은 취소 0 / 오탐 확정 0(LiDAR) | ✓ / ✓ |
| 재계획 성공 + 새 계획 검사 통과 | ✓ |

---

## 33.12 안전 세 겹이 코드 어디에 있나 (31.4)

| 겹 | 뜻 | 코드 | 확인 |
|---|---|---|---|
| (가) 계획 안전 | 계획 자체에 충돌이 없음 | `check_plan` — 처음 계획, 재계획 결과마다 | gtest 7개 + 변이 |
| (나) 순서 안전 | 한 칸은 한 번에 한 로봇만 가짐 | `Adg`(약속) + `release_ready`(약속이 지켜진 것만) | gtest + Gazebo 변이(약속을 빼면 실제로 부딪힘, 31.22) |
| (다) 몸 안전 | 몸은 가진 칸 밖으로 안 나감 | `follow_step`(칸 중심에서만 돌기, 중심선 따라가기) | gtest(적분) + `analyze_run` 칸 이탈 0 |
| 마지막 | 그래도 앞에 무언가 있으면 섬 | `cell_follower::front_blocked`(비상 정지) | 걸리면 실패로 셈 |

---

## 33.13 자주 헷갈리는 점

**Q. 계획 번호(스텝)와 실제 초는 어떤 관계?**
관계없다. 실행은 ADG 순서만 본다. robot_5는 계획 번호 5에 6행5열로 내려가야 했지만, 실제로는 4.12초(첫 동작이 끝나자마자)에 내려갔다.
막는 약속이 없었기 때문이다. `dt_nom_s`(3.5초)는 작업 스텝을 초로 바꾸는 데만 쓴다.

**Q. 왜 이동 중인 로봇이 다 설 때까지 기다렸다가 재계획하나?**
코어는 칸 단위 세계만 안다. 칸 사이에 있는 로봇은 "어느 칸"이라고 적을 수 없다(두 칸을 가짐). 기다리는 대신 정확하다.
값은 이 실행에서 6.6초. 곧게 지나가기 중 미리 보낸 동작은 취소해서 이 기다림을 줄인다.

**Q. 우리 방법과 전체 재계획은 어디가 다른가?**
`do_replan()`의 `planner.replan(...)` 한 줄과 `planner.full_replan(...)` 한 줄뿐이다.
발견, 확정, 멈추기, 번호 다시 붙이기, 검사, 실행은 모두 같은 코드다. 그래서 3D 비교가 공정하다.

**Q. 3D에서 도는 재계획이 2D와 정말 같은가?**
코어를 복사하지 않고 링크한다(`mapf_ros/CMakeLists.txt`의 `add_subdirectory(../../core)`).
재계획마다 입력·결과를 `replan_<n>.json`에 남겨 2D 파이썬으로 다시 풀어 같은지 본다(70/70 같음).

**Q. 흉내 낸 발견(`simulated`)과 LiDAR 발견(`lidar`)은?**
흉내(7-4): "어떤 로봇 중심이 칸 중심에서 d_detect 안 + 사이에 선반 없음"이면 발견, 발견 + T_wait = 확정. 실행기가 상자 위치를 알고 계산한다.
LiDAR(7-5~): 실제 스캔 점만으로 찾는다(33.8). 7-6은 모두 LiDAR. 기록에는 비교용으로 흉내 규칙의 발견 시각(`sim_detect_s`)도 같이 적는다.

**Q. 메시지 `ActionStatus`의 HELD는?**
7-4 설계 때 "follower가 보류를 알림"으로 만들었지만, 보류는 **실행기가 동작을 안 내주는 것**으로 구현해서 follower는 HELD를 보내지 않는다.
실행기가 HELD를 받으면 실패로 처리하는 코드만 남아 있다.

**Q. 실제 로봇(8번)에서는 무엇이 바뀌나?**
- odom이 정답이 아니다 → 위치 추정 결과로, world → odom TF도 그것으로
- 상자는 사람이 놓음(실행기의 상자 생성 끔)
- 접촉 센서 없음(영상, 측정으로)
- `cell_follower`, `mapf_executive`, `mapf_exec`, 코어는 그대로

---

## 33.14 파일 한 줄 사전

| 파일 | 한 줄 |
|---|---|
| **core/** | 2D 연구 코드. `PrioritizedPlanner`(PP + 시공간 A*), `plan` / `replan` / `full_replan`, `update_schedule` |
| `mapf_exec/geometry` | 칸 ↔ 미터, 몸 사각형(앞뒤 0.178 × 좌우 0.138 m), 사각형 겹침·거리, 칸 이탈 깊이 |
| `mapf_exec/plan_check` | 계획 검사 (가). 코어와 따로 짬 |
| `mapf_exec/follower_control` | `follow_step`(돌고-가기 계산), `continues_straight`, `segment_length` |
| `mapf_exec/adg` | 동작 목록, 로봇 사이 약속, 내줄 수 있는 동작, 곧게 지나가기 `straight_next`, 취소 `unrelease` |
| `mapf_exec/retime` | 번호 다시 붙이기(지금 = 새 0번) |
| `mapf_exec/lidar_detect` | `unknown_cells`(점 → 지도에 없는 물체 칸), `ObstacleConfirmer`(발견·확정·버림) |
| `mapf_exec/tools/analyze_run` | 주행 기록 채점 프로그램(몸 안전) |
| `mapf_exec/test/*` | gtest 59개(geometry 11, plan_check 7, follower 9, adg 13, retime 6, lidar 11, analyze_run 2) |
| `mapf_ros_msgs/msg/ActionCommand` | 실행기 → follower: MOVE / WAIT / CANCEL |
| `mapf_ros_msgs/msg/ActionStatus` | follower → 실행기: ACTIVE / DONE / (HELD) / ESTOP / CANCELED |
| `mapf_ros/src/mapf_executive.cpp` | 관제탑(전체 1개): 계획 읽기·검사·ADG·내주기·장애물·재계획·기록·마커 |
| `mapf_ros/src/cell_follower.cpp` | 운전기사(로봇마다): `follow_step` + 가속 제한 + 비상 정지 + 다음 차례 하나 |
| `mapf_gazebo/grid.py` | 칸 ↔ 미터(유일한 곳), 지도 규칙, 선반·벽 상자, 광선 계산 |
| `mapf_gazebo/scenario_io.py` | 시나리오 이름 → 파일, 읽기 |
| `mapf_gazebo/core.py` | 저장소의 `mapf_py`(코어 파이썬 모듈) 불러오기 |
| `mapf_gazebo/spawn.py` | TurtleBot3 생성(네임스페이스·접촉 센서), world → odom TF |
| `mapf_gazebo/rviz_config.py` | RViz 설정 파일 만들기 |
| `scenario_tools/make_scenario` · `add_obstacle` | 시나리오 만들기 · 장애물 넣기 |
| `scenario_tools/grid_to_world` · `draw_scenario` | 시나리오 → Gazebo 월드 · 시나리오 그림 |
| `checks/check_7_0` · `check_7_1` | 환경 점검(빈 월드 / 시나리오 월드) |
| `runs/run_7_2` | 로봇 한 대 손 경로 주행 시험 |
| `runs/run_7_3`(= `run_7_4`) | 실행기 실행 → analyze_run → 11개 검사 → summary.json |
| `runs/run_batch` | 여러 실행: launch 띄우기 → run_7_3 → 끄기(자기 프로세스 그룹만) |
| `analysis/summarize_runs` · `same_input_compare` · `check_replan_input` · `plot_run` | 결과 표 · 같은 입력 두 방법 · 3D = 2D 확인 · 궤적 그림 |
| `launch/multi_tb3.launch.py` | 7-0 전용: 빈 월드에 로봇 N대 |
| `launch/scenario.launch.py` | 7-1~: 시나리오 월드 + 로봇 + follower + RViz + 녹화 |
| `launch/replay.launch.py` | 녹화 다시 보기(RViz) |
| `scenarios/*.json` | 시나리오(형식 31.19) |

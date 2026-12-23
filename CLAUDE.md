# CLAUDE.md — 이 저장소에서 일할 때의 규칙

> Windows와 Ubuntu(듀얼부팅)를 오가며 작업한다. AI 세션의 메모리는 OS마다 따로라서, **지켜야 할 규칙과 현재 위치는 이 파일과
> `docs/PROGRESS.md`에 남긴다.** 새 세션은 먼저 이 파일 → `docs/PROGRESS.md`(맨 위 표와 "남은 작업 일정", 맨 아래 기록) →
> `docs/29_step6_easy_summary.md` 순서로 읽는다.

## 연구 한 줄
물류 창고에서 로봇들이 움직이는 도중 예기치 않은 장애물이 나타났을 때, 로봇별 경로만 받아서(처음 계획 방법과 무관),
**PP(고정 우선순위 계획) + 시공간 A\*** 엔진으로 영향받은 로봇만 빠르게 다시 계획하는 선택적 재계획. 주제·차별점은 `docs/26`.

## 용어 (헷갈리지 말 것)
- 엔진은 **PP**다. **PBS가 아니다**(진짜 PBS = Ma et al. 2019, 순서를 탐색하는 다른 방법). 코드 이름 `PrioritizedPlanner`.
- 우리 방법 = Tier 0(영향받은 로봇만) + ① 고정 먼저 + ② 도달 확인 + ③ 길 위 로봇 구조(Tier 1~2) + 안전망.
  - 안전망 ① 전체 재계획, 안전망 ② 전체 재계획까지 실패하면 처음 영향받은 로봇 순서를 바꿔 다시(최대 3번, 30장).
  - 벤치마크 옵션: `--order fixed-first --reachability --rescue path --tiers 2 --order-restarts 3` (모든 옵션 목록: `docs/OPTIONS.md`)
- 실행 순서: Tier 0 → Tier 1 → Tier 2 → 안전망 ①(전체 재계획) → 안전망 ②(처음 영향받은 로봇 순서만 바꿔 Tier 0~2를 다시, 최대 3번).
  (2026-11-20 전 우리 방법 실험도 ①②③은 켜져 있었고, 단계만 Tier 0 → Tier 1 → 안전망 ①이었다. 11-20에 Tier 2와 안전망 ②만 더함.
  "원래 방식"(legacy, 코드 기본값)은 ①②③이 모두 꺼진 Tier 0 → Tier 1 → 안전망 ①.)
- 엔진 고정 설정(논문 실험 조건에 반드시 적을 것): A\* 동점 규칙 = f 작은 쪽 → g 큰 쪽 → 먼저 넣은 쪽(`--tie-break larger-g`, 기본값),
  `max_timestep` 256(128×128은 512). 동점 규칙을 바꿔도 결론 유지(21장 21.8).
- "스스로 푼 수" = 안전망(①②) 없이 Tier 0~2에서 푼 수. 작업 시간(service time): 도착 후 작업 중인 로봇은 절대 안 움직임.
- 예전 문서의 "PIEF"는 잘못된 이름 → Švancara 2019의 **OID**.
- **칸 위치는 "행·열"로 말한다(사용자 요청 2026-11-27)**: 행 = 가로줄, 위에서 아래로 0행부터(코드의 `y`) / 열 = 세로줄, 왼쪽부터 0열(코드의 `x`).
  말할 때는 "9행 7열"처럼 **행을 먼저**. 코드·JSON의 좌표는 `[x, y]` = **[열, 행]** 순서라 거꾸로이므로, 숫자 쌍만 쓰지 말고 항상 "행·열"을 붙인다.

## 일하는 방식 (사용자 요청)
- **한국어**, 쉽고 자세하게. 채팅은 짧게, 자세한 설명·결과는 `docs/`에 md로 남긴다(쉬운 요약 + 자세한 장).
- **문서 그림(사용자 요청 2026-12-01)**: 연결도·흐름도는 글자 그림 대신 **사진(PNG)**으로. `docs/pictures/<문서 파일 이름>/`(예: `docs/pictures/33_3d_walkthrough/`)에 두고 md에서 상대 링크 `![그림 …](pictures/…/figNN_….png)`로 건다. 그림을 만든 스크립트(`make_figures.py`)도 같은 폴더에 둬서 다시 만들 수 있게 한다(graphviz `dot` + matplotlib, 글꼴 NanumGothic).
- 순서: **설계 → 사용자가 이해 → 코드 → 테스트 → 빌드 → 결과 해석**. 사용자가 이해 못 한 채로 다음 큰 단계로 넘어가지 않는다.
- 새 기능은 **스위치(기본 꺼짐)**로 넣고, 꺼짐일 때 기존 벤치마크 결과가 **시간 열(_ms) 빼고 칸마다 같은지** 확인한다.
  테스트가 처음부터 통과하면 코드를 일부러 틀리게 바꿔 테스트가 잡는지(변이 검사) 확인한다.
- 논리적 정확성이 우선. 결과를 부풀리지 말고, 안 되는 조건(예: 넓은 맵에선 차이 없음)도 그대로 적는다.
- 커밋은 한국어 메시지, 끝에 `Co-Authored-By` 줄. push는 사용자가 요청할 때만.
- 범위 결정: ML(학습) 아이디어는 제외. 3D·실제 로봇 실험은 **전체 재계획과만** 비교. Park식·LNS2식 비교는 2D에서만, LNS2식은 9번 직전(6″).

## 빌드·테스트
Windows(Visual Studio):
```
cmake --build build --config Release
build/tests/Release/run_tests.exe
python python/smoke_test.py
build/tools/Release/run_benchmark.exe [옵션]
```
Ubuntu:
```
sudo apt install build-essential cmake git python3-dev python3-pip
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/tests/run_tests
python3 python/smoke_test.py
./build/tools/run_benchmark [옵션]
```
(Ubuntu에서는 실행 파일 경로에 `Release/`가 없다. 파이썬 모듈은 `build/bindings/mapf_py*.so` — `python/_pathsetup.py`가 찾는다.)
3D(Ubuntu 전용, `ros2/README.md`): `cd ros2 && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash`,
`ros2 launch mapf_gazebo scenario.launch.py scenario:=corridor10_r6_s1_ob1 rviz:=true`(RViz2 한 창, 녹화 `record:=폴더`, 시나리오 JSON 형식은 31.19), 여러 실행은 `ros2 run mapf_gazebo run_batch`. **AI가 Gazebo를 띄우고 끌 때**: 먼저 `ps`로 사용자가 띄워 둔 Gazebo가 있는지 확인한다(있으면 같은 월드로 착각한 점검이 돌고, 새 gzserver는 죽는다 —
2026-11-26 실제로 겪음). 끌 때는 **자기가 띄운 launch의 PID로만** `kill -INT <PID>` 한다(띄울 때 `bash -c 'echo $$ > pidfile; exec ros2 launch ...'`로 PID를 적어 둠, 확인은 `pgrep -xa gzserver`). `pkill -f "ros2 launch mapf_gazebo"`는 사용자의 Gazebo까지 끄고,
패턴이 든 셸 자신도 끈다. 셸에서 `&`로 띄운 launch는 SIGINT를 무시하므로 여러 실행은 `run_batch`(새 프로세스 그룹)로 한다.

## 지금 위치 (2026-11-27)
일정 1~6 완료(6번 나머지 6″은 9번 직전). **일정 7(ROS2 + Gazebo 3D)은 7-0~7-6 완료** — 설계·결과 `docs/31_3d_gazebo_design.md`(31.24 곧게 지나가기·비상 정지 v2,
31.25 LiDAR 발견), 본 실험 `docs/32_3d_experiment_results.md`.
- 3D 실험 설정(32.1): `run_batch --pass-through --robust-estop --detection lidar`(셋 다 스위치, 코드 기본값은 꺼짐). **앞으로 3D 실행은 `--lockstep`도 켠다**(사용자 결정 2026-12-22, 코드 기본값은 꺼짐, Gazebo 11.10.2에서 LiDAR 스캔 빠짐 0 — 34.6.7-4). **`--skip-unaffected --batch-obstacles`도 항상 둘 다 켠다**(사용자 결정 2026-12-24, 코드 기본값은 꺼짐, 두 방법 공통 — 아무도 안 밟는 장애물이면 안 멈춤 + 기다리던 장애물을 한 번에 재계획, 함께 켠 확인 34.7.11. 장애물 1개인 32.8 숫자에는 영향 없음). 논문 3D 숫자는 lockstep 재실행인 32.8(`ros2/results/7_6_lockstep/`). 재계획 입력은 `replan_<n>.json`으로 남고
  `check_replan_input`(2D와 같은지)·`same_input_compare`(같은 입력에서 두 방법)로 본다.
- **다음(사용자 결정 2026-11-27)**: 먼저 7-0~7-6 구현을 단계별로 따라가며 이해·확인 → 7-6 결과 자세히 분석 → 그다음 결정. 결정할 것: 32.6 — 31.23 해석 3("바뀐 로봇은 적은데 가끔 끝나는 시간이 길다")을 논문에서 어떻게 다룰지(A 정직하게 맞바꿈 보고 추천 / B 우회 길이 상한 스위치 / C 비추천).
  그다음 시연 영상, 8번(실제 로봇 — 실험 바닥 크기 필요). **8번 시작 전: Ubuntu `~/.bashrc`의 `CYCLONEDDS_URI`(lo 전용) 줄을 주석 처리**(ros2/README.md "로봇이 안 뜰 때"). 이어받기 프롬프트: `docs/NEXT_SESSION_PROMPT.md`.
- **진행 방식(사용자 결정 2026-11-27)**: 한꺼번에 구현한 뒤 결과를 모아 보고하고, 사용자가 다시 보기(RViz)로 따라가며 이상한 장면을 짚으면 추가 검증한다.
  단계마다 테스트·변이 검사·문서 기록은 그대로. 화면은 **RViz2 한 창**(Gazebo는 화면 없이). 녹화는 `ros2/results/**/bag/`(git에 없음, 이 컴퓨터에만).
- **3D 동작 원리를 한 번에**: `docs/33_3d_walkthrough.md`(시나리오 하나를 처음부터 끝까지, 파일 연관도·토픽·파일 한 줄 사전).
- **3D 기초 다지기(2026-12-02~)**: `docs/34_3d_basics.md` — 개념 하나씩(ADG → 차동구동 → follow_step 수식 → …). **34.6부터 새 장난감(CLI)은 만들지 않는다**(사용자 2026-12-21: 터미널 출력은 도움 안 됨) — 숫자는 문서 표·그림에 바로 넣는다(기존 `tools/study_3d/`는 그림 재생성용으로 둠).
  한 절씩 사용자가 읽고 질문 → 이해되면 다음 절. 34.1.8 회전 고리 처리는 **결정됨(2026-12-18, 34.1.8-1의 (A))**: ADG 만들 때마다 고리 검사 → 있으면 스위치(고리 닫는 한 걸음 금지) 켜고 재계획. **34장 공부가 끝난 뒤** 진행(PROGRESS 일정 7′). 지금은 34.8(마지막 절)까지 씀.
- 핵심 설계(31장): 실행은 ADG, 재계획은 "지금 모습 = 새 0번" + 약속을 지키는 번호 다시 붙이기(31.6), 안전은 세 겹(31.4), 실행 중 `plan()`은 안 부름(저장된 `initial_plan`).

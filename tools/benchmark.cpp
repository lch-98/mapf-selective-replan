// ─────────────────────────────────────────────────────────────────
// tools/benchmark.cpp
//
// 논문용 데이터 수집 도구. 맵 2종(넓은 통로/좁은 통로) x 로봇 수
// (5/10/20/40) x 방법(전체 재계획 vs 선택적 재계획)을 50회씩 무작위
// 시나리오로 돌려서, 성공률과 실행 시간을 CSV로 출력한다.
//
// 로봇 40대는 이 맵 크기·완전 무작위 배치 조합에서는 PrioritizedPlanner의 고정 우선순위
// 구조상 초기 plan() 성공률이 낮을 수 있다 — 맵 문제가 아니라 "뒤 순위
// 로봇이 앞 로봇의 Tail Reservation에 점점 막히는" PrioritizedPlanner 자체의 한계다.
// find_solvable_scenario_and_run이 kMaxAttempts(200번)까지 재시도해도 못
// 찾으면 plan_ok=false로 기록하고 넘어가므로, 40대 구간은 plan_attempts와
// plan_ok 컬럼을 함께 확인해서 "초기 설계 자체의 난이도"를 읽어야 한다.
//
// 한 시나리오의 흐름:
//   1. plan()으로 초기 경로를 계획한다.
//   2. 장애물 1~3개를 무작위로 고르되, 그중 적어도 하나는 실제로 어느
//      로봇의 경로와 어느 시각에 겹치도록 만든다 — 그 충돌 시각의 한 스텝
//      전을 current_time으로 잡는다.
//   3. PrioritizedPlanner::path_hits_obstacle(replan()이 내부에서 쓰는 바로 그 판별
//      함수)로, 이 장애물이 실제로 적어도 한 로봇의 기존 경로를 막는지
//      직접 검증한다. 안 막으면 이 시나리오는 버리고 처음부터 다시 뽑는다
//      — "기존 경로 그대로 가면 실제로 실패하는" 시나리오만 표본으로
//      삼아야 한다. 장애물이 아무도 안 막으면 "재계획이 필요 없는" 경우라
//      방법 A/B 둘 다 의미 없이 가볍게 성공해버려서 비교가 무의미해진다.
//   4. 방법 A(전체 재계획): full_replan()을 호출 — "지금 위치 기준"으로
//      agents 전체를 처음부터 다시 계획한다(영향 안 받은 로봇도 다시 탐색).
//   5. 방법 B(선택적 재계획): replan()을 호출 — 영향받은 로봇만 Tier 0/1/
//      안전망 순서로 재계획한다.
//   6. 각 방법의 성공 여부와 걸린 시간(ms)을 기록한다.
//
// 방법 A와 방법 B는 같은 초기 경로, 같은(실제로 막히는 것이 검증된) 장애물,
// 같은 current_time을 공유한다(공정한 비교를 위해 같은 시나리오에 두 방법을
// 모두 적용한다) — full_replan()이 실패했을 때만 replan()을 시도하는 식의
// 조건부 실행이 아니라, 항상 둘 다 독립적으로 실행해서 같은 상황에서의
// 성공률·속도를 직접 비교한다.
// ─────────────────────────────────────────────────────────────────
#include <algorithm>
#include <atomic>
#include <chrono>
#include <fstream>
#include <cstdlib>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "benchmark_maps.hpp"
#include "mapf/prioritized_planner.hpp"

using namespace mapf;
using namespace mapf::bench;

namespace {

struct ScenarioResult {
    // --blocking-obstacles(35장)를 켰을 때만 CSV에 나온다
    int obstacle_n{0};       // 장애물 수
    int cut_off_n{0};        // 장애물 때문에 아예 길이 없는 로봇 수(count_cut_off)
    int full_bad{-1};        // 결과 검산(count_bad). 0이어야 함, 실패면 -1
    int selective_bad{-1};
    bool plan_ok{false};
    bool full_replan_ok{false};
    bool selective_replan_ok{false};
    double full_replan_ms{0.0};
    double selective_replan_ms{0.0};
    int escalation_tier{0};  // selective_replan_ok일 때만 의미 있음
    int plan_attempts{1};    // 이 trial을 채우기 위해 plan()을 몇 번 시도했는지
    int plan_failures{0};    // 그중 처음 PP 계획(plan())이 실패해서 버린 횟수
    int obstacle_retries{0};
    int affected_n{0};       // 장애물과 경로가 겹친 로봇 수(우리 Tier 0 대상, 6번 Park식 비교용)
    int hit_offset_max{0};
    int selective_events{0};
    int order_restart{0};    // 안전망 ②(--order-restarts)로 풀렸으면 몇 번째 순서 바꾸기에서(1부터), 아니면 0 // 방법 B가 replan()을 부른 횟수(--affected-window일 때 미룬 로봇마다 늘어남, 아니면 1)   // 그 로봇들이 장애물 칸에 처음 닿는 시각 - 지금 시각, 의 최댓값(스텝) // 그중 계획은 됐지만 장애물이 아무도 안 막아서(standing: 조건 맞는 로봇 없음) 버린 횟수

    // 경로 품질(12장). 방법이 실패했으면 -1.
    int initial_soc{-1};               // 초기 계획의 경로 비용 합(도착 시각의 합)
    int full_replan_soc{-1};           // 전체 재계획 결과의 경로 비용 합
    int full_replan_changed{-1};       // current_time 이후 움직임이 초기 경로와 달라진 로봇 수
    int selective_replan_soc{-1};
    int selective_replan_changed{-1};
    int selective_replanned{-1};       // 실제로 다시 탐색된 로봇 수(replanned_ids 크기)
    int selective_conflicts{-1};       // 결과 경로의 충돌 수 — 항상 0이어야 한다(검증용)
    int selective_yielded{-1};         // 비켜 달라고 해서 결과에 쓰인 로봇 수(19장, --yield)
    // 목적지 밖에 있는 시간의 합(19장): current_time부터 각 로봇이 자기 목적지가 아닌 칸에 있는 스텝
    // 수의 합. 경로 비용 합과 달리, 비켜 준 로봇은 실제로 비켜 있던 스텝만 더해진다.
    int full_replan_away{-1};
    int selective_away{-1};
    // 21장 5-2(20장 원칙 4): 시나리오를 설명하는 열 2개 + 결과 열 3개.
    int current_time{-1};              // 장애물이 나타난 시각
    int working_at_t{-1};              // 그 시각에 작업 중이던 로봇 수(작업 시간을 켰을 때만 0보다 큼)
    int full_replan_delayed{-1};       // 처음 계획보다 목적지에 늦게 (다시) 도착한 로봇 수
    int selective_delayed{-1};
    int selective_rescued{-1};         // 구조 로봇 수(rescued_ids 크기)
    // 23장 실험 ①: 장애물 순간 아직 목적지에 도착하지 않은 로봇 수(처음 계획 기준). 재계획을 기다리는 동안
    // 멈추면 도착이 늦어지는 로봇들이다.
    int moving_at_t{-1};
};

// 맵의 빈 칸(벽이 아닌 칸) 전부를 모은다.
std::vector<Cell> collect_free_cells(const Map& map) {
    std::vector<Cell> cells;
    for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
            if (map.is_passable(x, y)) cells.push_back(Cell{x, y});
        }
    }
    return cells;
}

// 빈 칸 목록에서 서로 겹치지 않는 num_agents개의 (start, goal) 쌍을 무작위로
// 뽑는다. start들끼리도, goal들끼리도 중복되지 않게 한다(start==goal인
// 로봇은 허용 — 04~05장 테스트에서도 다루는 정상적인 경우다).
std::vector<Agent> make_random_agents(const std::vector<Cell>& free_cells, int num_agents,
                                       std::mt19937& rng) {
    std::vector<Cell> shuffled_starts = free_cells;
    std::vector<Cell> shuffled_goals = free_cells;
    std::shuffle(shuffled_starts.begin(), shuffled_starts.end(), rng);
    std::shuffle(shuffled_goals.begin(), shuffled_goals.end(), rng);
    
    // 문제점: 에이전트 A와 에이전트 B가 동일한 시작점과 끝점을 가질 수 있다.
    // 그러나, plan에서 실패하므로 큰 문제는 아니다.
    std::vector<Agent> agents;
    for (int i = 0; i < num_agents; ++i) {
        agents.push_back(Agent{i, shuffled_starts[i], shuffled_goals[i]});
    }
    return agents;
}

// path에서 t 시점에 로봇이 서 있는 칸. PrioritizedPlanner::position_at(private)과 같은 규칙이다
// — 경로가 t보다 짧으면 이미 도착해서 목적지에 머무는 중(Tail)으로 본다.
Cell position_at(const Path& path, int t) {
    int index = std::max(0, t - path.front().t);
    if (static_cast<size_t>(index) >= path.size()) return Cell{path.back().x, path.back().y};
    return Cell{path[static_cast<size_t>(index)].x, path[static_cast<size_t>(index)].y};
}

// 로봇의 도착 시각: 마지막으로 목적지에 들어온 시각. 경로 끝에 목적지에서 기다리는
// 칸이 붙어 있어도(이미 도착한 로봇의 경로를 이어붙이면 생긴다) 늘어나지 않게,
// 끝에서부터 목적지에 계속 머문 구간을 건너뛰고 센다. 이 값을 모든 로봇에 대해 더한
// 것이 MAPF에서 흔히 쓰는 경로 비용 합(sum of costs)이다.
int arrival_time(const Path& path) {
    size_t i = path.size() - 1;
    while (i > 0 && path[i - 1].x == path.back().x && path[i - 1].y == path.back().y) --i;
    return path[i].t;
}

int sum_of_costs(const PlanResult& paths) {
    int sum = 0;
    for (const auto& [id, path] : paths) sum += arrival_time(path);
    return sum;
}

// current_time부터 각 로봇이 자기 목적지가 아닌 칸에 있는 스텝 수의 합(19장). 아직 가는 중인 로봇은
// 도착할 때까지, 비켜 준 로봇은 비켜 있던 스텝만 더해진다.
int count_away(const std::vector<Agent>& agents, const PlanResult& paths, int current_time) {
    int total = 0;
    for (const Agent& agent : agents) {
        const Path& path = paths.at(agent.id);
        for (int t = current_time; t <= path.back().t; ++t) {
            if (!(position_at(path, t) == agent.goal)) ++total;
        }
    }
    return total;
}

// 처음 계획보다 목적지에 늦게 도착하게 된 로봇 수(20장 원칙 4 "늦어진 로봇 수"). 도착 시각은
// arrival_time(마지막으로 목적지에 들어온 시각)이라, 주차 중에 구조되어 비켰다가 돌아온 로봇도 늦어진
// 것으로 센다. 길이만 같은 다른 길을 골라도 도착 시각은 같으므로 동점 규칙에 흔들리지 않는다.
int count_delayed(const PlanResult& before, const PlanResult& after) {
    int delayed = 0;
    for (const auto& [id, old_path] : before) {
        if (arrival_time(after.at(id)) > arrival_time(old_path)) ++delayed;
    }
    return delayed;
}

// current_time 이후의 움직임이 before와 달라진 로봇 수. 경로 벡터를 그대로 비교하면
// 이어붙이기로 시각만 채워진 경우(위치는 같음)도 "바뀜"으로 잡히므로, 시각별 위치를
// 비교한다. 다시 탐색했지만 같은 경로가 나온 로봇은 바뀌지 않은 것으로 센다.
int count_changed(const PlanResult& before, const PlanResult& after, int current_time) {
    int changed = 0;
    for (const auto& [id, old_path] : before) {
        const Path& new_path = after.at(id);
        int until = std::max(old_path.back().t, new_path.back().t);
        for (int t = current_time; t <= until; ++t) {
            if (!(position_at(old_path, t) == position_at(new_path, t))) {
                ++changed;
                break;
            }
        }
    }
    return changed;
}

// 결과 경로의 충돌(같은 시각 같은 칸 / 자리 맞바꾸기) 수. 결과는 register_path를
// 통과했으므로 항상 0이어야 한다 — 등록 순서(--order)를 바꿔도 안전한지 전수 검사한다.
int count_conflicts(const PlanResult& paths) {
    std::vector<const Path*> list;
    int horizon = 0;
    for (const auto& [id, path] : paths) {
        list.push_back(&path);
        horizon = std::max(horizon, path.back().t);
    }
    int conflicts = 0;
    for (int t = 0; t <= horizon; ++t) {
        std::map<std::pair<int, int>, size_t> who_at;  // t 시각의 칸 → 로봇 번호
        for (size_t i = 0; i < list.size(); ++i) {
            Cell c = position_at(*list[i], t);
            if (!who_at.emplace(std::make_pair(c.x, c.y), i).second) ++conflicts;
        }
        for (size_t i = 0; i < list.size(); ++i) {
            Cell a = position_at(*list[i], t);
            Cell b = position_at(*list[i], t + 1);
            if (a == b) continue;
            auto it = who_at.find(std::make_pair(b.x, b.y));
            if (it == who_at.end() || it->second <= i) continue;  // 한 쌍을 한 번만 센다
            if (position_at(*list[it->second], t + 1) == a) ++conflicts;
        }
    }
    return conflicts;
}

// t 시점에 어느 로봇이든 cell 위에 서 있는가?
bool someone_stands_on(const PlanResult& paths, Cell cell, int t) {
    for (const auto& [id, path] : paths) {
        if (position_at(path, t) == cell) return true;
    }
    return false;
}

// initial의 모든 경로에서 (칸, 시각) 쌍을 전부 모은다 — "장애물이 실제로
// 누군가의 길을 막는 시점"을 고르는 데 쓰인다. 두 종류의 칸은 제외한다:
//   - start 칸(t=0): 장애물이 당장 출발도 못 하게 막아버리면 "재계획"이
//     아니라 "처음부터 못 푼다"는 별개의 의미가 된다.
//   - goal 칸(경로의 마지막): 그 로봇은 도착 후 영원히 그 자리에 머문다는
//     Tail Reservation 전제(05장 5.5절)가 있는데, 장애물이 정확히 그
//     목적지를 그 도착 시각에 막아버리면 그 로봇은 어떤 방법으로도(전체
//     재계획이든 선택적 재계획이든) 갈 곳이 없다 — "재계획으로 우회
//     가능한 충돌"이 아니라 "목적지 자체가 봉쇄된, 누구도 못 푸는 상황"
//     이므로 의미 있는 벤치마크 시나리오가 아니다.
//
// 주의 1: 어느 로봇 A의 경로에서는 "지나가는 중간 칸"이라도, 다른 로봇 B의
// *목적지*와 같은 칸일 수 있다(서로 다른 로봇이니까). 그 칸을 장애물로
// 고르면 B는 영원히 도착 못 하는 상황이 되어 똑같은 문제가 생긴다. 그래서
// all_goals(모든 로봇의 목적지 집합)도 함께 받아서, 그 어떤 로봇의
// 목적지와도 겹치지 않는 칸만 후보로 남긴다.
//
// 주의 2: 같은 이유로, 로봇 A의 경로 중간 칸이 다른 로봇 B의 *시작점*과
// 같을 수도 있다. 이때 chosen.t==1인 후보가 뽑히면 current_time(=chosen.t-1)이
// 0이 되는데, path_hits_obstacle은 current_time을 포함해서 검사하므로
// (core/src/prioritized_planner.cpp의 for (t = current_time; ...) 참고) t=0에 그 칸에 서
// 있는 로봇 B가 "이미 장애물 안에 서 있는" 모순 상황에 놓인다. 이 경우
// register_path가 시작 칸 등록에서 실패해 full_replan/replan 둘 다
// 조용히 실패해버려서, "재계획으로 우회 가능한 충돌"이 아닌 데이터가 CSV에
// 섞여 들어간다(직접 코드를 추적해서 확인한 사각지대). all_goals와 똑같은
// 방식으로 all_starts(모든 로봇의 시작점 집합)도 걸러낸다.
//
// 주의 3: all_starts는 "t=0의 위치"만 걸러낸다. current_time(=t-1)이 0보다
// 크면 로봇들은 이미 움직인 뒤라, 다른 로봇 B가 t-1에 마침 그 칸을 지나가는
// 중일 수 있다(B가 앞서 지나가고 A가 뒤따라 들어오는 정상 경로). A가 그 칸에서
// 대기 중이어도 마찬가지다. 그러면 "로봇 바로 위에 장애물이 생기는" 현실에
// 없는 상황이 되어 두 방법 모두 register_path 시작 칸에서 무조건 실패한다
// (수정 전 벤치마크 344개 중 16개가 이 경우였고 전부 양쪽 실패 — 직접 세어서
// 확인). 그래서 t-1 시점에 그 칸 위에 서 있는 로봇이 있으면 후보에서 뺀다.
// (2D GUI도 "현재 로봇이 있는 칸"에는 장애물을 못 놓게 막는다.)
std::vector<SpaceTimeCell> collect_path_cells(const PlanResult& initial,
                                               const std::vector<Cell>& all_goals,
                                               const std::vector<Cell>& all_starts) {
    std::vector<SpaceTimeCell> cells;
    for (const auto& [id, path] : initial) {
        for (size_t i = 0; i < path.size(); ++i) {
            if (i == 0) continue;                  // 이 로봇 자신의 start
            if (i == path.size() - 1) continue;    // 이 로봇 자신의 goal
            Cell here{path[i].x, path[i].y};
            bool is_anyones_goal = false;
            for (const Cell& goal : all_goals) {
                if (goal == here) {
                    is_anyones_goal = true;
                    break;
                }
            }
            if (is_anyones_goal) continue;  // 다른 로봇의 목적지와 우연히 겹침 — 후보 제외
            bool is_anyones_start = false;
            for (const Cell& start : all_starts) {
                if (start == here) {
                    is_anyones_start = true;
                    break;
                }
            }
            if (is_anyones_start) continue;  // 다른 로봇의 시작점과 우연히 겹침 — 후보 제외
            // current_time(=t-1)에 누군가 그 칸 위에 서 있음 — 후보 제외(주의 3)
            if (someone_stands_on(initial, here, path[i].t - 1)) continue;
            cells.push_back(path[i]);
        }
    }
    return cells;
}

// 장애물 고르는 방식(23장 실험 ②).
enum class ObstacleMode {
    kPath,      // 기본: 누군가 지나갈 칸 중 무작위(지금까지와 같음)
    kStanding,  // 그중 "막힌 로봇의 가장 짧은 우회로 위에 이미 도착해 서 있는 로봇이 있는" 칸만
};

// 다른 로봇을 무시하고 벽과 blocked 칸만 피하는 from → to 최단 경로(BFS). 못 가면 빈 목록.
// core의 static_shortest_path와 같은 일을 하지만, 벤치마크가 core 내부 함수에 기대지 않도록 따로 둔다.
std::vector<Cell> bfs_route(const Map& map, Cell from, Cell to, Cell blocked) {
    const int width = map.width();
    auto index = [width](Cell c) { return static_cast<size_t>(c.y * width + c.x); };
    std::vector<int> parent(static_cast<size_t>(width * map.height()), -2);
    std::queue<Cell> frontier;
    parent[index(from)] = -1;
    frontier.push(from);
    while (!frontier.empty()) {
        Cell current = frontier.front();
        frontier.pop();
        if (current == to) break;
        for (const Cell& next : map.neighbors(current)) {
            if (next == current || next == blocked || parent[index(next)] != -2) continue;
            parent[index(next)] = static_cast<int>(index(current));
            frontier.push(next);
        }
    }
    if (parent[index(to)] == -2) return {};
    std::vector<Cell> route;
    for (int i = static_cast<int>(index(to)); i != -1; i = parent[static_cast<size_t>(i)]) {
        route.push_back(Cell{i % width, i / width});
    }
    std::reverse(route.begin(), route.end());
    return route;
}

// standing 조건(23장): 경로 칸 chosen(= 어떤 로봇 W가 chosen.t에 들어갈 칸)에 chosen.t-1에 장애물이 생기면,
// W가 장애물을 피해 가는 가장 짧은 우회로(W의 chosen.t-1 위치 → W의 목적지) 위에, 그 시각에 이미 자기
// 목적지에 도착해 서 있는 다른 로봇 R의 칸이 있는가. 있으면 R의 id, 없으면 -1.
int standing_robot_on_detour(const Map& map, const std::vector<Agent>& agents,
                             const PlanResult& initial, int w_id, const SpaceTimeCell& chosen) {
    const int t0 = chosen.t - 1;
    const Agent* w = nullptr;
    for (const Agent& agent : agents) {
        if (agent.id == w_id) w = &agent;
    }
    Cell from = position_at(initial.at(w_id), t0);
    std::vector<Cell> route = bfs_route(map, from, w->goal, Cell{chosen.x, chosen.y});
    for (size_t i = 1; i < route.size(); ++i) {
        for (const Agent& r : agents) {
            if (r.id == w_id || !(r.goal == route[i])) continue;
            if (arrival_time(initial.at(r.id)) <= t0) return r.id;
        }
    }
    return -1;
}

// 장애물 1~3개를 고른다. 그중 정확히 하나는 collect_path_cells에서 뽑은
// "실제로 어느 로봇이 그 시각에 지나가는 칸"이고, 나머지는 그냥 빈 칸 중
// 무작위로 고른다(장애물이 여러 개 동시에 생기는 상황을 흉내내되, 적어도
// 하나는 반드시 실제 충돌을 일으키게 보장한다).
//
// out_current_time에는 "그 칸에 도착하기 한 스텝 전" 시각을 채운다 — 장애물
// 칸의 시각(chosen.t) 그대로 쓰면 안 된다. 왜냐하면 PrioritizedPlanner::full_replan/replan은
// "current_time 시점에 로봇이 있던 칸"에서부터 재탐색을 시작하는데, 그 칸이
// 곧 장애물 칸이라면 "로봇이 이미 장애물 안에 서 있다"는 풀 수 없는 모순이
// 된다(A* 자체는 출발 칸 점유 검사를 안 해서 경로를 찾지만, 그 경로를
// 등록하는 register_path 단계에서 시작 칸이 이미 장애물 소유라 거절된다 —
// 직접 재현해서 확인한 사실이다). 우리가 원하는 의미는 "장애물이 생긴 그
// 순간, 로봇은 아직 그 칸에 도착하기 전이고 원래는 다음 스텝에 그 칸으로
// 들어갈 예정이었다"이므로, current_time은 chosen.t-1이어야 한다.
//
// 추가 장애물(0~2개)도 어느 로봇의 목적지와도 안 겹치는 칸으로만 고른다 —
// 그 이유는 collect_path_cells의 주석과 같다. 이걸 빠뜨리면, A*가 도달
// 불가능한 목적지를 향해 max_timestep까지 모든 경로를 다 헤매다 실패하는
// 데 수 초가 걸리는 사례가 실제로 재현됐다(직접 디버깅으로 확인).
//
// standing 모드(23장): 주 장애물을 "막힌 로봇의 가장 짧은 우회로 위에 서 있는 로봇이 있는" 칸으로만 고른다.
// 그런 칸이 없으면 빈 목록을 돌려준다 — 호출하는 쪽이 "아무도 안 막음"으로 보고 시나리오를 다시 뽑는다.
std::vector<Cell> make_obstacles_that_actually_block(const Map& map,
                                                       const std::vector<Cell>& free_cells,
                                                       const std::vector<Agent>& agents,
                                                       const PlanResult& initial,
                                                       std::mt19937& rng, int* out_current_time,
                                                       ObstacleMode mode) {
    std::vector<Cell> all_goals;
    std::vector<Cell> all_starts;
    for (const Agent& agent : agents) {
        all_goals.push_back(agent.goal);   // 모든 에이전트의 목적지
        all_starts.push_back(agent.start); // 모든 에이전트의 시작점
    }

    std::vector<SpaceTimeCell> path_cells = collect_path_cells(initial, all_goals, all_starts);
    // path_cells가 비는 경우(모든 로봇이 1~2스텝짜리 짧은 경로일 때 흔함, 또는
    // 중간 칸이 전부 누군가의 목적지와 겹치는 경우)는 충돌시킬 시공간이
    // 없으므로, 장애물을 빈 칸 중 무작위로 두고 current_time=0으로 둔다.
    //
    // 이때 fallback 칸은 누군가의 start와도, 누군가의 goal과도 겹치면 안 된다
    // — current_time=0이면 path_hits_obstacle이 t=0부터 검사하는데
    // (core/src/prioritized_planner.cpp), 겹치는 대상에 따라 서로 다른 이유로 문제가 생긴다:
    //   - start와 겹치면: t=0의 위치가 곧 그 로봇의 start이므로 그 로봇이
    //     "이미 장애물 안에 서 있는" 모순에 빠져 register_path가 실패한다.
    //   - goal과 겹치면: path_hits_obstacle의 check_until이 그 로봇의 도착
    //     시각(last_t)까지 검사하므로 t=last_t에 걸려 "막힌 로봇"으로 잡히고,
    //     reserve_new_obstacles가 current_time부터 영원히 그 칸을 점유시키므로
    //     그 로봇은 목적지 자체가 봉쇄되어 어떤 방법으로도 도착할 수 없다
    //     (collect_path_cells가 goal을 제외하는 것과 같은 이유).
    // (둘 다 직접 코드를 추적해서 확인한 사각지대.) all_starts에도 all_goals에도
    // 속하지 않는 첫 칸을 쓴다 — agents를 만들 때 start끼리도 goal끼리도 서로
    // 겹치지 않게 뽑았을 뿐 start 전체와 goal 전체가 free_cells를 다 채우는
    // 것은 아니므로(개수가 num_agents*2 <= free_cells인 한), 그런 칸이 항상
    // 존재한다.
    Cell blocking_cell = free_cells.front();
    // free_cell들 중 하나인 cell이 어떠한 start 점도 아니고, goal 점도 아니라면 초기 blocking_cell로 초기화
    for (const Cell& cell : free_cells) {
        bool is_taken = false; 
        for (const Cell& start : all_starts) {
            if (start == cell) { is_taken = true; break; }
        }
        if (!is_taken) {
            for (const Cell& goal : all_goals) {
                if (goal == cell) { is_taken = true; break; }
            }
        }
        if (!is_taken) {
            blocking_cell = cell;
            break;
        }
    }
    int current_time = 0;
    if (mode == ObstacleMode::kStanding) {
        // 후보를 무작위 순서로 확인해서 처음 조건에 맞는 것을 쓴다(= 맞는 후보 중 균등하게 하나).
        // 어느 로봇의 경로 칸인지 알아야 하므로, collect_path_cells 결과를 로봇별로 다시 찾는다.
        std::vector<std::pair<int, SpaceTimeCell>> owned;
        for (const SpaceTimeCell& cell : path_cells) {
            for (const auto& [id, path] : initial) {
                int index = cell.t - path.front().t;
                if (index > 0 && static_cast<size_t>(index) < path.size() &&
                    path[static_cast<size_t>(index)] == cell) {
                    owned.emplace_back(id, cell);
                }
            }
        }
        std::shuffle(owned.begin(), owned.end(), rng);
        bool found = false;
        for (const auto& [w_id, cell] : owned) {
            if (standing_robot_on_detour(map, agents, initial, w_id, cell) >= 0) {
                blocking_cell = Cell{cell.x, cell.y};
                current_time = cell.t - 1;
                found = true;
                break;
            }
        }
        if (!found) {
            *out_current_time = 0;
            return {};
        }
    } else if (!path_cells.empty()) {
        std::uniform_int_distribution<size_t> idx_dist(0, path_cells.size() - 1); // 실제 겹치는 점 중 장애물 하나를 균등한 확률로 뽑음.
        const SpaceTimeCell& chosen = path_cells[idx_dist(rng)];
        blocking_cell = Cell{chosen.x, chosen.y};
        current_time = chosen.t - 1;
    }
    *out_current_time = current_time;

    std::vector<Cell> obstacles = {blocking_cell};

    // 나머지 0~2개는 그냥 무작위 빈 칸(중복/누구의 목적지도 아닌 칸)으로 채운다.
    // current_time이 0인 경우(위 fallback 분기) t=0이 검사 범위에 들어가므로,
    // 여기서도 all_starts와 겹치는 칸은 똑같은 이유로 제외해야 한다 — 그렇지
    // 않으면 주 장애물만 고쳐도 추가 장애물이 같은 사각지대를 재현한다.
    // current_time > 0이면 all_starts만으로는 부족하므로, current_time에 로봇이
    // 서 있는 칸도 제외한다(collect_path_cells의 주의 3과 같은 이유).
    std::vector<Cell> candidates;
    for (const Cell& cell : free_cells) {
        if (cell == blocking_cell) continue;
        bool is_anyones_goal = false;
        for (const Cell& goal : all_goals) {
            if (goal == cell) {
                is_anyones_goal = true;
                break;
            }
        }
        if (is_anyones_goal) continue;
        bool is_anyones_start = false;
        for (const Cell& start : all_starts) {
            if (start == cell) {
                is_anyones_start = true;
                break;
            }
        }
        if (is_anyones_start) continue;
        if (someone_stands_on(initial, cell, current_time)) continue;
        candidates.push_back(cell);
    }
    std::shuffle(candidates.begin(), candidates.end(), rng);

    std::uniform_int_distribution<int> extra_count_dist(0, 2); // 0, 1, 2 중 하나를 균등한 확률로 뽑음
    int extra_count = extra_count_dist(rng);
    for (int i = 0; i < extra_count && i < static_cast<int>(candidates.size()); ++i) {
        obstacles.push_back(candidates[static_cast<size_t>(i)]);
    }
    return obstacles;
}

double elapsed_ms(std::chrono::steady_clock::time_point start) {
    auto end = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(end - start).count();
}

// --blocking-obstacles N(35장): 길을 막는 장애물을 정확히 N개로 만든다. 첫 장애물(누군가의 바로 다음 칸)은 위에서 고른 것을 쓰고,
// 나머지 N-1개는 "지금 이후 누군가가 지나갈 칸" 중에서 고른다. N만 바꿔 돌리면 로봇 배치·시각·첫 장애물이 같고 장애물이
// 포함 관계(1개 ⊂ 3개 ⊂ 5개 ⊂ 10개)가 되도록 (1) 고르는 데 별도 난수를 쓰고 (2) 후보가 모자라 버리는 조건을 N과 상관없이 똑같이 둔다.
// 후보가 모자라면 빈 목록(시나리오를 다시 뽑음).
constexpr int kNestedObstacles = 10;
std::vector<Cell> add_blocking_obstacles(const std::vector<Agent>& agents, const PlanResult& initial, Cell first,
                                         int current_time, int count, std::mt19937& extra_rng) {
    std::vector<Cell> candidates;
    for (const Agent& agent : agents) {  // agents 순서로 훑어 표준 라이브러리와 상관없이 같은 순서가 되게
        for (const SpaceTimeCell& c : initial.at(agent.id)) {
            const Cell here{c.x, c.y};
            if (c.t <= current_time || here == first) continue;
            bool bad = std::find(candidates.begin(), candidates.end(), here) != candidates.end();
            for (const Agent& other : agents) bad = bad || other.goal == here || other.start == here;
            if (bad || someone_stands_on(initial, here, current_time)) continue;
            candidates.push_back(here);
        }
    }
    const int need = std::max(kNestedObstacles, count) - 1;
    if (static_cast<int>(candidates.size()) < need) return {};
    std::vector<Cell> obstacles{first};
    for (int i = 0; i < need; ++i) {  // 앞에서부터 하나씩 뽑기(부분 섞기) — 항상 need개를 뽑아 순서를 고정하고 앞의 count-1개만 쓴다
        const size_t left = candidates.size() - static_cast<size_t>(i);
        std::swap(candidates[static_cast<size_t>(i)], candidates[static_cast<size_t>(i) + extra_rng() % left]);
        if (i < count - 1) obstacles.push_back(candidates[static_cast<size_t>(i)]);
    }
    return obstacles;
}

// 다른 로봇이 하나도 없어도 목적지에 못 가는 로봇 수(장애물이 길을 끊음). 이런 로봇이 있으면 어떤 방법으로도 풀 수 없다.
int count_cut_off(const Map& map, const std::vector<Agent>& agents, const PlanResult& initial,
                  const std::vector<Cell>& obstacles, int current_time) {
    Map blocked = map;
    for (const Cell& c : obstacles) blocked.set_obstacle(c.x, c.y);
    int n = 0;
    for (const Agent& agent : agents) {
        if (bfs_route(blocked, position_at(initial.at(agent.id), current_time), agent.goal, Cell{-1, -1}).empty()) ++n;
    }
    return n;
}

// 결과 검산: 로봇끼리 충돌 수 + 지금 이후 장애물 칸을 밟는 로봇 수. 0이어야 한다.
int count_bad(const std::vector<Agent>& agents, const PlanResult& paths, const std::vector<Cell>& obstacles, int current_time) {
    int n = count_conflicts(paths);
    for (const Agent& agent : agents) n += PrioritizedPlanner::path_hits_obstacle(paths.at(agent.id), obstacles, current_time) ? 1 : 0;
    return n;
}

// initial의 agents 중 적어도 한 명이, current_time 이후 시점에 obstacles와
// 실제로 겹치는지 확인한다. PrioritizedPlanner::path_hits_obstacle을 그대로 쓴다 —
// replan()이 "영향받는 로봇"을 판별할 때 쓰는 바로 그 함수이므로, 여기서
// "막혔다"고 판정되면 라이브러리 내부에서도 똑같이 "막혔다"고 판정된다는
// 보장이 생긴다(직접 복제한 로직이 아니라서 기준이 어긋날 일이 없다.)
bool obstacles_actually_block_someone(const std::vector<Agent>& agents, const PlanResult& initial,
                                       const std::vector<Cell>& obstacles, int current_time) {
    for (const Agent& agent : agents) {
        if (PrioritizedPlanner::path_hits_obstacle(initial.at(agent.id), obstacles, current_time)) return true;
    }
    return false;
}

// 한 무작위 시나리오를 만들고, 방법 A/B를 모두 돌려서 결과를 기록한다.
// 호출하는 쪽이 이미 "plan()에 성공하고, 장애물이 실제로 누군가를 막는"
// 시나리오를 확인한 뒤 agents/initial/obstacles/current_time을 넘겨주므로,
// 여기서는 plan_ok=true가 항상 보장된다.
ScenarioResult run_one_scenario(const Map& map, const std::vector<Agent>& agents,
                                 const PlanResult& initial, const std::vector<Cell>& obstacles,
                                 int current_time, const ReplanConfig& replan_config,
                                 const AStarConfig& astar_config) {
    ScenarioResult result;
    result.plan_ok = true;
    result.initial_soc = sum_of_costs(initial);
    result.current_time = current_time;
    result.moving_at_t = 0;
    for (const auto& [id, path] : initial) {
        if (arrival_time(path) > current_time) ++result.moving_at_t;
    }
    // 6번 Park식 비교(26·27장): 영향받은 로봇이 장애물에 "얼마나 뒤에" 닿는지. path_hits_obstacle과 같은 범위를 본다.
    for (const auto& [id, path] : initial) {
        const int check_until = std::max(path.back().t, current_time);
        for (int t = current_time; t <= check_until; ++t) {
            const Cell here = position_at(path, t);
            if (std::find(obstacles.begin(), obstacles.end(), here) != obstacles.end()) {
                ++result.affected_n;
                result.hit_offset_max = std::max(result.hit_offset_max, t - current_time);
                break;
            }
        }
    }

    // 근무표(17장). 처음 계획의 결과이므로 schedule_from_plan으로 읽는다. 21장 5-2부터 두 방법 모두
    // 근무표 버전 replan/full_replan을 부른다 — 예전 버전은 작업 시간이 전부 0일 때만 쓸 수 있다.
    const TaskSchedule schedule = schedule_from_plan(agents, initial);
    result.working_at_t = 0;
    for (const Agent& agent : agents) {
        if (task_state_at(schedule.at(agent.id), current_time) == TaskState::kWorking) {
            ++result.working_at_t;
        }
    }

    // 경로 품질은 타이머 밖에서 계산한다(실행 시간에 섞이지 않게).

    // 방법 A: 전체 재계획 (현재 위치 기준).
    {
        // 재계획 엔진만 astar_config(--tie-break)를 쓴다. 처음 계획(시나리오 만들기)은 기본 규칙
        // 그대로라서, 동점 규칙을 바꿔도 같은 시나리오끼리 비교된다(20장 원칙 3·5).
        PrioritizedPlanner planner_a(map, astar_config);
        auto t0 = std::chrono::steady_clock::now();
        std::optional<PlanResult> full = planner_a.full_replan(agents, initial, schedule, obstacles, current_time);
        result.full_replan_ms = elapsed_ms(t0);
        result.full_replan_ok = full.has_value();
        if (full.has_value()) {
            result.full_replan_soc = sum_of_costs(*full);
            result.full_replan_changed = count_changed(initial, *full, current_time);
            result.full_replan_away = count_away(agents, *full, current_time);
            result.full_replan_delayed = count_delayed(initial, *full);
            result.full_bad = count_bad(agents, *full, obstacles, current_time);
        }
    }

    // 방법 B: 선택적 재계획(Tier 0/1/안전망).
    {
        PrioritizedPlanner planner_b(map, astar_config, replan_config);
        auto t0 = std::chrono::steady_clock::now();
        // --affected-window(6번 Park식)이면 미룬 로봇이 창에 들어올 때마다 다시 부르는 replan_windowed. 계산 시간은 합.
        std::optional<ReplanResult> selective =
            replan_config.affected_window >= 0
                ? planner_b.replan_windowed(agents, initial, schedule, obstacles, current_time)
                : planner_b.replan(agents, initial, schedule, obstacles, current_time);
        result.selective_replan_ms = elapsed_ms(t0);
        result.selective_replan_ok = selective.has_value();
        if (selective.has_value()) {
            result.escalation_tier = selective->escalation_tier;
            result.selective_replan_soc = sum_of_costs(selective->paths);
            result.selective_replan_changed = count_changed(initial, selective->paths, current_time);
            result.selective_replanned = static_cast<int>(selective->replanned_ids.size());
            result.selective_conflicts = count_conflicts(selective->paths);
            result.selective_yielded = static_cast<int>(selective->yielded_ids.size());
            result.selective_away = count_away(agents, selective->paths, current_time);
            result.selective_delayed = count_delayed(initial, selective->paths);
            result.selective_rescued = static_cast<int>(selective->rescued_ids.size());
            result.selective_events = selective->event_times.empty() ? 1 : static_cast<int>(selective->event_times.size());
            result.order_restart = selective->order_restart;
            result.selective_bad = count_bad(agents, selective->paths, obstacles, current_time);
        }
    }

    return result;
}

// 실패 사례 저장(2026-11-20, 사용자 요청 "재계획에 실패하는 경우 찾기"): --dump-failures DIR이면
// 방법 B가 안전망을 쓰거나(escalation_tier == -1) 실패한 시나리오를 DIR/<지도>_<로봇수>_<번호>.json으로 저장한다.
// 파이썬(tools/analyze_failures.py)이 이 파일을 읽어 같은 장면을 그대로 다시 돌리고 원인을 나눈다. 결과에는 영향 없음.
std::string g_dump_dir;

void dump_scenario(const std::string& name, const Map& map, const std::vector<Agent>& agents,
                   const PlanResult& initial, const std::vector<Cell>& obstacles, int current_time,
                   const ScenarioResult& r) {
    std::ofstream out(g_dump_dir + "/" + name + ".json");
    out << "{" << "\n  \"map\": [";
    for (int y = 0; y < map.height(); ++y) {
        out << (y ? "," : "") << "\"";
        for (int x = 0; x < map.width(); ++x) out << (map.is_passable(x, y) ? '.' : '#');
        out << "\"";
    }
    out << "]," << "\n  \"agents\": [";
    for (size_t i = 0; i < agents.size(); ++i) {
        const Agent& a = agents[i];
        out << (i ? "," : "") << "[" << a.id << "," << a.start.x << "," << a.start.y << "," << a.goal.x << ","
            << a.goal.y << "," << a.service_time << "]";
    }
    out << "]," << "\n  \"paths\": {";
    bool first = true;
    for (const Agent& a : agents) {
        out << (first ? "" : ",") << "\"" << a.id << "\": [";
        first = false;
        const Path& path = initial.at(a.id);
        for (size_t i = 0; i < path.size(); ++i) {
            out << (i ? "," : "") << "[" << path[i].x << "," << path[i].y << "," << path[i].t << "]";
        }
        out << "]";
    }
    out << "}," << "\n  \"obstacles\": [";
    for (size_t i = 0; i < obstacles.size(); ++i) {
        out << (i ? "," : "") << "[" << obstacles[i].x << "," << obstacles[i].y << "]";
    }
    out << "]," << "\n  \"current_time\": " << current_time << "," << "\n  \"full_replan_ok\": "
        << (r.full_replan_ok ? 1 : 0) << ", \"selective_replan_ok\": " << (r.selective_replan_ok ? 1 : 0)
        << ", \"escalation_tier\": " << r.escalation_tier << "\n}" << "\n";
}

// plan()에 성공하고, 또한 무작위로 고른 장애물이 실제로 그 plan을 깨뜨리는
// (=적어도 한 로봇의 기존 경로와 실제로 겹치는) 시나리오를 찾을 때까지
// 재시도한다. 둘 중 하나라도 안 되면 표본에서 제외하고 다시 뽑는다 —
//
//   - plan() 자체가 실패: 재계획 비교와는 별개의 문제(A안, 기존 설명대로).
//   - plan()은 성공했지만 장애물이 아무도 안 막음: 이 경우 "재계획이 필요
//     없는" 시나리오인데, 그런 시나리오에 full_replan()/replan()을 돌려보면
//     둘 다 그냥 가볍게 성공해버려서 "재계획 방법 비교"가 아니라 "장애물
//     없는 경우의 우연한 성공"을 측정하는 의미 없는 데이터가 된다. 그래서
//     "기존 경로 그대로 가면 실제로 막히는 시나리오"만 표본으로 삼는다.
//
// max_attempts번 안에 못 찾으면(극히 드문 경우) 마지막 실패를 그대로
// plan_ok=false로 기록하고 멈춘다 — 무한 루프를 막기 위한 안전장치다.
//
// 작업 시간(21장 5-3): service_hi > 0이면 로봇마다 U[service_lo, service_hi] 정수를 service_rng에서
// 뽑는다. rng(로봇 배치·장애물)와 다른 난수 생성기를 쓰므로, 작업 시간을 켜도 rng의 흐름이 그대로라
// 로봇 배치·장애물·장애물 시각이 꺼진 경우와 같다(20장 원칙 5 "짝지은 비교").
ScenarioResult find_solvable_scenario_and_run(const Map& map, int num_agents, std::mt19937& rng,
                                              const ReplanConfig& replan_config,
                                              const AStarConfig& astar_config,
                                              std::mt19937& service_rng, int service_lo,
                                              int service_hi, ObstacleMode obstacle_mode,
                                              int blocking_obstacles, std::mt19937& extra_rng,
                                              const std::string& dump_name) {
    constexpr int kMaxAttempts = 200;

    std::vector<Cell> free_cells = collect_free_cells(map); // 벽이 아닌 모든 Cell들을 수집
    // 버린 이유를 따로 센다: plan_attempts = plan_failures + obstacle_retries + 1(쓴 배치).
    int plan_failures = 0;
    int obstacle_retries = 0;

    for (int attempt = 1; attempt <= kMaxAttempts; ++attempt) {
        std::vector<Agent> agents = make_random_agents(free_cells, num_agents, rng); // 벽이 아닌 모든 Cell 들에서 시작점과 도착점을 랜덤으로 에이전트에 할당
        if (service_hi > 0) {
            std::uniform_int_distribution<int> service_dist(service_lo, service_hi);
            for (Agent& agent : agents) agent.service_time = service_dist(service_rng);
        }

        // 처음 계획은 동점 규칙을 기본으로 두고 시간 상한만 재계획과 맞춘다(--max-timestep).
        AStarConfig initial_config;
        initial_config.max_timestep = astar_config.max_timestep;
        PrioritizedPlanner planner(map, initial_config);
        std::optional<PlanResult> initial = planner.plan(agents);
        if (!initial.has_value()) {
            ++plan_failures;
            if (attempt == kMaxAttempts) {
                ScenarioResult failed;
                failed.plan_ok = false;
                failed.plan_attempts = attempt;
                failed.plan_failures = plan_failures;
                failed.obstacle_retries = obstacle_retries;
                return failed;
            }
            continue;  // 이번 무작위 배치는 초기 계획부터 실패 — 다시 뽑는다.
        }

        int current_time = 0;
        // 장애물을 1~3개를 추출
        std::vector<Cell> obstacles =
            make_obstacles_that_actually_block(map, free_cells, agents, *initial, rng, &current_time,
                                               obstacle_mode);

        if (blocking_obstacles > 0 && !obstacles.empty()) {
            obstacles = add_blocking_obstacles(agents, *initial, obstacles.front(), current_time, blocking_obstacles, extra_rng);
        }

        // 장애물이 실제로 누군가의 기존 경로를 막는지 직접 검증한다 —
        // make_obstacles_that_actually_block이 "경로 중간 칸"에서 골랐다는
        // 사실에만 의존하지 않고, replan()이 실제로 쓰는 판별 함수로 다시
        // 한 번 확인해서 검증 단계를 빠뜨리지 않는다.
        if (obstacles.empty() ||
            !obstacles_actually_block_someone(agents, *initial, obstacles, current_time)) {
            ++obstacle_retries;
            if (attempt == kMaxAttempts) {
                ScenarioResult failed;
                failed.plan_ok = false;
                failed.plan_attempts = attempt;
                failed.plan_failures = plan_failures;
                failed.obstacle_retries = obstacle_retries;
                return failed;
            }
            continue;  // 이번 장애물은 아무도 안 막음 — 처음부터 다시 뽑는다.
        }

        ScenarioResult result =
            run_one_scenario(map, agents, *initial, obstacles, current_time, replan_config, astar_config);
        result.obstacle_n = static_cast<int>(obstacles.size());
        if (blocking_obstacles > 0) result.cut_off_n = count_cut_off(map, agents, *initial, obstacles, current_time);
        result.plan_attempts = attempt;
        result.plan_failures = plan_failures;
        result.obstacle_retries = obstacle_retries;
        if (!g_dump_dir.empty() && (!result.selective_replan_ok || result.escalation_tier == -1)) {
            dump_scenario(dump_name, map, agents, *initial, obstacles, current_time, result);
        }
        return result;
    }

    ScenarioResult failed;
    failed.plan_ok = false;
    failed.plan_attempts = kMaxAttempts;
    failed.plan_failures = plan_failures;
    failed.obstacle_retries = obstacle_retries;
    return failed;
}

// 한 trial(맵 x 로봇수 x 반복 번호)을 가리키는 작업 단위. map은 포인터로
// 들고 있다 — Map은 main()의 maps 벡터 안에서 트라이얼 실행 내내 살아있고,
// 복사하면 32x32 격자를 매번 복사하는 낭비가 생기기 때문이다.
struct Task {
    const Map* map;
    const char* map_name;
    int num_agents;
    int trial;
    uint32_t seed;  // 이 task 전용 시드 — 스레드 간에 절대 공유하지 않는다.
    ReplanConfig replan_config;  // 방법 B(replan)의 설정(--tiers). 모든 task가 같은 값.
    int service_lo{0};           // 작업 시간 분포 U[service_lo, service_hi](--service). hi가 0이면 끔.
    int service_hi{0};
    AStarConfig astar_config;    // 재계획 엔진의 A* 설정(--tie-break). 처음 계획에는 안 쓴다.
    ObstacleMode obstacle_mode{ObstacleMode::kPath};  // --obstacle-mode(23장)
    int blocking_obstacles{0};   // --blocking-obstacles(35장). 0이면 끔(예전처럼 1~3개, 하나만 확실히 막음)
};

// 작업 하나를 처리해서 CSV 한 줄(개행 포함)을 문자열로 만들어 돌려준다.
// std::cout에 직접 쓰지 않는 이유: 여러 스레드가 동시에 출력하면 줄이
// 서로 섞이기 때문이다(예: 두 줄의 글자가 한 줄에 뒤섞여 찍힘) — 대신
// 각자 자기 결과를 문자열로 모아두고, main()이 task 순서대로(스레드가
// 어떤 순서로 끝났든 상관없이) 한 번에 출력한다.
std::string run_task(const Task& task) {
    std::mt19937 rng(task.seed);  // 이 task만의 독립 RNG — 다른 스레드와 공유 없음.
    // 작업 시간 전용 RNG. 같은 task 씨앗에서 만들지만 rng와 다른 흐름이다(21장 21.2).
    std::seed_seq service_seed{task.seed, 1u};
    std::mt19937 service_rng(service_seed);
    std::seed_seq extra_seed{task.seed, 2u};  // 길을 막는 장애물을 더 고르는 난수(35장)
    std::mt19937 extra_rng(extra_seed);
    ScenarioResult r = find_solvable_scenario_and_run(*task.map, task.num_agents, rng,
                                                      task.replan_config, task.astar_config,
                                                      service_rng,
                                                      task.service_lo, task.service_hi,
                                                      task.obstacle_mode,
                                                      task.blocking_obstacles, extra_rng,
                                                      std::string(task.map_name) + "_" +
                                                          std::to_string(task.num_agents) + "_" +
                                                          std::to_string(task.trial));

    std::ostringstream out;
    out << task.map_name << "," << task.num_agents << "," << task.trial << ","
        << r.plan_attempts << "," << (r.plan_ok ? 1 : 0) << "," << (r.full_replan_ok ? 1 : 0)
        << "," << r.full_replan_ms << "," << (r.selective_replan_ok ? 1 : 0) << ","
        << r.selective_replan_ms << "," << r.escalation_tier << "," << r.initial_soc << ","
        << r.full_replan_soc << "," << r.full_replan_changed << "," << r.selective_replan_soc << ","
        << r.selective_replan_changed << "," << r.selective_replanned << "," << r.selective_conflicts
        << "," << r.selective_yielded << "," << r.full_replan_away << "," << r.selective_away << ","
        << r.current_time << "," << r.working_at_t << "," << r.full_replan_delayed << ","
        << r.selective_delayed << "," << r.selective_rescued << "," << r.moving_at_t << "," << r.plan_failures << ","
        << r.obstacle_retries << "," << r.affected_n << "," << r.hit_offset_max << "," << r.selective_events << "," << r.order_restart;
    if (task.blocking_obstacles > 0) {
        out << "," << r.obstacle_n << "," << r.cut_off_n << "," << r.full_bad << "," << r.selective_bad;
    }
    out << "\n";
    return out.str();
}

}  // namespace

int main(int argc, char** argv) {
    // 기본 실행: 32x32 맵, 로봇 5/10/20/40대, 50회(기존 결과와 동일한 설정).
    // --large    : 규모 확장 실험 — 64x64 맵, 로봇 50/100/150/200대.
    //              장애물은 그대로 1~3칸이라 "넓은 곳에서 국소적으로 막히는"
    //              상황이 된다. 전체 재계획은 로봇 수에 비례해 비싸지고,
    //              선택적 재계획은 영향받은 로봇만 다시 계산하므로 규모가 커질수록
    //              시간 차이가 벌어지는지를 보는 실험이다.
    // --repeats N: 반복 횟수(기본 50).
    // --tiers K  : 선택적 재계획이 "막은 로봇"을 몇 단계까지 추적할지
    //              (ReplanConfig::max_escalation_tiers, 기본 1). 시나리오 생성은
    //              이 값과 무관하므로 K만 바꿔 돌리면 같은 시나리오에서 비교된다.
    // --order O  : 선택적 재계획의 등록 순서(ReplanConfig::order, 12장).
    //              priority(기본, 원래 방식) | fixed-first(고정 로봇 먼저 + 구조 로봇은 뒤에).
    //              --tiers와 마찬가지로 시나리오 생성과 무관하다.
    // --reachability : 도달성 검사를 켠다(ReplanConfig::check_reachability, 13장).
    // --rescue R : 구조 로봇 고르는 방법(ReplanConfig::rescue_selection, 13장).
    //              blocked(기본, 막혀 본 모든 칸의 주인) | path(최단 경로와 부딪히는 로봇만).
    // --yield    : 재계획이 성공한 뒤 늦어진 로봇이 있으면 서 있는 로봇에게 비켜 달라고 한 번 더
    //              시도한다(ReplanConfig::request_yield, 19장).
    // --yield-min-delay N : 가장 빠른 도착보다 N스텝 이상 늦은 로봇이 있을 때만 시도(기본 1).
    // --service LO HI : 로봇마다 작업 시간을 U[LO, HI] 정수로 준다(21장 5-3). 별도 난수라서 로봇 배치·
    //                    장애물은 옵션이 없을 때와 같다. 없으면 전부 0(예전과 같음).
    bool large = false;
    // --huge : 더 큰 규모(23장 추가 실험) — 128x128 맵, 로봇 300/500/750/1000대.
    bool huge = false;
    // --max-timestep N : A* 시간 상한(기본 256, --huge면 512). 처음 계획과 두 재계획 모두에 적용.
    int max_timestep = -1;
    // --agents a,b,c : 로봇 수 목록을 직접 지정(맵 크기는 --large/--huge로 정함).
    std::vector<int> custom_counts;
    int repeats = 50;
    int service_lo = 0;
    int service_hi = 0;
    // --tie-break R : 재계획 엔진의 A* 동점 규칙(21장 5-5). larger-g(기본) | smaller-g | random:SEED.
    //                 처음 계획은 기본 규칙 그대로라 시나리오는 같다.
    AStarConfig astar_config;
    // --threads N : 동시에 돌릴 스레드 수(23장). 기본은 CPU 수. 시간을 깨끗하게 잴 때 1.
    // --obstacle-mode M : path(기본, 지금까지와 같음) | standing(우회로에 서 있는 로봇이 있는 장면, 23장)
    // --blocking-obstacles N : 길을 막는 장애물을 정확히 N개(35장). 없으면 예전과 같음(1~3개, 하나만 확실히 막음).
    int blocking_obstacles = 0;
    unsigned int requested_threads = 0;
    ObstacleMode obstacle_mode = ObstacleMode::kPath;
    ReplanConfig replan_config;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--large") {
            large = true;
        } else if (arg == "--huge") {
            huge = true;
        } else if (arg == "--max-timestep" && i + 1 < argc) {
            max_timestep = std::atoi(argv[++i]);
        } else if (arg == "--agents" && i + 1 < argc) {
            std::stringstream list(argv[++i]);
            std::string item;
            while (std::getline(list, item, ',')) custom_counts.push_back(std::atoi(item.c_str()));
        } else if (arg == "--repeats" && i + 1 < argc) {
            repeats = std::atoi(argv[++i]);
        } else if (arg == "--tiers" && i + 1 < argc) {
            replan_config.max_escalation_tiers = std::atoi(argv[++i]);
        } else if (arg == "--order" && i + 1 < argc) {
            std::string value = argv[++i];
            if (value == "priority") {
                replan_config.order = ReplanOrder::kPriority;
            } else if (value == "fixed-first") {
                replan_config.order = ReplanOrder::kFixedFirst;
            } else {
                std::cerr << "--order must be priority or fixed-first\n";
                return 1;
            }
        } else if (arg == "--reachability") {
            replan_config.check_reachability = true;
        } else if (arg == "--yield") {
            replan_config.request_yield = true;
        } else if (arg == "--service" && i + 2 < argc) {
            service_lo = std::atoi(argv[++i]);
            service_hi = std::atoi(argv[++i]);
            if (service_lo < 0 || service_hi < service_lo) {
                std::cerr << "--service needs 0 <= LO <= HI\n";
                return 1;
            }
        } else if (arg == "--threads" && i + 1 < argc) {
            int value = std::atoi(argv[++i]);
            if (value < 1) {
                std::cerr << "--threads must be >= 1\n";
                return 1;
            }
            requested_threads = static_cast<unsigned int>(value);
        } else if (arg == "--obstacle-mode" && i + 1 < argc) {
            std::string value = argv[++i];
            if (value == "path") {
                obstacle_mode = ObstacleMode::kPath;
            } else if (value == "standing") {
                obstacle_mode = ObstacleMode::kStanding;
            } else {
                std::cerr << "--obstacle-mode must be path or standing\n";
                return 1;
            }
        } else if (arg == "--blocking-obstacles" && i + 1 < argc) {
            blocking_obstacles = std::atoi(argv[++i]);
            if (blocking_obstacles < 1) {
                std::cerr << "--blocking-obstacles must be >= 1\n";
                return 1;
            }
        } else if (arg == "--tie-break" && i + 1 < argc) {
            std::string value = argv[++i];
            if (value == "larger-g") {
                astar_config.tie_break = TieBreak::kLargerG;
            } else if (value == "smaller-g") {
                astar_config.tie_break = TieBreak::kSmallerG;
            } else if (value.rfind("random:", 0) == 0) {
                astar_config.tie_break = TieBreak::kRandom;
                astar_config.tie_seed = static_cast<uint32_t>(std::stoul(value.substr(7)));
            } else {
                std::cerr << "--tie-break must be larger-g, smaller-g or random:SEED\n";
                return 1;
            }
        } else if (arg == "--order-restarts" && i + 1 < argc) {
            // 안전망 ②(30장): 전체 재계획까지 실패했을 때만 처음 영향받은 로봇 순서를 바꿔 최대 N번 다시.
            replan_config.order_restarts = std::atoi(argv[++i]);
        } else if (arg == "--restart-seed" && i + 1 < argc) {
            replan_config.restart_seed = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--dump-failures" && i + 1 < argc) {
            g_dump_dir = argv[++i];
        } else if (arg == "--affected-window" && i + 1 < argc) {
            // 6번 Park식(27장 P1): 지금부터 W스텝 안에 장애물에 닿는 로봇만 지금 다시 계획, 나머지는 창에 들어올 때.
            replan_config.affected_window = std::atoi(argv[++i]);
        } else if (arg == "--yield-min-delay" && i + 1 < argc) {
            replan_config.yield_min_delay = std::atoi(argv[++i]);
        } else if (arg == "--rescue" && i + 1 < argc) {
            std::string value = argv[++i];
            if (value == "blocked") {
                replan_config.rescue_selection = RescueSelection::kBlockedCells;
            } else if (value == "path") {
                replan_config.rescue_selection = RescueSelection::kShortestPathConflicts;
            } else {
                std::cerr << "--rescue must be blocked or path\n";
                return 1;
            }
        } else {
            std::cerr << "usage: run_benchmark [--large | --huge] [--agents a,b,c] [--max-timestep N] [--repeats N] [--tiers K] "
                         "[--order priority|fixed-first] [--reachability] [--rescue blocked|path] [--yield] [--yield-min-delay N] [--service LO HI] [--tie-break larger-g|smaller-g|random:SEED] [--threads N] [--obstacle-mode path|standing] [--blocking-obstacles N] [--affected-window W] [--dump-failures DIR] [--order-restarts N] [--restart-seed S]\n";
            return 1;
        }
    }
    const std::vector<int> agent_counts =
        !custom_counts.empty() ? custom_counts
        : huge    ? std::vector<int>{300, 500, 750, 1000}
        : large ? std::vector<int>{50, 100, 150, 200}
                : std::vector<int>{5, 10, 20, 40};
    const int kRepeats = repeats;
    const int map_size = huge ? 128 : (large ? 64 : kMapSize);
    // 128x128에서는 먼 거리 경로가 256스텝에 가까워 시간 상한 때문에 실패·느린 탐색이 생기므로 512를 기본으로 한다.
    if (max_timestep < 0) max_timestep = huge ? 512 : AStarConfig{}.max_timestep;
    astar_config.max_timestep = max_timestep;

    struct NamedMap {
        const char* name;
        Map map;
    };
    std::vector<NamedMap> maps;
    maps.push_back({"open", make_open_map(map_size)});
    maps.push_back({"corridor", make_corridor_map(map_size)});

    // (A안 명시) 이 CSV의 모든 행은 "장애물이 생기기 전, 초기 plan()에
    // 이미 성공한 시나리오"만 표본으로 삼는다 — 초기 계획 자체가 실패하는
    // 무작위 배치는 재시도해서 버리고 다시 뽑는다(find_solvable_scenario_and_run).
    // plan_attempts 컬럼이 "이 trial을 채우려고 몇 번 다시 뽑았는지"를
    // 보여준다 — 1보다 크면 그만큼 초기 설계가 어려웠다는 뜻이고, 이 값이
    // 로봇 수가 늘수록 커지는 추세 자체가 "초기 설계 난이도" 지표로 쓸 수 있다.
    std::cerr << "[note] every row's initial plan() already succeeded — scenarios where the "
                 "initial plan failed were retried (see plan_attempts column).\n";

    // 작업 목록을 미리 전부 만든다. 각 task의 seed는 (map, num_agents, trial)
    // 조합으로 결정되는 고유한 값이라서, 어떤 스레드가 몇 번째로 이 task를
    // 처리하든 — 즉 실행 순서가 매번 달라지더라도 — 항상 같은 무작위
    // 시나리오를 만든다. 그래서 멀티스레드로 돌려도 같은 시드로 실행하면
    // 항상 같은 CSV가 나온다(재현성 보장).
    constexpr uint32_t kBaseSeed = 12345;
    std::vector<Task> tasks;
    for (const NamedMap& named_map : maps) {
        for (int num_agents : agent_counts) {
            for (int trial = 0; trial < kRepeats; ++trial) {
                uint32_t seed = kBaseSeed + static_cast<uint32_t>(tasks.size());
                tasks.push_back(
                    Task{&named_map.map, named_map.name, num_agents, trial, seed, replan_config,
                         service_lo, service_hi, astar_config, obstacle_mode, blocking_obstacles});
            }
        }
    }

    // task 순서대로 결과 문자열을 채워 넣을 자리를 미리 마련해둔다 —
    // 스레드가 끝나는 순서는 뒤죽박죽이어도, 출력만큼은 항상 task 순서
    // (map -> num_agents -> trial)대로 나가게 하기 위해서다.
    std::vector<std::string> results(tasks.size());
    std::atomic<size_t> next_task_index{0};

    // thread 설정
    unsigned int num_threads = std::thread::hardware_concurrency(); // PC가 쓸 수 있느 thread 갯수를 return
    if (num_threads == 0) num_threads = 4;  // hardware_concurrency가 알 수 없다고 보고하면 4로 폴백.
    if (requested_threads > 0) num_threads = requested_threads;
    num_threads = std::min<unsigned int>(num_threads, static_cast<unsigned int>(tasks.size())); // thread 자원낭비를 방지 (ex. task가 8개인데 thread가 16개 일 때, thread를 8개만 사용)

    std::cerr << "[note] running " << tasks.size() << " trials on " << num_threads
              << " threads.\n";

    auto worker = [&]() {
        while (true) {
            size_t i = next_task_index.fetch_add(1);
            if (i >= tasks.size()) break;
            results[i] = run_task(tasks[i]);
        }
    };

    std::vector<std::thread> workers;
    for (unsigned int t = 0; t < num_threads; ++t) workers.emplace_back(worker);
    for (std::thread& t : workers) t.join();

    std::cout << "map,num_agents,trial,plan_attempts,plan_ok,full_replan_ok,full_replan_ms,"
                 "selective_replan_ok,selective_replan_ms,escalation_tier,initial_soc,"
                 "full_replan_soc,full_replan_changed,selective_replan_soc,"
                 "selective_replan_changed,selective_replanned,selective_conflicts,selective_yielded,full_replan_away,selective_away,"
                 "current_time,working_at_t,full_replan_delayed,selective_delayed,selective_rescued,moving_at_t,"
                 "plan_failures,obstacle_retries,affected_n,hit_offset_max,selective_events,order_restart";
    if (blocking_obstacles > 0) std::cout << ",obstacle_n,cut_off_n,full_bad,selective_bad";
    std::cout << "\n";
    for (const std::string& line : results) std::cout << line;

    return 0;
}

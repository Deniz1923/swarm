#include "swarm/plan/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

namespace swarm::plan {

PathResult plan_astar(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config) {
    PathResult result{};
    if (!map.in_bounds(start.x, start.y) || !map.in_bounds(goal.x, goal.y) ||
        map.is_blocked(start.x, start.y, config.sim_time_s) ||
        map.is_blocked(goal.x, goal.y, config.sim_time_s)) {
        return result;
    }

    const int w = map.width();
    const int h = map.height();
    const std::size_t total = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    auto idx = [w](int x, int y) -> std::size_t {
        return static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x);
    };

    constexpr double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(total, kInf);
    std::vector<int> parent(total, -1);

    struct Node {
        double f = 0.0;
        double g = 0.0;
        int x = 0;
        int y = 0;
        bool operator>(const Node& other) const noexcept { return f > other.f; }
    };

    auto heuristic = [&](int x, int y) -> double {
        return std::hypot(static_cast<double>(goal.x - x), static_cast<double>(goal.y - y));
    };

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    const std::size_t start_i = idx(start.x, start.y);
    g_score[start_i] = 0.0;
    open.push(Node{.f = heuristic(start.x, start.y), .g = 0.0, .x = start.x, .y = start.y});

    constexpr std::array<std::pair<int, int>, 8> kDirs{{
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1},
    }};

    while (!open.empty()) {
        const Node cur = open.top();
        open.pop();
        const std::size_t cur_i = idx(cur.x, cur.y);
        if (cur.g > g_score[cur_i]) {
            continue;  // Stale PQ entry
        }
        if (cur.x == goal.x && cur.y == goal.y) {
            result.found = true;
            result.total_cost = cur.g;
            int trace = static_cast<int>(cur_i);
            while (trace != -1) {
                result.waypoints.push_back(GridCoord{trace % w, trace / w});
                trace = parent[static_cast<std::size_t>(trace)];
            }
            std::reverse(result.waypoints.begin(), result.waypoints.end());
            return result;
        }

        for (auto [dx, dy] : kDirs) {
            const int nx = cur.x + dx;
            const int ny = cur.y + dy;
            if (map.is_blocked(nx, ny, config.sim_time_s)) {
                continue;
            }
            const double step_dist = (dx != 0 && dy != 0) ? 1.4142135623730951 : 1.0;
            const double risk = map.threat_risk(static_cast<double>(nx), static_cast<double>(ny), config.sim_time_s);
            const double tentative_g = cur.g + step_dist * (1.0 + config.risk_weight * risk);
            const std::size_t next_i = idx(nx, ny);
            if (tentative_g < g_score[next_i]) {
                g_score[next_i] = tentative_g;
                parent[next_i] = static_cast<int>(cur_i);
                open.push(Node{.f = tentative_g + heuristic(nx, ny), .g = tentative_g, .x = nx, .y = ny});
            }
        }
    }

    return result;
}

}  // namespace swarm::plan

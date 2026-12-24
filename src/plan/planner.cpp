#include "swarm/plan/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <utility>

namespace swarm::plan {
namespace {

constexpr double kSqrt2 = 1.4142135623730951;

[[nodiscard]] std::size_t grid_index(int x, int y, int w) noexcept {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(w) +
           static_cast<std::size_t>(x);
}

/// Bresenham ray that rejects corner cutting through blocked cells.
[[nodiscard]] bool grid_line_of_sight(
    const env::TacticalMap& map,
    GridCoord a,
    GridCoord b,
    double sim_time_s) noexcept {
    if (map.is_blocked(a.x, a.y, sim_time_s) || map.is_blocked(b.x, b.y, sim_time_s)) {
        return false;
    }
    int x = a.x;
    int y = a.y;
    const int dx = std::abs(b.x - a.x);
    const int dy = std::abs(b.y - a.y);
    const int sx = (b.x > a.x) ? 1 : ((b.x < a.x) ? -1 : 0);
    const int sy = (b.y > a.y) ? 1 : ((b.y < a.y) ? -1 : 0);
    int err = dx - dy;
    while (x != b.x || y != b.y) {
        const int e2 = 2 * err;
        int nx = x;
        int ny = y;
        if (e2 > -dy) {
            err -= dy;
            nx += sx;
        }
        if (e2 < dx) {
            err += dx;
            ny += sy;
        }
        if (nx != x && ny != y) {
            if (map.is_blocked(nx, y, sim_time_s) || map.is_blocked(x, ny, sim_time_s)) {
                return false;
            }
        }
        x = nx;
        y = ny;
        if (map.is_blocked(x, y, sim_time_s)) {
            return false;
        }
    }
    return true;
}

struct SegmentMetrics {
    double length = 0.0;
    double risk_exposure = 0.0;
};

[[nodiscard]] SegmentMetrics segment_metrics(
    const env::TacticalMap& map,
    Vec2 a,
    Vec2 b,
    double sim_time_s) noexcept {
    const double dist = distance(a, b);
    if (dist <= 1e-12) {
        return {};
    }
    const int samples = std::max(2, static_cast<int>(std::ceil(dist * 2.0)));
    double risk_sum = 0.0;
    for (int i = 1; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Vec2 p{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
        risk_sum += map.threat_risk(p.x, p.y, sim_time_s);
    }
    const double avg_risk = risk_sum / static_cast<double>(samples);
    return SegmentMetrics{.length = dist, .risk_exposure = dist * avg_risk};
}

[[nodiscard]] double cost_from_metrics(const SegmentMetrics& m, const PlannerConfig& cfg) noexcept {
    return m.length + cfg.risk_weight * m.risk_exposure + cfg.fuel_weight * m.length;
}

void finalize_grid_path(
    PathResult& result,
    const env::TacticalMap& map,
    const PlannerConfig& config,
    double total_cost) {
    result.found = true;
    result.total_cost = total_cost;
    result.path.reserve(result.waypoints.size());
    for (const GridCoord& wp : result.waypoints) {
        result.path.push_back(Vec2{static_cast<double>(wp.x), static_cast<double>(wp.y)});
    }
    SegmentMetrics total{};
    for (std::size_t i = 1; i < result.path.size(); ++i) {
        const SegmentMetrics seg =
            segment_metrics(map, result.path[i - 1], result.path[i], config.sim_time_s);
        total.length += seg.length;
        total.risk_exposure += seg.risk_exposure;
    }
    result.length = total.length;
    result.risk_exposure = total.risk_exposure;
    result.fuel_used = total.length;
}

struct SearchNode {
    double f = 0.0;
    double g = 0.0;
    int x = 0;
    int y = 0;
    bool operator>(const SearchNode& other) const noexcept { return f > other.f; }
};

/// Shared implementation for A* (use_theta=false) and Theta* (use_theta=true).
PathResult plan_grid(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config,
    bool use_theta) {
    PathResult result{};
    if (!map.in_bounds(start.x, start.y) || !map.in_bounds(goal.x, goal.y) ||
        map.is_blocked(start.x, start.y, config.sim_time_s) ||
        map.is_blocked(goal.x, goal.y, config.sim_time_s)) {
        return result;
    }

    const int w = map.width();
    const int h = map.height();
    const std::size_t total = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    auto idx = [w](int x, int y) -> std::size_t { return grid_index(x, y, w); };

    const double inf = std::numeric_limits<double>::infinity();
    const bool has_fuel_limit =
        std::isfinite(config.max_fuel) && config.max_fuel > 0.0;
    std::vector<double> g_score(total, inf);
    std::vector<double> len_score(total, inf);
    std::vector<int> parent(total, -1);

    auto heuristic = [&](int x, int y) -> double {
        return std::hypot(
            static_cast<double>(goal.x - x), static_cast<double>(goal.y - y));
    };

    std::priority_queue<SearchNode, std::vector<SearchNode>, std::greater<SearchNode>> open;
    const std::size_t start_i = idx(start.x, start.y);
    const std::size_t goal_i = idx(goal.x, goal.y);
    g_score[start_i] = 0.0;
    len_score[start_i] = 0.0;
    parent[start_i] = static_cast<int>(start_i);
    open.push(SearchNode{.f = heuristic(start.x, start.y), .g = 0.0, .x = start.x, .y = start.y});

    constexpr std::array<std::pair<int, int>, 8> kDirs{{
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1},
    }};

    auto finish = [&](std::size_t goal_index, double g_cost) {
        result.waypoints.clear();
        int trace = static_cast<int>(goal_index);
        const int start_int = static_cast<int>(start_i);
        while (trace != -1) {
            const int tx = trace % w;
            const int ty = trace / w;
            result.waypoints.push_back(GridCoord{tx, ty});
            if (trace == start_int) {
                break;
            }
            trace = parent[static_cast<std::size_t>(trace)];
        }
        std::reverse(result.waypoints.begin(), result.waypoints.end());
        finalize_grid_path(result, map, config, g_cost);
    };

    while (!open.empty()) {
        const SearchNode cur = open.top();
        open.pop();
        const std::size_t cur_i = idx(cur.x, cur.y);
        if (cur.g > g_score[cur_i] + 1e-12) {
            continue;
        }
        if (cur_i == goal_i) {
            finish(cur_i, cur.g);
            return result;
        }

        for (auto [dx, dy] : kDirs) {
            const int nx = cur.x + dx;
            const int ny = cur.y + dy;
            if (map.is_blocked(nx, ny, config.sim_time_s)) {
                continue;
            }
            if (dx != 0 && dy != 0) {
                // Prevent cutting diagonally through blocked corners.
                if (map.is_blocked(cur.x + dx, cur.y, config.sim_time_s) ||
                    map.is_blocked(cur.x, cur.y + dy, config.sim_time_s)) {
                    continue;
                }
            }
            const std::size_t next_i = idx(nx, ny);
            const double step_dist = (dx != 0 && dy != 0) ? kSqrt2 : 1.0;

            // Always consider the conservative step through cur.
            const double risk =
                map.threat_risk(static_cast<double>(nx), static_cast<double>(ny), config.sim_time_s);
            double best_g = std::numeric_limits<double>::infinity();
            double best_len = std::numeric_limits<double>::infinity();
            int best_parent = -1;

            const double via_cur_g =
                cur.g + step_dist * (1.0 + config.risk_weight * risk + config.fuel_weight);
            const double via_cur_len = len_score[cur_i] + step_dist;
            if (!has_fuel_limit || via_cur_len <= config.max_fuel + 1e-9) {
                best_g = via_cur_g;
                best_len = via_cur_len;
                best_parent = static_cast<int>(cur_i);
            }

            // Theta* shortcut: compare the LOS path via parent(u) too. For risk-weighted
            // costs the straight shortcut can be worse than the grid-aligned step.
            if (use_theta && parent[cur_i] >= 0) {
                const std::size_t theta_parent_i = static_cast<std::size_t>(parent[cur_i]);
                if (theta_parent_i != cur_i) {
                    const GridCoord theta_parent{
                        static_cast<int>(theta_parent_i) % w,
                        static_cast<int>(theta_parent_i) / w};
                    if (grid_line_of_sight(map, theta_parent, GridCoord{nx, ny}, config.sim_time_s)) {
                        const SegmentMetrics seg = segment_metrics(
                            map,
                            Vec2{static_cast<double>(theta_parent.x),
                                 static_cast<double>(theta_parent.y)},
                            Vec2{static_cast<double>(nx), static_cast<double>(ny)},
                            config.sim_time_s);
                        const double via_g = g_score[theta_parent_i] + cost_from_metrics(seg, config);
                        const double via_len = len_score[theta_parent_i] + seg.length;
                        const bool via_feasible =
                            !has_fuel_limit || via_len <= config.max_fuel + 1e-9;
                        // Prefer the any-angle parent on cost ties to collapse collinear steps.
                        if (via_feasible && via_g <= best_g + 1e-12) {
                            best_g = via_g;
                            best_len = via_len;
                            best_parent = static_cast<int>(theta_parent_i);
                        }
                    }
                }
            }

            if (best_parent < 0) {
                continue;
            }
            if (best_g < g_score[next_i] - 1e-12) {
                g_score[next_i] = best_g;
                len_score[next_i] = best_len;
                parent[next_i] = best_parent;
                open.push(SearchNode{
                    .f = best_g + heuristic(nx, ny), .g = best_g, .x = nx, .y = ny});
            }
        }
    }

    return result;
}

}  // namespace

PathResult plan_astar(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config) {
    return plan_grid(map, start, goal, config, false);
}

PathResult plan_theta_star(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config) {
    return plan_grid(map, start, goal, config, true);
}

PathResult plan_rrt_star(
    const env::TacticalMap& map,
    Vec2 start,
    Vec2 goal,
    RrtConfig config) {
    PathResult result{};
    config.max_iterations = std::max(1, config.max_iterations);
    config.step_size = std::max(0.25, config.step_size);
    if (map.is_blocked_at(start.x, start.y, config.sim_time_s) ||
        map.is_blocked_at(goal.x, goal.y, config.sim_time_s)) {
        return result;
    }

    struct Node {
        Vec2 pos{};
        int parent = -1;
        double cost = 0.0;
    };
    std::vector<Node> nodes;
    nodes.reserve(static_cast<std::size_t>(config.max_iterations) + 1);
    nodes.push_back(Node{.pos = start, .parent = -1, .cost = 0.0});

    std::mt19937_64 rng(config.seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const double max_x = static_cast<double>(map.width() - 1);
    const double max_y = static_cast<double>(map.height() - 1);
    const double planning_radius = config.step_size * 2.5;
    PlannerConfig cost_cfg{};
    cost_cfg.risk_weight = config.risk_weight;
    cost_cfg.fuel_weight = config.fuel_weight;
    cost_cfg.sim_time_s = config.sim_time_s;

    auto path_cost_between = [&](Vec2 a, Vec2 b) -> double {
        return cost_from_metrics(segment_metrics(map, a, b, config.sim_time_s), cost_cfg);
    };

    int goal_parent = -1;
    double best_goal_cost = std::numeric_limits<double>::infinity();

    for (int iter = 0; iter < config.max_iterations; ++iter) {
        Vec2 sample{};
        if (unit(rng) < config.goal_bias) {
            sample = goal;
        } else {
            sample = Vec2{unit(rng) * max_x, unit(rng) * max_y};
        }

        int nearest_idx = 0;
        double nearest_d2 = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            const double d2 = length_sq(nodes[i].pos - sample);
            if (d2 < nearest_d2) {
                nearest_d2 = d2;
                nearest_idx = static_cast<int>(i);
            }
        }

        const Vec2 nearest_pos = nodes[static_cast<std::size_t>(nearest_idx)].pos;
        const double d = distance(nearest_pos, sample);
        Vec2 new_pos = sample;
        if (d > config.step_size) {
            new_pos = nearest_pos + (sample - nearest_pos) * (config.step_size / d);
        }
        if (map.is_blocked_at(new_pos.x, new_pos.y, config.sim_time_s) ||
            !map.segment_clear(nearest_pos, new_pos, config.sim_time_s)) {
            continue;
        }

        // Choose best parent inside radius (RRT*).
        int best_parent = nearest_idx;
        double best_cost = nodes[static_cast<std::size_t>(nearest_idx)].cost +
                           path_cost_between(nearest_pos, new_pos);
        std::vector<int> near_nodes;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (distance(nodes[i].pos, new_pos) <= planning_radius) {
                near_nodes.push_back(static_cast<int>(i));
                if (!map.segment_clear(nodes[i].pos, new_pos, config.sim_time_s)) {
                    continue;
                }
                const double cand = nodes[i].cost + path_cost_between(nodes[i].pos, new_pos);
                if (cand < best_cost - 1e-12) {
                    best_cost = cand;
                    best_parent = static_cast<int>(i);
                }
            }
        }

        const int new_idx = static_cast<int>(nodes.size());
        nodes.push_back(Node{.pos = new_pos, .parent = best_parent, .cost = best_cost});

        // Rewire nearby nodes through the new node.
        for (int near_idx : near_nodes) {
            Node& other = nodes[static_cast<std::size_t>(near_idx)];
            if (near_idx == best_parent) {
                continue;
            }
            if (!map.segment_clear(new_pos, other.pos, config.sim_time_s)) {
                continue;
            }
            const double rewired = best_cost + path_cost_between(new_pos, other.pos);
            if (rewired < other.cost - 1e-12) {
                other.cost = rewired;
                other.parent = new_idx;
            }
        }

        if (distance(new_pos, goal) <= config.goal_tolerance &&
            map.segment_clear(new_pos, goal, config.sim_time_s)) {
            const double total = best_cost + path_cost_between(new_pos, goal);
            if (total < best_goal_cost) {
                best_goal_cost = total;
                goal_parent = new_idx;
            }
        }
    }

    if (goal_parent < 0) {
        return result;
    }

    std::vector<Vec2> raw;
    int cursor = goal_parent;
    while (cursor >= 0) {
        raw.push_back(nodes[static_cast<std::size_t>(cursor)].pos);
        cursor = nodes[static_cast<std::size_t>(cursor)].parent;
    }
    std::reverse(raw.begin(), raw.end());
    raw.push_back(goal);

    // Greedy LOS shortcutting removes sampling jitter while keeping clearance.
    std::vector<Vec2> simplified;
    simplified.push_back(raw.front());
    std::size_t anchor = 0;
    while (anchor + 1 < raw.size()) {
        std::size_t furthest = anchor + 1;
        for (std::size_t j = anchor + 2; j < raw.size(); ++j) {
            if (map.segment_clear(raw[anchor], raw[j], config.sim_time_s)) {
                furthest = j;
            } else {
                break;
            }
        }
        simplified.push_back(raw[furthest]);
        anchor = furthest;
    }

    const bool has_fuel_limit = std::isfinite(config.max_fuel) && config.max_fuel > 0.0;
    double total_len = 0.0;
    double total_risk = 0.0;
    double total_cost = 0.0;
    for (std::size_t i = 1; i < simplified.size(); ++i) {
        const SegmentMetrics seg =
            segment_metrics(map, simplified[i - 1], simplified[i], config.sim_time_s);
        total_len += seg.length;
        total_risk += seg.risk_exposure;
        total_cost += cost_from_metrics(seg, cost_cfg);
    }
    if (has_fuel_limit && total_len > config.max_fuel + 1e-9) {
        return result;
    }

    result.found = true;
    result.total_cost = total_cost;
    result.risk_exposure = total_risk;
    result.length = total_len;
    result.fuel_used = total_len;
    result.path = std::move(simplified);
    result.waypoints.reserve(result.path.size());
    for (const Vec2& p : result.path) {
        result.waypoints.push_back(GridCoord{
            static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y))});
    }
    return result;
}

}  // namespace swarm::plan

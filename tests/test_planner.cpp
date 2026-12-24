#include <algorithm>
#include "test_utils.hpp"
#include <cmath>
#include <iostream>

#include "swarm/env/tactical_map.hpp"
#include "swarm/plan/planner.hpp"

namespace {

double path_max_risk(const swarm::env::TacticalMap& map,
                     const std::vector<swarm::Vec2>& path,
                     double sim_time_s) {
    double max_risk = 0.0;
    for (const auto& p : path) {
        max_risk = std::max(max_risk, map.threat_risk(p.x, p.y, sim_time_s));
    }
    return max_risk;
}

void assert_path_clear(const swarm::env::TacticalMap& map,
                       const std::vector<swarm::Vec2>& path,
                       double sim_time_s) {
    for (std::size_t i = 1; i < path.size(); ++i) {
        SWARM_CHECK(map.segment_clear(path[i - 1], path[i], sim_time_s));
    }
}

}  // namespace

int main() {
    using namespace swarm;
    using namespace swarm::env;
    using namespace swarm::plan;

    // A* detours around a high-intensity radar core.
    {
        TacticalMap map(60, 60);
        map.add_threat({.center = {30.0, 30.0}, .radius = 12.0, .intensity = 25.0, .no_fly = false});

        const auto low_risk = plan_astar(map, {5, 30}, {55, 30}, {.risk_weight = 10.0});
        SWARM_CHECK(low_risk.found);
        SWARM_CHECK(low_risk.waypoints.front() == GridCoord{5, 30});
        SWARM_CHECK(low_risk.waypoints.back() == GridCoord{55, 30});
        SWARM_CHECK(low_risk.path.size() == low_risk.waypoints.size());
        SWARM_CHECK(low_risk.length > 50.0);
        SWARM_CHECK(low_risk.fuel_used == low_risk.length);
        SWARM_CHECK(low_risk.risk_exposure >= 0.0);

        double max_core_risk = 0.0;
        for (const auto& wp : low_risk.waypoints) {
            max_core_risk = std::max(
                max_core_risk,
                map.threat_risk(static_cast<double>(wp.x), static_cast<double>(wp.y)));
        }
        SWARM_CHECK(max_core_risk < 5.0);
    }

    // A* respects no-fly polygons and never cuts blocked corners.
    {
        TacticalMap map(60, 60);
        map.add_no_fly_polygon({{26.0, 10.0}, {34.0, 10.0}, {34.0, 50.0}, {26.0, 50.0}});
        const auto path = plan_astar(map, {5, 30}, {55, 30}, {.risk_weight = 1.0});
        SWARM_CHECK(path.found);
        for (const auto& wp : path.waypoints) {
            SWARM_CHECK(!map.is_blocked(wp.x, wp.y));
        }
        double min_x = 1e9;
        double max_x = -1e9;
        for (const auto& p : path.path) {
            if (p.x > 26.0 && p.x < 34.0) {
                // Only allowed above/below the obstacle.
                SWARM_CHECK(p.y < 10.0 || p.y > 50.0);
            }
            min_x = std::min(min_x, p.x);
            max_x = std::max(max_x, p.x);
        }
        (void)min_x;
        (void)max_x;
        SWARM_CHECK(path.length > 60.0);
    }

    // Fuel budget and fuel weighting.
    {
        TacticalMap map(60, 60);
        const auto infeasible = plan_astar(map, {5, 5}, {55, 55}, {.max_fuel = 40.0});
        SWARM_CHECK(!infeasible.found);
        const auto feasible = plan_astar(map, {5, 5}, {55, 55}, {.max_fuel = 120.0});
        SWARM_CHECK(feasible.found);
        SWARM_CHECK(feasible.fuel_used <= 120.0 + 1e-6);

        const auto cheap_fuel = plan_astar(map, {5, 5}, {55, 55}, {.fuel_weight = 0.0});
        const auto expensive_fuel = plan_astar(map, {5, 5}, {55, 55}, {.fuel_weight = 2.0});
        SWARM_CHECK(expensive_fuel.found);
        SWARM_CHECK(std::abs(expensive_fuel.length - cheap_fuel.length) < 1e-6);
        SWARM_CHECK(expensive_fuel.total_cost > cheap_fuel.total_cost * 2.0);
    }

    // Blocked start/goal returns no path.
    {
        TacticalMap map(20, 20);
        map.add_threat({.center = {10.0, 10.0}, .radius = 5.0, .intensity = 1.0, .no_fly = true});
        SWARM_CHECK(!plan_astar(map, {10, 10}, {15, 15}).found);
        SWARM_CHECK(!plan_astar(map, {0, 0}, {10, 10}).found);
    }

    // Theta* produces a smooth any-angle path with fewer waypoints and valid LOS.
    {
        TacticalMap map(60, 60);
        const auto astar = plan_astar(map, {5, 30}, {55, 30}, {.risk_weight = 4.0});
        const auto theta = plan_theta_star(map, {5, 30}, {55, 30}, {.risk_weight = 4.0});
        SWARM_CHECK(astar.found && theta.found);
        SWARM_CHECK(theta.waypoints.front() == GridCoord{5, 30});
        SWARM_CHECK(theta.waypoints.back() == GridCoord{55, 30});
        SWARM_CHECK(theta.waypoints.size() < astar.waypoints.size());
        SWARM_CHECK(theta.path.size() == theta.waypoints.size());
        SWARM_CHECK(theta.length <= astar.length + 1e-6);

        TacticalMap threat_map(60, 60);
        threat_map.add_threat({.center = {30.0, 30.0}, .radius = 14.0, .intensity = 12.0});
        const auto a2 = plan_astar(threat_map, {5, 30}, {55, 30}, {.risk_weight = 8.0});
        const auto t2 = plan_theta_star(threat_map, {5, 30}, {55, 30}, {.risk_weight = 8.0});
        SWARM_CHECK(a2.found && t2.found);
        SWARM_CHECK(t2.length <= a2.length + 1e-6);
        SWARM_CHECK(path_max_risk(threat_map, t2.path, 0.0) < 8.0);
    }

    // Theta* respects no-fly polygons (no straight segment may cross).
    {
        TacticalMap map(60, 60);
        map.add_no_fly_polygon({{26.0, 12.0}, {34.0, 12.0}, {34.0, 48.0}, {26.0, 48.0}});
        const auto theta = plan_theta_star(map, {5, 30}, {55, 30}, {.risk_weight = 1.0});
        SWARM_CHECK(theta.found);
        assert_path_clear(map, theta.path, 0.0);
        SWARM_CHECK(theta.waypoints.size() <= 5);
    }

    // Pop-up threat: inactive at t=0, active later -> planner detours.
    {
        TacticalMap map(60, 60);
        map.add_threat({.center = {30.0, 30.0},
                        .radius = 15.0,
                        .intensity = 20.0,
                        .activation_time_s = 5.0});
        const auto early = plan_theta_star(map, {5, 30}, {55, 30}, {.risk_weight = 10.0, .sim_time_s = 0.0});
        const auto late = plan_theta_star(map, {5, 30}, {55, 30}, {.risk_weight = 10.0, .sim_time_s = 6.0});
        SWARM_CHECK(early.found && late.found);
        SWARM_CHECK(std::abs(early.length - 50.0) < 1e-6);
        SWARM_CHECK(path_max_risk(map, early.path, 0.0) < 1e-9);
        SWARM_CHECK(late.length > early.length + 1.0);
        SWARM_CHECK(path_max_risk(map, late.path, 6.0) < 10.0);
    }

    // 2.5D masking changes planner risk: a ridge hides the radar, so no detour needed.
    {
        TacticalMap map(60, 60);
        map.set_agent_altitude(25.0);
        map.add_threat({.center = {30.0, 30.0},
                        .radius = 14.0,
                        .intensity = 20.0,
                        .terrain_masking = true});
        for (int x = 27; x <= 33; ++x) {
            for (int y = 27; y <= 33; ++y) {
                map.set_elevation(x, y, 150.0);
            }
        }
        const auto path = plan_theta_star(map, {5, 30}, {55, 30}, {.risk_weight = 10.0});
        SWARM_CHECK(path.found);
        // The start and goal heights are 0, the ridge masks the dome for both baseline
        // and detour cells; path stays near-direct because hidden radar costs nothing.
        SWARM_CHECK(path.length < 52.0);
    }

    // Deterministic RRT* finds a valid, smooth path around a no-fly dome.
    {
        TacticalMap map(50, 50);
        map.add_threat({.center = {25.0, 25.0}, .radius = 9.0, .intensity = 5.0, .no_fly = true});
        RrtConfig cfg{};
        cfg.max_iterations = 1200;
        cfg.step_size = 2.5;
        cfg.goal_tolerance = 2.0;
        cfg.seed = 123;
        const auto p1 = plan_rrt_star(map, {3.0, 3.0}, {47.0, 47.0}, cfg);
        const auto p2 = plan_rrt_star(map, {3.0, 3.0}, {47.0, 47.0}, cfg);
        SWARM_CHECK(p1.found);
        SWARM_CHECK(std::abs(p1.path.front().x - 3.0) < 1e-9);
        SWARM_CHECK(std::abs(p1.path.back().x - 47.0) < 1e-9);
        assert_path_clear(map, p1.path, 0.0);
        SWARM_CHECK(p1.length > 0.0);
        SWARM_CHECK(p1.path.size() == p2.path.size());
        for (std::size_t i = 0; i < p1.path.size(); ++i) {
            SWARM_CHECK(std::abs(p1.path[i].x - p2.path[i].x) < 1e-12);
            SWARM_CHECK(std::abs(p1.path[i].y - p2.path[i].y) < 1e-12);
        }
        // No shortcut segment clips the dome.
        for (std::size_t i = 1; i < p1.path.size(); ++i) {
            SWARM_CHECK(map.segment_clear(p1.path[i - 1], p1.path[i], 0.0));
        }

        RrtConfig tight = cfg;
        tight.max_fuel = 20.0;
        SWARM_CHECK(!plan_rrt_star(map, {3.0, 3.0}, {47.0, 47.0}, tight).found);
    }

    std::cout << "[PASS] swarm.planner (A*, Theta*, RRT*, fuel, pop-up, terrain masking)\n";
    return 0;
}

#pragma once

#include <limits>
#include <vector>

#include "swarm/core/types.hpp"
#include "swarm/env/tactical_map.hpp"

namespace swarm::plan {

struct PlannerConfig {
    double risk_weight = 4.0;
    double sim_time_s = 0.0;
    /// Extra edge-cost multiplier per unit distance (fuel-cost weighting).
    double fuel_weight = 0.0;
    /// Hard distance/fuel budget. Paths longer than this are rejected. <= 0 or inf = unlimited.
    double max_fuel = std::numeric_limits<double>::infinity();
};

struct PathResult {
    bool found = false;
    double total_cost = 0.0;
    double risk_exposure = 0.0;
    double length = 0.0;
    double fuel_used = 0.0;
    std::vector<GridCoord> waypoints;
    /// Continuous path (grid vertices for A*/Theta*, arbitrary points for RRT*).
    std::vector<Vec2> path;
};

/// Threat-weighted 8-connected A* planner.
[[nodiscard]] PathResult plan_astar(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config = {});

/// Any-angle Theta* planner with grid line-of-sight smoothing.
[[nodiscard]] PathResult plan_theta_star(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config = {});

struct RrtConfig {
    int max_iterations = 1500;
    double step_size = 2.0;
    double goal_bias = 0.08;
    double goal_tolerance = 2.0;
    double risk_weight = 4.0;
    double fuel_weight = 0.0;
    double max_fuel = std::numeric_limits<double>::infinity();
    double sim_time_s = 0.0;
    std::uint64_t seed = 1;
};

/// Deterministic sampling-based planner (RRT* with rewiring + greedy LOS shortcutting).
[[nodiscard]] PathResult plan_rrt_star(
    const env::TacticalMap& map,
    Vec2 start,
    Vec2 goal,
    RrtConfig config = {});

}  // namespace swarm::plan

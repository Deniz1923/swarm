#pragma once

#include <vector>

#include "swarm/core/types.hpp"
#include "swarm/env/tactical_map.hpp"

namespace swarm::plan {

struct PlannerConfig {
    double risk_weight = 4.0;
    double sim_time_s = 0.0;
};

struct PathResult {
    bool found = false;
    double total_cost = 0.0;
    std::vector<GridCoord> waypoints;
};

/// Threat-weighted 8-connected A* planner (Phase 2 adds Theta* LOS smoothing & RRT*).
[[nodiscard]] PathResult plan_astar(
    const env::TacticalMap& map,
    GridCoord start,
    GridCoord goal,
    PlannerConfig config = {});

}  // namespace swarm::plan

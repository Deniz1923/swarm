#include <cassert>
#include <iostream>

#include "swarm/env/tactical_map.hpp"
#include "swarm/plan/planner.hpp"

int main() {
    swarm::env::TacticalMap map(60, 60);
    // Place a lethal radar dome directly between start and goal
    map.add_threat({.center = {30.0, 30.0}, .radius = 12.0, .intensity = 25.0, .no_fly = false});

    const auto low_risk = swarm::plan::plan_astar(map, {5, 30}, {55, 30}, {.risk_weight = 10.0});
    assert(low_risk.found);
    assert(low_risk.waypoints.front() == swarm::GridCoord{5, 30});
    assert(low_risk.waypoints.back() == swarm::GridCoord{55, 30});

    // Verify route detours around the high-intensity core of the radar dome
    double max_core_risk = 0.0;
    for (const auto& wp : low_risk.waypoints) {
        const double r = map.threat_risk(static_cast<double>(wp.x), static_cast<double>(wp.y));
        if (r > max_core_risk) {
            max_core_risk = r;
        }
    }
    assert(max_core_risk < 5.0);

    std::cout << "[PASS] swarm.planner (threat-weighted A* avoids radar core, waypoints="
              << low_risk.waypoints.size() << ")\n";
    return 0;
}

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>

#include "swarm/coord/spatial_grid.hpp"
#include "swarm/sim/swarm_engine.hpp"

int main() {
    swarm::coord::SpatialGrid grid(100.0, 100.0, 10.0);
    grid.insert(0, 12.0, 12.0);
    grid.insert(1, 14.0, 13.0);
    grid.insert(2, 85.0, 85.0);

    std::vector<std::size_t> neighbors;
    grid.query_neighbors(12.0, 12.0, 5.0, neighbors);
    assert(std::find(neighbors.begin(), neighbors.end(), 1U) != neighbors.end());
    assert(std::find(neighbors.begin(), neighbors.end(), 2U) == neighbors.end());

    // Deterministic repeatability test for SoA SwarmEngine
    auto run_once = []() {
        swarm::env::TacticalMap map(100, 100);
        swarm::sim::SwarmEngine eng(std::move(map), {.seed = 77});
        eng.add_agent({5.0, 10.0});
        eng.add_agent({5.0, 20.0});
        eng.add_task({80.0, 15.0}, 1.0);
        const auto m = eng.run_ticks(40);
        assert(m.ticks == 40);
        return eng.agent_position(0);
    };

    const auto p1 = run_once();
    const auto p2 = run_once();
    assert(std::abs(p1.x - p2.x) < 1e-9 && std::abs(p1.y - p2.y) < 1e-9);

    std::cout << "[PASS] swarm.spatial_grid (neighbor lookup + deterministic SoA repeatability)\n";
    return 0;
}

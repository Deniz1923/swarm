#include <cstdint>
#include <iostream>
#include <random>

#include "swarm/sim/swarm_engine.hpp"

int main() {
    constexpr int kTrials = 20;
    std::size_t total_completed = 0;
    std::uint64_t total_collisions = 0;

    for (int trial = 0; trial < kTrials; ++trial) {
        const auto seed = std::uint64_t{1000} + static_cast<std::uint64_t>(trial);
        std::mt19937_64 rng(seed);
        std::uniform_real_distribution<double> coord(25.0, 95.0);

        swarm::env::TacticalMap map(120, 120);
        map.add_threat({.center = {coord(rng), coord(rng)}, .radius = 15.0, .intensity = 6.0});

        swarm::sim::SwarmEngine engine(std::move(map), {.seed = static_cast<std::uint64_t>(trial)});
        engine.add_agent({10.0, 30.0});
        engine.add_agent({10.0, 90.0});
        engine.add_task({105.0, 35.0}, 1.0);
        engine.add_task({105.0, 85.0}, 1.0);

        const auto m = engine.run_ticks(100);
        total_completed += m.completed_tasks;
        total_collisions += m.collision_violations;
    }

    std::cout << "[swarm-mc] trials=" << kTrials
              << " completed_tasks=" << total_completed << "/" << (kTrials * 2)
              << " total_collisions=" << total_collisions << "\n";
    return 0;
}

#include <filesystem>
#include <iostream>
#include <string_view>

#include "swarm/sim/swarm_engine.hpp"

int main(int argc, char** argv) {
    std::filesystem::path replay_out;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string_view(argv[i]) == "--out") {
            replay_out = argv[i + 1];
        }
    }

    swarm::env::TacticalMap map(120, 120);
    map.add_threat({.center = {60.0, 60.0}, .radius = 18.0, .intensity = 8.0, .no_fly = false});

    swarm::sim::SwarmEngine engine(std::move(map));
    engine.add_agent({10.0, 20.0});
    engine.add_agent({10.0, 60.0});
    engine.add_agent({10.0, 100.0});
    engine.add_task({105.0, 25.0}, 1.0);
    engine.add_task({105.0, 60.0}, 2.0);
    engine.add_task({105.0, 95.0}, 1.5);

    const auto m = engine.run_ticks(120, replay_out);
    std::cout << "[swarm-sim] ticks=" << m.ticks
              << " alive=" << m.alive_agents
              << " completed_tasks=" << m.completed_tasks
              << " collisions=" << m.collision_violations << "\n";
    return 0;
}

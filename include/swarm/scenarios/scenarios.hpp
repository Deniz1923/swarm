#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "swarm/env/tactical_map.hpp"
#include "swarm/sim/swarm_engine.hpp"

namespace swarm::scenarios {

struct AgentSpec {
    Vec2 pos{};
    double fuel = 100.0;
};

struct TaskSpec {
    Vec2 target{};
    double priority = 1.0;
};

struct LossSpec {
    AgentId agent_id = 0;
    double at_time_s = 0.0;
};

struct BlackoutSpec {
    AgentId agent_id = 0;
    double start_time_s = 0.0;
    double end_time_s = 0.0;
};

struct Scenario {
    std::string name;
    env::TacticalMap map{120, 120};
    sim::SwarmConfig config{};
    std::vector<AgentSpec> agents;
    std::vector<TaskSpec> tasks;
    std::vector<LossSpec> losses;
    std::vector<BlackoutSpec> blackouts;
    std::uint64_t default_ticks = 160;
};

[[nodiscard]] std::vector<std::string> scenario_names();
[[nodiscard]] Scenario make_scenario(std::string_view name, std::uint64_t seed = 7);

}  // namespace swarm::scenarios

#pragma once

#include <cstdint>
#include <filesystem>
#include <vector>

#include "swarm/coord/spatial_grid.hpp"
#include "swarm/core/types.hpp"
#include "swarm/env/tactical_map.hpp"

namespace swarm::sim {

struct SwarmConfig {
    std::uint64_t seed = 42;
    double dt_s = 0.2;
    double cruise_speed = 6.0;
    double min_separation = 2.0;
    double task_capture_radius = 2.5;
};

/// Data-oriented Structure-of-Arrays (SoA) multi-UAV simulation engine.
class SwarmEngine {
public:
    SwarmEngine(env::TacticalMap map, SwarmConfig config = {});

    AgentId add_agent(Vec2 pos, double fuel = 100.0);
    TaskId add_task(Vec2 target, double priority = 1.0);
    void kill_agent(AgentId id);

    void assign_tasks();
    void step();
    [[nodiscard]] SimMetrics run_ticks(std::uint64_t num_ticks, const std::filesystem::path& replay_path = {});

    [[nodiscard]] SimMetrics metrics() const noexcept;
    [[nodiscard]] Vec2 agent_position(AgentId id) const noexcept { return {pos_x_[id], pos_y_[id]}; }

private:
    env::TacticalMap map_;
    SwarmConfig config_;
    coord::SpatialGrid grid_;
    double sim_time_s_ = 0.0;
    std::uint64_t ticks_ = 0;
    std::uint64_t collisions_ = 0;

    // Structure of Arrays (SoA) agent storage for cache-friendly hot loops
    std::vector<double> pos_x_;
    std::vector<double> pos_y_;
    std::vector<double> vel_x_;
    std::vector<double> vel_y_;
    std::vector<double> fuel_;
    std::vector<std::uint8_t> alive_;
    std::vector<TaskId> assigned_task_;

    std::vector<MissionTask> tasks_;
    std::vector<std::size_t> scratch_neighbors_;
};

}  // namespace swarm::sim

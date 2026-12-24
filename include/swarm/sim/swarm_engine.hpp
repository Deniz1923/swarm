#pragma once

#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <random>
#include <vector>

#include "swarm/coord/orca.hpp"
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
    double risk_weight = 4.0;
    double fuel_per_distance = 0.5;
    double waypoint_radius = 0.75;
    double orca_time_horizon_s = 2.0;
    bool use_theta_star = true;
    bool use_orca = true;
    int max_replans_per_tick = 8;
    /// Stochastic per-agent failure rate (0 disables); consumed deterministically from seed.
    double attrition_per_minute = 0.0;
};

struct ScheduledLoss {
    AgentId agent_id = 0;
    double at_time_s = 0.0;
    bool applied = false;
};

struct ScheduledBlackout {
    AgentId agent_id = 0;
    double start_time_s = 0.0;
    double end_time_s = 0.0;
    bool active = false;
};

/// Data-oriented Structure-of-Arrays (SoA) multi-UAV simulation engine.
/// Integrates Theta*/A* routing, CBBA task allocation, SpatialGrid + ORCA avoidance,
/// fuel, dynamic pop-up threat replanning, deterministic faults, and JSONL replay export.
class SwarmEngine {
public:
    SwarmEngine(env::TacticalMap map, SwarmConfig config = {});

    AgentId add_agent(Vec2 pos, double fuel = 100.0);
    TaskId add_task(Vec2 target, double priority = 1.0);
    void kill_agent(AgentId id);
    void set_agent_comms(AgentId id, bool online);
    void add_threat(const ThreatDome& threat);
    void schedule_agent_loss(AgentId id, double at_time_s);
    void schedule_comms_blackout(AgentId id, double start_time_s, double end_time_s);

    /// Assigns unowned incomplete tasks to free, online agents via CBBA.
    void assign_tasks();
    void step();
    [[nodiscard]] SimMetrics run_ticks(
        std::uint64_t num_ticks,
        const std::filesystem::path& replay_path = {});

    [[nodiscard]] SimMetrics metrics() const noexcept;
    [[nodiscard]] Vec2 agent_position(AgentId id) const noexcept;
    [[nodiscard]] Vec2 agent_velocity(AgentId id) const noexcept;
    [[nodiscard]] double agent_fuel(AgentId id) const noexcept;
    [[nodiscard]] bool agent_alive(AgentId id) const noexcept;
    [[nodiscard]] bool agent_comms_online(AgentId id) const noexcept;
    [[nodiscard]] TaskId agent_task(AgentId id) const noexcept;
    [[nodiscard]] std::size_t agent_count() const noexcept { return pos_x_.size(); }
    [[nodiscard]] std::size_t task_count() const noexcept { return tasks_.size(); }
    [[nodiscard]] const std::vector<MissionTask>& tasks() const noexcept { return tasks_; }
    [[nodiscard]] const env::TacticalMap& map() const noexcept { return map_; }
    [[nodiscard]] double sim_time_s() const noexcept { return sim_time_s_; }
    [[nodiscard]] std::uint64_t ticks() const noexcept { return ticks_; }
    [[nodiscard]] const std::vector<double>& replan_latencies_us() const noexcept {
        return replan_latencies_us_;
    }
    [[nodiscard]] const std::vector<double>& tick_latencies_us() const noexcept {
        return tick_latencies_us_;
    }

private:
    bool plan_agent_path(std::size_t agent_idx);
    void check_new_threats();
    void apply_schedules();
    void replan_dirty_agents();
    void write_meta(std::ostream& out) const;
    void write_tick(std::ostream& out) const;
    [[nodiscard]] std::size_t find_task_index(TaskId id) const noexcept;

    env::TacticalMap map_;
    SwarmConfig config_;
    double neighbor_distance_ = 0.0;
    coord::SpatialGrid grid_;
    double sim_time_s_ = 0.0;
    std::uint64_t ticks_ = 0;
    std::uint64_t collisions_ = 0;
    bool pending_reassign_ = true;
    std::mt19937_64 rng_;

    // Structure of Arrays (SoA) agent storage for cache-friendly hot loops.
    std::vector<double> pos_x_;
    std::vector<double> pos_y_;
    std::vector<double> vel_x_;
    std::vector<double> vel_y_;
    std::vector<double> next_vel_x_;
    std::vector<double> next_vel_y_;
    std::vector<double> fuel_;
    std::vector<double> fuel_capacity_;
    std::vector<std::uint8_t> alive_;
    std::vector<std::uint8_t> comms_online_;
    std::vector<std::uint8_t> dirty_route_;
    std::vector<std::uint8_t> has_path_;
    std::vector<TaskId> assigned_task_;
    std::vector<std::vector<Vec2>> paths_;
    std::vector<std::size_t> path_index_;

    std::vector<MissionTask> tasks_;
    std::vector<ScheduledLoss> scheduled_losses_;
    std::vector<ScheduledBlackout> scheduled_blackouts_;
    std::vector<std::uint8_t> threat_was_active_;
    std::vector<std::size_t> scratch_neighbors_;
    std::vector<coord::OrcaNeighbor> scratch_orca_neighbors_;
    std::vector<double> replan_latencies_us_;
    std::vector<double> tick_latencies_us_;
};

}  // namespace swarm::sim

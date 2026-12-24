#pragma once

#include <cstddef>
#include <vector>

#include "swarm/core/types.hpp"

namespace swarm::env {
class TacticalMap;
}

namespace swarm::coord {

struct AgentBidView {
    AgentId id = 0;
    Vec2 pos{};
    bool alive = true;
    double fuel = 100.0;
    double fuel_capacity = 100.0;
};

struct Assignment {
    AgentId agent_id = 0;
    TaskId task_id = kNoTask;
};

struct AgentBundle {
    AgentId agent_id = 0;
    std::vector<TaskId> task_ids;
};

struct AllocationConfig {
    double risk_weight = 4.0;
    /// Fuel cost per distance unit; set to 0 to disable fuel feasibility checks.
    double fuel_per_distance = 0.5;
    double sim_time_s = 0.0;
    std::size_t max_tasks_per_agent = 8;
    int max_iterations = 32;
};

/// CBBA-style (Consensus-Based Bundle Algorithm) task allocator.
/// Builds ordered task bundles per agent from marginal priority / (distance + risk) bids,
/// then resolves conflicts by consensus; supports fuel feasibility and deterministic ties.
[[nodiscard]] std::vector<AgentBundle> allocate_tasks_cbba(
    const std::vector<AgentBidView>& agents,
    const std::vector<MissionTask>& tasks,
    const env::TacticalMap* map = nullptr,
    AllocationConfig config = {});

/// Convenience wrapper returning one best (highest-priority) task per agent bundle.
/// When an agent is lost, its incomplete task is no longer owned and surviving agents take over.
[[nodiscard]] std::vector<Assignment> allocate_tasks_auction(
    const std::vector<AgentBidView>& agents,
    const std::vector<MissionTask>& tasks,
    const env::TacticalMap* map = nullptr,
    AllocationConfig config = {});

}  // namespace swarm::coord

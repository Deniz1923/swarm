#pragma once

#include <vector>

#include "swarm/core/types.hpp"

namespace swarm::coord {

struct AgentBidView {
    AgentId id = 0;
    Vec2 pos{};
    bool alive = true;
};

struct Assignment {
    AgentId agent_id = 0;
    TaskId task_id = kNoTask;
};

/// Dynamic priority/distance auction allocator (reassigns incomplete tasks when agents fail).
[[nodiscard]] std::vector<Assignment> allocate_tasks_auction(
    const std::vector<AgentBidView>& agents,
    const std::vector<MissionTask>& tasks);

}  // namespace swarm::coord

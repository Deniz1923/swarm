#include "swarm/coord/allocator.hpp"

#include <algorithm>
#include <limits>

namespace swarm::coord {

std::vector<Assignment> allocate_tasks_auction(
    const std::vector<AgentBidView>& agents,
    const std::vector<MissionTask>& tasks) {
    std::vector<Assignment> result;
    std::vector<bool> agent_taken(agents.size(), false);

    // Sort incomplete tasks by descending priority
    std::vector<std::size_t> task_order;
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        if (!tasks[i].completed) {
            task_order.push_back(i);
        }
    }
    std::sort(task_order.begin(), task_order.end(), [&](std::size_t a, std::size_t b) {
        return tasks[a].priority > tasks[b].priority;
    });

    for (std::size_t ti : task_order) {
        double best_score = -1.0;
        std::size_t best_ai = std::numeric_limits<std::size_t>::max();
        for (std::size_t ai = 0; ai < agents.size(); ++ai) {
            if (!agents[ai].alive || agent_taken[ai]) {
                continue;
            }
            const double d = distance(agents[ai].pos, tasks[ti].target);
            const double bid = tasks[ti].priority / (d + 1.0);
            if (bid > best_score) {
                best_score = bid;
                best_ai = ai;
            }
        }
        if (best_ai != std::numeric_limits<std::size_t>::max()) {
            agent_taken[best_ai] = true;
            result.push_back(Assignment{.agent_id = agents[best_ai].id, .task_id = tasks[ti].id});
        }
    }

    return result;
}

}  // namespace swarm::coord

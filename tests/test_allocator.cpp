#include <cassert>
#include <iostream>

#include "swarm/coord/allocator.hpp"

int main() {
    using namespace swarm;

    std::vector<coord::AgentBidView> agents{
        {.id = 0, .pos = {0.0, 0.0}, .alive = true},
        {.id = 1, .pos = {100.0, 0.0}, .alive = true},
    };
    std::vector<MissionTask> tasks{
        {.id = 0, .target = {5.0, 0.0}, .priority = 1.0, .completed = false},
        {.id = 1, .target = {95.0, 0.0}, .priority = 1.0, .completed = false},
    };

    auto a1 = coord::allocate_tasks_auction(agents, tasks);
    assert(a1.size() == 2);

    // Simulate agent 0 loss -> surviving agent 1 takes over highest-priority incomplete task
    agents[0].alive = false;
    tasks[0].priority = 10.0;
    auto a2 = coord::allocate_tasks_auction(agents, tasks);
    assert(a2.size() == 1);
    assert(a2[0].agent_id == 1 && a2[0].task_id == 0);

    std::cout << "[PASS] swarm.allocator (auction assignment + agent-loss takeover)\n";
    return 0;
}

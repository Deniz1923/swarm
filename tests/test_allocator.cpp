#include <algorithm>
#include "test_utils.hpp"
#include <cmath>
#include <iostream>

#include "swarm/coord/allocator.hpp"
#include "swarm/env/tactical_map.hpp"

int main() {
    using namespace swarm;
    using namespace swarm::coord;

    // Legacy auction behavior: assignment + agent-loss takeover.
    {
        std::vector<AgentBidView> agents{
            {.id = 0, .pos = {0.0, 0.0}, .alive = true},
            {.id = 1, .pos = {100.0, 0.0}, .alive = true},
        };
        std::vector<MissionTask> tasks{
            {.id = 0, .target = {5.0, 0.0}, .priority = 1.0, .completed = false},
            {.id = 1, .target = {95.0, 0.0}, .priority = 1.0, .completed = false},
        };

        auto a1 = allocate_tasks_auction(agents, tasks);
        SWARM_CHECK(a1.size() == 2);
        SWARM_CHECK(a1[0].agent_id == 0 && a1[0].task_id == 0);
        SWARM_CHECK(a1[1].agent_id == 1 && a1[1].task_id == 1);

        // Simulate agent 0 loss -> surviving agent 1 takes over highest-priority task.
        agents[0].alive = false;
        tasks[0].priority = 10.0;
        auto a2 = allocate_tasks_auction(agents, tasks);
        SWARM_CHECK(a2.size() == 1);
        SWARM_CHECK(a2[0].agent_id == 1 && a2[0].task_id == 0);
    }

    // CBBA bundles multiple tasks, resolves conflicts, and skips completed tasks.
    {
        std::vector<AgentBidView> agents{
            {.id = 0, .pos = {0.0, 0.0}, .alive = true},
            {.id = 1, .pos = {100.0, 0.0}, .alive = true},
        };
        std::vector<MissionTask> tasks{
            {.id = 0, .target = {5.0, 0.0}, .priority = 1.0, .completed = false},
            {.id = 1, .target = {95.0, 0.0}, .priority = 1.0, .completed = false},
            {.id = 2, .target = {50.0, 0.0}, .priority = 1.0, .completed = false},
            {.id = 3, .target = {10.0, 0.0}, .priority = 1.0, .completed = true},
        };
        const auto bundles = allocate_tasks_cbba(agents, tasks);
        SWARM_CHECK(bundles.size() == 2);
        SWARM_CHECK(bundles[0].agent_id == 0 && bundles[1].agent_id == 1);

        std::vector<TaskId> assigned;
        for (const auto& b : bundles) {
            for (TaskId t : b.task_ids) {
                assigned.push_back(t);
            }
        }
        std::sort(assigned.begin(), assigned.end());
        SWARM_CHECK(assigned.size() == 3);
        SWARM_CHECK(assigned[0] == 0 && assigned[1] == 1 && assigned[2] == 2);
        SWARM_CHECK(bundles[0].task_ids.front() == 0);
        SWARM_CHECK(bundles[1].task_ids.front() == 1);

        // Determinism.
        const auto bundles2 = allocate_tasks_cbba(agents, tasks);
        for (std::size_t i = 0; i < bundles.size(); ++i) {
            SWARM_CHECK(bundles[i].task_ids == bundles2[i].task_ids);
        }
    }

    // Risk penalty makes a safe, equally distant task outrank a radar-covered one.
    {
        env::TacticalMap map(100, 60);
        map.add_threat({.center = {20.0, 10.0},
                        .radius = 12.0,
                        .intensity = 20.0,
                        .terrain_masking = false});
        std::vector<AgentBidView> agents{
            {.id = 0, .pos = {0.0, 0.0}, .alive = true},
        };
        std::vector<MissionTask> tasks{
            {.id = 0, .target = {20.0, 10.0}, .priority = 1.0, .completed = false},
            {.id = 1, .target = {20.0, 40.0}, .priority = 1.0, .completed = false},
        };
        // Without risk both tasks are near-equal; safe target has slightly larger distance.
        AllocationConfig cfg{};
        cfg.risk_weight = 20.0;
        const auto risky = allocate_tasks_cbba(agents, tasks, &map, cfg);
        SWARM_CHECK(risky.size() == 1);
        SWARM_CHECK(risky[0].task_ids.size() == 2);
        SWARM_CHECK(risky[0].task_ids.front() == 1);  // safe task first

        AllocationConfig no_risk = cfg;
        no_risk.risk_weight = 0.0;
        const auto plain = allocate_tasks_cbba(agents, tasks, &map, no_risk);
        SWARM_CHECK(plain[0].task_ids.front() == 0);  // closer task first without risk
    }

    // Fuel feasibility: a low-fuel agent cannot bid on an unreachable task.
    {
        std::vector<AgentBidView> agents{
            {.id = 0, .pos = {0.0, 0.0}, .alive = true, .fuel = 1.0, .fuel_capacity = 100.0},
            {.id = 1, .pos = {0.0, 0.0}, .alive = true, .fuel = 100.0, .fuel_capacity = 100.0},
        };
        std::vector<MissionTask> tasks{
            {.id = 0, .target = {50.0, 0.0}, .priority = 1.0, .completed = false},
        };
        AllocationConfig cfg{};
        cfg.fuel_per_distance = 0.5;
        const auto bundles = allocate_tasks_cbba(agents, tasks, nullptr, cfg);
        SWARM_CHECK(bundles.size() == 2);
        SWARM_CHECK(bundles[0].task_ids.empty());
        SWARM_CHECK(bundles[1].task_ids.size() == 1 && bundles[1].task_ids[0] == 0);

        const auto assignments = allocate_tasks_auction(agents, tasks, nullptr, cfg);
        SWARM_CHECK(assignments.size() == 1);
        SWARM_CHECK(assignments[0].agent_id == 1);
    }

    // Dead/zero-fuel agents are ignored; empty input is safe.
    {
        std::vector<AgentBidView> agents{
            {.id = 0, .pos = {0.0, 0.0}, .alive = false},
        };
        std::vector<MissionTask> tasks{
            {.id = 0, .target = {5.0, 0.0}, .priority = 5.0, .completed = false},
        };
        SWARM_CHECK(allocate_tasks_auction(agents, tasks).empty());
        SWARM_CHECK(allocate_tasks_auction({}, tasks).empty());
        SWARM_CHECK(allocate_tasks_cbba(agents, {}).empty());
        SWARM_CHECK(allocate_tasks_cbba(agents, tasks).empty());
    }

    std::cout << "[PASS] swarm.allocator (CBBA bundles, risk/fuel scoring, agent-loss takeover)\n";
    return 0;
}

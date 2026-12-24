#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "swarm/env/tactical_map.hpp"
#include "swarm/scenarios/scenarios.hpp"
#include "swarm/sim/swarm_engine.hpp"
#include "test_utils.hpp"

namespace {

bool has_substr(const std::string& text, const std::string& needle) {
    return text.find(needle) != std::string::npos;
}

}  // namespace

int main() {
    using namespace swarm;

    // End-to-end engine: path following, task capture, zero collisions.
    {
        env::TacticalMap map(60, 60);
        sim::SwarmConfig cfg{};
        cfg.seed = 5;
        cfg.fuel_per_distance = 0.3;
        cfg.max_replans_per_tick = 2;
        sim::SwarmEngine eng(std::move(map), cfg);
        eng.add_agent({5.0, 30.0}, 100.0);
        eng.add_agent({5.0, 40.0}, 100.0);
        eng.add_task({50.0, 25.0}, 1.0);
        eng.add_task({50.0, 45.0}, 1.0);
        const auto m = eng.run_ticks(180);
        SWARM_CHECK(m.completed_tasks == 2);
        SWARM_CHECK(m.alive_agents == 2);
        SWARM_CHECK(m.collision_violations == 0);
        SWARM_CHECK(m.replans >= 2);
        SWARM_CHECK(m.avg_replan_us > 0.0);
        SWARM_CHECK(m.avg_tick_us > 0.0);
    }

    // Deterministic seeded stochastic attrition (same seed -> same result).
    {
        auto run = [](std::uint64_t seed) {
            env::TacticalMap map(80, 80);
            sim::SwarmConfig cfg{};
            cfg.seed = seed;
            cfg.fuel_per_distance = 0.25;
            cfg.attrition_per_minute = 120.0;
            sim::SwarmEngine eng(std::move(map), cfg);
            for (int i = 0; i < 6; ++i) {
                eng.add_agent({5.0, 10.0 + 12.0 * i}, 100.0);
                eng.add_task({70.0, 10.0 + 12.0 * i}, 1.0);
            }
            const auto m = eng.run_ticks(60);
            struct Out {
                SimMetrics m;
                Vec2 p0;
            };
            return Out{.m = m, .p0 = eng.agent_position(0)};
        };
        const auto a = run(123);
        const auto b = run(123);
        SWARM_CHECK(a.m.alive_agents == b.m.alive_agents);
        SWARM_CHECK(a.m.completed_tasks == b.m.completed_tasks);
        SWARM_CHECK(a.m.collision_violations == b.m.collision_violations);
        SWARM_CHECK(std::abs(a.p0.x - b.p0.x) < 1e-12);
        SWARM_CHECK(std::abs(a.p0.y - b.p0.y) < 1e-12);
    }

    // Bounded pop-up replanning: only max_replans_per_tick routes refresh per tick,
    // all agents re-route around the activated no-fly dome and finish.
    {
        env::TacticalMap map(70, 50);
        map.add_threat({.center = {35.0, 25.0},
                        .radius = 12.0,
                        .intensity = 0.0,
                        .activation_time_s = 1.0,
                        .no_fly = true});
        sim::SwarmConfig cfg{};
        cfg.fuel_per_distance = 0.25;
        cfg.max_replans_per_tick = 2;
        sim::SwarmEngine eng(std::move(map), cfg);
        const double ys[] = {15.0, 20.0, 25.0, 30.0, 35.0};
        for (int i = 0; i < 5; ++i) {
            eng.add_agent({5.0, ys[i]}, 100.0);
            eng.add_task({65.0, ys[i]}, 1.0 + 0.1 * i);
        }
        eng.assign_tasks();
        const std::size_t initial_replans = eng.metrics().replans;
        SWARM_CHECK(initial_replans == 5);

        bool saw_bounded_activation_step = false;
        for (int tick = 0; tick < 200; ++tick) {
            const double before_t = eng.sim_time_s();
            const std::size_t before = eng.replan_latencies_us().size();
            eng.step();
            const std::size_t after = eng.replan_latencies_us().size();
            if (std::abs(before_t - 1.0) < 1e-9) {
                saw_bounded_activation_step = true;
                SWARM_CHECK(after - before <= 2);
                SWARM_CHECK(after > before);
            }
            if (eng.sim_time_s() > 1.7) {
                for (AgentId i = 0; i < eng.agent_count(); ++i) {
                    if (!eng.agent_alive(i)) continue;
                    const Vec2 p = eng.agent_position(i);
                    SWARM_CHECK(distance(p, {35.0, 25.0}) > 12.0 - 1.5);
                }
            }
        }
        SWARM_CHECK(saw_bounded_activation_step);
        const auto m = eng.metrics();
        SWARM_CHECK(m.completed_tasks == 5);
        SWARM_CHECK(m.collision_violations == 0);
        SWARM_CHECK(m.replans >= initial_replans + 5);
    }

    // Scheduled agent loss -> surviving agent takes over incomplete task.
    {
        env::TacticalMap map(60, 60);
        sim::SwarmConfig cfg{};
        cfg.fuel_per_distance = 0.25;
        sim::SwarmEngine eng(std::move(map), cfg);
        eng.add_agent({5.0, 20.0}, 100.0);  // id 0
        eng.add_agent({5.0, 40.0}, 100.0);  // id 1
        eng.add_task({55.0, 20.0}, 1.0);
        eng.add_task({55.0, 40.0}, 1.0);
        eng.schedule_agent_loss(0, 0.0);
        const auto m = eng.run_ticks(180);
        SWARM_CHECK(m.alive_agents == 1);
        SWARM_CHECK(m.completed_tasks == 2);
        SWARM_CHECK(m.collision_violations == 0);
        SWARM_CHECK(!eng.agent_alive(0));
    }

    // Comms blackout: offline idle agent is excluded from allocation; online agent
    // completes all tasks sequentially.
    {
        env::TacticalMap map(60, 60);
        sim::SwarmConfig cfg{};
        cfg.fuel_per_distance = 0.25;
        sim::SwarmEngine eng(std::move(map), cfg);
        eng.add_agent({5.0, 30.0}, 100.0);  // id 0
        eng.add_agent({5.0, 10.0}, 100.0);  // id 1
        eng.add_task({55.0, 30.0}, 1.0);
        eng.add_task({55.0, 10.0}, 1.0);
        eng.set_agent_comms(0, false);
        const auto m = eng.run_ticks(220);
        SWARM_CHECK(m.completed_tasks == 2);
        SWARM_CHECK(m.alive_agents == 2);
        SWARM_CHECK(eng.agent_task(0) == kNoTask);
        const Vec2 p0 = eng.agent_position(0);
        SWARM_CHECK(std::abs(p0.x - 5.0) < 1e-9 && std::abs(p0.y - 30.0) < 1e-9);

        // Blackout schedule restores comms after the window.
        sim::SwarmEngine eng2(env::TacticalMap(60, 60), cfg);
        eng2.add_agent({5.0, 30.0}, 100.0);
        eng2.schedule_comms_blackout(0, 0.0, 1.0);
        eng2.step();
        SWARM_CHECK(!eng2.agent_comms_online(0));
        for (int i = 0; i < 10; ++i) eng2.step();
        SWARM_CHECK(eng2.agent_comms_online(0));
    }

    // Fuel budget: insufficient fuel -> task not assigned, agent stays put.
    {
        env::TacticalMap map(60, 60);
        sim::SwarmConfig cfg{};
        cfg.fuel_per_distance = 1.0;
        sim::SwarmEngine eng(std::move(map), cfg);
        eng.add_agent({5.0, 5.0}, 5.0);
        eng.add_task({55.0, 5.0}, 1.0);
        const auto m = eng.run_ticks(30);
        SWARM_CHECK(m.completed_tasks == 0);
        SWARM_CHECK(m.alive_agents == 1);
        const Vec2 p = eng.agent_position(0);
        SWARM_CHECK(std::abs(p.x - 5.0) < 1e-9 && std::abs(p.y - 5.0) < 1e-9);
        SWARM_CHECK(eng.agent_task(0) == kNoTask);
    }

    // Replay JSONL schema: meta + compact tuples, active threats, completed tasks.
    {
        const auto replay_path =
            std::filesystem::temp_directory_path() / "swarm_test_replay.jsonl";
        env::TacticalMap map(50, 50);
        map.add_threat({.center = {25.0, 25.0},
                        .radius = 8.0,
                        .intensity = 4.0,
                        .activation_time_s = 0.0});
        sim::SwarmConfig cfg{};
        cfg.fuel_per_distance = 0.25;
        sim::SwarmEngine eng(std::move(map), cfg);
        eng.add_agent({5.0, 25.0}, 100.0);
        eng.add_task({45.0, 25.0}, 1.0);
        const auto m = eng.run_ticks(40, replay_path);
        SWARM_CHECK(m.ticks == 40);

        std::ifstream in(replay_path);
        SWARM_CHECK(in.good());
        std::string line;
        std::vector<std::string> lines;
        while (std::getline(in, line)) {
            lines.push_back(line);
        }
        in.close();
        std::filesystem::remove(replay_path);
        SWARM_CHECK(lines.size() == 41);
        SWARM_CHECK(has_substr(lines[0], "\"type\":\"meta\""));
        SWARM_CHECK(has_substr(lines[0], "\"terrain\":"));
        SWARM_CHECK(has_substr(lines[0], "\"tasks\":["));
        SWARM_CHECK(has_substr(lines[0], "\"threats\":["));
        SWARM_CHECK(has_substr(lines[1], "\"type\":\"tick\""));
        SWARM_CHECK(has_substr(lines[1], "\"active_threats\":[0]"));
        SWARM_CHECK(has_substr(lines[1], "\"completed_tasks\":["));
        SWARM_CHECK(has_substr(lines[1], "\"agents\":[[0,"));
        SWARM_CHECK(has_substr(lines[40], "\"agents\":[[0,"));
    }

    // Scenario builder metadata and deterministic construction.
    {
        const auto names = scenarios::scenario_names();
        SWARM_CHECK(names.size() == 4);
        const auto demo = scenarios::make_scenario("demo", 7);
        SWARM_CHECK(demo.name == "demo");
        SWARM_CHECK(demo.agents.size() == 8);
        SWARM_CHECK(demo.tasks.size() == 6);
        SWARM_CHECK(demo.map.threats().size() == 3);
        SWARM_CHECK(demo.map.no_fly_polygons().size() == 1);
        SWARM_CHECK(demo.losses.size() == 1);
        SWARM_CHECK(demo.blackouts.size() == 1);
        SWARM_CHECK(demo.config.seed == 7);
        bool threw = false;
        try {
            (void)scenarios::make_scenario("does-not-exist", 1);
        } catch (const std::exception&) {
            threw = true;
        }
        SWARM_CHECK(threw);
    }

    std::cout << "[PASS] swarm.engine (planner+CBBA+ORCA, popup replan, loss/comms/fuel, replay)\n";
    return 0;
}

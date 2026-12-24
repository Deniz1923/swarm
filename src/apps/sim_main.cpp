#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "swarm/scenarios/scenarios.hpp"
#include "swarm/sim/swarm_engine.hpp"

namespace {

void print_usage() {
    std::cout << "Usage: swarm-sim [--scenario <name>] [--out <replay.jsonl>] "
                 "[--ticks <n>] [--seed <n>] [--list] [--help]\n";
}

bool parse_u64(const char* text, std::uint64_t& out) {
    try {
        std::size_t pos = 0;
        const std::string s(text);
        const unsigned long long value = std::stoull(s, &pos);
        if (pos != s.size()) {
            return false;
        }
        out = static_cast<std::uint64_t>(value);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string scenario_name = "demo";
    std::filesystem::path replay_out;
    std::uint64_t seed = 7;
    std::uint64_t ticks_override = 0;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        }
        if (arg == "--list") {
            for (const std::string& name : swarm::scenarios::scenario_names()) {
                std::cout << name << "\n";
            }
            return 0;
        }
        if (arg == "--scenario" && i + 1 < argc) {
            scenario_name = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            replay_out = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            if (!parse_u64(argv[++i], seed)) {
                std::cerr << "invalid --seed\n";
                return 2;
            }
        } else if (arg == "--ticks" && i + 1 < argc) {
            if (!parse_u64(argv[++i], ticks_override)) {
                std::cerr << "invalid --ticks\n";
                return 2;
            }
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    swarm::scenarios::Scenario scenario;
    try {
        scenario = swarm::scenarios::make_scenario(scenario_name, seed);
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        print_usage();
        return 2;
    }

    swarm::sim::SwarmEngine engine(std::move(scenario.map), scenario.config);
    for (const auto& agent : scenario.agents) {
        engine.add_agent(agent.pos, agent.fuel);
    }
    for (const auto& task : scenario.tasks) {
        engine.add_task(task.target, task.priority);
    }
    for (const auto& loss : scenario.losses) {
        engine.schedule_agent_loss(loss.agent_id, loss.at_time_s);
    }
    for (const auto& blackout : scenario.blackouts) {
        engine.schedule_comms_blackout(blackout.agent_id, blackout.start_time_s, blackout.end_time_s);
    }

    const std::uint64_t ticks = ticks_override > 0 ? ticks_override : scenario.default_ticks;
    const auto m = engine.run_ticks(ticks, replay_out);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "[swarm-sim] scenario=" << scenario.name
              << " ticks=" << m.ticks
              << " alive=" << m.alive_agents << "/" << engine.agent_count()
              << " tasks=" << m.completed_tasks << "/" << engine.task_count()
              << " collisions=" << m.collision_violations
              << " replans=" << m.replans
              << " avg_replan_us=" << m.avg_replan_us
              << " p99_replan_us=" << m.p99_replan_us
              << " avg_tick_us=" << m.avg_tick_us
              << " p99_tick_us=" << m.p99_tick_us << "\n";
    if (!replay_out.empty()) {
        std::cout << "[swarm-sim] replay written to " << replay_out << "\n";
    }
    return 0;
}

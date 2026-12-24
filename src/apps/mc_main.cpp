#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "swarm/core/stats.hpp"
#include "swarm/env/tactical_map.hpp"
#include "swarm/sim/swarm_engine.hpp"

namespace {

void print_usage() {
    std::cout << "Usage: swarm-mc [--trials <n>] [--seed <n>] [--agents <n>] "
                 "[--tasks <n>] [--ticks <n>] [--json <path>] [--help]\n";
}

bool parse_u64(const char* text, std::uint64_t& out) {
    try {
        const std::string s(text);
        std::size_t pos = 0;
        const unsigned long long value = std::stoull(s, &pos);
        if (pos != s.size()) return false;
        out = static_cast<std::uint64_t>(value);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::uint64_t trials = 50;
    std::uint64_t base_seed = 100;
    std::uint64_t agents_per_trial = 6;
    std::uint64_t tasks_per_trial = 6;
    std::uint64_t ticks_per_trial = 140;
    std::filesystem::path json_out;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        }
        auto parse_next = [&](std::uint64_t& target) -> bool {
            if (i + 1 >= argc) return false;
            return parse_u64(argv[++i], target);
        };
        if (arg == "--trials") {
            if (!parse_next(trials)) { std::cerr << "invalid --trials\n"; return 2; }
        } else if (arg == "--seed") {
            if (!parse_next(base_seed)) { std::cerr << "invalid --seed\n"; return 2; }
        } else if (arg == "--agents") {
            if (!parse_next(agents_per_trial)) { std::cerr << "invalid --agents\n"; return 2; }
        } else if (arg == "--tasks") {
            if (!parse_next(tasks_per_trial)) { std::cerr << "invalid --tasks\n"; return 2; }
        } else if (arg == "--ticks") {
            if (!parse_next(ticks_per_trial)) { std::cerr << "invalid --ticks\n"; return 2; }
        } else if (arg == "--json" && i + 1 < argc) {
            json_out = argv[++i];
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    trials = std::max<std::uint64_t>(1, trials);
    agents_per_trial = std::clamp<std::uint64_t>(agents_per_trial, 1, 64);
    tasks_per_trial = std::clamp<std::uint64_t>(tasks_per_trial, 1, 64);
    ticks_per_trial = std::max<std::uint64_t>(1, ticks_per_trial);

    std::uint64_t total_completed = 0;
    std::uint64_t total_tasks = 0;
    std::uint64_t total_alive = 0;
    std::uint64_t total_agents = 0;
    std::uint64_t total_collisions = 0;
    std::vector<double> all_replans_us;
    std::vector<double> all_ticks_us;

    for (std::uint64_t trial = 0; trial < trials; ++trial) {
        const std::uint64_t trial_seed =
            base_seed * 0x9E3779B97F4A7C15ULL + trial * 0xBF58476D1CE4E5B9ULL;
        std::mt19937_64 rng(trial_seed);
        std::uniform_real_distribution<double> unit(0.0, 1.0);

        swarm::env::TacticalMap map(120, 120);
        swarm::env::generate_synthetic_terrain(
            map,
            trial_seed,
            swarm::env::TerrainConfig{
                .ridge_amplitude_m = 28.0, .noise_amplitude_m = 3.0, .ridge_frequency = 1.0});

        // Two randomized static radar/SAM domes.
        for (int k = 0; k < 2; ++k) {
            const double cx = 38.0 + unit(rng) * 47.0;
            const double cy = 18.0 + unit(rng) * 84.0;
            const double radius = 12.0 + unit(rng) * 9.0;
            const double intensity = 7.0 + unit(rng) * 8.0;
            const bool masking = unit(rng) < 0.65;
            const double antenna = 20.0 + unit(rng) * 12.0;
            map.add_threat(swarm::ThreatDome{.center = {cx, cy},
                                             .radius = radius,
                                             .intensity = intensity,
                                             .activation_time_s = 0.0,
                                             .no_fly = false,
                                             .antenna_height_m = antenna,
                                             .terrain_masking = masking});
        }
        // Two randomized pop-up threats activating mid-mission.
        for (int k = 0; k < 2; ++k) {
            const double cx = 32.0 + unit(rng) * 55.0;
            const double cy = 15.0 + unit(rng) * 90.0;
            const double radius = 10.0 + unit(rng) * 8.0;
            const double intensity = 10.0 + unit(rng) * 8.0;
            const double activation = 1.5 + unit(rng) * 4.5;
            const bool masking = unit(rng) < 0.5;
            map.add_threat(swarm::ThreatDome{.center = {cx, cy},
                                             .radius = radius,
                                             .intensity = intensity,
                                             .activation_time_s = activation,
                                             .no_fly = false,
                                             .terrain_masking = masking});
        }

        swarm::sim::SwarmConfig config{};
        config.seed = trial_seed;
        config.dt_s = 0.2;
        config.cruise_speed = 6.0;
        config.min_separation = 2.0;
        config.task_capture_radius = 2.5;
        config.risk_weight = 6.0;
        config.fuel_per_distance = 0.35;
        config.use_theta_star = true;
        config.use_orca = true;
        config.max_replans_per_tick = 3;

        swarm::sim::SwarmEngine engine(std::move(map), config);

        const double y_min = 12.0;
        const double y_max = 108.0;
        for (std::uint64_t a = 0; a < agents_per_trial; ++a) {
            const double y = agents_per_trial == 1
                                 ? 60.0
                                 : y_min + (y_max - y_min) *
                                               static_cast<double>(a) /
                                               static_cast<double>(agents_per_trial - 1);
            engine.add_agent({8.0, y}, 120.0);
        }
        for (std::uint64_t t = 0; t < tasks_per_trial; ++t) {
            const double base_y = tasks_per_trial == 1
                                      ? 60.0
                                      : y_min + (y_max - y_min) *
                                                     static_cast<double>(t) /
                                                     static_cast<double>(tasks_per_trial - 1);
            const double jitter = (unit(rng) - 0.5) * 6.0;
            const double y = std::clamp(base_y + jitter, 6.0, 114.0);
            const double priority = 0.8 + unit(rng) * 1.2;
            engine.add_task({112.0, y}, priority);
        }

        // Fault injection: occasional agent loss and comms blackout.
        if (agents_per_trial >= 2 && unit(rng) < 0.40) {
            const auto victim = static_cast<swarm::AgentId>(
                rng() % agents_per_trial);
            const double when = 2.0 + unit(rng) * 6.0;
            engine.schedule_agent_loss(victim, when);
        }
        if (agents_per_trial >= 2 && unit(rng) < 0.35) {
            const auto affected = static_cast<swarm::AgentId>(
                rng() % agents_per_trial);
            const double start = 1.0 + unit(rng) * 3.0;
            const double duration = 2.0 + unit(rng) * 2.0;
            engine.schedule_comms_blackout(affected, start, start + duration);
        }

        const auto m = engine.run_ticks(ticks_per_trial);
        total_completed += static_cast<std::uint64_t>(m.completed_tasks);
        total_tasks += tasks_per_trial;
        total_alive += static_cast<std::uint64_t>(m.alive_agents);
        total_agents += agents_per_trial;
        total_collisions += m.collision_violations;
        const auto& rl = engine.replan_latencies_us();
        all_replans_us.insert(all_replans_us.end(), rl.begin(), rl.end());
        const auto& tl = engine.tick_latencies_us();
        all_ticks_us.insert(all_ticks_us.end(), tl.begin(), tl.end());
    }

    const double completion_rate =
        100.0 * static_cast<double>(total_completed) / static_cast<double>(total_tasks);
    const double survival_rate =
        100.0 * static_cast<double>(total_alive) / static_cast<double>(total_agents);
    const double avg_tick = swarm::core::mean(all_ticks_us);
    const double p99_tick = swarm::core::percentile(all_ticks_us, 0.99);
    const double avg_replan = swarm::core::mean(all_replans_us);
    const double p99_replan = swarm::core::percentile(all_replans_us, 0.99);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "[swarm-mc] trials=" << trials << " seed=" << base_seed
              << " agents=" << agents_per_trial << " tasks=" << tasks_per_trial
              << " ticks=" << ticks_per_trial << "\n"
              << "completion_rate=" << completion_rate << "% (" << total_completed << "/"
              << total_tasks << ")\n"
              << "survival_rate=" << survival_rate << "% (" << total_alive << "/"
              << total_agents << ")\n"
              << "collision_violations=" << total_collisions << "\n"
              << "avg_tick_us=" << avg_tick << " p99_tick_us=" << p99_tick
              << " avg_replan_us=" << avg_replan << " p99_replan_us=" << p99_replan
              << " replans=" << all_replans_us.size() << "\n";

    if (!json_out.empty()) {
        std::ofstream out(json_out);
        if (!out) {
            std::cerr << "failed to open " << json_out << "\n";
            return 1;
        }
        out << std::fixed << std::setprecision(4)
            << "{\n"
            << "  \"trials\": " << trials << ",\n"
            << "  \"seed\": " << base_seed << ",\n"
            << "  \"agents_per_trial\": " << agents_per_trial << ",\n"
            << "  \"tasks_per_trial\": " << tasks_per_trial << ",\n"
            << "  \"ticks_per_trial\": " << ticks_per_trial << ",\n"
            << "  \"completion_rate_pct\": " << completion_rate << ",\n"
            << "  \"survival_rate_pct\": " << survival_rate << ",\n"
            << "  \"completed_tasks\": " << total_completed << ",\n"
            << "  \"total_tasks\": " << total_tasks << ",\n"
            << "  \"alive_agents\": " << total_alive << ",\n"
            << "  \"total_agents\": " << total_agents << ",\n"
            << "  \"collision_violations\": " << total_collisions << ",\n"
            << "  \"avg_tick_us\": " << avg_tick << ",\n"
            << "  \"p99_tick_us\": " << p99_tick << ",\n"
            << "  \"avg_replan_us\": " << avg_replan << ",\n"
            << "  \"p99_replan_us\": " << p99_replan << ",\n"
            << "  \"replans\": " << all_replans_us.size() << "\n"
            << "}\n";
    }
    return 0;
}

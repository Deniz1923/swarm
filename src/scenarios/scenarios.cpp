#include "swarm/scenarios/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace swarm::scenarios {
namespace {

sim::SwarmConfig base_config(std::uint64_t seed) {
    sim::SwarmConfig cfg{};
    cfg.seed = seed;
    cfg.dt_s = 0.2;
    cfg.cruise_speed = 6.0;
    cfg.min_separation = 2.0;
    cfg.task_capture_radius = 2.5;
    cfg.risk_weight = 6.0;
    cfg.fuel_per_distance = 0.35;
    cfg.waypoint_radius = 0.75;
    cfg.orca_time_horizon_s = 2.0;
    cfg.use_theta_star = true;
    cfg.use_orca = true;
    cfg.max_replans_per_tick = 4;
    return cfg;
}

Scenario make_demo(std::uint64_t seed) {
    Scenario s{};
    s.name = "demo";
    s.map = env::TacticalMap(120, 120);
    env::generate_synthetic_terrain(s.map, seed, env::TerrainConfig{
        .ridge_amplitude_m = 32.0, .noise_amplitude_m = 4.0, .ridge_frequency = 1.0});
    s.map.add_threat(ThreatDome{.center = {58.0, 58.0},
                                .radius = 24.0,
                                .intensity = 8.0,
                                .activation_time_s = 0.0,
                                .no_fly = false,
                                .antenna_height_m = 25.0,
                                .terrain_masking = true});
    s.map.add_threat(ThreatDome{.center = {88.0, 20.0},
                                .radius = 18.0,
                                .intensity = 10.0,
                                .activation_time_s = 0.0,
                                .no_fly = false,
                                .antenna_height_m = 30.0,
                                .terrain_masking = false});
    // Pop-up radar activates 3 seconds into the mission.
    s.map.add_threat(ThreatDome{.center = {55.0, 92.0},
                                .radius = 16.0,
                                .intensity = 12.0,
                                .activation_time_s = 3.0,
                                .no_fly = false,
                                .antenna_height_m = 20.0,
                                .terrain_masking = true});
    s.map.add_no_fly_polygon({{40.0, 4.0}, {52.0, 4.0}, {52.0, 16.0}, {40.0, 16.0}});
    s.config = base_config(seed);
    s.config.max_replans_per_tick = 4;

    for (int i = 0; i < 8; ++i) {
        const double y = 8.0 + static_cast<double>(i) * 16.0;
        s.agents.push_back(AgentSpec{.pos = {8.0, std::min(y, 116.0)}, .fuel = 100.0});
    }
    const double task_y[] = {15.0, 35.0, 55.0, 75.0, 95.0, 110.0};
    const double priorities[] = {1.0, 1.5, 2.0, 1.0, 1.5, 1.2};
    for (int i = 0; i < 6; ++i) {
        s.tasks.push_back(TaskSpec{.target = {112.0, task_y[i]}, .priority = priorities[i]});
    }
    s.losses.push_back(LossSpec{.agent_id = 1, .at_time_s = 4.0});
    s.blackouts.push_back(BlackoutSpec{.agent_id = 2, .start_time_s = 2.0, .end_time_s = 5.0});
    s.default_ticks = 160;
    return s;
}

Scenario make_popup(std::uint64_t seed) {
    Scenario s{};
    s.name = "popup";
    s.map = env::TacticalMap(100, 100);
    env::generate_synthetic_terrain(s.map, seed + 11, env::TerrainConfig{
        .ridge_amplitude_m = 22.0, .noise_amplitude_m = 3.0, .ridge_frequency = 1.0});
    s.map.add_threat(ThreatDome{.center = {50.0, 50.0},
                                .radius = 18.0,
                                .intensity = 20.0,
                                .activation_time_s = 1.0,
                                .terrain_masking = false});
    s.map.add_threat(ThreatDome{.center = {75.0, 45.0},
                                .radius = 14.0,
                                .intensity = 16.0,
                                .activation_time_s = 3.0,
                                .terrain_masking = false});
    s.map.add_threat(ThreatDome{.center = {58.0, 76.0},
                                .radius = 12.0,
                                .intensity = 0.0,
                                .activation_time_s = 4.0,
                                .no_fly = true});
    s.config = base_config(seed + 11);
    s.config.risk_weight = 8.0;
    // Bounded replanning: only 2 agents re-route per tick on activation.
    s.config.max_replans_per_tick = 2;

    const double start_y[] = {18.0, 40.0, 60.0, 82.0};
    const double goal_y[] = {15.0, 38.0, 64.0, 86.0};
    for (int i = 0; i < 4; ++i) {
        s.agents.push_back(AgentSpec{.pos = {5.0, start_y[i]}, .fuel = 120.0});
        s.tasks.push_back(TaskSpec{.target = {95.0, goal_y[i]}, .priority = 1.0 + 0.2 * i});
    }
    s.default_ticks = 180;
    return s;
}

Scenario make_comms(std::uint64_t seed) {
    Scenario s{};
    s.name = "comms";
    s.map = env::TacticalMap(100, 100);
    s.map.add_threat(ThreatDome{.center = {50.0, 30.0},
                                .radius = 14.0,
                                .intensity = 6.0,
                                .activation_time_s = 0.0,
                                .terrain_masking = false});
    s.map.add_threat(ThreatDome{.center = {50.0, 72.0},
                                .radius = 14.0,
                                .intensity = 6.0,
                                .activation_time_s = 0.0,
                                .terrain_masking = false});
    s.config = base_config(seed + 23);
    s.config.fuel_per_distance = 0.25;

    const double start_y[] = {15.0, 45.0, 75.0};
    for (int i = 0; i < 3; ++i) {
        s.agents.push_back(AgentSpec{.pos = {5.0, start_y[i]}, .fuel = 150.0});
    }
    const double goal_y[] = {12.0, 34.0, 56.0, 78.0, 94.0};
    for (int i = 0; i < 5; ++i) {
        s.tasks.push_back(TaskSpec{.target = {95.0, goal_y[i]}, .priority = 1.0 + 0.1 * i});
    }
    s.losses.push_back(LossSpec{.agent_id = 0, .at_time_s = 2.0});
    s.blackouts.push_back(BlackoutSpec{.agent_id = 1, .start_time_s = 1.0, .end_time_s = 6.0});
    s.default_ticks = 320;
    return s;
}

Scenario make_terrain(std::uint64_t seed) {
    Scenario s{};
    s.name = "terrain";
    s.map = env::TacticalMap(140, 140);
    env::generate_synthetic_terrain(s.map, seed + 41, env::TerrainConfig{
        .ridge_amplitude_m = 75.0, .noise_amplitude_m = 5.0, .ridge_frequency = 1.0});
    s.map.add_threat(ThreatDome{.center = {70.0, 70.0},
                                .radius = 32.0,
                                .intensity = 18.0,
                                .activation_time_s = 0.0,
                                .no_fly = false,
                                .antenna_height_m = 18.0,
                                .terrain_masking = true});
    s.map.add_threat(ThreatDome{.center = {35.0, 100.0},
                                .radius = 20.0,
                                .intensity = 10.0,
                                .activation_time_s = 0.0,
                                .no_fly = false,
                                .antenna_height_m = 20.0,
                                .terrain_masking = true});
    s.map.add_no_fly_polygon({{80.0, 5.0}, {92.0, 5.0}, {92.0, 18.0}, {80.0, 18.0}});
    s.config = base_config(seed + 41);
    s.config.risk_weight = 10.0;

    const double ys[] = {25.0, 70.0, 112.0};
    for (int i = 0; i < 3; ++i) {
        s.agents.push_back(AgentSpec{.pos = {8.0, ys[i]}, .fuel = 150.0});
        s.tasks.push_back(TaskSpec{.target = {132.0, ys[i]}, .priority = 1.0 + 0.5 * i});
    }
    s.default_ticks = 280;
    return s;
}

}  // namespace

std::vector<std::string> scenario_names() {
    return {"demo", "popup", "comms", "terrain"};
}

Scenario make_scenario(std::string_view name, std::uint64_t seed) {
    if (name == "demo") return make_demo(seed);
    if (name == "popup") return make_popup(seed);
    if (name == "comms") return make_comms(seed);
    if (name == "terrain") return make_terrain(seed);
    throw std::invalid_argument("unknown scenario: " + std::string(name));
}

}  // namespace swarm::scenarios

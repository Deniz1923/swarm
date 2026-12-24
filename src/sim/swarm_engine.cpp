#include "swarm/sim/swarm_engine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <ostream>
#include <string_view>
#include <utility>

#include "swarm/coord/allocator.hpp"
#include "swarm/core/stats.hpp"
#include "swarm/plan/planner.hpp"

namespace swarm::sim {
namespace {

constexpr double kEps = 1e-9;

[[nodiscard]] double compute_neighbor_distance(const SwarmConfig& config) noexcept {
    return std::max(config.min_separation * 4.0,
                    config.cruise_speed * config.orca_time_horizon_s * 2.0);
}

[[nodiscard]] double elapsed_us(const std::chrono::steady_clock::time_point& start) noexcept {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - start);
    return static_cast<double>(ns.count()) * 1e-3;
}

}  // namespace

SwarmEngine::SwarmEngine(env::TacticalMap map, SwarmConfig config)
    : map_(std::move(map)),
      config_(config),
      neighbor_distance_(compute_neighbor_distance(config_)),
      grid_(static_cast<double>(map_.width()),
            static_cast<double>(map_.height()),
            std::max(4.0, neighbor_distance_ * 0.5)),
      rng_(config_.seed) {
    threat_was_active_.assign(map_.threats().size(), 0U);
    for (std::size_t i = 0; i < map_.threats().size(); ++i) {
        if (map_.threats()[i].activation_time_s <= 0.0) {
            threat_was_active_[i] = 1U;
        }
    }
}

AgentId SwarmEngine::add_agent(Vec2 pos, double fuel) {
    const auto id = static_cast<AgentId>(pos_x_.size());
    pos_x_.push_back(pos.x);
    pos_y_.push_back(pos.y);
    vel_x_.push_back(0.0);
    vel_y_.push_back(0.0);
    next_vel_x_.push_back(0.0);
    next_vel_y_.push_back(0.0);
    const double clamped_fuel = std::max(0.0, fuel);
    fuel_.push_back(clamped_fuel);
    fuel_capacity_.push_back(clamped_fuel);
    alive_.push_back(1U);
    comms_online_.push_back(1U);
    dirty_route_.push_back(0U);
    has_path_.push_back(0U);
    assigned_task_.push_back(kNoTask);
    paths_.emplace_back();
    path_index_.push_back(0);
    pending_reassign_ = true;
    return id;
}

TaskId SwarmEngine::add_task(Vec2 target, double priority) {
    const auto id = static_cast<TaskId>(tasks_.size());
    tasks_.push_back(MissionTask{
        .id = id, .target = target, .priority = priority, .completed = false});
    pending_reassign_ = true;
    return id;
}

void SwarmEngine::kill_agent(AgentId id) {
    if (id < alive_.size()) {
        alive_[id] = 0U;
        assigned_task_[id] = kNoTask;
        has_path_[id] = 0U;
        dirty_route_[id] = 0U;
        paths_[id].clear();
        pending_reassign_ = true;
    }
}

void SwarmEngine::set_agent_comms(AgentId id, bool online) {
    if (id < comms_online_.size()) {
        const bool was = comms_online_[id] != 0U;
        comms_online_[id] = online ? 1U : 0U;
        if (online && !was) {
            pending_reassign_ = true;
        }
    }
}

void SwarmEngine::add_threat(const ThreatDome& threat) {
    map_.add_threat(threat);
}

void SwarmEngine::schedule_agent_loss(AgentId id, double at_time_s) {
    scheduled_losses_.push_back(ScheduledLoss{.agent_id = id, .at_time_s = at_time_s});
}

void SwarmEngine::schedule_comms_blackout(AgentId id, double start_time_s, double end_time_s) {
    scheduled_blackouts_.push_back(ScheduledBlackout{
        .agent_id = id, .start_time_s = start_time_s, .end_time_s = end_time_s});
}

std::size_t SwarmEngine::find_task_index(TaskId id) const noexcept {
    for (std::size_t i = 0; i < tasks_.size(); ++i) {
        if (tasks_[i].id == id) {
            return i;
        }
    }
    return tasks_.size();
}

void SwarmEngine::check_new_threats() {
    const auto& threats = map_.threats();
    if (threat_was_active_.size() < threats.size()) {
        threat_was_active_.resize(threats.size(), 0U);
    }
    bool newly_active = false;
    for (std::size_t i = 0; i < threats.size(); ++i) {
        if (threat_was_active_[i] == 0U &&
            sim_time_s_ + kEps >= threats[i].activation_time_s) {
            threat_was_active_[i] = 1U;
            newly_active = true;
        }
    }
    if (!newly_active) {
        return;
    }
    for (std::size_t i = 0; i < alive_.size(); ++i) {
        if (alive_[i] != 0U && assigned_task_[i] != kNoTask) {
            dirty_route_[i] = 1U;
        }
    }
}

void SwarmEngine::apply_schedules() {
    for (ScheduledLoss& loss : scheduled_losses_) {
        if (!loss.applied && sim_time_s_ + kEps >= loss.at_time_s) {
            loss.applied = true;
            kill_agent(loss.agent_id);
        }
    }
    for (ScheduledBlackout& blackout : scheduled_blackouts_) {
        if (!blackout.active && sim_time_s_ + kEps >= blackout.start_time_s &&
            sim_time_s_ < blackout.end_time_s) {
            blackout.active = true;
            set_agent_comms(blackout.agent_id, false);
        } else if (blackout.active && sim_time_s_ + kEps >= blackout.end_time_s) {
            blackout.active = false;
            set_agent_comms(blackout.agent_id, true);
        }
    }
    if (config_.attrition_per_minute > 0.0) {
        const double p = std::clamp(
            config_.attrition_per_minute / 60.0 * config_.dt_s, 0.0, 1.0);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        for (std::size_t i = 0; i < alive_.size(); ++i) {
            if (alive_[i] != 0U && unit(rng_) < p) {
                kill_agent(static_cast<AgentId>(i));
            }
        }
    }
}

bool SwarmEngine::plan_agent_path(std::size_t agent_idx) {
    const TaskId tid = assigned_task_[agent_idx];
    if (tid == kNoTask) {
        return false;
    }
    const std::size_t task_idx = find_task_index(tid);
    if (task_idx >= tasks_.size() || tasks_[task_idx].completed) {
        return false;
    }
    const MissionTask& task = tasks_[task_idx];
    if (fuel_[agent_idx] <= 0.0) {
        has_path_[agent_idx] = 0U;
        dirty_route_[agent_idx] = 0U;
        return false;
    }

    const int w = map_.width();
    const int h = map_.height();
    auto to_grid = [](double v, int hi) -> int {
        return std::clamp(static_cast<int>(std::lround(v)), 0, hi - 1);
    };
    const GridCoord start{to_grid(pos_x_[agent_idx], w), to_grid(pos_y_[agent_idx], h)};
    const GridCoord goal{to_grid(task.target.x, w), to_grid(task.target.y, h)};

    plan::PlannerConfig pcfg{};
    pcfg.risk_weight = config_.risk_weight;
    pcfg.sim_time_s = sim_time_s_;
    pcfg.max_fuel = fuel_[agent_idx] / std::max(1e-6, config_.fuel_per_distance);

    const auto t0 = std::chrono::steady_clock::now();
    const plan::PathResult result =
        config_.use_theta_star ? plan::plan_theta_star(map_, start, goal, pcfg)
                               : plan::plan_astar(map_, start, goal, pcfg);
    replan_latencies_us_.push_back(elapsed_us(t0));

    if (!result.found || result.path.empty()) {
        has_path_[agent_idx] = 0U;
        paths_[agent_idx].clear();
        path_index_[agent_idx] = 0;
        dirty_route_[agent_idx] = 0U;
        return false;
    }

    paths_[agent_idx] = result.path;
    if (paths_[agent_idx].size() == 1) {
        paths_[agent_idx].push_back(task.target);
    } else {
        paths_[agent_idx].back() = task.target;
    }
    path_index_[agent_idx] = 1;
    while (path_index_[agent_idx] + 1 < paths_[agent_idx].size() &&
           distance(Vec2{pos_x_[agent_idx], pos_y_[agent_idx]},
                    paths_[agent_idx][path_index_[agent_idx]]) <= config_.waypoint_radius) {
        ++path_index_[agent_idx];
    }
    has_path_[agent_idx] = 1U;
    dirty_route_[agent_idx] = 0U;
    return true;
}

void SwarmEngine::assign_tasks() {
    std::vector<std::size_t> free_agents;
    for (std::size_t i = 0; i < pos_x_.size(); ++i) {
        if (alive_[i] != 0U && comms_online_[i] != 0U &&
            assigned_task_[i] == kNoTask) {
            free_agents.push_back(i);
        }
    }
    if (free_agents.empty()) {
        pending_reassign_ = false;
        return;
    }

    std::vector<std::uint8_t> owned(tasks_.size(), 0U);
    for (std::size_t i = 0; i < pos_x_.size(); ++i) {
        if (alive_[i] != 0U && assigned_task_[i] != kNoTask) {
            const std::size_t ti = find_task_index(assigned_task_[i]);
            if (ti < tasks_.size()) {
                owned[ti] = 1U;
            }
        }
    }

    std::vector<MissionTask> pending_tasks;
    for (std::size_t ti = 0; ti < tasks_.size(); ++ti) {
        if (!tasks_[ti].completed && owned[ti] == 0U) {
            pending_tasks.push_back(tasks_[ti]);
        }
    }

    coord::AllocationConfig alloc_cfg{};
    alloc_cfg.risk_weight = config_.risk_weight;
    alloc_cfg.fuel_per_distance = config_.fuel_per_distance;
    alloc_cfg.sim_time_s = sim_time_s_;
    alloc_cfg.max_tasks_per_agent = 4;
    alloc_cfg.max_iterations = 16;

    for (int attempt = 0; attempt < 8 && !free_agents.empty() && !pending_tasks.empty();
         ++attempt) {
        std::vector<coord::AgentBidView> views;
        views.reserve(free_agents.size());
        for (std::size_t ai : free_agents) {
            views.push_back(coord::AgentBidView{
                .id = static_cast<AgentId>(ai),
                .pos = {pos_x_[ai], pos_y_[ai]},
                .alive = alive_[ai] != 0U,
                .fuel = fuel_[ai],
                .fuel_capacity = fuel_capacity_[ai],
            });
        }
        const auto assignments =
            coord::allocate_tasks_auction(views, pending_tasks, &map_, alloc_cfg);
        if (assignments.empty()) {
            break;
        }
        bool progressed = false;
        std::vector<std::size_t> next_free;
        for (std::size_t ai : free_agents) {
            bool handled = false;
            for (const coord::Assignment& a : assignments) {
                if (static_cast<std::size_t>(a.agent_id) != ai) {
                    continue;
                }
                handled = true;
                const std::size_t ti = find_task_index(a.task_id);
                if (ti >= tasks_.size() || tasks_[ti].completed) {
                    next_free.push_back(ai);
                    break;
                }
                assigned_task_[ai] = a.task_id;
                if (plan_agent_path(ai)) {
                    pending_tasks.erase(
                        std::remove_if(
                            pending_tasks.begin(),
                            pending_tasks.end(),
                            [&](const MissionTask& t) { return t.id == a.task_id; }),
                        pending_tasks.end());
                    progressed = true;
                } else {
                    // Unreachable for this agent: release task and let another bid.
                    assigned_task_[ai] = kNoTask;
                    // Drop this agent from the current round so it cannot spin on the
                    // same unreachable task forever; another agent gets a chance.
                }
                break;
            }
            if (!handled) {
                next_free.push_back(ai);
            }
        }
        const bool changed = next_free.size() != free_agents.size();
        free_agents = std::move(next_free);
        if (!changed && !progressed) {
            break;
        }
    }
    pending_reassign_ = false;
}

void SwarmEngine::replan_dirty_agents() {
    int budget = std::max(0, config_.max_replans_per_tick);
    if (budget == 0) {
        return;
    }
    for (std::size_t i = 0; i < alive_.size() && budget > 0; ++i) {
        if (alive_[i] != 0U && assigned_task_[i] != kNoTask && dirty_route_[i] != 0U) {
            plan_agent_path(i);
            --budget;
        }
    }
}

void SwarmEngine::step() {
    const auto tick_start = std::chrono::steady_clock::now();

    apply_schedules();
    check_new_threats();
    if (pending_reassign_) {
        assign_tasks();
    }
    replan_dirty_agents();

    const std::size_t n = pos_x_.size();
    grid_.clear();
    for (std::size_t i = 0; i < n; ++i) {
        if (alive_[i] != 0U) {
            grid_.insert(i, pos_x_[i], pos_y_[i]);
        }
    }

    // Keep a small ORCA safety margin beyond half the hard separation distance
    // to absorb discrete-time stepping overshoot.
    const double agent_radius = config_.min_separation * 0.55;
    const double max_x = static_cast<double>(map_.width() - 1);
    const double max_y = static_cast<double>(map_.height() - 1);
    const coord::OrcaConfig orca_cfg{
        .time_horizon_s = config_.orca_time_horizon_s,
        .dt_s = config_.dt_s,
        .max_speed = config_.cruise_speed,
    };

    for (std::size_t i = 0; i < n; ++i) {
        if (alive_[i] == 0U) {
            next_vel_x_[i] = 0.0;
            next_vel_y_[i] = 0.0;
            continue;
        }
        double pref_x = 0.0;
        double pref_y = 0.0;

        if (assigned_task_[i] != kNoTask && fuel_[i] > 0.0) {
            const std::size_t ti = find_task_index(assigned_task_[i]);
            if (ti >= tasks_.size() || tasks_[ti].completed) {
                assigned_task_[i] = kNoTask;
                has_path_[i] = 0U;
                dirty_route_[i] = 0U;
                paths_[i].clear();
                pending_reassign_ = true;
            } else {
                MissionTask& task = tasks_[ti];
                const Vec2 pos{pos_x_[i], pos_y_[i]};
                if (distance(pos, task.target) <= config_.task_capture_radius) {
                    task.completed = true;
                    assigned_task_[i] = kNoTask;
                    has_path_[i] = 0U;
                    dirty_route_[i] = 0U;
                    paths_[i].clear();
                    path_index_[i] = 0;
                    pending_reassign_ = true;
                } else if (has_path_[i] != 0U && !paths_[i].empty()) {
                    while (path_index_[i] + 1 < paths_[i].size() &&
                           distance(pos, paths_[i][path_index_[i]]) <=
                               config_.waypoint_radius) {
                        ++path_index_[i];
                    }
                    if (path_index_[i] >= paths_[i].size()) {
                        path_index_[i] = paths_[i].size() - 1;
                    }
                    const Vec2 wp = paths_[i][path_index_[i]];
                    const Vec2 delta = wp - pos;
                    const double d = length(delta);
                    if (d > kEps) {
                        const double speed =
                            std::min(config_.cruise_speed, d / std::max(1e-6, config_.dt_s));
                        pref_x = (delta.x / d) * speed;
                        pref_y = (delta.y / d) * speed;
                    }
                }
            }
        }

        grid_.query_neighbors(pos_x_[i], pos_y_[i], neighbor_distance_, scratch_neighbors_);
        scratch_orca_neighbors_.clear();
        double push_x = 0.0;
        double push_y = 0.0;
        for (std::size_t j : scratch_neighbors_) {
            if (j == i || alive_[j] == 0U) {
                continue;
            }
            const double dx = pos_x_[i] - pos_x_[j];
            const double dy = pos_y_[i] - pos_y_[j];
            const double d = std::hypot(dx, dy);
            if (j > i && d < config_.min_separation) {
                ++collisions_;
            }
            if (d <= neighbor_distance_) {
                scratch_orca_neighbors_.push_back(coord::OrcaNeighbor{
                    .position = {pos_x_[j], pos_y_[j]},
                    .velocity = {vel_x_[j], vel_y_[j]},
                    .radius = agent_radius,
                });
            }
            if (!config_.use_orca && d > kEps && d < config_.min_separation * 1.5) {
                const double push = (config_.min_separation * 1.5 - d) * 3.0;
                push_x += (dx / d) * push;
                push_y += (dy / d) * push;
            }
        }

        double vx = pref_x + push_x;
        double vy = pref_y + push_y;
        if (config_.use_orca && !scratch_orca_neighbors_.empty()) {
            const Vec2 v = coord::compute_orca_velocity(
                {pos_x_[i], pos_y_[i]},
                {vel_x_[i], vel_y_[i]},
                {pref_x, pref_y},
                agent_radius,
                scratch_orca_neighbors_,
                orca_cfg);
            vx = v.x;
            vy = v.y;
        }
        // The ORCA half-planes do not know about map borders; project out
        // outward velocity components so agents do not get pinned on a wall.
        if ((pos_x_[i] <= kEps && vx < 0.0) || (pos_x_[i] >= max_x - kEps && vx > 0.0)) {
            vx = 0.0;
        }
        if ((pos_y_[i] <= kEps && vy < 0.0) || (pos_y_[i] >= max_y - kEps && vy > 0.0)) {
            vy = 0.0;
        }
        next_vel_x_[i] = vx;
        next_vel_y_[i] = vy;
    }

    for (std::size_t i = 0; i < n; ++i) {
        vel_x_[i] = next_vel_x_[i];
        vel_y_[i] = next_vel_y_[i];
        if (alive_[i] == 0U) {
            continue;
        }
        pos_x_[i] = std::clamp(pos_x_[i] + vel_x_[i] * config_.dt_s, 0.0, max_x);
        pos_y_[i] = std::clamp(pos_y_[i] + vel_y_[i] * config_.dt_s, 0.0, max_y);
        const double speed = std::hypot(vel_x_[i], vel_y_[i]);
        const double burn = speed * config_.dt_s * config_.fuel_per_distance;
        fuel_[i] = std::max(0.0, fuel_[i] - burn);
    }

    sim_time_s_ += config_.dt_s;
    ++ticks_;
    tick_latencies_us_.push_back(elapsed_us(tick_start));
}

void SwarmEngine::write_meta(std::ostream& out) const {
    out << std::setprecision(6);
    out << "{\"type\":\"meta\",\"width\":" << map_.width()
        << ",\"height\":" << map_.height()
        << ",\"dt\":" << config_.dt_s << ",\"threats\":[";
    const auto& threats = map_.threats();
    for (std::size_t i = 0; i < threats.size(); ++i) {
        const auto& th = threats[i];
        if (i > 0) out << ",";
        out << "{\"x\":" << th.center.x << ",\"y\":" << th.center.y
            << ",\"r\":" << th.radius << ",\"intensity\":" << th.intensity
            << ",\"t\":" << th.activation_time_s
            << ",\"no_fly\":" << (th.no_fly ? "true" : "false")
            << ",\"terrain_masking\":" << (th.terrain_masking ? "true" : "false")
            << ",\"antenna_height\":" << th.antenna_height_m << "}";
    }
    out << "],\"no_fly\":[";
    const auto& polygons = map_.no_fly_polygons();
    for (std::size_t i = 0; i < polygons.size(); ++i) {
        if (i > 0) out << ",";
        out << "{\"points\":[";
        const auto& verts = polygons[i].vertices;
        for (std::size_t j = 0; j < verts.size(); ++j) {
            if (j > 0) out << ",";
            out << "[" << verts[j].x << "," << verts[j].y << "]";
        }
        out << "]}";
    }
    out << "],\"tasks\":[";
    for (std::size_t i = 0; i < tasks_.size(); ++i) {
        if (i > 0) out << ",";
        out << "{\"id\":" << tasks_[i].id << ",\"x\":" << tasks_[i].target.x
            << ",\"y\":" << tasks_[i].target.y << ",\"priority\":" << tasks_[i].priority
            << "}";
    }
    out << "],\"terrain\":{\"step\":4,\"width\":";
    const int step = 4;
    const int tw = (map_.width() + step - 1) / step;
    const int th = (map_.height() + step - 1) / step;
    out << tw << ",\"height\":" << th << ",\"elevation\":[";
    bool first = true;
    for (int ty = 0; ty < th; ++ty) {
        for (int tx = 0; tx < tw; ++tx) {
            const int sx = std::min(tx * step, map_.width() - 1);
            const int sy = std::min(ty * step, map_.height() - 1);
            if (!first) out << ",";
            first = false;
            out << map_.elevation(sx, sy);
        }
    }
    out << "]}}\n";
}

void SwarmEngine::write_tick(std::ostream& out) const {
    out << "{\"type\":\"tick\",\"t\":" << sim_time_s_ << ",\"active_threats\":[";
    bool first_threat = true;
    const auto& threats = map_.threats();
    for (std::size_t i = 0; i < threats.size(); ++i) {
        if (sim_time_s_ + kEps >= threats[i].activation_time_s) {
            if (!first_threat) out << ",";
            first_threat = false;
            out << i;
        }
    }
    out << "],\"completed_tasks\":[";
    bool first_done = true;
    for (const MissionTask& task : tasks_) {
        if (task.completed) {
            if (!first_done) out << ",";
            first_done = false;
            out << task.id;
        }
    }
    out << "],\"agents\":[";
    for (std::size_t i = 0; i < pos_x_.size(); ++i) {
        if (i > 0) out << ",";
        const TaskId tid = assigned_task_[i];
        out << "[" << i << "," << pos_x_[i] << "," << pos_y_[i] << ","
            << (alive_[i] != 0U ? "true" : "false") << ","
            << (tid == kNoTask ? -1LL : static_cast<long long>(tid)) << "]";
    }
    out << "]}\n";
}

SimMetrics SwarmEngine::run_ticks(
    std::uint64_t num_ticks,
    const std::filesystem::path& replay_path) {
    std::ofstream out;
    const bool write_replay = !replay_path.empty();
    if (write_replay) {
        out.open(replay_path);
        if (out.good()) {
            write_meta(out);
        }
    }
    // Apply time-zero schedule entries (loss/blackout) before the first allocation.
    apply_schedules();
    if (pending_reassign_) {
        assign_tasks();
    }
    for (std::uint64_t t = 0; t < num_ticks; ++t) {
        step();
        if (write_replay && out.good()) {
            write_tick(out);
        }
    }
    if (write_replay) {
        out.flush();
    }
    return metrics();
}

SimMetrics SwarmEngine::metrics() const noexcept {
    SimMetrics m{};
    m.ticks = ticks_;
    m.collision_violations = collisions_;
    for (std::uint8_t a : alive_) {
        if (a != 0U) ++m.alive_agents;
    }
    for (const MissionTask& task : tasks_) {
        if (task.completed) ++m.completed_tasks;
    }
    m.replans = static_cast<std::uint64_t>(replan_latencies_us_.size());
    m.avg_replan_us = core::mean(replan_latencies_us_);
    m.p99_replan_us = core::percentile(replan_latencies_us_, 0.99);
    m.avg_tick_us = core::mean(tick_latencies_us_);
    m.p99_tick_us = core::percentile(tick_latencies_us_, 0.99);
    return m;
}

Vec2 SwarmEngine::agent_position(AgentId id) const noexcept {
    if (id >= pos_x_.size()) {
        return {};
    }
    return {pos_x_[id], pos_y_[id]};
}

Vec2 SwarmEngine::agent_velocity(AgentId id) const noexcept {
    if (id >= vel_x_.size()) {
        return {};
    }
    return {vel_x_[id], vel_y_[id]};
}

double SwarmEngine::agent_fuel(AgentId id) const noexcept {
    if (id >= fuel_.size()) {
        return 0.0;
    }
    return fuel_[id];
}

bool SwarmEngine::agent_alive(AgentId id) const noexcept {
    return id < alive_.size() && alive_[id] != 0U;
}

bool SwarmEngine::agent_comms_online(AgentId id) const noexcept {
    return id < comms_online_.size() && comms_online_[id] != 0U;
}

TaskId SwarmEngine::agent_task(AgentId id) const noexcept {
    if (id >= assigned_task_.size()) {
        return kNoTask;
    }
    return assigned_task_[id];
}

}  // namespace swarm::sim

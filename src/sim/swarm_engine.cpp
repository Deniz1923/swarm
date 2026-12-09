#include "swarm/sim/swarm_engine.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <utility>

#include "swarm/coord/allocator.hpp"

namespace swarm::sim {

SwarmEngine::SwarmEngine(env::TacticalMap map, SwarmConfig config)
    : map_(std::move(map)),
      config_(config),
      grid_(static_cast<double>(map_.width()),
            static_cast<double>(map_.height()),
            std::max(4.0, config.min_separation * 2.0)) {}

AgentId SwarmEngine::add_agent(Vec2 pos, double fuel) {
    const auto id = static_cast<AgentId>(pos_x_.size());
    pos_x_.push_back(pos.x);
    pos_y_.push_back(pos.y);
    vel_x_.push_back(0.0);
    vel_y_.push_back(0.0);
    fuel_.push_back(fuel);
    alive_.push_back(1U);
    assigned_task_.push_back(kNoTask);
    return id;
}

TaskId SwarmEngine::add_task(Vec2 target, double priority) {
    const auto id = static_cast<TaskId>(tasks_.size());
    tasks_.push_back(MissionTask{.id = id, .target = target, .priority = priority, .completed = false});
    return id;
}

void SwarmEngine::kill_agent(AgentId id) {
    if (id < alive_.size()) {
        alive_[id] = 0U;
        assigned_task_[id] = kNoTask;
    }
}

void SwarmEngine::assign_tasks() {
    std::vector<coord::AgentBidView> views;
    views.reserve(pos_x_.size());
    for (std::size_t i = 0; i < pos_x_.size(); ++i) {
        assigned_task_[i] = kNoTask;
        views.push_back(coord::AgentBidView{
            .id = static_cast<AgentId>(i),
            .pos = {pos_x_[i], pos_y_[i]},
            .alive = alive_[i] != 0U,
        });
    }
    const auto assignments = coord::allocate_tasks_auction(views, tasks_);
    for (const auto& a : assignments) {
        assigned_task_[a.agent_id] = a.task_id;
    }
}

void SwarmEngine::step() {
    const std::size_t n = pos_x_.size();
    grid_.clear();
    for (std::size_t i = 0; i < n; ++i) {
        if (alive_[i] != 0U) {
            grid_.insert(i, pos_x_[i], pos_y_[i]);
        }
    }

    for (std::size_t i = 0; i < n; ++i) {
        if (alive_[i] == 0U) {
            continue;
        }
        double vx = 0.0;
        double vy = 0.0;

        if (assigned_task_[i] != kNoTask) {
            MissionTask& tk = tasks_[assigned_task_[i]];
            const double dx = tk.target.x - pos_x_[i];
            const double dy = tk.target.y - pos_y_[i];
            const double dist = std::hypot(dx, dy);
            if (dist <= config_.task_capture_radius) {
                tk.completed = true;
                assigned_task_[i] = kNoTask;
            } else if (dist > 1e-6) {
                vx = (dx / dist) * config_.cruise_speed;
                vy = (dy / dist) * config_.cruise_speed;
            }
        }

        // Spatial-grid local separation (Phase 3 upgrades to full ORCA velocity obstacles)
        grid_.query_neighbors(pos_x_[i], pos_y_[i], config_.min_separation * 2.0, scratch_neighbors_);
        for (std::size_t j : scratch_neighbors_) {
            if (j == i || alive_[j] == 0U) {
                continue;
            }
            const double dx = pos_x_[i] - pos_x_[j];
            const double dy = pos_y_[i] - pos_y_[j];
            const double d = std::hypot(dx, dy);
            if (d < config_.min_separation && i < j) {
                ++collisions_;
            }
            if (d > 1e-6 && d < config_.min_separation * 1.5) {
                const double push = (config_.min_separation * 1.5 - d) * 3.0;
                vx += (dx / d) * push;
                vy += (dy / d) * push;
            }
        }

        vel_x_[i] = vx;
        vel_y_[i] = vy;
    }

    for (std::size_t i = 0; i < n; ++i) {
        if (alive_[i] == 0U) {
            continue;
        }
        pos_x_[i] = std::clamp(pos_x_[i] + vel_x_[i] * config_.dt_s, 0.0, static_cast<double>(map_.width() - 1));
        pos_y_[i] = std::clamp(pos_y_[i] + vel_y_[i] * config_.dt_s, 0.0, static_cast<double>(map_.height() - 1));
    }

    sim_time_s_ += config_.dt_s;
    ++ticks_;
}

SimMetrics SwarmEngine::run_ticks(std::uint64_t num_ticks, const std::filesystem::path& replay_path) {
    std::ofstream out;
    const bool write_replay = !replay_path.empty();
    if (write_replay) {
        out.open(replay_path);
        out << "{\"type\":\"meta\",\"width\":" << map_.width()
            << ",\"height\":" << map_.height() << ",\"threats\":[";
        for (std::size_t i = 0; i < map_.threats().size(); ++i) {
            const auto& th = map_.threats()[i];
            if (i > 0) out << ",";
            out << "{\"x\":" << th.center.x << ",\"y\":" << th.center.y << ",\"r\":" << th.radius << "}";
        }
        out << "],\"tasks\":[";
        for (std::size_t i = 0; i < tasks_.size(); ++i) {
            if (i > 0) out << ",";
            out << "{\"x\":" << tasks_[i].target.x << ",\"y\":" << tasks_[i].target.y << "}";
        }
        out << "]}\n";
    }

    assign_tasks();
    for (std::uint64_t t = 0; t < num_ticks; ++t) {
        step();
        if (write_replay && out.good()) {
            out << "{\"type\":\"tick\",\"t\":" << sim_time_s_ << ",\"agents\":[";
            for (std::size_t i = 0; i < pos_x_.size(); ++i) {
                if (i > 0) out << ",";
                out << "{\"id\":" << i << ",\"x\":" << pos_x_[i] << ",\"y\":" << pos_y_[i]
                    << ",\"alive\":" << (alive_[i] != 0U ? "true" : "false") << "}";
            }
            out << "]}\n";
        }
    }
    return metrics();
}

SimMetrics SwarmEngine::metrics() const noexcept {
    SimMetrics m{.ticks = ticks_, .alive_agents = 0, .completed_tasks = 0, .collision_violations = collisions_};
    for (std::uint8_t a : alive_) {
        if (a != 0U) ++m.alive_agents;
    }
    for (const MissionTask& tk : tasks_) {
        if (tk.completed) ++m.completed_tasks;
    }
    return m;
}

}  // namespace swarm::sim

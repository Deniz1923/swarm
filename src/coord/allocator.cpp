#include "swarm/coord/allocator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "swarm/env/tactical_map.hpp"

namespace swarm::coord {
namespace {

struct BundleState {
    std::size_t view_index = 0;
    std::vector<std::size_t> bundle;  // indices into tasks
    std::vector<double> bid;          // parallel to bundle
    std::vector<double> known_winner_bid;  // per-task consensus info
};

[[nodiscard]] double task_score(
    const AgentBidView& agent,
    const MissionTask& task,
    const env::TacticalMap* map,
    const AllocationConfig& config) noexcept {
    const double dist = distance(agent.pos, task.target);
    double risk_penalty = 0.0;
    if (map != nullptr && config.risk_weight > 0.0) {
        const double target_risk = map->threat_risk(task.target.x, task.target.y, config.sim_time_s);
        const Vec2 mid{(agent.pos.x + task.target.x) * 0.5,
                       (agent.pos.y + task.target.y) * 0.5};
        const double mid_risk = map->threat_risk(mid.x, mid.y, config.sim_time_s);
        risk_penalty = config.risk_weight * (target_risk + 0.5 * mid_risk) * 2.0;
    }
    const double score = task.priority / (dist + risk_penalty + 1.0);
    if (!std::isfinite(score) || score <= 0.0) {
        return 0.0;
    }
    // Prefer agents with more remaining fuel on near-equal bids.
    double fuel_factor = 1.0;
    if (agent.fuel_capacity > 0.0) {
        const double ratio = std::clamp(agent.fuel / agent.fuel_capacity, 0.0, 1.0);
        fuel_factor = 0.25 + 0.75 * ratio;
    }
    return score * fuel_factor;
}

}  // namespace

std::vector<AgentBundle> allocate_tasks_cbba(
    const std::vector<AgentBidView>& agents,
    const std::vector<MissionTask>& tasks,
    const env::TacticalMap* map,
    AllocationConfig config) {
    std::vector<AgentBundle> result;
    result.reserve(agents.size());

    std::vector<std::size_t> alive_indices;
    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (agents[i].alive) {
            alive_indices.push_back(i);
        }
    }
    for (std::size_t ai : alive_indices) {
        result.push_back(AgentBundle{.agent_id = agents[ai].id, .task_ids = {}});
    }
    if (alive_indices.empty() || tasks.empty()) {
        return result;
    }

    const std::size_t task_count = tasks.size();
    const std::size_t max_bundle = std::max<std::size_t>(1, config.max_tasks_per_agent);
    const int max_iterations = std::max(1, config.max_iterations);

    std::vector<BundleState> states(alive_indices.size());
    for (std::size_t s = 0; s < states.size(); ++s) {
        states[s].view_index = alive_indices[s];
        states[s].known_winner_bid.assign(task_count, 0.0);
    }

    std::vector<std::vector<std::size_t>> prev_bundles(states.size());

    for (int iter = 0; iter < max_iterations; ++iter) {
        for (std::size_t s = 0; s < states.size(); ++s) {
            prev_bundles[s].assign(
                states[s].bundle.begin(), states[s].bundle.end());
            BundleState& st = states[s];
            const AgentBidView& agent = agents[st.view_index];

            // Recompute fuel/last position from the current (possibly shortened) bundle.
            Vec2 cursor = agent.pos;
            double fuel_left = agent.fuel;
            for (std::size_t ti : st.bundle) {
                fuel_left -= distance(cursor, tasks[ti].target) * config.fuel_per_distance;
                fuel_left = std::max(0.0, fuel_left);
                cursor = tasks[ti].target;
            }

            // Bundle-add phase: greedily add the best marginal task.
            while (st.bundle.size() < max_bundle) {
                double best_score = 0.0;
                std::size_t best_task = task_count;
                for (std::size_t ti = 0; ti < task_count; ++ti) {
                    if (tasks[ti].completed) {
                        continue;
                    }
                    const bool already = std::find(st.bundle.begin(), st.bundle.end(), ti) != st.bundle.end();
                    if (already) {
                        continue;
                    }
                    // Fuel feasibility uses the cumulative route cursor; the bid score
                    // itself stays consistent from the agent's base position.
                    if (config.fuel_per_distance > 0.0) {
                        const double needed =
                            distance(cursor, tasks[ti].target) * config.fuel_per_distance;
                        if (fuel_left <= 0.0 || needed > fuel_left + 1e-9) {
                            continue;
                        }
                    }
                    const double score = task_score(agent, tasks[ti], map, config);
                    if (score <= 0.0 || score <= st.known_winner_bid[ti] + 1e-12) {
                        continue;
                    }
                    if (best_task == task_count || score > best_score + 1e-12 ||
                        (std::abs(score - best_score) <= 1e-12 &&
                         tasks[ti].id < tasks[best_task].id)) {
                        best_score = score;
                        best_task = ti;
                    }
                }
                if (best_task >= task_count || best_score <= 0.0) {
                    break;
                }
                st.bundle.push_back(best_task);
                st.bid.push_back(best_score);
                fuel_left -= distance(cursor, tasks[best_task].target) * config.fuel_per_distance;
                fuel_left = std::max(0.0, fuel_left);
                cursor = tasks[best_task].target;
            }
        }

        // Consensus phase: for each task, highest bid wins (ties -> lower agent id).
        std::vector<std::size_t> winner_agent(task_count, states.size());
        std::vector<double> winner_bid(task_count, 0.0);
        for (std::size_t s = 0; s < states.size(); ++s) {
            const BundleState& st = states[s];
            for (std::size_t k = 0; k < st.bundle.size(); ++k) {
                const std::size_t ti = st.bundle[k];
                const double bid = st.bid[k];
                if (bid <= 0.0) {
                    continue;
                }
                const AgentId agent_id = agents[st.view_index].id;
                const bool better =
                    bid > winner_bid[ti] + 1e-12 ||
                    (std::abs(bid - winner_bid[ti]) <= 1e-12 && winner_agent[ti] < states.size() &&
                     agent_id < agents[states[winner_agent[ti]].view_index].id);
                if (winner_agent[ti] == states.size() || better) {
                    winner_agent[ti] = s;
                    winner_bid[ti] = bid;
                }
            }
        }

        bool changed = false;
        for (std::size_t s = 0; s < states.size(); ++s) {
            BundleState& st = states[s];
            for (std::size_t k = 0; k < st.bundle.size(); ++k) {
                const std::size_t ti = st.bundle[k];
                if (winner_agent[ti] != s ||
                    std::abs(winner_bid[ti] - st.bid[k]) > 1e-9) {
                    // Bundle-removal rule: drop the lost task and everything after it.
                    st.bundle.resize(k);
                    st.bid.resize(k);
                    changed = true;
                    break;
                }
            }
        }

        // Update each agent's known winning bid per task from the surviving bundles.
        // Agents that lost a task will not re-bid below the known winner.
        std::vector<double> surviving_bid(task_count, 0.0);
        std::vector<std::size_t> surviving_winner(task_count, states.size());
        for (std::size_t s = 0; s < states.size(); ++s) {
            const BundleState& st = states[s];
            for (std::size_t k = 0; k < st.bundle.size(); ++k) {
                const std::size_t ti = st.bundle[k];
                const double bid = st.bid[k];
                const bool better =
                    surviving_winner[ti] == states.size() ||
                    bid > surviving_bid[ti] + 1e-12 ||
                    (std::abs(bid - surviving_bid[ti]) <= 1e-12 &&
                     agents[st.view_index].id <
                         agents[states[surviving_winner[ti]].view_index].id);
                if (better) {
                    surviving_winner[ti] = s;
                    surviving_bid[ti] = bid;
                }
            }
        }
        for (std::size_t s = 0; s < states.size(); ++s) {
            for (std::size_t ti = 0; ti < task_count; ++ti) {
                states[s].known_winner_bid[ti] = surviving_bid[ti];
            }
        }

        bool stable = !changed;
        if (!stable) {
            // If the next bundle-add cycle would reproduce identical bundles, we are done.
            stable = true;
            for (std::size_t s = 0; s < states.size(); ++s) {
                if (prev_bundles[s] !=
                    std::vector<std::size_t>(states[s].bundle.begin(), states[s].bundle.end())) {
                    stable = false;
                    break;
                }
            }
        }
        if (stable && iter > 0) {
            break;
        }
    }

    for (std::size_t s = 0; s < states.size(); ++s) {
        result[s].task_ids.reserve(states[s].bundle.size());
        for (std::size_t ti : states[s].bundle) {
            result[s].task_ids.push_back(tasks[ti].id);
        }
    }
    return result;
}

std::vector<Assignment> allocate_tasks_auction(
    const std::vector<AgentBidView>& agents,
    const std::vector<MissionTask>& tasks,
    const env::TacticalMap* map,
    AllocationConfig config) {
    const std::vector<AgentBundle> bundles = allocate_tasks_cbba(agents, tasks, map, config);
    std::vector<Assignment> assignments;
    assignments.reserve(bundles.size());
    for (const AgentBundle& bundle : bundles) {
        if (bundle.task_ids.empty()) {
            continue;
        }
        // Pick the highest-priority task in the bundle (ties -> lower task id).
        TaskId best = bundle.task_ids.front();
        for (TaskId tid : bundle.task_ids) {
            const auto it = std::find_if(tasks.begin(), tasks.end(), [tid](const MissionTask& t) {
                return t.id == tid;
            });
            const auto best_it = std::find_if(tasks.begin(), tasks.end(), [best](const MissionTask& t) {
                return t.id == best;
            });
            if (it == tasks.end() || best_it == tasks.end()) {
                continue;
            }
            if (it->priority > best_it->priority + 1e-12 ||
                (std::abs(it->priority - best_it->priority) <= 1e-12 && tid < best)) {
                best = tid;
            }
        }
        assignments.push_back(Assignment{.agent_id = bundle.agent_id, .task_id = best});
    }
    return assignments;
}

}  // namespace swarm::coord

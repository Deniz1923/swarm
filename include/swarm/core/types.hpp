#pragma once

#include <cmath>
#include <cstdint>

namespace swarm {

using AgentId = std::uint32_t;
using TaskId = std::uint32_t;
inline constexpr TaskId kNoTask = 0xFFFF'FFFFU;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

[[nodiscard]] inline double distance(const Vec2& a, const Vec2& b) noexcept {
    return std::hypot(a.x - b.x, a.y - b.y);
}

struct GridCoord {
    int x = 0;
    int y = 0;

    bool operator==(const GridCoord& other) const noexcept = default;
};

struct ThreatDome {
    Vec2 center{};
    double radius = 10.0;
    double intensity = 5.0;
    double activation_time_s = 0.0;
    bool no_fly = false;
};

struct MissionTask {
    TaskId id = 0;
    Vec2 target{};
    double priority = 1.0;
    bool completed = false;
};

struct SimMetrics {
    std::uint64_t ticks = 0;
    std::size_t alive_agents = 0;
    std::size_t completed_tasks = 0;
    std::uint64_t collision_violations = 0;
};

}  // namespace swarm

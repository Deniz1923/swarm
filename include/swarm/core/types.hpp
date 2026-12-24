#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace swarm {

using AgentId = std::uint32_t;
using TaskId = std::uint32_t;
inline constexpr TaskId kNoTask = 0xFFFF'FFFFU;

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

[[nodiscard]] inline Vec2 operator+(Vec2 a, Vec2 b) noexcept {
    return {a.x + b.x, a.y + b.y};
}
[[nodiscard]] inline Vec2 operator-(Vec2 a, Vec2 b) noexcept {
    return {a.x - b.x, a.y - b.y};
}
[[nodiscard]] inline Vec2 operator*(Vec2 a, double s) noexcept {
    return {a.x * s, a.y * s};
}
[[nodiscard]] inline Vec2 operator*(double s, Vec2 a) noexcept {
    return {a.x * s, a.y * s};
}
[[nodiscard]] inline Vec2 operator/(Vec2 a, double s) noexcept {
    return {a.x / s, a.y / s};
}
inline Vec2& operator+=(Vec2& a, Vec2 b) noexcept {
    a.x += b.x;
    a.y += b.y;
    return a;
}
inline Vec2& operator-=(Vec2& a, Vec2 b) noexcept {
    a.x -= b.x;
    a.y -= b.y;
    return a;
}

[[nodiscard]] inline double dot(Vec2 a, Vec2 b) noexcept {
    return a.x * b.x + a.y * b.y;
}
[[nodiscard]] inline double det(Vec2 a, Vec2 b) noexcept {
    return a.x * b.y - a.y * b.x;
}
[[nodiscard]] inline double length_sq(Vec2 v) noexcept {
    return dot(v, v);
}
[[nodiscard]] inline double length(Vec2 v) noexcept {
    return std::hypot(v.x, v.y);
}
[[nodiscard]] inline double distance(const Vec2& a, const Vec2& b) noexcept {
    return std::hypot(a.x - b.x, a.y - b.y);
}
[[nodiscard]] inline Vec2 normalized(Vec2 v) noexcept {
    const double len = length(v);
    if (len <= 1e-12) {
        return {};
    }
    return v / len;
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
    /// Radar antenna height above terrain at the dome centre (meters).
    double antenna_height_m = 20.0;
    /// When true, terrain ridges can mask the radar line-of-sight (2.5D).
    bool terrain_masking = true;
};

struct NoFlyPolygon {
    std::vector<Vec2> vertices;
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
    std::uint64_t replans = 0;
    double avg_replan_us = 0.0;
    double p99_replan_us = 0.0;
    double avg_tick_us = 0.0;
    double p99_tick_us = 0.0;
};

}  // namespace swarm

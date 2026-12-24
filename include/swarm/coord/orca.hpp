#pragma once

#include <span>

#include "swarm/core/types.hpp"

namespace swarm::coord {

struct OrcaConfig {
    double time_horizon_s = 2.0;
    double dt_s = 0.2;
    double max_speed = 6.0;
};

struct OrcaNeighbor {
    Vec2 position{};
    Vec2 velocity{};
    double radius = 1.0;
};

/// Computes the ORCA (Optimal Reciprocal Collision Avoidance) velocity closest to
/// preferred_velocity that stays outside all neighbors' velocity obstacles.
[[nodiscard]] Vec2 compute_orca_velocity(
    Vec2 position,
    Vec2 velocity,
    Vec2 preferred_velocity,
    double radius,
    std::span<const OrcaNeighbor> neighbors,
    const OrcaConfig& config = {});

}  // namespace swarm::coord

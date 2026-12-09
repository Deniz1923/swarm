#include "swarm/env/tactical_map.hpp"

#include <algorithm>
#include <cmath>

namespace swarm::env {

TacticalMap::TacticalMap(int width, int height)
    : width_(width),
      height_(height),
      elevation_(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0.0) {}

void TacticalMap::add_threat(const ThreatDome& threat) {
    threats_.push_back(threat);
}

void TacticalMap::set_elevation(int x, int y, double altitude_m) {
    if (in_bounds(x, y)) {
        elevation_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
                   static_cast<std::size_t>(x)] = altitude_m;
    }
}

bool TacticalMap::in_bounds(int x, int y) const noexcept {
    return x >= 0 && x < width_ && y >= 0 && y < height_;
}

bool TacticalMap::is_blocked(int x, int y, double sim_time_s) const noexcept {
    if (!in_bounds(x, y)) {
        return true;
    }
    const Vec2 p{static_cast<double>(x), static_cast<double>(y)};
    for (const ThreatDome& th : threats_) {
        if (th.no_fly && sim_time_s >= th.activation_time_s &&
            distance(p, th.center) <= th.radius) {
            return true;
        }
    }
    return false;
}

double TacticalMap::threat_risk(double x, double y, double sim_time_s) const noexcept {
    double risk = 0.0;
    const Vec2 p{x, y};
    for (const ThreatDome& th : threats_) {
        if (sim_time_s < th.activation_time_s || th.radius <= 1e-6) {
            continue;
        }
        const double d = distance(p, th.center);
        if (d < th.radius) {
            const double norm = 1.0 - (d / th.radius);
            risk += th.intensity * norm * norm;
        }
    }
    return risk;
}

double TacticalMap::elevation(int x, int y) const noexcept {
    if (!in_bounds(x, y)) {
        return 0.0;
    }
    return elevation_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
                      static_cast<std::size_t>(x)];
}

}  // namespace swarm::env

#pragma once

#include <vector>

#include "swarm/core/types.hpp"

namespace swarm::env {

/// 2.5D tactical grid with terrain heightmap, radar/SAM threat domes, and no-fly zones.
class TacticalMap {
public:
    TacticalMap(int width, int height);

    void add_threat(const ThreatDome& threat);
    void set_elevation(int x, int y, double altitude_m);

    [[nodiscard]] int width() const noexcept { return width_; }
    [[nodiscard]] int height() const noexcept { return height_; }
    [[nodiscard]] bool in_bounds(int x, int y) const noexcept;
    [[nodiscard]] bool is_blocked(int x, int y, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] double threat_risk(double x, double y, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] double elevation(int x, int y) const noexcept;
    [[nodiscard]] const std::vector<ThreatDome>& threats() const noexcept { return threats_; }

private:
    int width_;
    int height_;
    std::vector<double> elevation_;
    std::vector<ThreatDome> threats_;
};

}  // namespace swarm::env

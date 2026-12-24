#pragma once

#include <cstdint>
#include <vector>

#include "swarm/core/types.hpp"

namespace swarm::env {

struct TerrainConfig {
    double ridge_amplitude_m = 55.0;
    double noise_amplitude_m = 6.0;
    double ridge_frequency = 1.0;  ///< Multiplier on ridge slope/width scale.
};

/// 2.5D tactical grid with terrain heightmap, radar/SAM threat domes, and no-fly zones.
class TacticalMap {
public:
    TacticalMap(int width, int height);

    void add_threat(const ThreatDome& threat);
    void add_no_fly_polygon(std::vector<Vec2> vertices);
    void set_elevation(int x, int y, double altitude_m);
    void set_agent_altitude(double agl_m) noexcept;

    [[nodiscard]] int width() const noexcept { return width_; }
    [[nodiscard]] int height() const noexcept { return height_; }
    [[nodiscard]] bool in_bounds(int x, int y) const noexcept;
    [[nodiscard]] bool is_blocked(int x, int y, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] bool is_blocked_at(double x, double y, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] bool segment_clear(Vec2 a, Vec2 b, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] bool has_line_of_sight(
        Vec2 from, double from_altitude_m, Vec2 to, double to_altitude_m) const noexcept;
    [[nodiscard]] double threat_risk(double x, double y, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] double elevation(int x, int y) const noexcept;
    [[nodiscard]] double elevation_at(Vec2 p) const noexcept;
    [[nodiscard]] double agent_altitude_m() const noexcept { return agent_altitude_m_; }
    [[nodiscard]] const std::vector<ThreatDome>& threats() const noexcept { return threats_; }
    [[nodiscard]] const std::vector<NoFlyPolygon>& no_fly_polygons() const noexcept {
        return no_fly_polygons_;
    }
    [[nodiscard]] const std::vector<double>& elevation_data() const noexcept { return elevation_; }

private:
    int width_;
    int height_;
    double agent_altitude_m_ = 25.0;
    std::vector<double> elevation_;
    std::vector<ThreatDome> threats_;
    std::vector<NoFlyPolygon> no_fly_polygons_;
};

/// Fills the map with deterministic synthetic ridges and low-frequency noise.
void generate_synthetic_terrain(
    TacticalMap& map,
    std::uint64_t seed = 1,
    const TerrainConfig& config = {});

}  // namespace swarm::env

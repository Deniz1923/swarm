#include "test_utils.hpp"
#include <cmath>
#include <iostream>

#include "swarm/env/tactical_map.hpp"

int main() {
    using namespace swarm;
    using namespace swarm::env;

    // Bilinear elevation interpolation.
    {
        TacticalMap map(5, 5);
        map.set_elevation(1, 1, 10.0);
        map.set_elevation(2, 1, 20.0);
        map.set_elevation(1, 2, 30.0);
        map.set_elevation(2, 2, 50.0);
        SWARM_CHECK(std::abs(map.elevation_at({1.5, 1.5}) - 27.5) < 1e-9);
        SWARM_CHECK(std::abs(map.elevation_at({1.0, 1.0}) - 10.0) < 1e-9);
    }

    // No-fly polygon blocks interior points and crossing segments, not distant ones.
    {
        TacticalMap map(40, 40);
        map.add_no_fly_polygon({{15.0, 10.0}, {25.0, 10.0}, {25.0, 25.0}, {15.0, 25.0}});
        SWARM_CHECK(map.is_blocked_at(20.0, 15.0, 0.0));
        SWARM_CHECK(!map.is_blocked_at(5.0, 15.0, 0.0));
        SWARM_CHECK(!map.segment_clear({5.0, 18.0}, {35.0, 18.0}, 0.0));
        SWARM_CHECK(map.segment_clear({5.0, 5.0}, {35.0, 5.0}, 0.0));
    }

    // Timed no-fly dome only blocks after activation.
    {
        TacticalMap map(40, 40);
        map.add_threat({.center = {20.0, 20.0},
                        .radius = 6.0,
                        .intensity = 0.0,
                        .activation_time_s = 4.0,
                        .no_fly = true});
        SWARM_CHECK(!map.is_blocked_at(20.0, 20.0, 1.0));
        SWARM_CHECK(map.is_blocked_at(20.0, 20.0, 4.0));
    }

    // 2.5D terrain masking: a ridge hides the radar target.
    {
        TacticalMap map(60, 60);
        const ThreatDome radar{.center = {10.0, 30.0},
                               .radius = 40.0,
                               .intensity = 8.0,
                               .activation_time_s = 0.0,
                               .no_fly = false,
                               .antenna_height_m = 20.0,
                               .terrain_masking = true};
        map.add_threat(radar);
        const double visible_risk = map.threat_risk(40.0, 30.0, 0.0);
        SWARM_CHECK(visible_risk > 0.1);

        for (int x = 22; x <= 26; ++x) {
            for (int y = 28; y <= 32; ++y) {
                map.set_elevation(x, y, 120.0);
            }
        }
        const double masked_risk = map.threat_risk(40.0, 30.0, 0.0);
        SWARM_CHECK(masked_risk < 1e-9);
        SWARM_CHECK(!map.has_line_of_sight({10.0, 30.0}, 20.0, {40.0, 30.0}, 25.0));

        // Raising the antenna above the ridge restores line-of-sight.
        TacticalMap high_radar(60, 60);
        ThreatDome elevated = radar;
        elevated.antenna_height_m = 400.0;
        high_radar.add_threat(elevated);
        for (int x = 22; x <= 26; ++x) {
            for (int y = 28; y <= 32; ++y) {
                high_radar.set_elevation(x, y, 120.0);
            }
        }
        SWARM_CHECK(high_radar.threat_risk(40.0, 30.0, 0.0) > 0.1);

        // Disabling terrain masking ignores the ridge.
        TacticalMap flat_radar(60, 60);
        ThreatDome no_mask = radar;
        no_mask.terrain_masking = false;
        flat_radar.add_threat(no_mask);
        for (int x = 22; x <= 26; ++x) {
            for (int y = 28; y <= 32; ++y) {
                flat_radar.set_elevation(x, y, 120.0);
            }
        }
        SWARM_CHECK(flat_radar.threat_risk(40.0, 30.0, 0.0) > 0.1);
    }

    // Synthetic terrain is deterministic and non-flat.
    {
        TacticalMap a(64, 64);
        TacticalMap b(64, 64);
        generate_synthetic_terrain(a, 7);
        generate_synthetic_terrain(b, 7);
        double min_h = 1e9;
        double max_h = -1e9;
        for (int y = 0; y < 64; ++y) {
            for (int x = 0; x < 64; ++x) {
                SWARM_CHECK(a.elevation(x, y) == b.elevation(x, y));
                min_h = std::min(min_h, a.elevation(x, y));
                max_h = std::max(max_h, a.elevation(x, y));
            }
        }
        SWARM_CHECK(max_h - min_h > 10.0);

        TacticalMap c(64, 64);
        generate_synthetic_terrain(c, 99);
        bool differs = false;
        for (int y = 0; y < 64 && !differs; ++y) {
            for (int x = 0; x < 64; ++x) {
                if (std::abs(a.elevation(x, y) - c.elevation(x, y)) > 1e-6) {
                    differs = true;
                    break;
                }
            }
        }
        SWARM_CHECK(differs);
    }

    std::cout << "[PASS] swarm.map (bilinear DEM, no-fly polygons, terrain LOS masking, terrain gen)\n";
    return 0;
}

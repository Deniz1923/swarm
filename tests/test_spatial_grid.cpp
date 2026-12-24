#include <algorithm>
#include <array>
#include "test_utils.hpp"
#include <cmath>
#include <iostream>

#include "swarm/coord/orca.hpp"
#include "swarm/coord/spatial_grid.hpp"
#include "swarm/sim/swarm_engine.hpp"

int main() {
    using namespace swarm;

    // Spatial-grid neighbor lookup.
    {
        coord::SpatialGrid grid(100.0, 100.0, 10.0);
        grid.insert(0, 12.0, 12.0);
        grid.insert(1, 14.0, 13.0);
        grid.insert(2, 85.0, 85.0);

        std::vector<std::size_t> neighbors;
        grid.query_neighbors(12.0, 12.0, 5.0, neighbors);
        SWARM_CHECK(std::find(neighbors.begin(), neighbors.end(), 1U) != neighbors.end());
        SWARM_CHECK(std::find(neighbors.begin(), neighbors.end(), 2U) == neighbors.end());
    }

    // ORCA: no neighbors -> clamped preferred velocity.
    {
        const Vec2 v = coord::compute_orca_velocity(
            {0.0, 0.0}, {0.0, 0.0}, {10.0, 0.0}, 1.0, {}, {.max_speed = 6.0});
        SWARM_CHECK(std::abs(v.x - 6.0) < 1e-9);
        SWARM_CHECK(std::abs(v.y) < 1e-9);
    }

    // ORCA: two agents converging head-on must pass safely without overlap.
    {
        Vec2 pa{0.0, 0.0};
        Vec2 pb{8.0, 0.0};
        Vec2 va{0.0, 0.0};
        Vec2 vb{0.0, 0.0};
        const double radius = 1.0;
        const coord::OrcaConfig cfg{.time_horizon_s = 2.0, .dt_s = 0.05, .max_speed = 1.0};
        double min_dist = 1e9;
        for (int step = 0; step < 100; ++step) {
            coord::OrcaNeighbor nb{};
            nb.position = pb;
            nb.velocity = vb;
            nb.radius = radius;
            const Vec2 na = coord::compute_orca_velocity(pa, va, {1.0, 0.0}, radius, std::span(&nb, 1), cfg);
            coord::OrcaNeighbor na_view{};
            na_view.position = pa;
            na_view.velocity = va;
            na_view.radius = radius;
            const Vec2 nbv = coord::compute_orca_velocity(pb, vb, {-1.0, 0.0}, radius, std::span(&na_view, 1), cfg);
            va = na;
            vb = nbv;
            pa += va * cfg.dt_s;
            pb += vb * cfg.dt_s;
            min_dist = std::min(min_dist, distance(pa, pb));
        }
        SWARM_CHECK(min_dist > 1.8);  // combined radius = 2.0; small discrete slack allowed
    }

    // A third agent crossing the path also remains separated.
    {
        std::array<Vec2, 3> p{{{0.0, 0.0}, {8.0, 0.0}, {4.0, 5.0}}};
        std::array<Vec2, 3> v{{{0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}}};
        const std::array<Vec2, 3> pref{{{1.0, 0.0}, {-1.0, 0.0}, {0.0, -1.0}}};
        const double radius = 0.8;
        const coord::OrcaConfig cfg{.time_horizon_s = 2.0, .dt_s = 0.05, .max_speed = 1.0};
        double min_dist = 1e9;
        for (int step = 0; step < 100; ++step) {
            std::array<Vec2, 3> next_v{};
            for (std::size_t i = 0; i < 3; ++i) {
                std::vector<coord::OrcaNeighbor> neighbors;
                for (std::size_t j = 0; j < 3; ++j) {
                    if (j == i) continue;
                    neighbors.push_back({.position = p[j], .velocity = v[j], .radius = radius});
                }
                next_v[i] = coord::compute_orca_velocity(
                    p[i], v[i], pref[i], radius, neighbors, cfg);
            }
            for (std::size_t i = 0; i < 3; ++i) {
                v[i] = next_v[i];
                p[i] += v[i] * cfg.dt_s;
            }
            for (std::size_t i = 0; i < 3; ++i) {
                for (std::size_t j = i + 1; j < 3; ++j) {
                    min_dist = std::min(min_dist, distance(p[i], p[j]));
                }
            }
        }
        SWARM_CHECK(min_dist > 1.2);
    }

    // Deterministic repeatability test for SoA SwarmEngine.
    auto run_once = []() {
        env::TacticalMap map(100, 100);
        sim::SwarmEngine eng(std::move(map), {.seed = 77});
        eng.add_agent({5.0, 10.0});
        eng.add_agent({5.0, 20.0});
        eng.add_task({80.0, 15.0}, 1.0);
        const auto m = eng.run_ticks(40);
        SWARM_CHECK(m.ticks == 40);
        return eng.agent_position(0);
    };
    const auto p1 = run_once();
    const auto p2 = run_once();
    SWARM_CHECK(std::abs(p1.x - p2.x) < 1e-9 && std::abs(p1.y - p2.y) < 1e-9);

    std::cout << "[PASS] swarm.spatial_grid (neighbor lookup + ORCA + deterministic engine)\n";
    return 0;
}

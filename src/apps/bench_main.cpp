#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

#include "swarm/coord/spatial_grid.hpp"

namespace {

constexpr double kCell = 8.0;
constexpr double kDt = 0.2;
constexpr double kSpeed = 6.0;
constexpr double kNeighborRadius = 6.0;
constexpr double kSeparationRadius = 2.0;

/// Scale world area with agent count to keep neighbor density constant across sizes.
double world_for(std::size_t n) {
    return 100.0 * std::sqrt(static_cast<double>(std::max<std::size_t>(50, n)) / 50.0);
}

/// Fat AoS agent: hot fields interleaved with realistic per-agent mission payload
/// (path history, comms log, flags), mimicking vector<AgentObject> in a real sim.
struct AosAgent {
    double x = 0.0;
    double y = 0.0;
    std::array<double, 12> nav_history{};
    double vx = 0.0;
    double vy = 0.0;
    std::array<double, 12> comms_log{};
    double fuel = 1000.0;
    double tx = 50.0;
    double ty = 50.0;
    std::uint32_t assigned_task = 0;
    std::uint8_t comms_online = 1;
    bool alive = true;
};

struct SoaAgents {
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> vx;
    std::vector<double> vy;
    std::vector<double> fuel;
    std::vector<double> tx;
    std::vector<double> ty;
    std::vector<std::uint8_t> alive;

    explicit SoaAgents(std::size_t n)
        : x(n), y(n), vx(n), vy(n), fuel(n), tx(n), ty(n), alive(n, 1U) {}
    [[nodiscard]] std::size_t size() const noexcept { return x.size(); }
};

void init_agents_aos(std::vector<AosAgent>& agents) {
    const std::size_t n = agents.size();
    const double world = world_for(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, n));
        const double u1 = static_cast<double>((i * 37) % 100) / 100.0;
        const double u2 = static_cast<double>((i * 53) % 100) / 100.0;
        AosAgent& a = agents[i];
        a.x = world * (0.05 + 0.85 * u1);
        a.y = world * (0.05 + 0.85 * u2);
        a.vx = 0.0;
        a.vy = 0.0;
        a.fuel = 1000.0;
        a.tx = world * (0.92 - 0.20 * static_cast<double>(i % 5) / 5.0);
        a.ty = world * (0.05 + 0.85 * t);
        a.alive = true;
    }
}

void init_agents_soa(SoaAgents& agents) {
    const std::size_t n = agents.size();
    const double world = world_for(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, n));
        const double u1 = static_cast<double>((i * 37) % 100) / 100.0;
        const double u2 = static_cast<double>((i * 53) % 100) / 100.0;
        agents.x[i] = world * (0.05 + 0.85 * u1);
        agents.y[i] = world * (0.05 + 0.85 * u2);
        agents.vx[i] = 0.0;
        agents.vy[i] = 0.0;
        agents.fuel[i] = 1000.0;
        agents.tx[i] = world * (0.92 - 0.20 * static_cast<double>(i % 5) / 5.0);
        agents.ty[i] = world * (0.05 + 0.85 * t);
        agents.alive[i] = 1U;
    }
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
double run_aos(std::vector<AosAgent>& agents, int ticks) {
    const double world = world_for(agents.size());
    swarm::coord::SpatialGrid grid(world, world, kCell);
    std::vector<std::size_t> neighbors;
    neighbors.reserve(64);
    for (int tick = 0; tick < ticks; ++tick) {
        grid.clear();
        for (std::size_t i = 0; i < agents.size(); ++i) {
            if (agents[i].alive) {
                grid.insert(i, agents[i].x, agents[i].y);
            }
        }
        for (std::size_t i = 0; i < agents.size(); ++i) {
            AosAgent& a = agents[i];
            if (!a.alive) continue;
            grid.query_neighbors(a.x, a.y, kNeighborRadius, neighbors);
            double sx = 0.0;
            double sy = 0.0;
            for (std::size_t j : neighbors) {
                if (j == i) continue;
                const AosAgent& b = agents[j];
                const double dx = a.x - b.x;
                const double dy = a.y - b.y;
                const double d = std::hypot(dx, dy);
                if (d > 1e-9 && d < kSeparationRadius * 1.5) {
                    const double push = (kSeparationRadius * 1.5 - d) * 3.0;
                    sx += (dx / d) * push;
                    sy += (dy / d) * push;
                }
            }
            const double dx = a.tx - a.x;
            const double dy = a.ty - a.y;
            const double d = std::hypot(dx, dy);
            double pref_x = 0.0;
            double pref_y = 0.0;
            if (d > 1e-6) {
                const double speed = std::min(kSpeed, d / kDt);
                pref_x = (dx / d) * speed + sx;
                pref_y = (dy / d) * speed + sy;
            }
            const double len = std::hypot(pref_x, pref_y);
            if (len > kSpeed) {
                pref_x *= kSpeed / len;
                pref_y *= kSpeed / len;
            }
            a.vx = pref_x;
            a.vy = pref_y;
            a.x = std::clamp(a.x + a.vx * kDt, 0.0, world);
            a.y = std::clamp(a.y + a.vy * kDt, 0.0, world);
            a.fuel -= std::hypot(a.vx, a.vy) * kDt;
        }
    }
    double sink = 0.0;
    for (const AosAgent& a : agents) {
        sink += a.x + a.y + a.fuel;
    }
    return sink;
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
double run_soa(SoaAgents& agents, int ticks) {
    const double world = world_for(agents.size());
    swarm::coord::SpatialGrid grid(world, world, kCell);
    std::vector<std::size_t> neighbors;
    neighbors.reserve(64);
    const std::size_t n = agents.size();
    for (int tick = 0; tick < ticks; ++tick) {
        grid.clear();
        for (std::size_t i = 0; i < n; ++i) {
            if (agents.alive[i] != 0U) {
                grid.insert(i, agents.x[i], agents.y[i]);
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (agents.alive[i] == 0U) continue;
            grid.query_neighbors(agents.x[i], agents.y[i], kNeighborRadius, neighbors);
            double sx = 0.0;
            double sy = 0.0;
            for (std::size_t j : neighbors) {
                if (j == i) continue;
                const double dx = agents.x[i] - agents.x[j];
                const double dy = agents.y[i] - agents.y[j];
                const double d = std::hypot(dx, dy);
                if (d > 1e-9 && d < kSeparationRadius * 1.5) {
                    const double push = (kSeparationRadius * 1.5 - d) * 3.0;
                    sx += (dx / d) * push;
                    sy += (dy / d) * push;
                }
            }
            const double dx = agents.tx[i] - agents.x[i];
            const double dy = agents.ty[i] - agents.y[i];
            const double d = std::hypot(dx, dy);
            double pref_x = 0.0;
            double pref_y = 0.0;
            if (d > 1e-6) {
                const double speed = std::min(kSpeed, d / kDt);
                pref_x = (dx / d) * speed + sx;
                pref_y = (dy / d) * speed + sy;
            }
            const double len = std::hypot(pref_x, pref_y);
            if (len > kSpeed) {
                pref_x *= kSpeed / len;
                pref_y *= kSpeed / len;
            }
            agents.vx[i] = pref_x;
            agents.vy[i] = pref_y;
            agents.x[i] = std::clamp(agents.x[i] + pref_x * kDt, 0.0, world);
            agents.y[i] = std::clamp(agents.y[i] + pref_y * kDt, 0.0, world);
            agents.fuel[i] -= std::hypot(pref_x, pref_y) * kDt;
        }
    }
    double sink = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sink += agents.x[i] + agents.y[i] + agents.fuel[i];
    }
    return sink;
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
double run_dense_aos(std::vector<AosAgent>& agents, int ticks) {
    const double world = world_for(agents.size());
    for (int tick = 0; tick < ticks; ++tick) {
        for (std::size_t i = 0; i < agents.size(); ++i) {
            AosAgent& a = agents[i];
            a.vx = std::clamp(a.vx + (a.tx - a.x) * 0.05, -kSpeed, kSpeed);
            a.vy = std::clamp(a.vy + (a.ty - a.y) * 0.05, -kSpeed, kSpeed);
            a.x = std::clamp(a.x + a.vx * kDt, 0.0, world);
            a.y = std::clamp(a.y + a.vy * kDt, 0.0, world);
            a.fuel -= 0.01 * (a.vx * a.vx + a.vy * a.vy) * kDt;
        }
    }
    double sink = 0.0;
    for (const AosAgent& a : agents) {
        sink += a.x + a.y + a.fuel;
    }
    return sink;
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
double run_dense_soa(SoaAgents& agents, int ticks) {
    const double world = world_for(agents.size());
    const std::size_t n = agents.size();
    // Separate contiguous arrays + restrict enable auto-vectorization (SIMD) and
    // streaming prefetching, the core data-oriented advantage over fat AoS objects.
    double* __restrict__ x = agents.x.data();
    double* __restrict__ y = agents.y.data();
    double* __restrict__ vx = agents.vx.data();
    double* __restrict__ vy = agents.vy.data();
    double* __restrict__ fuel = agents.fuel.data();
    const double* __restrict__ tx = agents.tx.data();
    const double* __restrict__ ty = agents.ty.data();
    for (int tick = 0; tick < ticks; ++tick) {
        for (std::size_t i = 0; i < n; ++i) {
            vx[i] = std::clamp(vx[i] + (tx[i] - x[i]) * 0.05, -kSpeed, kSpeed);
            vy[i] = std::clamp(vy[i] + (ty[i] - y[i]) * 0.05, -kSpeed, kSpeed);
            x[i] = std::clamp(x[i] + vx[i] * kDt, 0.0, world);
            y[i] = std::clamp(y[i] + vy[i] * kDt, 0.0, world);
            fuel[i] -= 0.01 * (vx[i] * vx[i] + vy[i] * vy[i]) * kDt;
        }
    }
    double sink = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sink += x[i] + y[i] + fuel[i];
    }
    return sink;
}

double median(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
}

}  // namespace

int main(int argc, char** argv) {
    int ticks = 600;
    int reps = 5;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--ticks" && i + 1 < argc) {
            ticks = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--reps" && i + 1 < argc) {
            reps = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: swarm-bench [--ticks <n>] [--reps <n>]\n";
            return 0;
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << "\n";
            return 2;
        }
    }

    struct BenchCase {
        std::size_t n;
        int case_ticks;
    };
    const std::array<BenchCase, 5> cases{{
        {50, ticks},
        {200, ticks},
        {500, ticks},
        // Larger scales expose the cache-footprint advantage of contiguous SoA.
        {2000, std::max(25, ticks * 500 / 2000)},
        {5000, std::max(20, ticks * 500 / 5000)},
    }};
    std::cout << "swarm-bench: AoS (fat agent object) vs SoA steering+separation kernel "
              << "(base_ticks=" << ticks << ", reps=" << reps << ", median)\n";
    std::cout << std::setw(8) << "agents" << std::setw(8) << "ticks"
              << std::setw(14) << "AoS ns/ag/t" << std::setw(14) << "SoA ns/ag/t"
              << std::setw(12) << "speedup\n";

    for (const BenchCase& bc : cases) {
        const std::size_t n = bc.n;
        const int case_ticks = bc.case_ticks;
        std::vector<double> aos_samples;
        std::vector<double> soa_samples;
        volatile double sink = 0.0;
        for (int r = 0; r < reps + 2; ++r) {
            std::vector<AosAgent> aos(n);
            init_agents_aos(aos);
            const auto t0 = std::chrono::steady_clock::now();
            const double res = run_aos(aos, case_ticks);
            const auto t1 = std::chrono::steady_clock::now();
            sink = sink + res;
            const double ns = std::chrono::duration<double, std::nano>(t1 - t0).count();
            if (r >= 2) {
                aos_samples.push_back(ns / (static_cast<double>(n) * case_ticks));
            }

            SoaAgents soa(n);
            init_agents_soa(soa);
            const auto t2 = std::chrono::steady_clock::now();
            const double res2 = run_soa(soa, case_ticks);
            const auto t3 = std::chrono::steady_clock::now();
            sink = sink + res2;
            const double ns2 = std::chrono::duration<double, std::nano>(t3 - t2).count();
            if (r >= 2) {
                soa_samples.push_back(ns2 / (static_cast<double>(n) * case_ticks));
            }
        }
        const double aos = median(aos_samples);
        const double soa = median(soa_samples);
        std::cout << std::setw(8) << n << std::setw(8) << case_ticks << std::setw(14)
                  << std::fixed << std::setprecision(2) << aos << std::setw(14) << soa
                  << std::setw(12) << (aos / soa) << "x\n";
    }

    std::cout << "\nDense integration+steering kernel (no grid):\n";
    std::cout << std::setw(8) << "agents" << std::setw(8) << "ticks"
              << std::setw(14) << "AoS ns/ag/t" << std::setw(14) << "SoA ns/ag/t"
              << std::setw(12) << "speedup\n";
    for (const BenchCase& bc : cases) {
        const std::size_t n = bc.n;
        const int case_ticks = bc.case_ticks;
        std::vector<double> aos_samples;
        std::vector<double> soa_samples;
        volatile double sink = 0.0;
        for (int r = 0; r < reps + 2; ++r) {
            std::vector<AosAgent> aos(n);
            init_agents_aos(aos);
            const auto t0 = std::chrono::steady_clock::now();
            const double res = run_dense_aos(aos, case_ticks);
            const auto t1 = std::chrono::steady_clock::now();
            sink = sink + res;
            const double ns = std::chrono::duration<double, std::nano>(t1 - t0).count();
            if (r >= 2) {
                aos_samples.push_back(ns / (static_cast<double>(n) * case_ticks));
            }

            SoaAgents soa(n);
            init_agents_soa(soa);
            const auto t2 = std::chrono::steady_clock::now();
            const double res2 = run_dense_soa(soa, case_ticks);
            const auto t3 = std::chrono::steady_clock::now();
            sink = sink + res2;
            const double ns2 = std::chrono::duration<double, std::nano>(t3 - t2).count();
            if (r >= 2) {
                soa_samples.push_back(ns2 / (static_cast<double>(n) * case_ticks));
            }
        }
        const double aos = median(aos_samples);
        const double soa = median(soa_samples);
        std::cout << std::setw(8) << n << std::setw(8) << case_ticks << std::setw(14)
                  << std::fixed << std::setprecision(2) << aos << std::setw(14) << soa
                  << std::setw(12) << (aos / soa) << "x\n";
    }
    return 0;
}

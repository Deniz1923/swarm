#include "swarm/env/tactical_map.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <utility>

namespace swarm::env {
namespace {

constexpr double kEps = 1e-9;

double point_segment_distance_sq(Vec2 p, Vec2 a, Vec2 b) noexcept {
    const Vec2 ab = b - a;
    const double len_sq = length_sq(ab);
    if (len_sq <= kEps) {
        return length_sq(p - a);
    }
    const double t = std::clamp(dot(p - a, ab) / len_sq, 0.0, 1.0);
    const Vec2 closest = a + ab * t;
    return length_sq(p - closest);
}

double orientation(Vec2 a, Vec2 b, Vec2 c) noexcept {
    return det(b - a, c - a);
}

bool on_segment(Vec2 a, Vec2 b, Vec2 p) noexcept {
    if (std::abs(orientation(a, b, p)) > 1e-8) {
        return false;
    }
    return p.x >= std::min(a.x, b.x) - 1e-8 && p.x <= std::max(a.x, b.x) + 1e-8 &&
           p.y >= std::min(a.y, b.y) - 1e-8 && p.y <= std::max(a.y, b.y) + 1e-8;
}

bool segments_intersect(Vec2 a, Vec2 b, Vec2 c, Vec2 d) noexcept {
    const double o1 = orientation(a, b, c);
    const double o2 = orientation(a, b, d);
    const double o3 = orientation(c, d, a);
    const double o4 = orientation(c, d, b);
    constexpr double eps = 1e-8;
    if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
        ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))) {
        return true;
    }
    return on_segment(a, b, c) || on_segment(a, b, d) || on_segment(c, d, a) ||
           on_segment(c, d, b);
}

bool point_in_polygon(const NoFlyPolygon& poly, Vec2 p) noexcept {
    const auto& v = poly.vertices;
    if (v.size() < 3) {
        return false;
    }
    bool inside = false;
    const std::size_t n = v.size();
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        if (on_segment(v[j], v[i], p)) {
            return true;
        }
        const bool crosses = (v[i].y > p.y) != (v[j].y > p.y);
        if (crosses) {
            const double x_int =
                v[i].x + (p.y - v[i].y) * (v[j].x - v[i].x) / (v[j].y - v[i].y);
            if (p.x < x_int) {
                inside = !inside;
            }
        }
    }
    return inside;
}

bool segment_intersects_polygon(const NoFlyPolygon& poly, Vec2 a, Vec2 b) noexcept {
    const auto& v = poly.vertices;
    if (v.size() < 3) {
        return false;
    }
    const std::size_t n = v.size();
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        if (segments_intersect(a, b, v[j], v[i])) {
            return true;
        }
    }
    return false;
}

}  // namespace

TacticalMap::TacticalMap(int width, int height)
    : width_(std::max(1, width)),
      height_(std::max(1, height)),
      elevation_(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), 0.0) {}

void TacticalMap::add_threat(const ThreatDome& threat) {
    threats_.push_back(threat);
}

void TacticalMap::add_no_fly_polygon(std::vector<Vec2> vertices) {
    if (vertices.size() >= 3) {
        no_fly_polygons_.push_back(NoFlyPolygon{std::move(vertices)});
    }
}

void TacticalMap::set_elevation(int x, int y, double altitude_m) {
    if (in_bounds(x, y)) {
        elevation_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
                   static_cast<std::size_t>(x)] = altitude_m;
    }
}

void TacticalMap::set_agent_altitude(double agl_m) noexcept {
    agent_altitude_m_ = std::max(0.0, agl_m);
}

bool TacticalMap::in_bounds(int x, int y) const noexcept {
    return x >= 0 && x < width_ && y >= 0 && y < height_;
}

bool TacticalMap::is_blocked(int x, int y, double sim_time_s) const noexcept {
    if (!in_bounds(x, y)) {
        return true;
    }
    return is_blocked_at(static_cast<double>(x), static_cast<double>(y), sim_time_s);
}

bool TacticalMap::is_blocked_at(double x, double y, double sim_time_s) const noexcept {
    const double max_x = static_cast<double>(width_ - 1);
    const double max_y = static_cast<double>(height_ - 1);
    if (x < 0.0 || x > max_x || y < 0.0 || y > max_y) {
        return true;
    }
    const Vec2 p{x, y};
    for (const ThreatDome& th : threats_) {
        if (th.no_fly && sim_time_s >= th.activation_time_s &&
            distance(p, th.center) <= th.radius) {
            return true;
        }
    }
    for (const NoFlyPolygon& poly : no_fly_polygons_) {
        if (point_in_polygon(poly, p)) {
            return true;
        }
    }
    return false;
}

bool TacticalMap::segment_clear(Vec2 a, Vec2 b, double sim_time_s) const noexcept {
    if (is_blocked_at(a.x, a.y, sim_time_s) || is_blocked_at(b.x, b.y, sim_time_s)) {
        return false;
    }
    for (const ThreatDome& th : threats_) {
        if (th.no_fly && sim_time_s >= th.activation_time_s &&
            point_segment_distance_sq(th.center, a, b) <= th.radius * th.radius) {
            return false;
        }
    }
    for (const NoFlyPolygon& poly : no_fly_polygons_) {
        if (segment_intersects_polygon(poly, a, b)) {
            return false;
        }
    }
    return true;
}

bool TacticalMap::has_line_of_sight(
    Vec2 from,
    double from_altitude_m,
    Vec2 to,
    double to_altitude_m) const noexcept {
    const double dist = distance(from, to);
    if (dist <= 1e-9) {
        return true;
    }
    const int samples = std::max(2, static_cast<int>(std::ceil(dist * 4.0)));
    for (int i = 1; i < samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Vec2 p{from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t};
        const double ray_z = from_altitude_m + (to_altitude_m - from_altitude_m) * t;
        if (elevation_at(p) > ray_z) {
            return false;
        }
    }
    return true;
}

double TacticalMap::threat_risk(double x, double y, double sim_time_s) const noexcept {
    double risk = 0.0;
    const Vec2 p{x, y};
    for (const ThreatDome& th : threats_) {
        if (sim_time_s < th.activation_time_s || th.radius <= 1e-6 || th.intensity <= 0.0) {
            continue;
        }
        const double d = distance(p, th.center);
        if (d >= th.radius) {
            continue;
        }
        if (th.terrain_masking) {
            const double antenna_z = elevation_at(th.center) + th.antenna_height_m;
            const double target_z = elevation_at(p) + agent_altitude_m_;
            if (!has_line_of_sight(th.center, antenna_z, p, target_z)) {
                continue;
            }
        }
        const double norm = 1.0 - (d / th.radius);
        risk += th.intensity * norm * norm;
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

double TacticalMap::elevation_at(Vec2 p) const noexcept {
    if (width_ <= 1 || height_ <= 1) {
        return elevation(0, 0);
    }
    const double cx = std::clamp(p.x, 0.0, static_cast<double>(width_ - 1));
    const double cy = std::clamp(p.y, 0.0, static_cast<double>(height_ - 1));
    const int x0 = std::min(static_cast<int>(std::floor(cx)), width_ - 2);
    const int y0 = std::min(static_cast<int>(std::floor(cy)), height_ - 2);
    const double fx = cx - static_cast<double>(x0);
    const double fy = cy - static_cast<double>(y0);
    const double h00 = elevation(x0, y0);
    const double h10 = elevation(x0 + 1, y0);
    const double h01 = elevation(x0, y0 + 1);
    const double h11 = elevation(x0 + 1, y0 + 1);
    const double top = h00 + (h10 - h00) * fx;
    const double bottom = h01 + (h11 - h01) * fx;
    return top + (bottom - top) * fy;
}

void generate_synthetic_terrain(
    TacticalMap& map,
    std::uint64_t seed,
    const TerrainConfig& config) {
    const int w = map.width();
    const int h = map.height();
    std::mt19937_64 rng(seed * 0x9E3779B97F4A7C15ULL + 12345ULL);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    struct Ridge {
        Vec2 a{};
        Vec2 b{};
        double width = 6.0;
        double height = 40.0;
    };
    std::array<Ridge, 3> ridges{};
    const double span = static_cast<double>(std::min(w, h));
    for (std::size_t i = 0; i < ridges.size(); ++i) {
        const double angle = (static_cast<double>(i) * 2.399963 + unit(rng) * 1.2);
        const Vec2 dir{std::cos(angle), std::sin(angle)};
        const double cx = unit(rng) * static_cast<double>(w - 1);
        const double cy = unit(rng) * static_cast<double>(h - 1);
        const double half_len = span * (0.28 + 0.32 * unit(rng));
        ridges[i] = Ridge{
            .a = {cx - dir.x * half_len, cy - dir.y * half_len},
            .b = {cx + dir.x * half_len, cy + dir.y * half_len},
            .width = std::max(2.0, span * (0.055 + 0.03 * unit(rng)) / config.ridge_frequency),
            .height = config.ridge_amplitude_m * (0.55 + 0.45 * unit(rng)),
        };
    }
    const double phase1 = unit(rng) * 6.283185307179586;
    const double phase2 = unit(rng) * 6.283185307179586;

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const Vec2 p{static_cast<double>(x), static_cast<double>(y)};
            double height = 0.0;
            for (const Ridge& ridge : ridges) {
                const Vec2 ab = ridge.b - ridge.a;
                const double len_sq = std::max(1e-9, length_sq(ab));
                const double t = std::clamp(dot(p - ridge.a, ab) / len_sq, 0.0, 1.0);
                const Vec2 closest = ridge.a + ab * t;
                const double d = distance(p, closest);
                height += ridge.height * std::exp(-(d * d) / (ridge.width * ridge.width));
            }
            const double nx = static_cast<double>(x) / static_cast<double>(std::max(1, w - 1));
            const double ny = static_cast<double>(y) / static_cast<double>(std::max(1, h - 1));
            height += config.noise_amplitude_m *
                      (std::sin(nx * 17.0 + phase1) * std::cos(ny * 13.0 + phase2) * 0.5 + 0.5);
            map.set_elevation(x, y, std::max(0.0, height));
        }
    }
}

}  // namespace swarm::env

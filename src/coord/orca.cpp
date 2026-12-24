#include "swarm/coord/orca.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace swarm::coord {
namespace {

constexpr double kEps = 1e-9;

struct Line {
    Vec2 point{};
    Vec2 direction{};
};

[[nodiscard]] Vec2 clamp_speed(Vec2 v, double max_speed) noexcept {
    const double len = length(v);
    if (len > max_speed && len > kEps) {
        return v * (max_speed / len);
    }
    return v;
}

/// Solves a 1D linear program along a constraint line: returns false if infeasible.
[[nodiscard]] bool linear_program_1(
    const std::vector<Line>& lines,
    std::size_t line_no,
    double radius,
    Vec2 opt_velocity,
    bool direction_opt,
    Vec2& result) noexcept {
    const double dot_product = dot(lines[line_no].point, lines[line_no].direction);
    const double discriminant =
        dot_product * dot_product + radius * radius - length_sq(lines[line_no].point);
    if (discriminant < 0.0) {
        return false;
    }
    const double sqrt_disc = std::sqrt(discriminant);
    double t_left = -dot_product - sqrt_disc;
    double t_right = -dot_product + sqrt_disc;

    for (std::size_t i = 0; i < line_no; ++i) {
        const double denominator = det(lines[line_no].direction, lines[i].direction);
        const double numerator =
            det(lines[i].direction, lines[line_no].point - lines[i].point);
        if (std::abs(denominator) <= kEps) {
            if (numerator < 0.0) {
                return false;
            }
            continue;
        }
        const double t = numerator / denominator;
        if (denominator >= 0.0) {
            t_right = std::min(t_right, t);
        } else {
            t_left = std::max(t_left, t);
        }
        if (t_left > t_right) {
            return false;
        }
    }

    if (direction_opt) {
        result = lines[line_no].point + lines[line_no].direction * t_right;
    } else {
        double t = dot(opt_velocity, lines[line_no].direction);
        t = std::clamp(t, t_left, t_right);
        result = lines[line_no].point + lines[line_no].direction * t;
    }
    return true;
}

/// Solves the 2D linear program for lines [0, line_count).
/// Returns the index of the first failed line, or lines.size() on success.
[[nodiscard]] std::size_t linear_program_2(
    const std::vector<Line>& lines,
    std::size_t line_count,
    double radius,
    Vec2 opt_velocity,
    bool direction_opt,
    Vec2& result) {
    if (direction_opt) {
        result = opt_velocity * radius;
    } else if (length_sq(opt_velocity) > radius * radius) {
        result = normalized(opt_velocity) * radius;
    } else {
        result = opt_velocity;
    }

    for (std::size_t i = 0; i < line_count; ++i) {
        if (det(lines[i].direction, lines[i].point - result) > 0.0) {
            const Vec2 temp_result = result;
            if (!linear_program_1(lines, i, radius, opt_velocity, direction_opt, result)) {
                result = temp_result;
                return i;
            }
        }
    }
    return line_count;
}

/// Fallback 2D linear program that minimizes the maximum constraint violation.
void linear_program_3(
    const std::vector<Line>& lines,
    std::size_t begin_line,
    double radius,
    Vec2& result) {
    double distance = 0.0;
    std::vector<Line> proj_lines;
    for (std::size_t i = begin_line; i < lines.size(); ++i) {
        if (det(lines[i].direction, lines[i].point - result) > distance) {
            proj_lines.clear();
            for (std::size_t j = 0; j < i; ++j) {
                Line line{};
                const double determinant = det(lines[i].direction, lines[j].direction);
                if (std::abs(determinant) <= kEps) {
                    if (dot(lines[i].direction, lines[j].direction) > 0.0) {
                        continue;
                    }
                    line.point = (lines[i].point + lines[j].point) * 0.5;
                } else {
                    line.point = lines[i].point +
                                 lines[i].direction *
                                     (det(lines[j].direction, lines[i].point - lines[j].point) /
                                      determinant);
                }
                line.direction = normalized(lines[j].direction - lines[i].direction);
                proj_lines.push_back(line);
            }
            const Vec2 temp_result = result;
            const Vec2 opt{-lines[i].direction.y, lines[i].direction.x};
            if (linear_program_2(
                    proj_lines, proj_lines.size(), radius, opt, true, result) <
                proj_lines.size()) {
                result = temp_result;
            }
            distance = det(lines[i].direction, lines[i].point - result);
        }
    }
}

}  // namespace

Vec2 compute_orca_velocity(
    Vec2 position,
    Vec2 velocity,
    Vec2 preferred_velocity,
    double radius,
    std::span<const OrcaNeighbor> neighbors,
    const OrcaConfig& config) {
    const double time_horizon = std::max(1e-3, config.time_horizon_s);
    const double dt = std::max(1e-4, config.dt_s);
    const double inv_time_horizon = 1.0 / time_horizon;
    const double inv_time_step = 1.0 / dt;
    const double max_speed = std::max(0.0, config.max_speed);

    const Vec2 pref = clamp_speed(preferred_velocity, max_speed);
    std::vector<Line> lines;
    lines.reserve(neighbors.size());

    for (const OrcaNeighbor& other : neighbors) {
        Vec2 relative_position = other.position - position;
        Vec2 relative_velocity = velocity - other.velocity;
        double dist_sq = length_sq(relative_position);
        const double combined_radius = std::max(0.0, radius) + std::max(0.0, other.radius);
        const double combined_radius_sq = combined_radius * combined_radius;

        if (dist_sq <= kEps) {
            // Coincident agents: deterministic break of symmetry.
            relative_position = Vec2{1e-3, 0.0};
            dist_sq = length_sq(relative_position);
        }

        Line line{};
        Vec2 u{};

        if (dist_sq > combined_radius_sq) {
            // Project on the cutoff circle for the time horizon.
            const Vec2 w = relative_velocity - relative_position * inv_time_horizon;
            const double w_length_sq = length_sq(w);
            const double dot_product_1 = dot(w, relative_position);

            if (dot_product_1 < 0.0 &&
                dot_product_1 * dot_product_1 > combined_radius_sq * w_length_sq) {
                // Project on the cutoff circle.
                const double w_length = std::sqrt(std::max(0.0, w_length_sq));
                const Vec2 unit_w = w_length > kEps ? (w / w_length) : Vec2{1.0, 0.0};
                line.direction = Vec2{unit_w.y, -unit_w.x};
                u = unit_w * (combined_radius * inv_time_horizon - w_length);
            } else {
                // Project on the legs of the velocity obstacle cone.
                const double leg = std::sqrt(std::max(0.0, dist_sq - combined_radius_sq));
                if (det(relative_position, w) > 0.0) {
                    line.direction = Vec2{
                        relative_position.x * leg - relative_position.y * combined_radius,
                        relative_position.x * combined_radius + relative_position.y * leg};
                } else {
                    line.direction = Vec2{
                        -relative_position.x * leg - relative_position.y * combined_radius,
                        relative_position.x * combined_radius - relative_position.y * leg};
                }
                line.direction = line.direction / dist_sq;
                if (length_sq(line.direction) <= kEps) {
                    line.direction = Vec2{0.0, 1.0};
                }
                const double dot_product_2 = dot(relative_velocity, line.direction);
                u = line.direction * dot_product_2 - relative_velocity;
            }
        } else {
            // Already overlapping: resolve within one timestep.
            const Vec2 w = relative_velocity - relative_position * inv_time_step;
            const double w_length = length(w);
            const Vec2 unit_w = w_length > kEps ? (w / w_length) : Vec2{1.0, 0.0};
            line.direction = Vec2{unit_w.y, -unit_w.x};
            u = unit_w * (combined_radius * inv_time_step - w_length);
        }

        line.point = velocity + u * 0.5;
        if (length_sq(line.direction) > kEps) {
            lines.push_back(line);
        }
    }

    Vec2 result{};
    if (lines.empty()) {
        return pref;
    }
    const std::size_t fail_line =
        linear_program_2(lines, lines.size(), max_speed, pref, false, result);
    if (fail_line < lines.size()) {
        linear_program_3(lines, fail_line, max_speed, result);
    }
    return clamp_speed(result, max_speed);
}

}  // namespace swarm::coord

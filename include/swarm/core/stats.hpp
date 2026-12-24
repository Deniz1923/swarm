#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <vector>

namespace swarm::core {

/// Returns the p-quantile (0..1) using the nearest-rank method. Does not mutate its input.
[[nodiscard]] inline double percentile(const std::vector<double>& values, double q) {
    if (values.empty()) {
        return 0.0;
    }
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    const double clamped = std::clamp(q, 0.0, 1.0);
    const std::size_t rank = static_cast<std::size_t>(
        std::ceil(clamped * static_cast<double>(sorted.size())));
    const std::size_t idx = rank == 0 ? 0 : std::min(rank - 1, sorted.size() - 1);
    return sorted[idx];
}

[[nodiscard]] inline double mean(const std::vector<double>& values) {
    if (values.empty()) {
        return 0.0;
    }
    const double sum = std::accumulate(values.begin(), values.end(), 0.0);
    return sum / static_cast<double>(values.size());
}

}  // namespace swarm::core

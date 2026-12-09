#include "swarm/coord/spatial_grid.hpp"

#include <algorithm>
#include <cmath>

namespace swarm::coord {

SpatialGrid::SpatialGrid(double world_width, double world_height, double cell_size)
    : cell_size_(std::max(1.0, cell_size)),
      cols_(std::max(1, static_cast<int>(std::ceil(world_width / cell_size_)))),
      rows_(std::max(1, static_cast<int>(std::ceil(world_height / cell_size_)))),
      buckets_(static_cast<std::size_t>(cols_) * static_cast<std::size_t>(rows_)) {}

void SpatialGrid::clear() {
    for (auto& bucket : buckets_) {
        bucket.clear();
    }
}

int SpatialGrid::cell_x(double x) const noexcept {
    return std::clamp(static_cast<int>(std::floor(x / cell_size_)), 0, cols_ - 1);
}

int SpatialGrid::cell_y(double y) const noexcept {
    return std::clamp(static_cast<int>(std::floor(y / cell_size_)), 0, rows_ - 1);
}

std::size_t SpatialGrid::cell_index(int cx, int cy) const noexcept {
    return static_cast<std::size_t>(cy) * static_cast<std::size_t>(cols_) +
           static_cast<std::size_t>(cx);
}

void SpatialGrid::insert(std::size_t agent_idx, double x, double y) {
    buckets_[cell_index(cell_x(x), cell_y(y))].push_back(agent_idx);
}

void SpatialGrid::query_neighbors(
    double x,
    double y,
    double radius,
    std::vector<std::size_t>& out_indices) const {
    out_indices.clear();
    const int span = std::max(1, static_cast<int>(std::ceil(radius / cell_size_)));
    const int cx = cell_x(x);
    const int cy = cell_y(y);

    const int min_x = std::max(0, cx - span);
    const int max_x = std::min(cols_ - 1, cx + span);
    const int min_y = std::max(0, cy - span);
    const int max_y = std::min(rows_ - 1, cy + span);

    for (int gy = min_y; gy <= max_y; ++gy) {
        for (int gx = min_x; gx <= max_x; ++gx) {
            const auto& bucket = buckets_[cell_index(gx, gy)];
            out_indices.insert(out_indices.end(), bucket.begin(), bucket.end());
        }
    }
}

}  // namespace swarm::coord

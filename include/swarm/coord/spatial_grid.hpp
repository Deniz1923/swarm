#pragma once

#include <cstddef>
#include <vector>

#include "swarm/core/types.hpp"

namespace swarm::coord {

/// Uniform spatial grid for O(1)-cell neighbor lookup and collision avoidance (no O(N^2) loops).
class SpatialGrid {
public:
    SpatialGrid(double world_width, double world_height, double cell_size);

    void clear();
    void insert(std::size_t agent_idx, double x, double y);
    void query_neighbors(double x, double y, double radius, std::vector<std::size_t>& out_indices) const;

private:
    [[nodiscard]] int cell_x(double x) const noexcept;
    [[nodiscard]] int cell_y(double y) const noexcept;
    [[nodiscard]] std::size_t cell_index(int cx, int cy) const noexcept;

    double cell_size_;
    int cols_;
    int rows_;
    std::vector<std::vector<std::size_t>> buckets_;
};

}  // namespace swarm::coord

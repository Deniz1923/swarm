# Algorithms & Data Structures

## 1. Threat-Weighted Route Planning (`A*` -> `Theta*`)
Standard shortest-path planning flies straight through radar coverage. Each cell transition cost combines geometric distance and threat exposure:

```text
step_cost(u -> v) = dist(u, v) * (1.0 + risk_weight * threat_risk(v, altitude))
```

- **Heuristic admissibility:** Because `threat_risk >= 0`, pure Euclidean distance `dist(v, goal)` remains an **admissible and consistent** lower bound, guaranteeing optimal minimum-cost paths under A*.
- **Theta\* (Phase 2):** Relaxes grid-axis zig-zags by checking line-of-sight (LOS) to `parent(u)` while ensuring the LOS segment does not clip no-fly zones or higher-risk cells.

## 2. Dynamic Auction Task Allocation
Tasks carry `(x, y, priority)`. Unassigned agents bid `score = priority / (distance + risk_penalty + 1.0)`. When an agent is lost (`alive[i] == false`), its incomplete task returns to the unassigned pool and surviving agents re-bid on the next coordination tick.

## 3. Uniform `SpatialGrid` & ORCA Avoidance
Instead of checking all `N * (N - 1) / 2` pairs per tick:
- Insert every alive agent into a uniform cell grid (`cell_size >= neighbor_radius`) in `O(N)`.
- Query only the 3x3 neighborhood around each agent's cell.
- Apply repulsive/ORCA velocity adjustments to maintain minimum separation distance without deadlocks.

## 4. Structure of Arrays (SoA) Layout
`SwarmEngine` stores positions, velocities, fuel, and status in parallel contiguous `std::vector` arrays rather than `std::vector<FatAgentObject>`, maximizing cache-line utilization during tight integration and neighbor-update loops.

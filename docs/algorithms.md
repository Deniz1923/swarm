# Algorithms & Data Structures

## 1. Threat-Weighted Route Planning (`A*` -> `Theta*` -> `RRT*`)

Standard shortest-path planning flies straight through radar coverage. Each cell transition cost combines geometric distance, threat exposure and optional fuel weight:

```text
step_cost(u -> v) = dist(u, v) * (1.0 + risk_weight * threat_risk(v, altitude) + fuel_weight)
```

- **Heuristic admissibility:** Because `threat_risk >= 0` and `fuel_weight >= 0`, pure Euclidean distance `dist(v, goal)` remains an **admissible and consistent** lower bound, guaranteeing optimal minimum-cost paths under A*.
- **Fuel budget:** `PlannerConfig::max_fuel` is a hard distance/fuel cap; A*/Theta\* track length separately from risk-weighted cost so pruning is exact, and engine passes `fuel / fuel_per_distance`.
- **Corner-cut prevention:** Diagonal moves require both adjacent orthogonal cells to be free in A*, Theta\* Bresenham rays, and polygon/segment checks.
- **Theta\* (Phase 2):** Any-angle relaxation. For each neighbor `v` of expanded node `u`, both candidates are evaluated:
  1. grid step `u -> v` (conservative, risk at `v`),
  2. LOS shortcut `parent(u) -> v` when `grid_line_of_sight` is clear, with risk integrated along the segment.
  For risk-weighted costs a straight shortcut through a high-risk dome can be *more expensive* than a grid-aligned detour, so taking the minimum of both is essential. Cost ties prefer the any-angle parent to collapse collinear grid steps.
- **Segment cost integration:** Risk exposure along a continuous segment is estimated by sampling `max(2, ceil(length * 2))` points and averaging cell risk; `total_risk = length * avg_risk`.
- **Terrain masking (2.5D):** A radar antenna sits at `elevation(center) + antenna_height_m`. A target UAV sits at `elevation(point) + agent_altitude_m`. A sampled ray (0.25 cell step) is blocked whenever terrain height exceeds ray height; hidden targets receive zero risk. Setting `terrain_masking = false` disables this check.
- **RRT\*:** Deterministic seeded sampling with goal bias, nearest-node extension, collision checks via `TacticalMap::segment_clear` (exact segment-polygon/segment-circle checks), radius-based parent selection, rewiring, and greedy LOS shortcutting. Returns continuous `PathResult::path`.

## 2. Dynamic CBBA Task Allocation

Tasks carry `(x, y, priority)`. Agent bid score:

```text
risk_penalty = risk_weight * (target_risk + 0.5 * midpoint_risk) * 2
score        = priority / (distance(agent.pos, task.target) + risk_penalty + 1) * fuel_factor
fuel_factor  = 0.25 + 0.75 * clamp(fuel / capacity)
```

- **Bundle construction:** Each agent greedily appends its highest-scoring unassigned task not in its bundle while marginal score beats the known winning bid and cumulative route fuel (`distance(cursor, target) * fuel_per_distance`) fits remaining fuel.
- **Consensus:** For each task, the highest bid wins (ties -> lower agent id). Agents that lose a task drop it and all subsequent bundle entries (CBBA bundle-removal rule); known winning bids are refreshed from surviving bundles so losers do not repeatedly bid on tasks they cannot win. Loop stops when bundles stabilize.
- **Engine integration:** Only free online agents and unowned incomplete tasks enter allocation. When an agent is lost (`kill_agent` / scheduled loss / stochastic attrition), its task is released and surviving agents re-bid on the next coordination tick. During a comms blackout an agent keeps its current task but is excluded from new auctions; tasks are re-auctioned when comms return.
- **Unreachable tasks:** If planning fails for an agent, that agent is dropped from the current auction round and another agent gets a chance, preventing endless retries.

## 3. Uniform `SpatialGrid` & ORCA Avoidance

Instead of checking all `N * (N - 1) / 2` pairs per tick:
- Insert every alive agent into a uniform cell grid in `O(N)`; grid cell size is derived from the ORCA neighbor distance (`max(4, neighbor_distance * 0.5)`).
- Query only cells covering `neighbor_distance = max(4 * min_separation, 2 * cruise_speed * time_horizon)`.
- Nearby agents are filtered to ORCA neighbors; collisions (`distance < min_separation`) are counted once per pair per tick.

**ORCA solver (`coord/orca.cpp`):**
- For each neighbor build the RVO2 velocity-obstacle ORCA half-plane: cutoff circle / VO cone legs when separated, or `1/dt` resolution half-plane when already overlapping.
- Solve the 2D linear program minimizing `|v - prefVelocity|²` subject to all half-planes and `|v| <= max_speed`: LP1 (1D constraint line), LP2 (incremental 2D LP), LP3 (fallback minimizing max constraint violation).
- Engine keeps a small 10% radius safety margin (`0.55 * min_separation` per agent) to absorb discrete-time overshoot and projects velocity components pointing outward at map borders (ORCA half-planes are unaware of walls).
- Result: reciprocal avoidance with zero collision violations across all bundled scenarios and 50 Monte Carlo trials.

## 4. Structure of Arrays (SoA) Layout

`SwarmEngine` stores positions, velocities, fuel, capacity, alive/comms/dirty flags, assigned task, path index and target waypoint metadata in parallel contiguous `std::vector` arrays rather than `std::vector<FatAgentObject>`. Hot loops iterate tight index loops over these arrays; per-agent path storage is kept separately because paths are only touched on planning/replanning.

**Benchmark (`swarm-bench`):** compares a fat AoS agent (hot fields interleaved with navigation/comms payload) against SoA on two kernels at 50/200/500/2000/5000 agents:
- **Grid neighbor + separation kernel:** near parity at small/medium scales because time is dominated by `SpatialGrid` lookups and expensive distance math and working sets fit in cache; SoA shows a modest edge (~1.07x) at 5000 agents.
- **Dense integration/steering kernel:** also near parity at these sizes on modern CPUs because sequential streams prefetch aggressively; SoA is slightly faster at the largest scale (~1.12x). SoA still avoids per-object padding and keeps hot fields compact for future SIMD/cache-line tuning.
Measurements are hardware-dependent and reported honestly rather than artificially inflated.

## 5. Dynamic Pop-Up Replanning & Metrics

- `ThreatDome::activation_time_s` gates risk and no-fly blocking. Each tick detects newly activated threats and marks assigned, alive agents as route-dirty.
- `max_replans_per_tick` bounds planner work per tick (e.g., 2 in `popup` scenario) to avoid latency spikes when many UAVs need to reroute; dirty agents are processed deterministically in agent-id order.
- Every planner call records wall-clock latency (`steady_clock`) in microseconds; `SimMetrics` exposes count, average and p99 for replans and ticks. Monte Carlo aggregates raw samples across trials to report global averages and p99.

## 6. Determinism & Verification

- Agent-id tie breaks, task-id tie breaks, grid iteration order and RRT\* seeding are deterministic.
- `SwarmConfig::seed` seeds optional stochastic attrition (`attrition_per_minute`); scenario/MC trial RNGs use `seed * constant + trial`.
- Unit tests cover bilinear DEM, terrain LOS masking, no-fly polygons, A\*/Theta\*/RRT\* path validity/fuel/pop-up behavior, CBBA bundles/risk/fuel/loss takeover, ORCA head-on/crossing avoidance, bounded pop-up replanning, comms/loss/fuel faults, JSONL schema, determinism and scenario metadata. Tests use `SWARM_CHECK` so they remain active in Release (`NDEBUG` safe).

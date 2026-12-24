# swarm — System Design Specification

Date: 2026-12-09 · Status: **Implemented (Phases 1–5 complete)**

## 1. Intent & Why

Build a data-oriented **C++20 Multi-UAV Tactical Mission Planning & Swarm Simulation Engine** targeting defense C2, autonomous swarm coordination, and simulation teams (**HAVELSAN**, **STM**, **TUSAŞ**, **Baykar Simulation/Autopilot/R&D**, **ROKETSAN**, **MilSOFT**).

This project complements `flightlink` (single-UAV protocol/EKF/HIL) and `aegis-eo` (EO/IR GPU tracking) by focusing squarely on **algorithms, spatial data structures, multi-agent coordination, data-oriented SoA performance, and Monte Carlo verification**.

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
- Zero-dependency C++20 core (`swarm_core`) compiling cleanly with `-Wall -Wextra -Wpedantic -Wconversion -Werror` and ASan/UBSan.
- **2.5D Tactical Environment (`env/`):** Heightmap terrain (DEM) with bilinear sampling and synthetic ridge generation, radar/SAM threat domes with terrain-masking line-of-sight, no-fly polygons/domes, and timed **pop-up threats**.
- **Risk- & Fuel-Aware Route Planning (`plan/`):** Grid `A*` + any-angle `Theta*` + sampling `RRT*` minimizing `distance + risk_weight * threat_exposure` with fast online replanning on pop-up threats.
- **Swarm Coordination (`coord/`):** CBBA-style auction/bundle task allocation with automatic task takeover upon agent loss + uniform `SpatialGrid` neighbor search + ORCA velocity-obstacle avoidance solved with linear programming.
- **Data-Oriented SoA Simulation & Monte Carlo (`sim/`, `swarm-sim`, `swarm-mc`):** Contiguous Structure-of-Arrays agent state supporting 100+ UAVs with deterministic seeded RNG, fuel consumption, comms blackout/agent-loss faults and statistical verification (survival rate, mission completion, collision count, p99 replan latency).
- **Decoupled Dual Visualization:**
  - `web/replay.html`: Zero-framework single-file HTML5 Canvas tactical replay player consuming JSONL exports from `swarm-sim`.
  - `swarm-viz`: Optional native C++20 SDL2 live C2 viewer (`-DSWARM_BUILD_VIZ=ON`) with built-in bitmap-font HUD; no ImGui/SDL_ttf dependency required.

### Non-Goals
- Photorealistic 3D game engine rendering (UE5/Unity).
- High-fidelity 6-DoF flight dynamics or IMU/EKF sensor fusion (covered by `flightlink`).

### Anti-Goals
- Brute-force $O(N^2)$ neighbor loops for collision avoidance.
- Non-deterministic RNG breaking Monte Carlo reproducibility.
- UI/graphics dependencies leaking into `swarm_core`.

## 3. Architectural Approaches Considered

| Approach | Summary | Trade-offs | Decision |
|---|---|---|---|
| **A. Zero-dep SoA Core + Browser Replay + Optional Native C2** | Core exports deterministic JSONL replays viewable immediately in `web/replay.html`, plus optional Native `swarm-viz` | Fast visual feedback & README demos while keeping CI headless and algorithm-focused | **Selected** |
| **B. Headless CLI + CSV/SVG only** | Minimal surface, pure numbers | Harder to inspect dynamic replanning and collision avoidance visually | Rejected |

## 4. Phased Implementation Plan — Status

1. **Phase 1 — 2.5D Tactical Map & Risk-Aware A\* (`env/`, `plan/`):** ✅ Complete
   - Bilinear DEM elevation, deterministic synthetic ridges, radar/SAM domes with intensity falloff, circular and polygon no-fly zones, double-precision risk/timing, risk/fuel-weighted 8-connected A\* with corner-cut prevention, unit tests verifying threat avoidance.
2. **Phase 2 — Any-Angle Theta\*, Terrain Masking & Dynamic Pop-Up Replanning:** ✅ Complete
   - Theta\* evaluates both the LOS shortcut via `parent(u)` and the conservative grid step, compares risk-aware costs and breaks ties toward smooth any-angle parents; corner-safe Bresenham LOS; terrain-masked radar LOS using antenna height vs. UAV AGL; deterministic RRT\* with rewiring + greedy shortcutting; pop-up activation drives bounded per-tick replanning with latency metrics.
3. **Phase 3 — Auction/CBBA Allocation & Spatial-Grid ORCA Avoidance (`coord/`):** ✅ Complete
   - CBBA bundle-add/consensus/removal with known winning bids, priority/distance/risk/fuel scoring, deterministic ties and agent-loss takeover; comms-online filtering for blackouts; uniform `SpatialGrid` neighbor search; RVO2-style ORCA half-plane construction + LP1/LP2/LP3 linear programming.
4. **Phase 4 — SoA Scaling, Monte Carlo Suite & Browser Replay (`swarm-sim`, `swarm-mc`, `web/replay.html`):** ✅ Complete
   - SoA engine with fuel, task queues, bounded replans, scheduled/stochastic faults, JSONL replay with compact tuples + terrain metadata, 100-trial-capable MC CLI with completion/survival/collision/p99 latency reporting and JSON export, AoS vs SoA microbenchmark across 50/200/500/2000/5000 agents, interactive browser player with terrain/threat/trail rendering and timeline scrubbing.
5. **Phase 5 — Optional Native C2 Viewer (`swarm-viz`):** ✅ Complete
   - SDL2 live tactical map with built-in 5x7 bitmap font atlas, click-to-deploy pop-up threats, click-to-kill agents, comms toggle injection, speed/pause controls, scenario cycling, hover telemetry, headless metrics mode and BMP screenshot capture. ImGui is not required; keeping SDL2 as the only optional dependency preserves a zero-dependency core.

## 5. Module Layout

```text
include/swarm/core/       types, stats helpers
include/swarm/env/        TacticalMap, terrain, threats, no-fly, LOS
include/swarm/plan/       A*, Theta*, RRT* planners
include/swarm/coord/      CBBA allocator, SpatialGrid, ORCA solver
include/swarm/sim/        SoA SwarmEngine + JSONL replay export
include/swarm/scenarios/  demo, popup, comms, terrain scenario builders
src/apps/                 swarm-sim, swarm-mc, swarm-bench, swarm-viz
web/replay.html           zero-framework Canvas replay player
tests/                    map, planner, allocator, spatial_grid, engine
```

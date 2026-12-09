# swarm — System Design Specification

Date: 2026-12-09 · Status: **Approved**

## 1. Intent & Why

Build a data-oriented **C++20 Multi-UAV Tactical Mission Planning & Swarm Simulation Engine** targeting defense C2, autonomous swarm coordination, and simulation teams (**HAVELSAN**, **STM**, **TUSAŞ**, **Baykar Simulation/Autopilot/R&D**, **ROKETSAN**, **MilSOFT**).

This project complements `flightlink` (single-UAV protocol/EKF/HIL) and `aegis-eo` (EO/IR GPU tracking) by focusing squarely on **algorithms, spatial data structures, multi-agent coordination, data-oriented SoA performance, and Monte Carlo verification**.

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
- Zero-dependency C++20 core (`swarm_core`) compiling cleanly with `-Wall -Wextra -Wpedantic -Wconversion -Werror` and ASan/UBSan.
- **2.5D Tactical Environment (`env/`):** Heightmap terrain (DEM), radar/SAM threat domes with terrain-masking line-of-sight, no-fly zones, and timed **pop-up threats**.
- **Risk- & Fuel-Aware Route Planning (`plan/`):** Grid `A*` + any-angle `Theta*` (plus optional `RRT*`) minimizing `distance + risk_weight * threat_exposure` with fast online replanning on pop-up threats.
- **Swarm Coordination (`coord/`):** Auction/CBBA-style task allocation with automatic task takeover upon agent loss + uniform `SpatialGrid` neighbor search + ORCA/VO collision avoidance.
- **Data-Oriented SoA Simulation & Monte Carlo (`sim/`, `swarm-sim`, `swarm-mc`):** Contiguous Structure-of-Arrays agent state supporting 100+ UAVs with deterministic seeded RNG and statistical verification (survival rate, mission completion, collision count, p99 replan latency).
- **Decoupled Dual Visualization:**
  - `web/replay.html`: Zero-framework single-file HTML5 Canvas tactical replay player consuming JSONL exports from `swarm-sim`.
  - `swarm-viz`: Optional Phase 5 Native C++20 ImGui/SDL2 live C2 viewer (`-DSWARM_BUILD_VIZ=ON`).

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
| **A. Zero-dep SoA Core + Browser Replay + Optional Native C2** | Core exports deterministic JSONL replays viewable immediately in `web/replay.html`, plus optional Native `swarm-viz` in Phase 5 | Fast visual feedback & README demos while keeping CI headless and algorithm-focused | **Selected** |
| **B. Headless CLI + CSV/SVG only** | Minimal surface, pure numbers | Harder to inspect dynamic replanning and collision avoidance visually | Rejected |

## 4. Phased Implementation Plan

1. **Phase 1 — 2.5D Tactical Map & Risk-Aware A\* (`env/`, `plan/`):**
   - Synthetic terrain ridges, radar/SAM domes, no-fly polygons, risk-weighted A* routing, and unit tests verifying threat avoidance.
2. **Phase 2 — Any-Angle Theta\*, Terrain Masking & Dynamic Pop-Up Replanning:**
   - Line-of-sight Bresenham/DDA checks for smooth Theta* paths, terrain shadow masking against radar LOS, and incremental/bounded replanning when pop-up threats activate.
3. **Phase 3 — Auction/CBBA Allocation & Spatial-Grid ORCA Avoidance (`coord/`):**
   - Multi-UAV task bidding with fuel/distance/risk cost, automatic task reassignment on agent loss or comms partition, and ORCA velocity obstacles over `SpatialGrid`.
4. **Phase 4 — SoA Scaling, Monte Carlo Suite & Browser Replay (`swarm-sim`, `swarm-mc`, `web/replay.html`):**
   - AoS vs. SoA microbenchmark at 50/200/500 agents, 100-trial Monte Carlo statistical reporting, and interactive timeline scrubbing in `web/replay.html`.
5. **Phase 5 — Optional Native C2 Viewer (`swarm-viz`):**
   - Interactive ImGui/SDL2 desktop tactical map allowing live click-to-place pop-up threats and agent kill injection.

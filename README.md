# swarm

Data-oriented **C++20 Multi-UAV Tactical Mission Planning & Swarm Simulation Engine** built for defense C2, autonomous routing, and swarm coordination engineering.

```text
[2.5D Terrain (DEM) + Radar/SAM Threats + Pop-Up Threats + No-Fly Zones]
        |
        v
[Route Planner: Risk & Fuel Weighted A* / Theta* / RRT*]
        |
        v
[Swarm Coordination: Auction/CBBA Allocation + Spatial Grid + ORCA Avoidance]
        |
        v
[SoA Simulation Core (100+ UAVs, deterministic tick, comms/agent-loss faults)]
        |
        +--> [swarm-sim]       Run mission + export JSONL tactical replay
        +--> [swarm-mc]        Deterministic Monte Carlo evaluator (N seeds)
        +--> [web/replay.html] Zero-framework browser tactical map player
        +--> [swarm-viz]       Optional native C++20 ImGui/SDL2 live C2 view
```

## Build & Test

Requires **CMake >= 3.25**, **C++20 compiler** (GCC 13+ or Clang 16+), and **Ninja**. `swarm_core` has **zero external dependencies**.

```bash
# Debug + ASan/UBSan
cmake --preset debug-asan
cmake --build --preset debug-asan
ctest --preset debug-asan --output-on-failure

# Release benchmark & Monte Carlo runs
cmake --preset release
cmake --build --preset release
./build/release/swarm-sim --out replay.jsonl
./build/release/swarm-mc --trials 50
```

Open `web/replay.html` in any browser and load `replay.jsonl` to inspect radar domes, trajectories, and dynamic mission progress.

## Documentation

- [`docs/design.md`](docs/design.md) — Approved system specification, trade-offs, SoA design, and 5-phase roadmap
- [`docs/algorithms.md`](docs/algorithms.md) — Threat-aware A*/Theta*, auction allocation, spatial grid, and ORCA avoidance notes
- [`docs/learning_roadmap.md`](docs/learning_roadmap.md) — Data-oriented C++20, graph/geometry algorithms, and defense C2 interview prep
- [`docs/scenarios.md`](docs/scenarios.md) — Tactical scenario definitions and Monte Carlo metrics schema

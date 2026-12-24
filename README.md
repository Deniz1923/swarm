# swarm

Data-oriented **C++20 Multi-UAV Tactical Mission Planning & Swarm Simulation Engine** built for defense C2, autonomous routing, and swarm coordination engineering.

```text
[2.5D Terrain (DEM) + Radar/SAM Threats + Pop-Up Threats + No-Fly Zones/Polygons]
        |
        v
[Route Planner: Risk & Fuel Weighted A* / Theta* / RRT* with terrain LOS masking]
        |
        v
[Swarm Coordination: CBBA Auction Allocation + Spatial Grid + ORCA Avoidance]
        |
        v
[SoA Simulation Core (deterministic tick, fuel, comms/agent-loss faults, bounded replanning)]
        |
        +--> [swarm-sim]       Run scenario + export JSONL tactical replay
        +--> [swarm-mc]        Deterministic Monte Carlo evaluator (N seeds, JSON report)
        +--> [swarm-bench]     AoS vs SoA microbenchmark at 50..5000 agents
        +--> [web/replay.html] Zero-framework browser tactical map player
        +--> [swarm-viz]       Optional native C++20 SDL2 live C2 view (no ImGui required)
```

## Implemented Phases

All 5 design phases are implemented:

1. **2.5D tactical environment (`env/`)** — bilinear DEM elevation sampling, deterministic synthetic ridges, radar/SAM threat domes, terrain-masking line-of-sight, timed pop-up threats, circular and polygon no-fly zones.
2. **Risk- & fuel-aware planning (`plan/`)** — 8-connected A*, any-angle Theta* with corner-safe Bresenham LOS, deterministic RRT* with rewiring and greedy shortcutting, fuel budgets/weights, time-dependent threat activation.
3. **Swarm coordination (`coord/`)** — CBBA-style bundle/consensus task allocator with risk/fuel scoring and agent-loss takeover, uniform `SpatialGrid` neighbor lookup, full ORCA velocity-obstacle avoidance solved with 2D linear programming.
4. **SoA simulation & evaluation (`sim/`, apps, web)** — comms blackouts, scheduled/stochastic agent loss, bounded per-tick replanning on pop-up threats, JSONL replay export with compact agent tuples, Monte Carlo CLI, AoS/SoA benchmark, browser replay player with terrain/threat/trail rendering and timeline scrubbing.
5. **Native C2 viewer (`swarm-viz`)** — optional SDL2 live viewer with built-in 5x7 bitmap font/HUD (zero ImGui/SDL_ttf dependency), click-to-place pop-up threats, agent kill/comms injection, speed control, scenario cycling, headless metrics mode and BMP screenshots.

`swarm_core` has **zero external dependencies**. Only the optional `swarm-viz` target links `SDL2`.

## Build & Test

Requires **CMake >= 3.25**, **C++20 compiler** (GCC 13+ or Clang 16+), and **Ninja**. For `swarm-viz`, SDL2 development files are also needed (`find_package(SDL2 CONFIG)`).

```bash
# Debug + ASan/UBSan
cmake --preset debug-asan
cmake --build --preset debug-asan
ctest --preset debug-asan --output-on-failure

# Release benchmark, scenarios & Monte Carlo
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure

# Optional native SDL2 live C2 viewer
cmake --preset full-viz
cmake --build --preset full-viz
```

> Note: under ptrace-based sandboxes, LSan may fail with "LeakSanitizer does not work under ptrace"; run tests with `ASAN_OPTIONS=detect_leaks=0` in that environment.

## Usage

```bash
# Run a scenario and export a browser replay
./build/release/swarm-sim --scenario demo --out replay.jsonl
./build/release/swarm-sim --list
./build/release/swarm-sim --scenario terrain --ticks 280 --seed 7

# Monte Carlo evaluation (deterministic for a given seed)
./build/release/swarm-mc --trials 50 --seed 100 --json mc_report.json

# AoS vs SoA microbenchmark
./build/release/swarm-bench

# Live C2 viewer (headless metrics or native window)
./build/full-viz/swarm-viz --headless --scenario demo
./build/full-viz/swarm-viz --scenario demo
SDL_VIDEODRIVER=dummy ./build/full-viz/swarm-viz --frames 5 --screenshot shot.bmp
```

Scenarios: `demo` (combined terrain/radar/pop-up/loss/blackout), `popup` (bounded pop-up replanning), `comms` (agent loss + comms blackout takeover), `terrain` (strong ridges + terrain-masked radars).

Open `web/replay.html` in any browser and load `replay.jsonl` (or drag & drop it anywhere) to inspect terrain shading, radar domes, active/pending pop-up threats, no-fly zones, agent trails, task assignment lines and mission progress.

### Live Viewer Controls

- `Space` pause/resume, `R` restart, `Tab` next scenario, `Esc` quit
- `1` popup threat mode (click map to deploy a new active radar dome)
- `2` kill agent mode (click an agent), `3` comms toggle mode
- `+` / `-` playback speed (0.5x .. 8x)
- `--screenshot out.bmp` saves the last rendered frame; `--headless` runs without opening a window

### Sample Release Results (this machine)

```text
[swarm-sim] scenario=demo     tasks=6/6 collisions=0 replans=13
[swarm-sim] scenario=popup    tasks=4/4 collisions=0 replans=16
[swarm-sim] scenario=comms    tasks=5/5 collisions=0 replans=6
[swarm-sim] scenario=terrain  tasks=3/3 collisions=0 replans=3

[swarm-mc] trials=50 seed=100
completion_rate=98.33% (295/300)
survival_rate=94.67% (284/300)
collision_violations=0
```

## Documentation

- [`docs/design.md`](docs/design.md) — System specification, trade-offs, SoA design, and implemented 5-phase roadmap
- [`docs/algorithms.md`](docs/algorithms.md) — Threat-aware A*/Theta*/RRT*, terrain LOS, CBBA, spatial grid, ORCA, SoA notes
- [`docs/learning_roadmap.md`](docs/learning_roadmap.md) — Data-oriented C++20, graph/geometry algorithms, defense C2 interview prep
- [`docs/scenarios.md`](docs/scenarios.md) — Tactical scenario definitions, JSONL replay schema, Monte Carlo metrics, viewer controls

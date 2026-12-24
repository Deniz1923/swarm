# swarm — Learning Roadmap & Interview Prep

Target interviews: **HAVELSAN (C2 / Simülasyon)**, **STM (Sürü İHA)**, **TUSAŞ**, **Baykar (*Simülasyon* / *Otopilot* / *Ar-Ge*)**, **ROKETSAN**, **MilSOFT**.

---

## Phase 1 & 2: Graph Search, Admissibility, and Geometry
- **Concepts:** Priority queue (`std::priority_queue`) stale-entry pattern in A*, why non-negative threat weights preserve Euclidean heuristic admissibility, Theta* line-of-sight relaxation, 2.5D terrain LOS occlusion, RRT* nearest/rewire/shortcut.
- **Implementation anchors:** `src/plan/planner.cpp` (`plan_grid` shared A*/Theta\* loop, `grid_line_of_sight`, `segment_metrics`, `plan_rrt_star`), `src/env/tactical_map.cpp` (`has_line_of_sight`, `threat_risk`, `elevation_at`).
- **Interview questions & answers:**
  1. *"What breaks in A\* if your heuristic overestimates the true remaining cost?"* — It is no longer admissible; A* can pop the goal early and return a suboptimal path. Our heuristic is plain Euclidean distance while edge costs are `distance * (1 + risk_weight*risk + fuel_weight) >= distance`, so it is admissible and consistent.
  2. *"Why does Theta\* produce shorter, smoother UAV trajectories than 8-connected A\*?"* — A* can only turn at grid cell centers and accumulates zig-zags on diagonals; Theta\* allows edges to any visible neighbor of the parent, collapsing collinear steps via LOS. With risk-weighted costs, our Theta\* compares the LOS shortcut against the grid step and takes the cheaper one, avoiding a shortcut through a radar core.
  3. *"How do terrain ridges mask a radar in 2.5D?"* — Sample the ray from antenna height above terrain at the dome to UAV altitude above terrain at the target; if terrain elevation exceeds ray height anywhere, risk is zero.

## Phase 3: Multi-Agent Coordination & Spatial Partitioning
- **Concepts:** Centralized Hungarian vs. decentralized Auction/CBBA when communications are degraded, uniform spatial hash grids vs. quadtrees for uniform vs. clustered swarms, velocity obstacles (VO/ORCA) for reciprocal collision avoidance.
- **Implementation anchors:** `src/coord/allocator.cpp`, `src/coord/spatial_grid.cpp`, `src/coord/orca.cpp`, `src/sim/swarm_engine.cpp` (`assign_tasks`, `plan_agent_path`, `replan_dirty_agents`, `step`).
- **Interview questions & answers:**
  1. *"How does your swarm recover when two UAVs lose comms or get neutralized mid-mission?"* — On `kill_agent` (scheduled, stochastic or interactive) the task is released (`assigned_task_ = kNoTask`) and `pending_reassign_` triggers a new CBBA auction among free online agents on the next tick. Offline agents keep their current task (autonomous continuation) but are excluded from auctions until `set_agent_comms(online)`; tasks remain reachable through online survivors.
  2. *"Why ORCA over simple repulsion?"* — Repulsion only reacts when already close and can deadlock or bounce; ORCA shares collision avoidance responsibility via half-plane constraints and solves for the velocity closest to preferred within speed bounds (RVO2 LP1/LP2/LP3), giving reciprocal avoidance. We add a 10% radius margin and project wall-outward velocities because ORCA half-planes don't model map borders.

## Phase 4: Data-Oriented C++20 (SoA vs. AoS) & Monte Carlo Verification
- **Concepts:** CPU cache lines (64 B), hardware prefetching, why iterating `pos_x[]`/`pos_y[]` beats dereferencing pointers/fat objects, deterministic PRNG seeding (`seed + trial_idx`) for reproducible Monte Carlo statistics.
- **Implementation anchors:** `include/swarm/sim/swarm_engine.hpp` SoA arrays, `src/apps/bench_main.cpp`, `src/apps/mc_main.cpp`, `tests/test_engine.cpp`.
- **Interview question:** *"How would you benchmark and prove that your SoA layout is actually faster than AoS?"*
  - Build equivalent kernels (same math, same neighbor list) over a fat AoS object with realistic navigation/comms payload interleaved among hot fields vs. SoA arrays; warm up, take median of multiple reps, verify checksums match, report ns/agent/tick at multiple scales and separate compute-bound neighbor kernels from dense integration kernels. On this machine: grid neighbor kernel near parity at 50–500 agents (~1.0x) and ~1.07x SoA at 5000 agents; dense kernel ~1.12x SoA at 5000 agents. Explain that SoA's real win is predictable cache-line packing and SIMD-friendliness; at tiny working sets hardware prefetch hides AoS stride, so don't claim universal speedups — measure and state the regime.
  - Determinism: Monte Carlo derives each trial seed from `base_seed * constant + trial`; engine faults use `SwarmConfig::seed`; tests verify identical metrics/positions for repeated seeds.

## Phase 5: Native C2 Visualization
- **Concepts:** Decoupling visualization from core (zero-dep core exports JSONL; browser player + optional native viewer), immediate-mode HUD without external UI toolkit, interactive fault injection.
- **Implementation anchors:** `web/replay.html`, `src/apps/viz_main.cpp`, `docs/scenarios.md`.

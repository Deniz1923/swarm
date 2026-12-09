# swarm — Learning Roadmap & Interview Prep

Target interviews: **HAVELSAN (C2 / Simülasyon)**, **STM (Sürü İHA)**, **TUSAŞ**, **Baykar (*Simülasyon* / *Otopilot* / *Ar-Ge*)**, **ROKETSAN**, **MilSOFT**.

---

## Phase 1 & 2: Graph Search, Admissibility, and Geometry
- **Concepts:** Priority queue (`std::priority_queue`) stale-entry pattern in A*, why non-negative threat weights preserve Euclidean heuristic admissibility, Theta* line-of-sight relaxation, 2.5D terrain LOS occlusion.
- **Interview questions:**
  1. *"What breaks in A\* if your heuristic overestimates the true remaining cost?"*
  2. *"Why does Theta\* produce shorter, smoother UAV trajectories than 8-connected A\*?"*

## Phase 3: Multi-Agent Coordination & Spatial Partitioning
- **Concepts:** Centralized Hungarian vs. decentralized Auction/CBBA when communications are degraded, uniform spatial hash grids vs. quadtrees for uniform vs. clustered swarms, velocity obstacles (VO/ORCA) for reciprocal collision avoidance.
- **Interview question:** *"How does your swarm recover when two UAVs lose comms or get neutralized mid-mission?"*

## Phase 4: Data-Oriented C++20 (SoA vs. AoS) & Monte Carlo Verification
- **Concepts:** CPU cache lines (64 B), hardware prefetching, why iterating `pos_x[]`/`pos_y[]` beats dereferencing pointers/fat objects, deterministic PRNG seeding (`seed + trial_idx`) for reproducible Monte Carlo statistics.
- **Interview question:** *"How would you benchmark and prove that your SoA layout is actually faster than AoS?"*

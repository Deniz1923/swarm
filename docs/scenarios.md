# Tactical Scenarios, Replay & Monte Carlo Metrics

## Scenario Catalog (`swarm-sim --scenario <name>`)

| Name | Map | Features |
|---|---|---|
| `demo` | 120×120 synthetic ridges | 8 agents, 6 tasks; terrain-masked radar + static SAM + no-fly polygon; pop-up radar at t=3s; scheduled agent loss at t=4s; comms blackout t=2–5s |
| `popup` | 100×100 light terrain | 4 agents, 4 tasks; two pop-up radar domes at t=1s/3s + pop-up no-fly dome at t=4s; `max_replans_per_tick=2` for bounded replanning |
| `comms` | 100×100 flat | 3 agents, 5 tasks; two static radars; agent 0 lost at t=2s; agent 1 blackout t=1–6s; surviving online agent takes over all tasks |
| `terrain` | 140×140 strong ridges | 3 agents, 3 tasks; two terrain-masked radars behind ridges; no-fly polygon; high risk weight (`10`) |

`swarm-sim --list` prints the catalog. `--ticks N` and `--seed N` override defaults.

## Replay Export Format (`.jsonl`)

`swarm-sim --out replay.jsonl` emits newline-delimited JSON frames consumed directly by `web/replay.html`:

- Line 1 (`meta`):
  ```json
  {
    "type": "meta",
    "width": 120, "height": 120, "dt": 0.2,
    "threats": [
      {"x": 58, "y": 58, "r": 24, "intensity": 8, "t": 0,
       "no_fly": false, "terrain_masking": true, "antenna_height": 25}
    ],
    "no_fly": [{"points": [[40, 4], [52, 4], [52, 16], [40, 16]]}],
    "tasks": [{"id": 0, "x": 112, "y": 15, "priority": 1}],
    "terrain": {"step": 4, "width": 30, "height": 30, "elevation": [0, 0, "..."]}
  }
  ```
- Subsequent lines (`tick`):
  ```json
  {
    "type": "tick", "t": 3.0,
    "active_threats": [0, 1, 2],
    "completed_tasks": [1],
    "agents": [[0, 42.1, 15.3, true, 0], [1, 38.0, 30.2, false, -1]]
  }
  ```
  Agent tuples are compact `[id, x, y, alive, task_id]` with `task_id = -1` when idle/completed. `active_threats` are threat indices and `completed_tasks` are task ids.

## Browser Replay Viewer (`web/replay.html`)

Zero-framework single file, works from `file://`:
- Load via file picker or drag & drop anywhere.
- Terrain elevation heat map, radar/SAM domes (active red gradient vs. pending cyan dashed), no-fly polygons, tasks (yellow diamond / green completed), agent trails, task assignment lines, heading ticks.
- Timeline scrubber, play/pause, prev/next frame, speed 0.5×–8×, keyboard shortcuts (`Space`, `←/→`, `Home/End`), hover tooltip with agent id/position/task.
- Telemetry panel: time, tick, alive UAVs, completed tasks, active threats, active pop-ups.

## Monte Carlo Output (`swarm-mc`)

```bash
swarm-mc --trials 50 --seed 100 [--agents 6] [--tasks 6] [--ticks 140] [--json report.json]
```

Each trial generates a deterministic randomized map (synthetic terrain, 2 static radars, 2 pop-up threats activating 1.5–6s) from `seed * const + trial`, randomized task priorities and occasional agent-loss / comms-blackout faults. Report fields:

- **Mission completion rate (%)** — completed tasks / total tasks
- **Agent survival rate (%)** — alive agents / total agents
- **Total collision violations** — target `0`
- **Average & p99 tick latency (µs)** and **average & p99 replan latency (µs)** computed from raw per-event samples across all trials
- JSON export with the same fields plus `replans`, `completed_tasks`, `total_tasks`, `alive_agents`, `total_agents`.
- Mission outcomes (seeds, maps, faults, completion/survival/collision/replan counts) are fully deterministic for a given seed; only wall-clock latency measurements vary slightly between runs.

Sample release run (`--trials 50 --seed 100`): `completion_rate=98.33% (295/300)`, `survival_rate=94.67% (284/300)`, `collision_violations=0`, `replans=868`.

## AoS vs SoA Microbenchmark (`swarm-bench`)

Compares a fat AoS agent object (hot fields interleaved with navigation/comms payload) against parallel contiguous SoA arrays on identical steering+separation kernels. Default scales: 50/200/500/2000/5000 agents; first table uses `SpatialGrid` neighbor queries, second table is a dense integration/steering kernel without grid. Options: `--ticks`, `--reps`. Results are hardware-dependent; see `docs/algorithms.md` for discussion.

## Native Live Viewer (`swarm-viz`, optional)

Built when `-DSWARM_BUILD_VIZ=ON` (SDL2 development package required). Controls:
- `Space` pause/resume, `R` restart, `Tab` next scenario, `Esc` quit
- `1` popup threat mode + click map, `2` kill agent mode + click agent, `3` comms toggle mode + click agent
- `+/-` simulation speed, hover agent for position/fuel/task/comms telemetry
- `--headless [--frames N]` prints final metrics without opening a window
- `--frames N --screenshot out.bmp` renders N frames and saves the last frame (works with `SDL_VIDEODRIVER=dummy`)

# Tactical Scenarios & Monte Carlo Metrics

## Replay Export Format (`.jsonl`)
`swarm-sim --out replay.jsonl` emits newline-delimited JSON frames consumed directly by `web/replay.html`:

- Line 1 (`meta`): map dimensions, static threats, and mission targets.
- Subsequent lines (`tick`): simulation time `t`, active pop-up threats, and compact agent tuples `[id, x, y, alive, task_id]`.

## Monte Carlo Output (`swarm-mc`)
Running `swarm-mc --trials 50 --seed 100` executes 50 independent deterministic trials with randomized pop-up threat locations and reports:
- **Mission completion rate (%)**
- **Agent survival rate (%)**
- **Total collision violations** (target: `0`)
- **Average & p99 tick/replan latency (us)**

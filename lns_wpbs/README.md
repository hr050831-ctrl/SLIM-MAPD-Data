# Clean LNS-wPBS

Clean reimplementation of the LNS-wPBS baseline from:

Q. Xu, J. Li, S. Koenig, and H. Ma, "Multi-Goal Multi-Agent Pickup and Delivery," IROS 2022.

This implementation is intended as a reproducible baseline for finite lifelong MAPD experiments. It follows the paper-level algorithmic structure:

- online lifelong MAPD loop;
- LNS task-sequence assignment with Hungarian-based insertion, Shaw removal, and regret-based reinsertion;
- task-sequence truncation with `C = 2` by default;
- pairwise-distinct dummy endpoint assignment for LNS-wPBS;
- windowed PBS, checking collisions only inside the rolling window.

It is not the original authors' code.

## Build

```powershell
cmake -S . -B build
cmake --build build --config Release
```

## Run

```powershell
.\build\Release\clean_lns_wpbs.exe --map path\to\map.map --agents 50 --tasks 500 --lambda 5 --seed 42
```

Optional:

- `--scen file.scen`: initialize agents from a MovingAI scenario file starts.
- `--task-endpoints file.txt`: sample task pickup/delivery locations from the listed endpoint coordinates, one `x y` pair per line.
- `--task-endpoints-from-map`: sample task pickup/delivery locations from `S`/`G` cells in the map file.
- `--task-endpoints-from-scen`: sample task pickup/delivery locations from the goal coordinates in the MovingAI scenario file. This is useful when no separate endpoint file is available.
- `--lns-time 1.0`: LNS runtime limit per replanning call, in seconds.
- `--window 10`: wPBS time window.
- `--seq-cap 2`: maximum assigned task-sequence length.
- `--quiet`: print only final CSV summary.

For paper-style experiments, provide a task endpoint pool with `--task-endpoints`,
`--task-endpoints-from-map`, or `--task-endpoints-from-scen`. If none is supplied, the
program falls back to sampling task goals from all free cells and prints a warning,
because the IROS 2022 experiments choose task goal locations from task endpoints.

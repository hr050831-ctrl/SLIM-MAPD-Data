# SLIM Supplementary Code and Data

This anonymous package contains the implementation, baselines, benchmark maps,
scenario files, and supplementary derivation used to evaluate SLIM for lifelong
multi-agent pickup and delivery (MAPD).

## Contents

- `slim/`: SLIM with FSH-A*, Hungarian task assignment, path locking,
  asynchronous pre-planning, conflict-driven LNS, and local escape recovery.
- `baselines/pibt/`: PIBT, PIBT-NoDist, and Token Passing (TP), adapted from the
  authors' public implementation.
- `baselines/rmca/`: RMCA source adapted from its public implementation.
- `baselines/lns_wpbs/`: an independent reproduction of LNS-wPBS from the paper;
  it is not the original authors' source code.
- `maps/`: Random, Empty, Warehouse, Warehouse-Large, Paris, and Hotspot-80
  MovingAI-format instances.
- `scripts/`: hotspot generation, RMCA input conversion, and metric validation.
- `references/`: citations, provenance, and the escape-reachability derivation.

No generated distance matrices are distributed. They are large derived files and
are not required by SLIM, PIBT-NoDist, TP, LNS-wPBS, or the included RMCA
conversion workflow.

## Requirements

- CMake 3.16 or newer.
- A C++17 compiler for SLIM, PIBT/TP, and LNS-wPBS.
- Python 3.9 or newer and NumPy for the data-preparation scripts.
- Boost `program_options` and `system` when building RMCA.

Install the Python dependency with:

```bash
python -m pip install -r requirements.txt
```

## Build

SLIM, PIBT/TP, and LNS-wPBS are enabled by default:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Enable RMCA when Boost is available:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_RMCA_BASELINE=ON
cmake --build build --parallel
```

The principal executables are:

- `build/slim/slim_mapd`
- `build/baselines/pibt/pibt_mapd`
- `build/baselines/lns_wpbs/clean_lns_wpbs`
- `build/baselines/rmca/rmca_mapd`, when enabled

On multi-configuration generators, append the configuration directory, such as
`Release`, to the executable paths.

## SLIM Example

```bash
./build/slim/slim_mapd \
  --map maps/random/random-32-32-10.map \
  --scen maps/random/scenarios/random-32-32-10-random-1.scen \
  --agents 10 --tasks 30 --lambda 1.0 --makespan 250 --seed 7 \
  --metrics-output results/slim_metrics.csv --quiet
```

For long streaming runs, the memory-maintenance parameters are explicit and
configurable:

```bash
./build/slim/slim_mapd \
  --map maps/warehouse_large/warehouse-20-40-10-2-1.map \
  --scen maps/warehouse_large/scenarios/warehouse-20-40-10-2-1-random-1.scen \
  --scen-count 25 --agents 1000 --tasks 2000 --lambda 2.0 \
  --makespan 10000 --seed 1 --prune-completed-history \
  --compact-state-interval 500 \
  --memory-trim-interval 500 --memory-sample-interval 1 \
  --metrics-output results/warehouse_large_seed1.csv --quiet
```

State compaction rebuilds online hash structures without changing plans or task
states. Allocator trimming only asks the runtime to return unused pages. Neither
operation changes task assignment, collision constraints, or metric definitions.

## Metric Definitions

For every completed task `i`:

```text
service_time_i = completion_time_i - release_time_i
```

Service Time therefore includes queueing before assignment, planning delay,
travel to pickup, and travel from pickup to delivery. It never starts at
assignment or pickup. The reported average is the total Service Time divided by
the number of completed tasks.

Path Length counts actual agent moves and excludes waits. Average Path Length is
the total number of moves divided by completed tasks. Peak memory is the maximum
resident set size observed during the run. Throughput is completed tasks divided
by makespan.

Validate a SLIM metrics file with:

```bash
python scripts/validate_metrics.py results/slim_metrics.csv
```

## Baselines

PIBT-NoDist, PIBT with precomputed distances, and TP share one executable:

```bash
./build/baselines/pibt/pibt_mapd --map MAP --scen SCEN \
  --agents 10 --tasks 30 --frequency 1 --solver PIBT \
  --max-timestep 250 --seed 7 --log-short --output results/pibt_nodist.txt

./build/baselines/pibt/pibt_mapd --map MAP --scen SCEN \
  --agents 10 --tasks 30 --frequency 1 --solver PIBT --use-distance-table \
  --max-timestep 250 --seed 7 --log-short --output results/pibt.txt

./build/baselines/pibt/pibt_mapd --map MAP --scen SCEN \
  --agents 10 --tasks 30 --frequency 1 --solver TP \
  --max-timestep 250 --seed 7 --log-short --output results/tp.txt
```

The paper-faithful LNS-wPBS reproduction uses graph shortest-path estimates and
all-agent wPBS:

```bash
./build/baselines/lns_wpbs/clean_lns_wpbs --map MAP --scen SCEN \
  --task-endpoints-from-scen --agents 10 --tasks 30 --lambda 1.0 \
  --seed 7 --max-timesteps 250 --quiet > results/lns_wpbs.csv
```

RMCA requires a Kiva-format instance. Convert the same MovingAI inputs, then run
the public RMCA configuration:

```bash
python scripts/prepare_rmca_instance.py --map MAP --scen SCEN \
  --agents 10 --tasks 30 --lambda-rate 1.0 --seed 7 \
  --output-dir results/rmca_input --prefix random_seed7

./build/baselines/rmca/rmca_mapd \
  -m results/rmca_input/random_seed7.map \
  -a results/rmca_input/random_seed7.map \
  -t results/rmca_input/random_seed7.task -s PP --capacity 1 \
  --objective total-travel-delay --only-update-top --kiva --online --regret \
  -o results/rmca.csv
```

## Hotspot-80

Hotspot-80 assigns 80% of tasks between side-buffer station zones and central
shelf zones; the remaining 20% retain the source scenario distribution. Rebuild
the included scenarios with:

```bash
python scripts/generate_hotspot_scenarios.py --ratio 0.8 --count 25 \
  --tasks-per-file 1000 --output-dir results/hotspot80
```

## Provenance and Licenses

See `references/REFERENCES.md` and `THIRD_PARTY.md`. Upstream license files are
retained where they were present in the source distribution. This package does
not claim authorship of third-party baseline code or benchmark maps.

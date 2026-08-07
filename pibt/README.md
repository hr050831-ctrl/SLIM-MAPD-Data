# PIBT, PIBT-NoDist, and TP

This directory is adapted from the public `pibt2` implementation associated with
Priority Inheritance with Backtracking. The MAPD scenario runner exposes three
configurations without adding SLIM mechanisms:

- `--solver PIBT --use-distance-table`: PIBT with precomputed distances.
- `--solver PIBT`: PIBT-NoDist.
- `--solver TP`: Token Passing.

The original license is retained as `LICENCE.txt`; the bundled
`grid-pathfinding` dependency retains its own license.

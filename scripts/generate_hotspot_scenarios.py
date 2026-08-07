#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Generate hotspot MovingAI scenario files for Warehouse-Large.

By default the script generates Hotspot-80, but the hotspot ratio can be changed
with --ratio. A hotspot-biased task connects two realistic hotspot types:
one endpoint is sampled from dock/workstation zones in the side buffers, and
the other endpoint is sampled from popular shelf/SKU zones in the central
storage area.

The output remains standard MovingAI .scen format:

    bucket map width height start_x start_y goal_x goal_y optimal_length

The current C++ loader uses only start/goal coordinates for MAPD tasks. The final
optimal_length field is filled with Manhattan distance, following the project's
own MovingAILoader::export_scen behavior.

Example:
    python scripts/generate_hotspot_scenarios.py
"""

from __future__ import annotations

import argparse
import random
import re
from dataclasses import dataclass
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAP = REPOSITORY_ROOT / "maps" / "warehouse_large" / "warehouse-20-40-10-2-1.map"
DEFAULT_INPUT_DIR = REPOSITORY_ROOT / "maps" / "warehouse_large" / "scenarios"
DEFAULT_OUTPUT_DIR = REPOSITORY_ROOT / "maps" / "warehouse_large" / "hotspot80"


@dataclass(frozen=True)
class ScenRow:
    bucket: str
    map_name: str
    width: int
    height: int
    start_x: int
    start_y: int
    goal_x: int
    goal_y: int
    optimal: float


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate hotspot scen files from random Warehouse-Large scen files."
    )
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP, help="MovingAI .map file.")
    parser.add_argument(
        "--input-dir",
        type=Path,
        default=DEFAULT_INPUT_DIR,
        help="Directory containing source scen files.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help="Directory where hotspot scen files will be written.",
    )
    parser.add_argument(
        "--ratio",
        type=float,
        default=0.8,
        help="Fraction of tasks converted to station-biased hotspot tasks.",
    )
    parser.add_argument(
        "--zone-radius",
        type=int,
        default=2,
        help="Manhattan radius of each hotspot zone.",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=25,
        help="Number of scen files to generate, sorted by numeric suffix.",
    )
    parser.add_argument(
        "--tasks-per-file",
        type=int,
        default=1000,
        help="Number of task rows to read from each source scen file.",
    )
    parser.add_argument("--seed", type=int, default=20260729, help="Base random seed.")
    parser.add_argument(
        "--prefix",
        default="warehouse-20-40-10-2-1-hotspot80",
        help="Output scen filename prefix.",
    )
    return parser.parse_args()


def load_map(map_path: Path) -> tuple[int, int, list[str]]:
    lines = map_path.read_text(encoding="utf-8").splitlines()
    if len(lines) < 5 or lines[3].strip() != "map":
        raise ValueError(f"Unexpected MovingAI map format: {map_path}")
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    grid = lines[4 : 4 + height]
    if len(grid) != height or any(len(row) != width for row in grid):
        raise ValueError("Map dimensions do not match the grid body.")
    return width, height, grid


def is_free(grid: list[str], x: int, y: int) -> bool:
    return 0 <= y < len(grid) and 0 <= x < len(grid[0]) and grid[y][x] == "."


def nearest_free(grid: list[str], x: int, y: int, max_radius: int = 8) -> tuple[int, int]:
    if is_free(grid, x, y):
        return (x, y)
    best: tuple[int, int] | None = None
    best_dist = 10**9
    for radius in range(1, max_radius + 1):
        for yy in range(y - radius, y + radius + 1):
            for xx in range(x - radius, x + radius + 1):
                if not is_free(grid, xx, yy):
                    continue
                dist = abs(xx - x) + abs(yy - y)
                if dist < best_dist:
                    best = (xx, yy)
                    best_dist = dist
        if best is not None:
            return best
    raise ValueError(f"No free cell near ({x}, {y}) within radius {max_radius}.")


def build_zone_cells(
    grid: list[str],
    centers: list[tuple[int, int]],
    radius: int,
) -> tuple[list[tuple[int, int]], list[tuple[int, int]]]:
    if radius < 0:
        raise ValueError("radius must be non-negative.")

    adjusted_centers = [nearest_free(grid, x, y) for x, y in centers]
    zone_cells: list[tuple[int, int]] = []
    seen: set[tuple[int, int]] = set()
    for cx, cy in adjusted_centers:
        for y in range(cy - radius, cy + radius + 1):
            for x in range(cx - radius, cx + radius + 1):
                if abs(x - cx) + abs(y - cy) > radius:
                    continue
                if not is_free(grid, x, y):
                    continue
                if (x, y) in seen:
                    continue
                seen.add((x, y))
                zone_cells.append((x, y))
    if not zone_cells:
        raise RuntimeError("No free cells found in hotspot zones.")
    return adjusted_centers, zone_cells


def build_station_zones(grid: list[str], radius: int) -> tuple[list[tuple[int, int]], list[tuple[int, int]]]:
    # Side-buffer dock/workstation locations. They sit in open zones rather than
    # on the aisle mouths, so congestion arises naturally through warehouse access.
    raw_centers = [
        (20, 20),
        (20, 60),
        (20, 100),
        (300, 20),
        (300, 60),
        (300, 100),
    ]
    return build_zone_cells(grid, raw_centers, radius)


def build_shelf_zones(grid: list[str], radius: int) -> tuple[list[tuple[int, int]], list[tuple[int, int]]]:
    # Popular SKU/shelf zones in the central storage area. Raw centers may fall
    # on racks, so each one is snapped to the nearest free aisle cell.
    raw_centers = [
        (120, 30),
        (160, 30),
        (200, 30),
        (120, 90),
        (160, 90),
        (200, 90),
    ]
    return build_zone_cells(grid, raw_centers, radius)


def scen_numeric_key(path: Path) -> tuple[int, str]:
    match = re.search(r"random-(\d+)\.scen$", path.name)
    if match:
        return (int(match.group(1)), path.name)
    match = re.search(r"(\d+)\.scen$", path.name)
    if match:
        return (int(match.group(1)), path.name)
    return (10**9, path.name)


def read_scen_rows(path: Path, limit: int) -> list[ScenRow]:
    lines = path.read_text(encoding="utf-8").splitlines()
    if not lines or not lines[0].startswith("version"):
        raise ValueError(f"Unexpected scen format: {path}")

    rows: list[ScenRow] = []
    for line in lines[1:]:
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        parts = line.split()
        if len(parts) < 9:
            continue
        rows.append(
            ScenRow(
                bucket=parts[0],
                map_name=parts[1],
                width=int(parts[2]),
                height=int(parts[3]),
                start_x=int(parts[4]),
                start_y=int(parts[5]),
                goal_x=int(parts[6]),
                goal_y=int(parts[7]),
                optimal=float(parts[8]),
            )
        )
        if limit > 0 and len(rows) >= limit:
            break

    if not rows:
        raise ValueError(f"No task rows read from {path}")
    return rows


def manhattan(a: tuple[int, int], b: tuple[int, int]) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def make_hotspot_row(
    base: ScenRow,
    map_name: str,
    width: int,
    height: int,
    station_cells: list[tuple[int, int]],
    shelf_cells: list[tuple[int, int]],
    rng: random.Random,
) -> ScenRow:
    station = rng.choice(station_cells)
    shelf = rng.choice(shelf_cells)
    while shelf == station:
        shelf = rng.choice(shelf_cells)

    if rng.random() < 0.5:
        start = station
        goal = shelf
    else:
        start = shelf
        goal = station

    return ScenRow(
        bucket=base.bucket,
        map_name=map_name,
        width=width,
        height=height,
        start_x=start[0],
        start_y=start[1],
        goal_x=goal[0],
        goal_y=goal[1],
        optimal=float(manhattan(start, goal)),
    )


def write_scen(path: Path, rows: list[ScenRow]) -> None:
    with path.open("w", encoding="utf-8", newline="\n") as f:
        f.write("version 1\n")
        for row in rows:
            optimal_text = (
                str(int(row.optimal))
                if abs(row.optimal - int(row.optimal)) < 1e-9
                else f"{row.optimal:.8f}"
            )
            f.write(
                f"{row.bucket}\t{row.map_name}\t{row.width}\t{row.height}\t"
                f"{row.start_x}\t{row.start_y}\t{row.goal_x}\t{row.goal_y}\t"
                f"{optimal_text}\n"
            )


def main() -> None:
    args = parse_args()
    if not (0.0 <= args.ratio <= 1.0):
        raise ValueError("--ratio must be between 0 and 1.")

    map_width, map_height, grid = load_map(args.map)
    map_name = args.map.name
    station_centers, station_cells = build_station_zones(grid, args.zone_radius)
    shelf_centers, shelf_cells = build_shelf_zones(grid, args.zone_radius)

    source_files = sorted(args.input_dir.glob("*.scen"), key=scen_numeric_key)
    source_files = source_files[: args.count]
    if not source_files:
        raise FileNotFoundError(f"No .scen files found in {args.input_dir}")

    args.output_dir.mkdir(parents=True, exist_ok=True)

    label = f"Hotspot-{int(round(args.ratio * 100))}"
    print(f"[{label}] Map:", args.map)
    print(f"[{label}] Output:", args.output_dir)
    print(f"[{label}] Station centers:", station_centers)
    print(f"[{label}] Station-zone cells:", len(station_cells))
    print(f"[{label}] Shelf centers:", shelf_centers)
    print(f"[{label}] Shelf-zone cells:", len(shelf_cells))
    print(f"[{label}] Zone radius:", args.zone_radius)
    print(f"[{label}] Ratio:", args.ratio)
    print(f"[{label}] Files:", len(source_files))

    total_rows = 0
    total_hotspot = 0
    for file_index, source in enumerate(source_files, start=1):
        rows = read_scen_rows(source, args.tasks_per_file)
        rng = random.Random(args.seed + file_index)
        hotspot_count = int(round(len(rows) * args.ratio))
        hotspot_indices = set(rng.sample(range(len(rows)), hotspot_count))

        out_rows: list[ScenRow] = []
        for i, base in enumerate(rows):
            if i in hotspot_indices:
                out_rows.append(
                    make_hotspot_row(
                        base=base,
                        map_name=map_name,
                        width=map_width,
                        height=map_height,
                        station_cells=station_cells,
                        shelf_cells=shelf_cells,
                        rng=rng,
                    )
                )
            else:
                # Keep the original random task, but normalize map metadata to match
                # the current map file exactly.
                out_rows.append(
                    ScenRow(
                        bucket=base.bucket,
                        map_name=map_name,
                        width=map_width,
                        height=map_height,
                        start_x=base.start_x,
                        start_y=base.start_y,
                        goal_x=base.goal_x,
                        goal_y=base.goal_y,
                        optimal=base.optimal,
                    )
                )

        output = args.output_dir / f"{args.prefix}-{file_index}.scen"
        write_scen(output, out_rows)
        total_rows += len(out_rows)
        total_hotspot += hotspot_count
        print(
            f"  -> {output.name}: rows={len(out_rows)}, "
            f"hotspot={hotspot_count}, random={len(out_rows) - hotspot_count}"
        )

    print(
        f"[{label}] Done. Generated {len(source_files)} files, "
        f"{total_rows} tasks, {total_hotspot} hotspot-biased tasks."
    )


if __name__ == "__main__":
    main()

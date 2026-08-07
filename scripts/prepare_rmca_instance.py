#!/usr/bin/env python3
"""Convert a MovingAI MAPD instance to the Kiva format used by RMCA."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np


PASSABLE = {".", "G", "S"}


def read_map(path: Path) -> tuple[int, int, list[list[str]]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    height = width = 0
    map_start = -1
    for index, line in enumerate(lines):
        fields = line.split()
        if fields and fields[0] == "height":
            height = int(fields[1])
        elif fields and fields[0] == "width":
            width = int(fields[1])
        elif line.strip() == "map":
            map_start = index + 1
            break
    if height <= 0 or width <= 0 or map_start < 0:
        raise ValueError(f"Invalid MovingAI map header: {path}")
    grid = [list(row) for row in lines[map_start : map_start + height]]
    if len(grid) != height or any(len(row) != width for row in grid):
        raise ValueError(f"Map dimensions do not match the header: {path}")
    return height, width, grid


def read_scenario(path: Path, task_count: int) -> list[tuple[int, int, int, int]]:
    rows: list[tuple[int, int, int, int]] = []
    for line in path.read_text(encoding="utf-8").splitlines()[1:]:
        fields = line.split()
        if len(fields) < 8:
            continue
        rows.append(tuple(map(int, fields[4:8])))
        if len(rows) == task_count:
            break
    if len(rows) < task_count:
        raise ValueError(
            f"Scenario contains {len(rows)} valid rows, fewer than requested {task_count}"
        )
    return rows


def nearest_endpoint(
    point: tuple[int, int], endpoint_ids: dict[tuple[int, int], int]
) -> tuple[int, int]:
    return min(
        endpoint_ids,
        key=lambda candidate: abs(candidate[0] - point[0])
        + abs(candidate[1] - point[1]),
    )


def convert(args: argparse.Namespace) -> tuple[Path, Path]:
    height, width, grid = read_map(args.map)
    scenario = read_scenario(args.scen, args.tasks)
    passable = [
        (row, column)
        for row in range(height)
        for column in range(width)
        if grid[row][column] in PASSABLE
    ]
    if len(passable) <= args.agents:
        raise ValueError("The map does not contain enough free cells for agents and endpoints")

    rng = np.random.RandomState(args.seed)
    shuffled = np.asarray(passable, dtype=np.int64)
    rng.shuffle(shuffled)
    agent_positions = {tuple(position) for position in shuffled[: args.agents]}

    endpoint_ids: dict[tuple[int, int], int] = {}
    for row in range(height):
        for column in range(width):
            if grid[row][column] not in PASSABLE:
                grid[row][column] = "@"
            elif (row, column) in agent_positions:
                grid[row][column] = "r"
            else:
                grid[row][column] = "e"
                endpoint_ids[(row, column)] = len(endpoint_ids)

    arrival_rng = np.random.RandomState(args.seed)
    intervals = arrival_rng.exponential(1.0 / args.lambda_rate, args.tasks)
    release_times = np.cumsum(intervals).astype(int)

    converted_tasks: list[tuple[int, int, int]] = []
    for index, (start_x, start_y, goal_x, goal_y) in enumerate(scenario):
        pickup = (start_y, start_x)
        delivery = (goal_y, goal_x)
        if pickup not in endpoint_ids:
            pickup = nearest_endpoint(pickup, endpoint_ids)
        if delivery not in endpoint_ids:
            delivery = nearest_endpoint(delivery, endpoint_ids)
        converted_tasks.append(
            (int(release_times[index]), endpoint_ids[pickup], endpoint_ids[delivery])
        )

    args.output_dir.mkdir(parents=True, exist_ok=True)
    map_output = args.output_dir / f"{args.prefix}.map"
    task_output = args.output_dir / f"{args.prefix}.task"

    with map_output.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(f"{height},{width}\n")
        stream.write(f"{len(endpoint_ids)}\n")
        stream.write(f"{args.agents}\n")
        stream.write(f"{args.tasks * 10}\n")
        for row in grid:
            stream.write("".join(row) + "\n")

    with task_output.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write(f"{len(converted_tasks)}\n")
        for release, pickup, delivery in converted_tasks:
            stream.write(f"{release}\t{pickup}\t{delivery}\t0\t0\n")

    return map_output, task_output


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--scen", type=Path, required=True)
    parser.add_argument("--agents", type=int, required=True)
    parser.add_argument("--tasks", type=int, required=True)
    parser.add_argument("--lambda-rate", type=float, required=True)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--prefix", default="rmca_instance")
    args = parser.parse_args()
    if args.agents <= 0 or args.tasks <= 0 or args.lambda_rate <= 0:
        parser.error("agents, tasks, and lambda-rate must be positive")
    return args


def main() -> None:
    map_output, task_output = convert(parse_args())
    print(f"map={map_output}")
    print(f"tasks={task_output}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Validate SLIM metrics CSV files for basic consistency."""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path


REQUIRED_COLUMNS = {
    "status",
    "completed_tasks",
    "total_tasks",
    "simulation_steps",
    "total_service_time",
    "avg_service_time",
    "total_path_length",
    "avg_path_length",
    "wall_time_sec",
    "peak_memory_mb",
}


def as_number(row: dict[str, str], key: str) -> float:
    try:
        value = float(row[key])
    except (KeyError, ValueError) as error:
        raise ValueError(f"{key} is not numeric") from error
    if not math.isfinite(value):
        raise ValueError(f"{key} is not finite")
    return value


def validate_row(row: dict[str, str], source: Path, row_number: int) -> None:
    missing = REQUIRED_COLUMNS.difference(row)
    if missing:
        raise ValueError(f"missing columns: {', '.join(sorted(missing))}")
    completed = as_number(row, "completed_tasks")
    total = as_number(row, "total_tasks")
    steps = as_number(row, "simulation_steps")
    service_total = as_number(row, "total_service_time")
    service_average = as_number(row, "avg_service_time")
    path_total = as_number(row, "total_path_length")
    path_average = as_number(row, "avg_path_length")
    wall_time = as_number(row, "wall_time_sec")
    peak_memory = as_number(row, "peak_memory_mb")

    if not 0 <= completed <= total:
        raise ValueError("completed_tasks must be between zero and total_tasks")
    if min(total, steps, service_total, path_total, wall_time, peak_memory) < 0:
        raise ValueError("metrics must be nonnegative")
    expected_service_average = service_total / completed if completed else 0.0
    expected_path_average = path_total / completed if completed else 0.0
    if not math.isclose(service_average, expected_service_average, abs_tol=5e-4):
        raise ValueError(
            f"avg_service_time={service_average} but expected {expected_service_average}"
        )
    if not math.isclose(path_average, expected_path_average, abs_tol=5e-4):
        raise ValueError(
            f"avg_path_length={path_average} but expected {expected_path_average}"
        )
    if row.get("status") not in {"OK", "TIMEOUT"}:
        raise ValueError(f"unexpected status: {row.get('status')}")
    print(
        f"{source.name}:{row_number}: valid; completion_rate="
        f"{(completed / total if total else 0.0):.6f}"
    )


def validate_file(path: Path) -> None:
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None:
            raise ValueError("missing CSV header")
        rows = list(reader)
    if not rows:
        raise ValueError("metrics CSV has no data rows")
    for row_number, row in enumerate(rows, start=2):
        try:
            validate_row(row, path, row_number)
        except ValueError as error:
            raise ValueError(f"{path}:{row_number}: {error}") from error


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("metrics", type=Path, nargs="+")
    args = parser.parse_args()
    for path in args.metrics:
        validate_file(path)


if __name__ == "__main__":
    main()

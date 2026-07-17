#!/usr/bin/env python3
"""Verify generic solver invariants, stability, and route-distance regressions."""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path


CANONICAL_FORMAT = "delimited-v3"
DEFAULT_MAX_ELAPSED_MS = 8000
STABLE_FIELDS = ("frames", "moves", "ai_sha256", "vehicle_grid_distance")


def _validate_record(
    record: dict[str, object], max_elapsed_ms: int = DEFAULT_MAX_ELAPSED_MS
) -> list[str]:
    raw_index = record.get("index")
    if not isinstance(raw_index, int):
        return [f"record index must be an integer, got {raw_index!r}"]

    prefix = f"map_{raw_index}"
    errors: list[str] = []
    for field in (
        "load_ok",
        "solve_ended",
        "info_ok",
        "ai_ok",
        "ai_canonical_ok",
    ):
        if record.get(field) is not True:
            errors.append(f"{prefix}: {field} is not true")
    if record.get("solved") != "YES":
        errors.append(f"{prefix}: solved is not YES")
    if record.get("active_boxes_final") != 0:
        errors.append(f"{prefix}: active boxes remain")
    if record.get("abnormal_markers"):
        errors.append(f"{prefix}: abnormal markers {record['abnormal_markers']}")
    replay_violations = record.get("replay_invariant_violations")
    if not isinstance(replay_violations, list):
        errors.append(f"{prefix}: replay_invariant_violations must be a list")
    elif replay_violations:
        errors.append(
            f"{prefix}: replay invariant violations "
            f"{replay_violations}"
        )
    if record.get("car_box_overlap_count") != 0:
        errors.append(f"{prefix}: car-box overlap detected")

    dimensions = record.get("map_dimensions")
    if not (
        isinstance(dimensions, dict)
        and isinstance(dimensions.get("rows"), int)
        and isinstance(dimensions.get("cols"), int)
        and dimensions["rows"] > 0
        and dimensions["cols"] > 0
    ):
        errors.append(f"{prefix}: map_dimensions is invalid: {dimensions}")

    ai_map_index = record.get("ai_map_index")
    if ai_map_index != raw_index:
        errors.append(
            f"{prefix}: ai_map_index does not match requested input: {ai_map_index}"
        )

    elapsed_ms = record.get("elapsed_ms")
    if not isinstance(elapsed_ms, int) or elapsed_ms < 0:
        errors.append(f"{prefix}: elapsed_ms is invalid: {elapsed_ms}")
    elif elapsed_ms > max_elapsed_ms:
        errors.append(
            f"{prefix}: elapsed_ms limit {max_elapsed_ms}, got {elapsed_ms}"
        )

    distance = record.get("vehicle_grid_distance")
    if not isinstance(distance, int) or distance < 0:
        errors.append(f"{prefix}: vehicle_grid_distance is invalid: {distance}")
    distance_source = record.get("vehicle_grid_distance_source")
    if distance_source != "solver_plan_v2":
        errors.append(
            f"{prefix}: vehicle_grid_distance_source must be solver_plan_v2, "
            f"got {distance_source!r}"
        )
    return errors


def validate_records(
    records: list[dict[str, object]], max_elapsed_ms: int = DEFAULT_MAX_ELAPSED_MS
) -> list[str]:
    errors: list[str] = []
    if not records:
        return ["no map records supplied"]

    runs_by_index: dict[int, list[dict[str, object]]] = defaultdict(list)
    for record in records:
        raw_index = record.get("index")
        errors.extend(_validate_record(record, max_elapsed_ms))
        if not isinstance(raw_index, int):
            continue
        runs_by_index[raw_index].append(record)

    for index, runs in runs_by_index.items():
        if len(runs) < 2:
            continue
        first = runs[0]
        for field in STABLE_FIELDS:
            if any(run.get(field) != first.get(field) for run in runs[1:]):
                errors.append(f"map_{index}: repeated runs differ in {field}")
    return errors


def validate_route_regression(
    candidate_records: list[dict[str, object]],
    reference_records: list[dict[str, object]],
    max_elapsed_ms: int = DEFAULT_MAX_ELAPSED_MS,
) -> list[str]:
    candidate_errors = validate_records(candidate_records, max_elapsed_ms)
    if candidate_errors:
        return [f"candidate {error}" for error in candidate_errors]

    candidate_by_index: dict[int, dict[str, object]] = {}
    for record in candidate_records:
        index = record.get("index")
        if isinstance(index, int):
            candidate_by_index[index] = record

    reference_distances: dict[int, list[int]] = defaultdict(list)
    for record in reference_records:
        if _validate_record(record, max_elapsed_ms):
            continue
        index = record.get("index")
        distance = record.get("vehicle_grid_distance")
        if isinstance(index, int) and isinstance(distance, int):
            reference_distances[index].append(distance)
    if not reference_distances:
        return ["no valid reference map inputs"]

    missing = sorted(reference_distances.keys() - candidate_by_index.keys())
    if missing:
        rendered = ", ".join(f"map_{index}" for index in missing)
        return [f"candidate missing reference inputs: {rendered}"]

    errors: list[str] = []
    for index in sorted(reference_distances):
        candidate_distance = candidate_by_index[index].get("vehicle_grid_distance")
        if not isinstance(candidate_distance, int):
            errors.append(f"map_{index}: vehicle_grid_distance is missing")
            continue
        reference_distance = min(reference_distances[index])
        if candidate_distance > reference_distance:
            errors.append(
                f"map_{index}: vehicle_grid_distance regressed "
                f"from {reference_distance} to {candidate_distance}"
            )
    return errors


def validate_acceptance(
    candidate_records: list[dict[str, object]],
    reference_records: list[dict[str, object]],
    max_elapsed_ms: int = DEFAULT_MAX_ELAPSED_MS,
) -> list[str]:
    errors = validate_records(candidate_records, max_elapsed_ms)

    if not reference_records:
        errors.append("reference summary is required for route acceptance")
        return errors

    reference_errors = validate_records(reference_records, max_elapsed_ms)
    errors.extend(f"reference {error}" for error in reference_errors)
    if not reference_errors:
        errors.extend(
            validate_route_regression(
                candidate_records, reference_records, max_elapsed_ms
            )
        )
    return errors


def _load_json_object(path: Path, artifact: str) -> dict[str, object]:
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: {artifact} root must be a JSON object")
    return data


def load_records(paths: list[Path]) -> list[dict[str, object]]:
    records: list[dict[str, object]] = []
    for path in paths:
        data = _load_json_object(path, "summary")
        actual_format = data.get("ai_canonical_format")
        if actual_format != CANONICAL_FORMAT:
            raise ValueError(
                f"{path}: summary ai_canonical_format="
                f"{actual_format or 'missing'}; expected {CANONICAL_FORMAT}"
            )
        maps = data.get("maps")
        if not isinstance(maps, list) or any(
            not isinstance(record, dict) for record in maps
        ):
            raise ValueError(f"{path}: summary maps must be a list of objects")
        records.extend(maps)
    return records


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--summary", action="append", required=True, type=Path)
    parser.add_argument(
        "--compare-summary", action="append", required=True, type=Path
    )
    parser.add_argument(
        "--max-elapsed-ms", type=int, default=DEFAULT_MAX_ELAPSED_MS
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        records = load_records(args.summary)
        references = load_records(args.compare_summary) if args.compare_summary else []
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print(f"FAIL: {error}")
        return 1
    errors = validate_acceptance(records, references, args.max_elapsed_ms)
    if errors:
        for error in errors:
            print(f"FAIL: {error}")
        return 1
    print("PASS: solver invariants, stability, and route-distance checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Verify the required fast-solver cold-start regression results."""

from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path


EXPECTED = {
    1: {"elapsed_ms": 490, "frames": 74, "moves": 73, "runs": 1},
    2: {"elapsed_ms": 460, "frames": 64, "moves": 63, "runs": 1},
    9: {"elapsed_ms": 1049, "frames": 102, "moves": 101, "runs": 2},
    11: {"elapsed_ms": 1069, "frames": 72, "moves": 71, "runs": 1},
    24: {"elapsed_ms": 458, "frames": 45, "moves": 44, "runs": 1},
}
CANONICAL_FORMAT = "delimited-v2"


def validate_records(
    records: list[dict[str, object]], baseline_hashes: dict[str, str]
) -> list[str]:
    errors: list[str] = []
    selected = [record for record in records if record.get("index") in EXPECTED]
    counts = Counter(int(record["index"]) for record in selected)

    for index, expected in EXPECTED.items():
        actual_runs = counts[index]
        if actual_runs != expected["runs"]:
            errors.append(
                f"map_{index}: expected {expected['runs']} runs, got {actual_runs}"
            )

    for record in selected:
        index = int(record["index"])
        expected = EXPECTED[index]
        prefix = f"map_{index}"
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
        if record.get("car_box_overlap_count") != 0:
            errors.append(f"{prefix}: car-box overlap detected")

        elapsed_ms = record.get("elapsed_ms")
        if not isinstance(elapsed_ms, int) or elapsed_ms > expected["elapsed_ms"]:
            errors.append(
                f"{prefix}: elapsed_ms limit {expected['elapsed_ms']}, got {elapsed_ms}"
            )

        for field in ("frames", "moves"):
            if record.get(field) != expected[field]:
                errors.append(
                    f"{prefix}: {field} expected {expected[field]}, got {record.get(field)}"
                )

        baseline_hash = baseline_hashes.get(str(index))
        if not baseline_hash:
            errors.append(f"{prefix}: baseline ai_sha256 is missing")
        elif record.get("ai_sha256") != baseline_hash:
            errors.append(
                f"{prefix}: ai_sha256 expected {baseline_hash}, got {record.get('ai_sha256')}"
            )

    map9 = [record for record in selected if record.get("index") == 9]
    if len(map9) == 2:
        stable_fields = ("frames", "moves", "ai_sha256")
        for field in stable_fields:
            if map9[0].get(field) != map9[1].get(field):
                errors.append(f"map_9: two runs differ in {field}")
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


def load_baseline_hashes(path: Path) -> dict[str, str]:
    data = _load_json_object(path, "baseline")
    actual_format = data.get("canonical_format")
    if actual_format != CANONICAL_FORMAT:
        raise ValueError(
            f"{path}: baseline canonical_format={actual_format or 'missing'}; "
            f"expected {CANONICAL_FORMAT}. Recapture the five maps on COM8 "
            "before using this baseline."
        )
    hashes = data.get("ai_sha256")
    if not isinstance(hashes, dict):
        raise ValueError(f"{path}: baseline ai_sha256 must be an object")
    return {str(key): str(value) for key, value in hashes.items()}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--summary", action="append", required=True, type=Path)
    parser.add_argument("--baseline", required=True, type=Path)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        records = load_records(args.summary)
        baseline_hashes = load_baseline_hashes(args.baseline)
    except (OSError, ValueError, json.JSONDecodeError) as error:
        print(f"FAIL: {error}")
        return 1
    errors = validate_records(records, baseline_hashes)
    if errors:
        for error in errors:
            print(f"FAIL: {error}")
        return 1
    print("PASS: fast-solver cold-start results and AI hashes match the baseline")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

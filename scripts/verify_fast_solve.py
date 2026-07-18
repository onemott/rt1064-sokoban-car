#!/usr/bin/env python3
"""Verify generic solver invariants, stability, and route-distance regressions."""

from __future__ import annotations

import argparse
import ast
import json
import hashlib
import re
from collections import defaultdict
from pathlib import Path


CANONICAL_FORMAT = "delimited-v3"
REFERENCE_SCHEMA = "fast_solve-reference-v3"
DEFAULT_MAX_ELAPSED_MS = 8000
STABLE_FIELDS = ("frames", "moves", "ai_sha256", "vehicle_grid_distance")
MAP_ENTRY_RE = re.compile(
    r"\{\s*\"(?P<name>map_\d+)\"\s*,(?P<body>.*?)\n\s*\},",
    re.S,
)
STRING_LITERAL_RE = re.compile(r'"(?:\\.|[^"\\])*"')
HEX64_RE = re.compile(r"^[0-9A-Fa-f]{64}$")


class RecordBatch(list[dict[str, object]]):
    """Records loaded from one or more summaries, with their v3 identity."""

    def __init__(
        self,
        records: list[dict[str, object]],
        reference_metadata: dict[str, object] | None = None,
    ) -> None:
        super().__init__(records)
        self.reference_metadata = reference_metadata


def map_registry_metadata(path: Path) -> dict[str, object]:
    """Decode the SDBG map literals and return byte-level registry digests."""
    text = path.read_text(encoding="utf-8", errors="strict")
    entries: list[tuple[str, bytes]] = []
    for match in MAP_ENTRY_RE.finditer(text):
        name = match.group("name")
        literals = STRING_LITERAL_RE.findall(match.group("body"))
        if not literals:
            continue
        try:
            value = "".join(ast.literal_eval(literal) for literal in literals)
        except (SyntaxError, ValueError) as error:
            raise ValueError(f"{path}: invalid C string for {name}: {error}") from error
        entries.append((name, value.encode("utf-8")))

    if not entries:
        raise ValueError(f"{path}: no map_N string entries found")
    names = [name for name, _ in entries]
    if len(names) != len(set(names)):
        raise ValueError(f"{path}: duplicate map names in registry")

    digest_parts = []
    map_digests: dict[str, str] = {}
    for name, value in entries:
        index = name.split("_", 1)[1]
        map_digests[index] = hashlib.sha256(value).hexdigest().upper()
        digest_parts.append(name.encode("ascii") + b"\0" + value)
    return {
        "map_count": len(entries),
        "map_digests": map_digests,
        "map_registry_sha256": hashlib.sha256(b"".join(digest_parts)).hexdigest().upper(),
    }


def _validate_reference_metadata(
    metadata: object, path: Path,
    expected_registry_sha256: str | None = None,
) -> dict[str, object]:
    if not isinstance(metadata, dict):
        raise ValueError(f"{path}: reference_v3 metadata is required")
    if metadata.get("schema") != REFERENCE_SCHEMA:
        raise ValueError(f"{path}: reference_v3 schema is invalid")
    required = (
        "map_registry_sha256", "map_count", "map_digests", "mode",
        "blast_radius", "solver_commit", "solver_tree", "config_sha256",
        "axf_sha256",
    )
    missing = [field for field in required if field not in metadata]
    if missing:
        raise ValueError(f"{path}: reference_v3 missing {', '.join(missing)}")
    if (
        not isinstance(metadata["map_registry_sha256"], str)
        or not HEX64_RE.fullmatch(metadata["map_registry_sha256"])
    ):
        raise ValueError(f"{path}: map_registry_sha256 must be a SHA-256 digest")
    if expected_registry_sha256 and metadata["map_registry_sha256"] != expected_registry_sha256:
        raise ValueError(
            f"{path}: map registry digest differs from current source "
            f"({metadata['map_registry_sha256']} != {expected_registry_sha256})"
        )
    if not isinstance(metadata["map_count"], int) or metadata["map_count"] != 47:
        raise ValueError(f"{path}: reference_v3 map_count must be 47")
    if metadata["mode"] not in ("Classic", "Semantic", "Bomb"):
        raise ValueError(f"{path}: reference_v3 mode must be Classic/Semantic/Bomb")
    if not isinstance(metadata["blast_radius"], int) or metadata["blast_radius"] < 0:
        raise ValueError(f"{path}: reference_v3 blast_radius is invalid")
    for field in ("solver_commit", "solver_tree"):
        if not isinstance(metadata[field], str) or not metadata[field]:
            raise ValueError(f"{path}: reference_v3 {field} is invalid")
    for field in ("config_sha256", "axf_sha256"):
        if (
            not isinstance(metadata[field], str)
            or not HEX64_RE.fullmatch(metadata[field])
        ):
            raise ValueError(f"{path}: reference_v3 {field} must be a SHA-256 digest")
    map_digests = metadata["map_digests"]
    expected_indices = {str(index) for index in range(47)}
    if (
        not isinstance(map_digests, dict)
        or set(map_digests) != expected_indices
        or any(
            not isinstance(value, str) or not HEX64_RE.fullmatch(value)
            for value in map_digests.values()
        )
    ):
        raise ValueError(f"{path}: reference_v3 map_digests must contain 47 entries")
    return metadata


def _validate_record_metadata(
    record: dict[str, object], metadata: dict[str, object], path: Path
) -> None:
    index = record.get("index")
    if not isinstance(index, int) or not 0 <= index < 47:
        raise ValueError(f"{path}: reference_v3 record index must be in 0..46")
    expected_digest = metadata["map_digests"][str(index)]
    if record.get("map_digest") != expected_digest:
        raise ValueError(
            f"{path}: map_{index} map_digest differs from reference_v3 metadata"
        )
    for field in ("mode", "blast_radius"):
        if record.get(field) != metadata[field]:
            raise ValueError(
                f"{path}: map_{index} {field} differs from reference_v3 metadata"
            )


def _reference_compatibility_errors(
    candidate_metadata: dict[str, object] | None,
    reference_metadata: dict[str, object] | None,
) -> list[str]:
    if candidate_metadata is None and reference_metadata is None:
        return []
    if candidate_metadata is None or reference_metadata is None:
        return ["candidate and reference summaries must both contain reference_v3"]

    errors: list[str] = []
    for field in (
        "map_registry_sha256",
        "map_count",
        "map_digests",
        "mode",
        "blast_radius",
        "config_sha256",
    ):
        if candidate_metadata[field] != reference_metadata[field]:
            errors.append(f"reference_v3 {field} differs between candidate and reference")
    return errors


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
        "mode_ok",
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

    errors.extend(
        _reference_compatibility_errors(
            getattr(candidate_records, "reference_metadata", None),
            getattr(reference_records, "reference_metadata", None),
        )
    )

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


def load_records(
    paths: list[Path], map_source: Path | None = None
) -> RecordBatch:
    records: list[dict[str, object]] = []
    metadata: dict[str, object] | None = None
    expected_registry_sha256 = None
    if map_source is not None:
        expected_registry_sha256 = map_registry_metadata(map_source)[
            "map_registry_sha256"
        ]
    for path in paths:
        data = _load_json_object(path, "summary")
        summary_metadata = _validate_reference_metadata(
            data.get("reference_v3"), path, expected_registry_sha256
        )
        if metadata is None:
            metadata = summary_metadata
        elif summary_metadata != metadata:
            raise ValueError(f"{path}: reference_v3 metadata differs between summary files")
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
        for record in maps:
            _validate_record_metadata(record, summary_metadata, path)
        records.extend(maps)
    if metadata is None:
        raise ValueError("at least one summary is required")
    return RecordBatch(records, metadata)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--summary", action="append", required=True, type=Path)
    parser.add_argument(
        "--compare-summary", action="append", required=True, type=Path
    )
    parser.add_argument(
        "--max-elapsed-ms", type=int, default=DEFAULT_MAX_ELAPSED_MS
    )
    parser.add_argument(
        "--map-source", type=Path, default=Path("Project/CODE/maps.h")
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    try:
        records = load_records(args.summary, args.map_source)
        references = (
            load_records(args.compare_summary, args.map_source)
            if args.compare_summary
            else []
        )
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

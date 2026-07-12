# -*- coding: utf-8 -*-
"""Parse raw sdbg capture logs into per-map CSV and JSON summaries."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
from pathlib import Path


def match_int(pattern: str, text: str) -> int | None:
    match = re.search(pattern, text)
    return int(match.group(1)) if match else None


def parse_log(path: Path) -> dict[str, object]:
    text = path.read_text(encoding="utf-8")
    map_match = re.search(r"Loading map (\d+):\s*([^\s.]+)", text)
    mode_match = re.search(r"Game Mode set to:\s*(Semantic|Classic)", text)
    total_match = re.search(r"TOTAL elapsed_ms=(\d+) \(([^)]+)\)", text)
    perf_match = re.search(
        r"build_ms=(\d+) core_ms=(\d+) \(([^)]+)\)", text
    )
    replay_match = re.search(r"Replay frames: (\d+), moves: (\d+)", text)
    abort_matches = re.findall(
        r"\[STAGE\]\s+([^\n]+?)\s+abort\s+dt_ms=\d+\s+total_ms=\d+"
        r"\s+mode=\d+\s+status=([^\r\n]+)",
        text,
    )

    solve_ended = "Solve ended" in text
    elapsed_kind = total_match.group(2) if total_match else ""
    core_status = perf_match.group(3) if perf_match else ""

    failure_reason = ""
    if not solve_ended:
        failure_reason = "未收到 Solve ended"
    elif abort_matches:
        failure_reason = abort_matches[-1][1]
    elif elapsed_kind == "dry_run abort":
        failure_reason = "dry_run abort"
    elif core_status == "GREEDY_STUCK":
        failure_reason = "GREEDY_STUCK"
    elif total_match is None:
        failure_reason = "缺少 TOTAL elapsed_ms"

    return {
        "map": int(map_match.group(1)) if map_match else path.stem,
        "name": map_match.group(2) if map_match else "",
        "mode": mode_match.group(1) if mode_match else "",
        "result": "PASS" if not failure_reason else "FAIL",
        "solve_ended": solve_ended,
        "elapsed_ms": int(total_match.group(1)) if total_match else None,
        "elapsed_kind": elapsed_kind,
        "build_ms": int(perf_match.group(1)) if perf_match else None,
        "core_ms": int(perf_match.group(2)) if perf_match else None,
        "core_status": core_status,
        "frames": int(replay_match.group(1)) if replay_match else None,
        "moves": int(replay_match.group(2)) if replay_match else None,
        "failure_reason": failure_reason,
        "raw_log": path.name,
    }


def percentile_nearest_rank(values: list[int], percentile: float) -> int | None:
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, math.ceil(percentile * len(ordered)))
    return ordered[rank - 1]


def stats(rows: list[dict[str, object]]) -> dict[str, object]:
    elapsed = [int(row["elapsed_ms"]) for row in rows if row["elapsed_ms"] is not None]
    pass_elapsed = [
        int(row["elapsed_ms"])
        for row in rows
        if row["result"] == "PASS" and row["elapsed_ms"] is not None
    ]
    moves = [int(row["moves"]) for row in rows if row["moves"] is not None]
    return {
        "maps": len(rows),
        "pass": sum(row["result"] == "PASS" for row in rows),
        "fail": sum(row["result"] == "FAIL" for row in rows),
        "solve_ended": sum(bool(row["solve_ended"]) for row in rows),
        "elapsed_samples": len(elapsed),
        "elapsed_mean_ms": round(statistics.fmean(elapsed), 3) if elapsed else None,
        "elapsed_median_ms": statistics.median(elapsed) if elapsed else None,
        "elapsed_p95_ms_nearest_rank": percentile_nearest_rank(elapsed, 0.95),
        "elapsed_max_ms": max(elapsed) if elapsed else None,
        "pass_elapsed_samples": len(pass_elapsed),
        "pass_elapsed_mean_ms": (
            round(statistics.fmean(pass_elapsed), 3) if pass_elapsed else None
        ),
        "pass_elapsed_median_ms": statistics.median(pass_elapsed) if pass_elapsed else None,
        "pass_elapsed_p95_ms_nearest_rank": percentile_nearest_rank(pass_elapsed, 0.95),
        "pass_elapsed_max_ms": max(pass_elapsed) if pass_elapsed else None,
        "moves_mean": round(statistics.fmean(moves), 3) if moves else None,
        "moves_median": statistics.median(moves) if moves else None,
        "moves_max": max(moves) if moves else None,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input_dir", type=Path)
    parser.add_argument("--csv", dest="csv_path", type=Path, required=True)
    parser.add_argument("--json", dest="json_path", type=Path, required=True)
    args = parser.parse_args()

    paths = sorted(
        args.input_dir.glob("[0-9]*.txt"),
        key=lambda path: int(path.stem),
    )
    rows = [parse_log(path) for path in paths]
    fields = list(rows[0].keys()) if rows else []

    args.csv_path.parent.mkdir(parents=True, exist_ok=True)
    with args.csv_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    by_mode = {
        mode: stats([row for row in rows if row["mode"] == mode])
        for mode in ("Semantic", "Classic")
    }
    payload = {"summary": stats(rows), "by_mode": by_mode, "maps": rows}
    args.json_path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()

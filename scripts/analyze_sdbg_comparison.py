#!/usr/bin/env python3
"""Parse current and baseline sdbg logs into reproducible comparison tables."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
from dataclasses import dataclass
from pathlib import Path


MAP_RE = re.compile(r"Map map_(\d+) loaded, auto-detected mode: (Semantic|Classic)")
TIMING_RE = re.compile(r"TOTAL elapsed_ms=(\d+) \(([^)]+)\)")
CORE_RE = re.compile(r"build_ms=(\d+) core_ms=(\d+) \(([^)]+)\)")
REPLAY_RE = re.compile(r"Solve ended\. Replay frames: (\d+), moves: (\d+)")


@dataclass
class Run:
    map: int
    mode: str
    solve_ended: bool
    status: str
    reason: str
    elapsed_ms: int | None
    build_ms: int | None
    core_ms: int | None
    core_status: str
    frames: int | None
    moves: int | None


def parse_log(path: Path, expected_map: int) -> Run:
    text = path.read_text(encoding="utf-8", errors="replace") if path.exists() else ""
    map_match = MAP_RE.search(text)
    timing_match = TIMING_RE.search(text)
    core_match = CORE_RE.search(text)
    replay_match = REPLAY_RE.search(text)

    mode = map_match.group(2) if map_match else ("Semantic" if expected_map <= 13 else "Classic")
    reason = timing_match.group(2) if timing_match else ""
    solve_ended = replay_match is not None
    if "abort" in reason.lower():
        status = "ABORT"
    elif reason == "dry_run end":
        status = "PASS"
    elif solve_ended:
        status = "ENDED_NO_TIMING"
        reason = "Solve ended but TOTAL timing is absent; early return"
    else:
        status = "TIMEOUT_NO_END"
        reason = "No Solve ended marker within capture window"

    return Run(
        map=expected_map,
        mode=mode,
        solve_ended=solve_ended,
        status=status,
        reason=reason,
        elapsed_ms=int(timing_match.group(1)) if timing_match else None,
        build_ms=int(core_match.group(1)) if core_match else None,
        core_ms=int(core_match.group(2)) if core_match else None,
        core_status=core_match.group(3) if core_match else "",
        frames=int(replay_match.group(1)) if replay_match else None,
        moves=int(replay_match.group(2)) if replay_match else None,
    )


def pct(delta: int | None, baseline: int | None) -> float | None:
    if delta is None or baseline in (None, 0):
        return None
    return delta * 100.0 / baseline


def outcome(current: Run, baseline: Run, field: str) -> str:
    if current.status != "PASS":
        return "loss"
    cur = getattr(current, field)
    base = getattr(baseline, field)
    if cur is None or base is None:
        return "loss"
    if cur < base:
        return "win"
    if cur > base:
        return "loss"
    return "tie"


def nearest_rank_p95(values: list[int]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    return float(ordered[max(0, math.ceil(0.95 * len(ordered)) - 1)])


def stats(values: list[int]) -> dict[str, float | int | None]:
    if not values:
        return {"n": 0, "sum": None, "mean": None, "median": None, "p95": None, "max": None}
    return {
        "n": len(values),
        "sum": sum(values),
        "mean": round(statistics.fmean(values), 3),
        "median": round(float(statistics.median(values)), 3),
        "p95": nearest_rank_p95(values),
        "max": max(values),
    }


def summarize(rows: list[dict[str, object]], mode: str | None) -> dict[str, object]:
    selected = [row for row in rows if mode is None or row["mode"] == mode]
    passed = [row for row in selected if row["current_status"] == "PASS"]
    count = lambda key, value: sum(row[key] == value for row in selected)
    elapsed_reg = [row for row in passed if row["elapsed_delta_ms"] is not None]
    move_reg = [row for row in passed if row["moves_delta"] is not None]

    def extreme(source: list[dict[str, object]], key: str, largest: bool) -> dict[str, object] | None:
        if not source:
            return None
        row = sorted(source, key=lambda item: item[key], reverse=largest)[0]
        return {"map": row["map"], "delta": row[key]}

    return {
        "attempted": len(selected),
        "passed": len(passed),
        "quality_wins": count("quality_outcome", "win"),
        "quality_ties": count("quality_outcome", "tie"),
        "quality_losses": count("quality_outcome", "loss"),
        "elapsed_aux_wins": count("elapsed_outcome_aux", "win"),
        "elapsed_aux_ties": count("elapsed_outcome_aux", "tie"),
        "elapsed_aux_losses": count("elapsed_outcome_aux", "loss"),
        "baseline_elapsed_all": stats([int(row["baseline_elapsed_ms"]) for row in selected]),
        "baseline_elapsed_pass_subset": stats([int(row["baseline_elapsed_ms"]) for row in passed]),
        "current_elapsed_pass_subset": stats([int(row["current_elapsed_ms"]) for row in passed]),
        "baseline_moves_pass_subset": stats([int(row["baseline_moves"]) for row in passed]),
        "current_moves_pass_subset": stats([int(row["current_moves"]) for row in passed]),
        "max_elapsed_regression_aux": extreme(elapsed_reg, "elapsed_delta_ms", True),
        "max_elapsed_improvement_aux": extreme(elapsed_reg, "elapsed_delta_ms", False),
        "max_move_regression": extreme(move_reg, "moves_delta", True),
        "max_move_improvement": extreme(move_reg, "moves_delta", False),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True, type=Path)
    parser.add_argument("--current", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--repeat-dir", action="append", default=[], type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    baseline = {idx: parse_log(args.baseline / f"{idx}.txt", idx) for idx in range(1, 21)}
    current = {idx: parse_log(args.current / f"{idx}.txt", idx) for idx in range(1, 21)}
    rows: list[dict[str, object]] = []

    for idx in range(1, 21):
        base = baseline[idx]
        cur = current[idx]
        elapsed_delta = cur.elapsed_ms - base.elapsed_ms if cur.elapsed_ms is not None and base.elapsed_ms is not None else None
        frames_delta = cur.frames - base.frames if cur.frames is not None and base.frames is not None else None
        moves_delta = cur.moves - base.moves if cur.moves is not None and base.moves is not None else None
        rows.append({
            "map": idx,
            "mode": cur.mode,
            "solve_ended": cur.solve_ended,
            "current_status": cur.status,
            "failure_reason": cur.reason,
            "baseline_elapsed_ms": base.elapsed_ms,
            "current_elapsed_ms": cur.elapsed_ms,
            "elapsed_delta_ms": elapsed_delta,
            "elapsed_delta_pct": round(pct(elapsed_delta, base.elapsed_ms), 3) if elapsed_delta is not None else None,
            "elapsed_strictly_comparable": False,
            "baseline_build_ms": base.build_ms,
            "current_build_ms": cur.build_ms,
            "baseline_core_ms": base.core_ms,
            "current_core_ms": cur.core_ms,
            "core_status": cur.core_status,
            "baseline_frames": base.frames,
            "current_frames": cur.frames,
            "frames_delta": frames_delta,
            "frames_delta_pct": round(pct(frames_delta, base.frames), 3) if frames_delta is not None else None,
            "baseline_moves": base.moves,
            "current_moves": cur.moves,
            "moves_delta": moves_delta,
            "moves_delta_pct": round(pct(moves_delta, base.moves), 3) if moves_delta is not None else None,
            "quality_outcome": outcome(cur, base, "moves"),
            "elapsed_outcome_aux": outcome(cur, base, "elapsed_ms"),
        })

    csv_path = args.output / "逐图对比.csv"
    with csv_path.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    summary = {
        "comparison_policy": {
            "baseline_repeats": 1,
            "strict_metrics": ["status", "frames", "moves"],
            "auxiliary_only": ["elapsed_ms", "build_ms", "core_ms"],
            "reason": "Different commits and link layouts execute solver code from cacheable SDRAM.",
        },
        "all_20": summarize(rows, None),
        "semantic_13": summarize(rows, "Semantic"),
        "classic_7": summarize(rows, "Classic"),
    }

    repeat_rows: list[dict[str, object]] = []
    repeat_dirs = [args.current, *args.repeat_dir]
    for idx in range(1, 21):
        runs = [parse_log(path / f"{idx}.txt", idx) for path in repeat_dirs if (path / f"{idx}.txt").exists()]
        values = [run.elapsed_ms for run in runs if run.elapsed_ms is not None]
        if len(values) < 2:
            continue
        mean = statistics.fmean(values)
        repeat_rows.append({
            "map": idx,
            "mode": runs[0].mode,
            "statuses": ";".join(run.status for run in runs),
            "elapsed_values_ms": ";".join(str(value) for value in values),
            "min_ms": min(values),
            "max_ms": max(values),
            "range_ms": max(values) - min(values),
            "range_pct_of_mean": round((max(values) - min(values)) * 100.0 / mean, 3),
        })
    if repeat_rows:
        with (args.output / "同固件重复.csv").open("w", encoding="utf-8-sig", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(repeat_rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(repeat_rows)
        summary["same_firmware_repeats"] = repeat_rows

    with (args.output / "汇总.json").open("w", encoding="utf-8", newline="\n") as handle:
        handle.write(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

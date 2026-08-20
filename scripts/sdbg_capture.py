#!/usr/bin/env python3
"""Capture a full SDBG map batch from the RT1064 FinSH shell."""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import re
import time
from collections import Counter
from pathlib import Path

import serial


ANSI_RE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
AI_CANONICAL_FORMAT = "delimited-v3"
REFERENCE_SCHEMA = "fast_solve-reference-v3"
MAP_ENTRY_RE = re.compile(
    r"\{\s*\"(?P<name>map_\d+)\"\s*,(?P<body>.*?)\n\s*\},",
    re.S,
)
STRING_LITERAL_RE = re.compile(r'"(?:\\.|[^"\\])*"')
SDBG_LIST_RE = re.compile(r"\[SDBG\]\s+Available maps:", re.I)
CAR_DEST_RE = re.compile(r"\bcar=\([^)]*\)->\((-?\d+),(-?\d+)\)")
CAR_MOVE_RE = re.compile(
    r"\bcar=\((-?\d+),(-?\d+)\)->\((-?\d+),(-?\d+)\)"
)
BOXES_RE = re.compile(r"\sboxes=(.*?)\s+bombs=")
ACTIVE_BOX_RE = re.compile(r"[^,\s]+@\((-?\d+),(-?\d+)\):on\b")
AI_HEADER_RE = re.compile(
    r"\[SDBG_AI\]\s+schema=v1.*?\bmap=(\d+):(\S+).*?\bsolved=(\d+)"
    r".*?\bframes=(\d+).*?\bmoves=(\d+).*?\btruncated=(\d+)",
    re.S,
)
AI_HEADER_V2_RE = re.compile(
    r"\[SDBG_AI\]\s+schema=v2.*?\bmap=(\d+):(\S+).*?\bsolved=(\d+)"
    r".*?\bframes=(\d+).*?\bmoves=(\d+).*?\btruncated=(\d+)"
    r".*?\bplanned_grid_distance=(\d+)",
    re.S,
)
AI_STEP_RE = re.compile(
    r"\[SDBG_AI\]\s+step=(\d+)/(\d+)\s+action=(\S+)\s+obj=(\S)\s+"
    r"move=(\S+)\s+car=\((-?\d+),(-?\d+)\)->\((-?\d+),(-?\d+)\)"
)
PUSHED_OBJECT_MOVE_RE = re.compile(
    r"\bobj_move=(\S):\((-?\d+),(-?\d+)\)->\((-?\d+),(-?\d+)\)"
)
BOX_TOKEN_RE = re.compile(
    r"([^,\s])@\((-?\d+),(-?\d+)\):(on|done):v(\d+):r([^,\s])"
)
BOMB_TOKEN_RE = re.compile(r"\*@\((-?\d+),(-?\d+)\)")
PUSH_DELTA_RE = re.compile(
    r"(?:box:[^:;]+|bomb):\((-?\d+),(-?\d+)\)->\((-?\d+),(-?\d+)\)"
)
BOX_PUSH_DELTA_RE = re.compile(
    r"box:([^:;]+):\((-?\d+),(-?\d+)\)->\((-?\d+),(-?\d+)\):"
    r"(on|done)->(on|done)"
)
TARGET_TOKEN_RE = re.compile(
    r"([^,\s])@\((-?\d+),(-?\d+)\):v(\d+):r([^,\s])"
)
MAP_SIZE_RE = re.compile(r"^\s*Size\s*:\s*(\d+)\s*x\s*(\d+)\s*$", re.I | re.M)
GRID_DELTA_RE = re.compile(
    r"(?:^|,)\((-?\d+),(-?\d+)\)([^,;])>([^,;])"
)
REPLAY_INVARIANT_MARKER = "replay_invariant"


def map_registry_metadata(path: Path) -> dict[str, object]:
    """Decode map literals so a capture is tied to exact source bytes."""
    text = path.read_text(encoding="utf-8", errors="strict")
    entries: list[tuple[str, bytes]] = []
    for match in MAP_ENTRY_RE.finditer(text):
        literals = STRING_LITERAL_RE.findall(match.group("body"))
        if not literals:
            continue
        try:
            value = "".join(ast.literal_eval(literal) for literal in literals)
        except (SyntaxError, ValueError) as error:
            raise ValueError(f"{path}: invalid C string for {match.group('name')}: {error}") from error
        entries.append((match.group("name"), value.encode("utf-8")))
    if not entries:
        raise ValueError(f"{path}: no map_N string entries found")
    names = [name for name, _ in entries]
    if len(names) != len(set(names)):
        raise ValueError(f"{path}: duplicate map names in registry")
    map_digests: dict[str, str] = {}
    digest_parts: list[bytes] = []
    for name, value in entries:
        index = name.split("_", 1)[1]
        map_digests[index] = hashlib.sha256(value).hexdigest().upper()
        digest_parts.append(name.encode("ascii") + b"\0" + value)
    return {
        "map_count": len(entries),
        "map_digests": map_digests,
        "map_registry_sha256": hashlib.sha256(b"".join(digest_parts)).hexdigest().upper(),
    }


def _section(text: str, start: str, end: str) -> str:
    match = re.search(rf"\s{start}=(.*?)\s{end}=", text, re.S)
    return match.group(1) if match else ""


def _canonical_tokens(
    section: str, pattern: re.Pattern[str], token_format: str
) -> str:
    tokens = [token_format.format(*match.groups()) for match in pattern.finditer(section)]
    if tokens:
        return ",".join(tokens)
    return "none" if "none" in section else "invalid"


def canonicalize_ai_replay(text: str) -> str:
    v2_header = AI_HEADER_V2_RE.search(text)
    header = v2_header or AI_HEADER_RE.search(text)
    if not header:
        return ""
    schema = "v2" if v2_header else "v1"
    distance_field = (
        f" planned_grid_distance={header.group(7)}" if v2_header else ""
    )
    lines = [
        f"[SDBG_AI] schema={schema} "
        f"map={header.group(1)}:{header.group(2)} solved={header.group(3)} "
        f"frames={header.group(4)} moves={header.group(5)} "
        f"truncated={header.group(6)}{distance_field}"
    ]
    steps = list(AI_STEP_RE.finditer(text))
    for index, step in enumerate(steps):
        chunk_end = steps[index + 1].start() if index + 1 < len(steps) else len(text)
        chunk = text[step.start():chunk_end]
        boxes = _canonical_tokens(
            _section(chunk, "boxes", "bombs"),
            BOX_TOKEN_RE,
            "{}@({},{}):{}:v{}:r{}",
        )
        bombs = _canonical_tokens(
            _section(chunk, "bombs", "targets"), BOMB_TOKEN_RE, "*@({},{})"
        )
        targets_match = re.search(r"\stargets=(.*?)\sstatus=", chunk, re.S)
        targets = _canonical_tokens(
            targets_match.group(1) if targets_match else "",
            TARGET_TOKEN_RE,
            "{}@({},{}):v{}:r{}",
        )
        lines.append(
            "[SDBG_AI] "
            f"step={step.group(1)}/{step.group(2)} action={step.group(3)} "
            f"obj={step.group(4)} move={step.group(5)} "
            f"car=({step.group(6)},{step.group(7)})->"
            f"({step.group(8)},{step.group(9)}) "
            f"boxes={boxes} bombs={bombs} targets={targets}"
        )
    return "\n".join(lines)


def canonical_ai_is_complete(replay: str) -> bool:
    lines = replay.splitlines()
    if not lines or any("invalid" in line for line in lines):
        return False
    header = AI_HEADER_V2_RE.search(lines[0]) or AI_HEADER_RE.search(lines[0])
    if not header:
        return False
    solved = int(header.group(3))
    frame_count = int(header.group(4))
    move_count = int(header.group(5))
    truncated = int(header.group(6))
    if solved != 1 or truncated != 0 or frame_count <= 0:
        return False
    if move_count != frame_count - 1 or len(lines) - 1 != frame_count:
        return False

    expected_total = frame_count - 1
    for expected_step, line in enumerate(lines[1:]):
        step = AI_STEP_RE.search(line)
        if not step:
            return False
        if int(step.group(1)) != expected_step or int(step.group(2)) != expected_total:
            return False
    return True


def count_car_box_overlaps(ai_lines: list[str]) -> int:
    overlaps = 0
    for line in ai_lines:
        car_match = CAR_DEST_RE.search(line)
        boxes_match = BOXES_RE.search(line)
        if not car_match or not boxes_match:
            continue
        car = (int(car_match.group(1)), int(car_match.group(2)))
        active_boxes = {
            (int(match.group(1)), int(match.group(2)))
            for match in ACTIVE_BOX_RE.finditer(boxes_match.group(1))
        }
        if car in active_boxes:
            overlaps += 1
    return overlaps


def total_vehicle_grid_distance(ai_lines: list[str]) -> int:
    v2_header = AI_HEADER_V2_RE.search("\n".join(ai_lines))
    if v2_header:
        return int(v2_header.group(7))

    total = 0
    for line in ai_lines:
        match = CAR_MOVE_RE.search(line)
        if not match:
            continue
        start_row, start_col, end_row, end_col = map(int, match.groups())
        total += abs(end_row - start_row) + abs(end_col - start_col)
    return total


def vehicle_direction_changes(ai_lines: list[str]) -> int:
    changes = 0
    previous_direction: tuple[int, int] | None = None
    for line in ai_lines:
        match = CAR_MOVE_RE.search(line)
        if not match:
            continue
        start_row, start_col, end_row, end_col = map(int, match.groups())
        delta_row = end_row - start_row
        delta_col = end_col - start_col
        direction = (
            (delta_row > 0) - (delta_row < 0),
            (delta_col > 0) - (delta_col < 0),
        )
        if direction == (0, 0):
            continue
        if previous_direction is not None and direction != previous_direction:
            changes += 1
        previous_direction = direction
    return changes


def vehicle_grid_distance_source(ai_lines: list[str]) -> str:
    return (
        "solver_plan_v2"
        if AI_HEADER_V2_RE.search("\n".join(ai_lines))
        else "endpoint_fallback"
    )


def parse_map_dimensions(text: str) -> tuple[int, int] | None:
    match = MAP_SIZE_RE.search(text)
    if not match:
        return None
    rows, cols = int(match.group(1)), int(match.group(2))
    return (rows, cols) if rows > 0 and cols > 0 else None


def _parse_box_states(section: str) -> Counter[tuple[int, int, str]] | None:
    matches = list(BOX_TOKEN_RE.finditer(section))
    if not matches:
        return Counter() if "none" in section else None
    return Counter(
        (int(match.group(2)), int(match.group(3)), match.group(4))
        for match in matches
    )


def _parse_box_verified_states(
    section: str,
) -> dict[tuple[str, int, int], int] | None:
    matches = list(BOX_TOKEN_RE.finditer(section))
    if not matches:
        return {} if "none" in section else None
    return {
        (match.group(1), int(match.group(2)), int(match.group(3))):
        int(match.group(5))
        for match in matches
    }


def _parse_target_verified_states(
    section: str,
) -> dict[tuple[str, int, int], int] | None:
    matches = list(TARGET_TOKEN_RE.finditer(section))
    if not matches:
        return {} if "none" in section else None
    return {
        (match.group(1), int(match.group(2)), int(match.group(3))):
        int(match.group(4))
        for match in matches
    }


def _semantic_verification_transitions(
    previous: dict[tuple[str, int, int], int] | None,
    current: dict[tuple[str, int, int], int] | None,
) -> list[tuple[str, int, int]]:
    if previous is None or current is None:
        return []
    return [
        key
        for key, verified in current.items()
        if verified != 0 and previous.get(key) == 0
    ]


def _parse_bomb_states(section: str) -> Counter[tuple[int, int]] | None:
    matches = list(BOMB_TOKEN_RE.finditer(section))
    if not matches:
        return Counter() if "none" in section else None
    return Counter(
        (int(match.group(1)), int(match.group(2))) for match in matches
    )


def _changed_object_count(previous: Counter, current: Counter) -> int:
    removed = sum((previous - current).values())
    added = sum((current - previous).values())
    return max(removed, added)


def _is_straight_multi_push_frame(
    frame: dict[str, object], object_changes: int, has_observation: bool
) -> bool:
    if has_observation or frame.get("action") not in ("PUSH_BOX", "PUSH_BOMB"):
        return False
    car_from = frame.get("car_from")
    car_to = frame.get("car_to")
    delta = frame.get("delta")
    if not isinstance(car_from, tuple) or not isinstance(car_to, tuple):
        return False
    if not isinstance(delta, str):
        return False
    car_dr = car_to[0] - car_from[0]
    car_dc = car_to[1] - car_from[1]
    if (car_dr == 0) == (car_dc == 0):
        return False
    push_deltas = list(PUSH_DELTA_RE.finditer(delta))
    if len(push_deltas) != object_changes:
        return False
    for match in push_deltas:
        from_row, from_col, to_row, to_col = map(int, match.groups())
        obj_dr = to_row - from_row
        obj_dc = to_col - from_col
        if car_dr:
            if from_col != car_from[1] or to_col != car_from[1] or obj_dc != 0:
                return False
            if obj_dr == 0 or (obj_dr > 0) != (car_dr > 0):
                return False
        else:
            if from_row != car_from[0] or to_row != car_from[0] or obj_dr != 0:
                return False
            if obj_dc == 0 or (obj_dc > 0) != (car_dc > 0):
                return False
    return True


def _grid_deltas(delta: str) -> list[tuple[int, int, str, str]]:
    grid = re.search(r"(?:^|;)grid:(.*?)(?:;|$)", delta)
    if not grid:
        return []
    return [
        (int(match.group(1)), int(match.group(2)), match.group(3), match.group(4))
        for match in GRID_DELTA_RE.finditer(grid.group(1))
    ]


def _axis_cells(
    start: tuple[int, int], end: tuple[int, int]
) -> list[tuple[int, int]]:
    dr = (end[0] > start[0]) - (end[0] < start[0])
    dc = (end[1] > start[1]) - (end[1] < start[1])
    if (dr == 0) == (dc == 0):
        return []
    distance = abs(end[0] - start[0]) + abs(end[1] - start[1])
    return [
        (start[0] + dr * step, start[1] + dc * step)
        for step in range(1, distance + 1)
    ]


def _parse_sdbg_wall_grid(text: str) -> list[list[bool]]:
    rows: list[list[bool]] = []
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        if len(stripped) < 3 or not stripped.startswith("#"):
            if rows:
                break
            continue
        if any(char not in "#-.$*^v<>ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789" for char in stripped):
            if rows:
                break
            continue
        rows.append([char == "#" for char in stripped])
    if not rows or any(len(row) != len(rows[0]) for row in rows):
        return []
    return rows


def _static_reverse_push_distances(
    walls: list[list[bool]], target: tuple[int, int]
) -> dict[tuple[int, int], int]:
    if not walls or not walls[0]:
        return {}
    rows = len(walls)
    cols = len(walls[0])
    if not (0 <= target[0] < rows and 0 <= target[1] < cols):
        return {}
    if walls[target[0]][target[1]]:
        return {}
    distances = {target: 0}
    queue = [target]
    head = 0
    while head < len(queue):
        current = queue[head]
        head += 1
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            predecessor = (current[0] - dr, current[1] - dc)
            support = (predecessor[0] - dr, predecessor[1] - dc)
            if not (
                0 <= predecessor[0] < rows and
                0 <= predecessor[1] < cols and
                0 <= support[0] < rows and
                0 <= support[1] < cols
            ):
                continue
            if walls[predecessor[0]][predecessor[1]]:
                continue
            if walls[support[0]][support[1]] or predecessor in distances:
                continue
            distances[predecessor] = distances[current] + 1
            queue.append(predecessor)
    return distances


def analyze_classic_route_quality(
    text: str, map_text: str = ""
) -> dict[str, object]:
    """Reconstruct per-box push histories and surface route-quality warnings."""
    steps = list(AI_STEP_RE.finditer(text))
    if not steps:
        return {
            "box_count": 0,
            "boxes": [],
            "direct_reversals": 0,
            "revisited_cells": 0,
            "nonmonotone_push_cells": 0,
            "static_push_excess_cells": 0,
            "interrupted_push_runs": 0,
            "intermediate_target_crossings": 0,
            "zero_approach_target_opportunities": 0,
            "deferred_zero_approach_target_opportunities": 0,
            "deferred_zero_approach_details": [],
            "tracking_errors": ["replay has no SDBG_AI steps"],
        }

    frames: list[dict[str, object]] = []
    for index, step in enumerate(steps):
        chunk_end = steps[index + 1].start() if index + 1 < len(steps) else len(text)
        chunk = text[step.start():chunk_end]
        boxes_section = _section(chunk, "boxes", "bombs")
        targets_match = re.search(r"\stargets=(.*?)\sstatus=", chunk, re.S)
        frames.append({
            "step": int(step.group(1)),
            "car_to": (int(step.group(8)), int(step.group(9))),
            "boxes": [
                {
                    "label": match.group(1),
                    "position": (int(match.group(2)), int(match.group(3))),
                    "state": match.group(4),
                }
                for match in BOX_TOKEN_RE.finditer(boxes_section)
            ],
            "bombs": {
                (int(match.group(1)), int(match.group(2)))
                for match in BOMB_TOKEN_RE.finditer(
                    _section(chunk, "bombs", "targets")
                )
            },
            "targets": {
                (int(match.group(2)), int(match.group(3)))
                for match in TARGET_TOKEN_RE.finditer(
                    targets_match.group(1) if targets_match else ""
                )
            },
            "box_moves": [
                {
                    "label": match.group(1),
                    "from": (int(match.group(2)), int(match.group(3))),
                    "to": (int(match.group(4)), int(match.group(5))),
                    "from_state": match.group(6),
                    "to_state": match.group(7),
                }
                for match in BOX_PUSH_DELTA_RE.finditer(
                    _section(chunk, "delta", "boxes")
                )
            ],
        })

    tracks: list[dict[str, object]] = []
    by_position: dict[tuple[int, int], int] = {}
    for box in frames[0]["boxes"]:
        position = box["position"]
        track_index = len(tracks)
        by_position[position] = track_index
        tracks.append({
            "track": track_index,
            "label": box["label"],
            "start": position,
            "final": position,
            "final_state": box["state"],
            "delivered_step": None,
            "pushes": [],
            "push_cells": [position],
            "direct_reversals": 0,
            "revisited_cells": 0,
            "nonmonotone_push_cells": 0,
            "static_push_lower_bound": None,
            "static_push_excess_cells": 0,
            "interrupted_push_runs": 0,
            "intermediate_target_crossings": 0,
        })

    tracking_errors: list[str] = []
    push_track_sequence: list[int] = []
    for frame in frames[1:]:
        for move in frame["box_moves"]:
            start = move["from"]
            end = move["to"]
            track_index = by_position.pop(start, None)
            if track_index is None:
                tracking_errors.append(
                    f"step {frame['step']}: no tracked box at {start}"
                )
                continue
            if end in by_position:
                tracking_errors.append(
                    f"step {frame['step']}: two tracked boxes end at {end}"
                )
            track = tracks[track_index]
            cells = _axis_cells(start, end)
            if not cells:
                tracking_errors.append(
                    f"step {frame['step']}: non-axis or zero box move {start}->{end}"
                )
                continue
            previous_pushes = track["pushes"]
            dr = (end[0] > start[0]) - (end[0] < start[0])
            dc = (end[1] > start[1]) - (end[1] < start[1])
            if previous_pushes:
                previous_direction = previous_pushes[-1]["direction"]
                if previous_direction == (-dr, -dc):
                    track["direct_reversals"] += 1
            seen = set(track["push_cells"])
            for cell in cells:
                if cell in seen:
                    track["revisited_cells"] += 1
                seen.add(cell)
                track["push_cells"].append(cell)
            track["pushes"].append({
                "step": frame["step"],
                "from": start,
                "to": end,
                "direction": (dr, dc),
                "distance": len(cells),
                "delivered": move["to_state"] == "done",
            })
            track["final"] = end
            track["final_state"] = move["to_state"]
            if move["to_state"] == "done":
                track["delivered_step"] = frame["step"]
            else:
                by_position[end] = track_index
            push_track_sequence.append(track_index)

    compact_sequence: list[int] = []
    for track_index in push_track_sequence:
        if not compact_sequence or compact_sequence[-1] != track_index:
            compact_sequence.append(track_index)
    run_counts = Counter(compact_sequence)

    initial_targets = frames[0]["targets"]
    walls = _parse_sdbg_wall_grid(map_text)
    topology_changed = bool(re.search(r"\baction=EXPLODE\b", text))
    for track in tracks:
        track_index = track["track"]
        track["interrupted_push_runs"] = max(0, run_counts[track_index] - 1)
        final = track["final"]
        cells = track["push_cells"]
        if track["final_state"] == "done":
            previous_distance = (
                abs(cells[0][0] - final[0]) + abs(cells[0][1] - final[1])
            )
            for cell in cells[1:]:
                distance = abs(cell[0] - final[0]) + abs(cell[1] - final[1])
                if distance > previous_distance:
                    track["nonmonotone_push_cells"] += 1
                previous_distance = distance
            track["intermediate_target_crossings"] = sum(
                cell in initial_targets and cell != final for cell in cells[1:]
            )
            if walls and not topology_changed:
                lower_bound = _static_reverse_push_distances(
                    walls, final
                ).get(track["start"])
                track["static_push_lower_bound"] = lower_bound
                if lower_bound is not None:
                    track["static_push_excess_cells"] = max(
                        0, len(cells) - 1 - lower_bound
                    )

    zero_approach_opportunities = 0
    deferred_details: list[dict[str, object]] = []
    for index, frame in enumerate(frames[:-1]):
        car = frame["car_to"]
        active_boxes = {
            box["position"] for box in frame["boxes"] if box["state"] == "on"
        }
        occupied = {box["position"] for box in frame["boxes"]} | frame["bombs"]
        for box in sorted(active_boxes):
            dr = (box[0] > car[0]) - (box[0] < car[0])
            dc = (box[1] > car[1]) - (box[1] < car[1])
            if abs(box[0] - car[0]) + abs(box[1] - car[1]) != 1:
                continue
            destination = (box[0] + dr, box[1] + dc)
            if destination not in frame["targets"] or destination in occupied:
                continue
            zero_approach_opportunities += 1
            taken = any(
                move["from"] == box and move["to"] == destination and
                move["to_state"] == "done"
                for move in frames[index + 1]["box_moves"]
            )
            if not taken:
                deferred_details.append({
                    "step": frame["step"],
                    "car": car,
                    "box": box,
                    "target": destination,
                })

    totals = {
        key: sum(int(track[key]) for track in tracks)
        for key in (
            "direct_reversals",
            "revisited_cells",
            "nonmonotone_push_cells",
            "static_push_excess_cells",
            "interrupted_push_runs",
            "intermediate_target_crossings",
        )
    }
    return {
        "box_count": len(tracks),
        "boxes": tracks,
        **totals,
        "zero_approach_target_opportunities": zero_approach_opportunities,
        "deferred_zero_approach_target_opportunities": len(deferred_details),
        "deferred_zero_approach_details": deferred_details,
        "tracking_errors": tracking_errors,
    }


def analyze_replay_invariants(
    text: str, map_dimensions: tuple[int, int] | None = None
) -> dict[str, object]:
    steps = list(AI_STEP_RE.finditer(text))
    frames: list[dict[str, object]] = []
    for index, step in enumerate(steps):
        chunk_end = steps[index + 1].start() if index + 1 < len(steps) else len(text)
        chunk = text[step.start():chunk_end]
        boxes_section = _section(chunk, "boxes", "bombs")
        targets_section = _section(chunk, "targets", "status")
        object_move = PUSHED_OBJECT_MOVE_RE.search(chunk)
        frames.append(
            {
                "step": int(step.group(1)),
                "total": int(step.group(2)),
                "action": step.group(3),
                "obj": step.group(4),
                "move": step.group(5),
                "car_from": (int(step.group(6)), int(step.group(7))),
                "car_to": (int(step.group(8)), int(step.group(9))),
                "object_from": (
                    (int(object_move.group(2)), int(object_move.group(3)))
                    if object_move else None
                ),
                "object_to": (
                    (int(object_move.group(4)), int(object_move.group(5)))
                    if object_move else None
                ),
                "boxes": _parse_box_states(boxes_section),
                "box_verified": _parse_box_verified_states(boxes_section),
                "bombs": _parse_bomb_states(_section(chunk, "bombs", "targets")),
                "target_verified": _parse_target_verified_states(targets_section),
                "delta": _section(chunk, "delta", "boxes"),
            }
        )

    violations: list[str] = []
    pushed_object_change_frames = 0
    multi_object_change_frames = 0
    explode_frames = 0
    invalid_explode_frames = 0
    wall_delta_frames = 0
    invalid_wall_delta_frames = 0
    max_pushed_objects_changed = 0
    discontinuous_vehicle_frames = 0
    semantic_verification_transitions = 0
    multi_semantic_verification_frames = 0
    invalid_semantic_verifications = 0
    split_same_direction_push_runs = 0

    previous_push: tuple[int, str] | None = None
    straight_direction = ""
    previous_frame: dict[str, object] | None = None
    for frame in frames:
        has_observation = False
        if previous_frame is not None:
            has_observation = bool(
                _semantic_verification_transitions(
                    previous_frame["box_verified"], frame["box_verified"]
                )
                or _semantic_verification_transitions(
                    previous_frame["target_verified"], frame["target_verified"]
                )
            )
        if has_observation:
            previous_push = None
            straight_direction = ""

        action = frame["action"]
        move = frame["move"]
        direction = move[0] if isinstance(move, str) and move else ""
        if action in ("PUSH_BOX", "PUSH_BOMB"):
            obj = frame["obj"]
            if straight_direction and direction != straight_direction:
                previous_push = None
            if (
                previous_push is not None
                and previous_push[1] == direction
                and direction in "UDLR"
            ):
                split_same_direction_push_runs += 1
            previous_push = (frame["step"], direction)
            straight_direction = direction
        elif action == "MOVE" and direction in "UDLR":
            if straight_direction and direction != straight_direction:
                previous_push = None
            straight_direction = direction
        elif action == "EXPLODE":
            previous_push = None
            straight_direction = ""
        elif action not in ("WAIT", "INIT"):
            previous_push = None
            straight_direction = ""
        previous_frame = frame

    for previous, current in zip(frames, frames[1:]):
        step = current["step"]
        previous_boxes = previous["boxes"]
        current_boxes = current["boxes"]
        previous_bombs = previous["bombs"]
        current_bombs = current["bombs"]
        delta = current["delta"]
        wall_deltas = _grid_deltas(delta) if isinstance(delta, str) else []

        box_verifications = _semantic_verification_transitions(
            previous["box_verified"], current["box_verified"]
        )
        target_verifications = _semantic_verification_transitions(
            previous["target_verified"], current["target_verified"]
        )
        frame_verifications = [
            ("box", *item) for item in box_verifications
        ] + [
            ("target", *item) for item in target_verifications
        ]
        semantic_verification_transitions += len(frame_verifications)
        if len(frame_verifications) > 1:
            multi_semantic_verification_frames += 1
            violations.append(
                f"step {step}: verified {len(frame_verifications)} semantic objects"
            )
        car_from = current["car_from"]
        car_to = current["car_to"]
        for kind, label, row, col in frame_verifications:
            if any(
                abs(car_row - row) + abs(car_col - col) == 1
                for car_row, car_col in (car_from, car_to)
            ):
                continue
            invalid_semantic_verifications += 1
            car_trace = (
                f"{car_from}" if car_from == car_to else f"{car_from}->{car_to}"
            )
            violations.append(
                f"step {step}: {kind} {label}@({row},{col}) verified from "
                f"car {car_trace}, expected an endpoint at Manhattan distance 1"
            )

        if previous["car_to"] != current["car_from"]:
            discontinuous_vehicle_frames += 1
            violations.append(
                f"step {step}: vehicle trace discontinuity "
                f"{previous['car_to']}->{current['car_from']}"
            )

        object_changes: int | None = None
        if (
            isinstance(previous_boxes, Counter)
            and isinstance(current_boxes, Counter)
            and isinstance(previous_bombs, Counter)
            and isinstance(current_bombs, Counter)
        ):
            object_changes = _changed_object_count(
                previous_boxes, current_boxes
            ) + _changed_object_count(previous_bombs, current_bombs)
            max_pushed_objects_changed = max(
                max_pushed_objects_changed, object_changes
            )
            if object_changes:
                pushed_object_change_frames += 1
            if object_changes > 1:
                if not _is_straight_multi_push_frame(
                    current, object_changes, bool(frame_verifications)
                ):
                    multi_object_change_frames += 1
                    violations.append(
                        f"step {step}: changed {object_changes} pushed objects"
                    )

        bomb_count_decreased = (
            isinstance(previous_bombs, Counter)
            and isinstance(current_bombs, Counter)
            and sum(current_bombs.values()) < sum(previous_bombs.values())
        )
        is_explosion = (
            current["action"] == "EXPLODE"
            or bomb_count_decreased
            or bool(wall_deltas)
        )
        if is_explosion:
            explode_frames += 1
            explode_violations_before = len(violations)
            if isinstance(previous_bombs, Counter) and isinstance(current_bombs, Counter):
                previous_count = sum(previous_bombs.values())
                current_count = sum(current_bombs.values())
                if previous_count - current_count != 1:
                    violations.append(
                        f"step {step}: explosion bomb count {previous_count}->{current_count}, "
                        "expected exactly one consumed"
                    )
            if isinstance(previous_boxes, Counter) and isinstance(current_boxes, Counter):
                previous_active = Counter(
                    (row, col)
                    for (row, col, state), count in previous_boxes.items()
                    for _ in range(count)
                    if state == "on"
                )
                current_active = Counter(
                    (row, col)
                    for (row, col, state), count in current_boxes.items()
                    for _ in range(count)
                    if state == "on"
                )
                if previous_active - current_active:
                    violations.append(f"step {step}: explosion changed active box state")
            if len(violations) > explode_violations_before:
                invalid_explode_frames += 1

        if wall_deltas:
            wall_delta_frames += 1
            wall_violations_before = len(violations)
            if map_dimensions is None:
                violations.append(
                    f"step {step}: map dimensions unavailable for wall boundary validation"
                )
            for row, col, before, after in wall_deltas:
                if (before, after) != ("#", "-"):
                    violations.append(
                        f"step {step}: wall delta ({row},{col}) {before}>{after} "
                        "is not a removal"
                    )
                if map_dimensions is not None:
                    rows, cols = map_dimensions
                    if not (0 <= row < rows and 0 <= col < cols):
                        violations.append(
                            f"step {step}: wall delta ({row},{col}) is outside map bounds"
                        )
                    elif row in (0, rows - 1) or col in (0, cols - 1):
                        violations.append(
                            f"step {step}: wall removal ({row},{col}) touches outer border"
                        )
            if len(violations) > wall_violations_before:
                invalid_wall_delta_frames += 1

    semantic_pair_count: int | None = None
    semantic_observation_upper_bound: int | None = None
    if frames:
        initial_boxes = frames[0]["box_verified"]
        initial_targets = frames[0]["target_verified"]
        if (
            isinstance(initial_boxes, dict)
            and isinstance(initial_targets, dict)
            and len(initial_boxes) > 0
            and len(initial_boxes) == len(initial_targets)
            and all("A" <= label <= "J" for label, _, _ in initial_boxes)
            and all("0" <= label <= "9" for label, _, _ in initial_targets)
        ):
            semantic_pair_count = len(initial_boxes)
            semantic_observation_upper_bound = 2 * semantic_pair_count - 1
            if semantic_verification_transitions > semantic_observation_upper_bound:
                violations.append(
                    "semantic camera observations "
                    f"{semantic_verification_transitions} exceeds 2n-1 bound "
                    f"{semantic_observation_upper_bound}"
                )

    return {
        "frames_checked": max(0, len(frames) - 1),
        "pushed_object_change_frames": pushed_object_change_frames,
        "multi_object_change_frames": multi_object_change_frames,
        "max_pushed_objects_changed": max_pushed_objects_changed,
        "explode_frames": explode_frames,
        "invalid_explode_frames": invalid_explode_frames,
        "wall_delta_frames": wall_delta_frames,
        "invalid_wall_delta_frames": invalid_wall_delta_frames,
        "discontinuous_vehicle_frames": discontinuous_vehicle_frames,
        "semantic_pair_count": semantic_pair_count,
        "semantic_observation_upper_bound": semantic_observation_upper_bound,
        "semantic_verification_transitions": semantic_verification_transitions,
        "multi_semantic_verification_frames": multi_semantic_verification_frames,
        "invalid_semantic_verifications": invalid_semantic_verifications,
        "split_same_direction_push_runs": split_same_direction_push_runs,
        "violations": violations,
    }


def replay_invariant_markers(report: dict[str, object]) -> list[str]:
    violations = report.get("violations")
    return [REPLAY_INVARIANT_MARKER] if isinstance(violations, list) and violations else []


def count_active_boxes_in_final_frame(ai_lines: list[str]) -> int | None:
    final_step = next((line for line in reversed(ai_lines) if " step=" in line), "")
    boxes_match = BOXES_RE.search(final_step)
    if not boxes_match:
        return None
    return len(re.findall(r":on(?::|,|$)", boxes_match.group(1)))


def find_abnormal_markers(text: str) -> list[str]:
    checks = [
        ("#FATAL#", re.compile(r"#FATAL#|\bfatal\b", re.I)),
        ("stuck", re.compile(r"#STUCK#|\bstuck\b", re.I)),
        ("abort", re.compile(r"#ABORT#|\babort(?:ed)?\b", re.I)),
        ("assertion", re.compile(r"\bassertion\b", re.I)),
    ]
    return [label for label, pattern in checks if pattern.search(text)]


def parse_indices(spec: str, count: int) -> list[int]:
    if not spec:
        return list(range(count))
    result: list[int] = []
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            start_text, end_text = part.split("-", 1)
            start, end = int(start_text), int(end_text)
            result.extend(range(start, end + 1))
        else:
            result.append(int(part))
    return result


class FinshSerial:
    def __init__(self, port: str, baud: int) -> None:
        self.serial = serial.Serial(port, baud, timeout=0.1)

    def close(self) -> None:
        self.serial.close()

    def drain(self, quiet_seconds: float = 0.25) -> str:
        chunks: list[bytes] = []
        quiet_since = time.monotonic()
        while time.monotonic() - quiet_since < quiet_seconds:
            data = self.serial.read(self.serial.in_waiting or 1)
            if data:
                chunks.append(data)
                quiet_since = time.monotonic()
        return b"".join(chunks).decode("utf-8", errors="replace")

    def run(
        self,
        command: str,
        expected: re.Pattern[str],
        timeout: float,
        settle_seconds: float = 0.3,
    ) -> tuple[str, bool]:
        self.drain(0.1)
        self.serial.write((command + "\r\n").encode("ascii"))
        self.serial.flush()
        chunks: list[bytes] = []
        deadline = time.monotonic() + timeout
        matched_at: float | None = None

        while time.monotonic() < deadline:
            data = self.serial.read(self.serial.in_waiting or 1)
            if data:
                chunks.append(data)
                text = b"".join(chunks).decode("utf-8", errors="replace")
                if expected.search(text):
                    matched_at = time.monotonic()
            elif matched_at is not None and time.monotonic() - matched_at >= settle_seconds:
                break

        text = b"".join(chunks).decode("utf-8", errors="replace")
        return ANSI_RE.sub("", text), expected.search(text) is not None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--count", type=int, default=47)
    parser.add_argument("--indices", default="")
    parser.add_argument("--load-timeout", type=float, default=8.0)
    parser.add_argument("--solve-timeout", type=float, default=90.0)
    parser.add_argument("--capture-ai", action="store_true")
    parser.add_argument(
        "--mode", choices=("Classic", "Semantic", "Bomb"), default="Semantic"
    )
    parser.add_argument("--blast-radius", type=int, default=1)
    parser.add_argument(
        "--map-source", type=Path, default=Path("Project/CODE/maps.h")
    )
    parser.add_argument("--commit")
    parser.add_argument("--tree")
    parser.add_argument("--config-sha256")
    parser.add_argument("--axf-sha256")
    return parser


def main() -> int:
    args = build_parser().parse_args()

    reference_v3: dict[str, object] | None = None
    if args.capture_ai:
        missing_identity = [
            name
            for name, value in (
                ("--commit", args.commit),
                ("--tree", args.tree),
                ("--config-sha256", args.config_sha256),
                ("--axf-sha256", args.axf_sha256),
            )
            if not value
        ]
        if missing_identity:
            print(
                "FAIL: --capture-ai requires reference identity: "
                + ", ".join(missing_identity)
            )
            return 2
        try:
            registry = map_registry_metadata(args.map_source)
        except (OSError, ValueError) as error:
            print(f"FAIL: {error}")
            return 2
        reference_v3 = {
            "schema": REFERENCE_SCHEMA,
            **registry,
            "mode": args.mode,
            "blast_radius": args.blast_radius,
            "solver_commit": args.commit,
            "solver_tree": args.tree,
            "config_sha256": args.config_sha256.upper(),
            "axf_sha256": args.axf_sha256.upper(),
        }

    args.output.mkdir(parents=True, exist_ok=True)
    shell = FinshSerial(args.port, args.baud)
    summary: dict[str, object] = {
        "port": args.port,
        "baud": args.baud,
        "ai_canonical_format": AI_CANONICAL_FORMAT if args.capture_ai else None,
        "reference_v3": reference_v3,
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "maps": [],
    }

    try:
        shell.serial.write(b"\r\n")
        shell.serial.flush()
        time.sleep(0.3)
        startup = shell.drain(0.5)

        preflight_parts = [startup]
        preflight_ok = True
        checks = [
            ("", re.compile(r"msh\s*>"), 3.0),
            ("list_memheap", re.compile(r"memheap|available size", re.I), 5.0),
            ("list_thread", re.compile(r"tshell", re.I), 5.0),
            ("sdbg_list", SDBG_LIST_RE, 8.0),
        ]
        for command, expected, timeout in checks:
            text, ok = shell.run(command, expected, timeout)
            preflight_parts.append(text)
            preflight_ok = preflight_ok and ok
        (args.output / "板端前置验证.log").write_text(
            "".join(preflight_parts), encoding="utf-8"
        )
        summary["preflight_ok"] = preflight_ok
        if not preflight_ok:
            (args.output / "捕获汇总.json").write_text(
                json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            return 2

        load_expected = re.compile(r"Map\s+map_\d+\s+loaded|auto-detected mode", re.I)
        solve_expected = re.compile(r"Solve ended")
        info_expected = re.compile(r"Solver Debug Info", re.I)
        ai_expected = re.compile(r"\[SDBG_AI\]\s+schema=v[12]")
        mode_ids = {"Classic": 0, "Semantic": 1, "Bomb": 2}
        mode_expected = re.compile(
            rf"Game Mode set to:\s*{re.escape(args.mode)}\s*\({mode_ids[args.mode]}\)",
            re.I,
        )
        for index in parse_indices(args.indices, args.count):
            started = time.monotonic()
            load_text, load_ok = shell.run(
                f"sdbg_load {index}", load_expected, args.load_timeout
            )
            mode_text = ""
            mode_ok = False
            if load_ok:
                mode_text, mode_ok = shell.run(
                    f"semantic_set_mode {mode_ids[args.mode]}",
                    mode_expected,
                    5.0,
                )
            solve_text = ""
            solve_ok = False
            info_text = ""
            info_ok = False
            ai_text = ""
            ai_ok = False
            if load_ok and mode_ok:
                solve_text, solve_ok = shell.run(
                    "sdbg_solve", solve_expected, args.solve_timeout, settle_seconds=0.5
                )
            if solve_ok:
                info_text, info_ok = shell.run(
                    "sdbg_info", info_expected, 8.0, settle_seconds=0.4
                )
                if args.capture_ai:
                    ai_text, ai_ok = shell.run(
                        "sdbg_ai all", ai_expected, 20.0, settle_seconds=1.0
                    )
            raw = load_text + mode_text + solve_text + info_text
            (args.output / f"{index + 1}.txt").write_text(raw, encoding="utf-8")
            if args.capture_ai:
                (args.output / f"{index + 1}.ai.txt").write_text(
                    ai_text, encoding="utf-8"
                )
            elapsed_match = re.search(r"TOTAL elapsed_ms=(\d+)", raw)
            moves_match = re.search(r"Replay frames:\s*(\d+),\s*moves:\s*(\d+)", raw)
            solved_match = re.search(r"Solved\s*:\s*(YES|NO)", raw, re.I)
            active_boxes = len(re.findall(r"^\s+\[[^\]]+\].*\bactive\s*$", info_text, re.M))
            ai_replay = canonicalize_ai_replay(ai_text)
            ai_lines = ai_replay.splitlines()
            ai_canonical_ok = canonical_ai_is_complete(ai_replay)
            ai_header = AI_HEADER_V2_RE.search(ai_text) or AI_HEADER_RE.search(ai_text)
            ai_map_index = int(ai_header.group(1)) if ai_header else None
            map_dimensions = parse_map_dimensions(info_text)
            replay_invariants = analyze_replay_invariants(ai_text, map_dimensions)
            route_quality = analyze_classic_route_quality(ai_text, load_text)
            abnormal_markers = find_abnormal_markers(raw + "\n" + ai_text)
            abnormal_markers.extend(replay_invariant_markers(replay_invariants))
            ai_active_boxes = count_active_boxes_in_final_frame(ai_lines)
            if ai_active_boxes is not None:
                active_boxes = ai_active_boxes
            item = {
                "index": index,
                "map_digest": (
                    reference_v3["map_digests"].get(str(index))
                    if reference_v3 is not None else None
                ),
                "mode": args.mode if reference_v3 is not None else None,
                "blast_radius": (
                    args.blast_radius if reference_v3 is not None else None
                ),
                "mode_ok": mode_ok,
                "load_ok": load_ok,
                "solve_ended": solve_ok,
                "info_ok": info_ok,
                "ai_ok": ai_ok if args.capture_ai else None,
                "ai_canonical_ok": ai_canonical_ok if args.capture_ai else None,
                "ai_map_index": ai_map_index if args.capture_ai else None,
                "ai_sha256": hashlib.sha256(ai_replay.encode("utf-8")).hexdigest().upper()
                if ai_replay else None,
                "solved": solved_match.group(1).upper() if solved_match else None,
                "active_boxes_final": active_boxes if info_ok else None,
                "wall_seconds": round(time.monotonic() - started, 3),
                "elapsed_ms": int(elapsed_match.group(1)) if elapsed_match else None,
                "frames": int(moves_match.group(1)) if moves_match else None,
                "moves": int(moves_match.group(2)) if moves_match else None,
                "abnormal_markers": abnormal_markers,
                "car_box_overlap_count": count_car_box_overlaps(ai_lines),
                "vehicle_grid_distance": total_vehicle_grid_distance(ai_lines)
                if args.capture_ai else None,
                "vehicle_direction_changes": vehicle_direction_changes(ai_lines)
                if args.capture_ai else None,
                "vehicle_grid_distance_source": vehicle_grid_distance_source(ai_lines)
                if args.capture_ai else None,
                "map_dimensions": {
                    "rows": map_dimensions[0],
                    "cols": map_dimensions[1],
                } if map_dimensions is not None else None,
                "replay_invariant_metrics": {
                    key: value
                    for key, value in replay_invariants.items()
                    if key != "violations"
                } if args.capture_ai else None,
                "replay_invariant_violations": replay_invariants["violations"]
                if args.capture_ai else None,
                "classic_route_quality": route_quality
                if args.capture_ai and args.mode == "Classic" else None,
            }
            summary["maps"].append(item)
            print(json.dumps(item, ensure_ascii=False), flush=True)

        postflight_parts: list[str] = []
        for command, expected, timeout in checks[1:]:
            text, _ = shell.run(command, expected, timeout)
            postflight_parts.append(text)
        (args.output / "板端结束复验.log").write_text(
            "".join(postflight_parts), encoding="utf-8"
        )
    finally:
        shell.close()

    summary["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    (args.output / "捕获汇总.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return 0 if all(
        item["mode_ok"] and item["solve_ended"] and item["solved"] == "YES" and
        item["active_boxes_final"] == 0 and
        not item["abnormal_markers"] and
        item["car_box_overlap_count"] == 0 and
        (not args.capture_ai or (item["ai_ok"] and item["ai_canonical_ok"]))
        for item in summary["maps"]
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())

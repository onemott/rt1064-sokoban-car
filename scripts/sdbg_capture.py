#!/usr/bin/env python3
"""Capture a full SDBG map batch from the RT1064 FinSH shell."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import time
from pathlib import Path

import serial


ANSI_RE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
AI_CANONICAL_FORMAT = "delimited-v2"
CAR_DEST_RE = re.compile(r"\bcar=\([^)]*\)->\((-?\d+),(-?\d+)\)")
BOXES_RE = re.compile(r"\sboxes=(.*?)\s+bombs=")
ACTIVE_BOX_RE = re.compile(r"[^,\s]+@\((-?\d+),(-?\d+)\):on\b")
AI_HEADER_RE = re.compile(
    r"\[SDBG_AI\]\s+schema=v1.*?\bmap=(\d+):(\S+).*?\bsolved=(\d+)"
    r".*?\bframes=(\d+).*?\bmoves=(\d+).*?\btruncated=(\d+)",
    re.S,
)
AI_STEP_RE = re.compile(
    r"\[SDBG_AI\]\s+step=(\d+)/(\d+)\s+action=(\S+)\s+obj=(\S)\s+"
    r"move=(\S+)\s+car=\((-?\d+),(-?\d+)\)->\((-?\d+),(-?\d+)\)"
)
BOX_TOKEN_RE = re.compile(
    r"([^,\s])@\((-?\d+),(-?\d+)\):(on|done):v(\d+):r([^,\s])"
)
BOMB_TOKEN_RE = re.compile(r"\*@\((-?\d+),(-?\d+)\)")
TARGET_TOKEN_RE = re.compile(
    r"([^,\s])@\((-?\d+),(-?\d+)\):v(\d+):r([^,\s])"
)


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
    header = AI_HEADER_RE.search(text)
    if not header:
        return ""
    lines = [
        "[SDBG_AI] schema=v1 "
        f"map={header.group(1)}:{header.group(2)} solved={header.group(3)} "
        f"frames={header.group(4)} moves={header.group(5)} truncated={header.group(6)}"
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
    frames_match = re.search(r"\bframes=(\d+)", lines[0])
    return bool(frames_match and len(lines) - 1 == int(frames_match.group(1)))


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
    return parser


def main() -> int:
    args = build_parser().parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    shell = FinshSerial(args.port, args.baud)
    summary: dict[str, object] = {
        "port": args.port,
        "baud": args.baud,
        "ai_canonical_format": AI_CANONICAL_FORMAT if args.capture_ai else None,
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
            ("sdbg_list", re.compile(r"map_46|47\s+maps", re.I), 8.0),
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
        ai_expected = re.compile(r"\[SDBG_AI\]\s+schema=v1")
        for index in parse_indices(args.indices, args.count):
            started = time.monotonic()
            load_text, load_ok = shell.run(
                f"sdbg_load {index}", load_expected, args.load_timeout
            )
            solve_text = ""
            solve_ok = False
            info_text = ""
            info_ok = False
            ai_text = ""
            ai_ok = False
            if load_ok:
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
            raw = load_text + solve_text + info_text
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
            ai_active_boxes = count_active_boxes_in_final_frame(ai_lines)
            if ai_active_boxes is not None:
                active_boxes = ai_active_boxes
            item = {
                "index": index,
                "load_ok": load_ok,
                "solve_ended": solve_ok,
                "info_ok": info_ok,
                "ai_ok": ai_ok if args.capture_ai else None,
                "ai_canonical_ok": ai_canonical_ok if args.capture_ai else None,
                "ai_sha256": hashlib.sha256(ai_replay.encode("utf-8")).hexdigest().upper()
                if ai_replay else None,
                "solved": solved_match.group(1).upper() if solved_match else None,
                "active_boxes_final": active_boxes if info_ok else None,
                "wall_seconds": round(time.monotonic() - started, 3),
                "elapsed_ms": int(elapsed_match.group(1)) if elapsed_match else None,
                "frames": int(moves_match.group(1)) if moves_match else None,
                "moves": int(moves_match.group(2)) if moves_match else None,
                "abnormal_markers": find_abnormal_markers(raw + "\n" + ai_text),
                "car_box_overlap_count": count_car_box_overlaps(ai_lines),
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
        item["solve_ended"] and item["solved"] == "YES" and
        item["active_boxes_final"] == 0 and
        not item["abnormal_markers"] and
        item["car_box_overlap_count"] == 0 and
        (not args.capture_ai or (item["ai_ok"] and item["ai_canonical_ok"]))
        for item in summary["maps"]
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())

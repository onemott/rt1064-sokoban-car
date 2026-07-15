import re
import unittest
from pathlib import Path

from scripts import sdbg_capture
from scripts import verify_fast_solve


BASELINE_HASHES = {
    "1": "A" * 64,
    "2": "B" * 64,
    "9": "C" * 64,
    "11": "D" * 64,
    "24": "E" * 64,
}


def make_record(index, elapsed_ms, frames, moves, ai_sha256):
    return {
        "index": index,
        "load_ok": True,
        "solve_ended": True,
        "info_ok": True,
        "ai_ok": True,
        "ai_canonical_ok": True,
        "ai_sha256": ai_sha256,
        "solved": "YES",
        "active_boxes_final": 0,
        "elapsed_ms": elapsed_ms,
        "frames": frames,
        "moves": moves,
        "abnormal_markers": [],
        "car_box_overlap_count": 0,
    }


def passing_records():
    return [
        make_record(1, 490, 74, 73, BASELINE_HASHES["1"]),
        make_record(2, 460, 64, 63, BASELINE_HASHES["2"]),
        make_record(9, 1049, 102, 101, BASELINE_HASHES["9"]),
        make_record(9, 1049, 102, 101, BASELINE_HASHES["9"]),
        make_record(11, 1069, 72, 71, BASELINE_HASHES["11"]),
        make_record(24, 458, 45, 44, BASELINE_HASHES["24"]),
    ]


class CaptureTests(unittest.TestCase):
    def test_fast_solve_build_enables_sdbg(self):
        maps_header = Path("Project/CODE/maps.h").read_text(
            encoding="utf-8", errors="replace"
        )
        match = re.search(r"^#define\s+SDBG_ENABLED\s+(\d+)", maps_header, re.M)
        self.assertIsNotNone(match)
        self.assertEqual(match.group(1), "1")

    def test_defaults_to_com12(self):
        args = sdbg_capture.build_parser().parse_args(["--output", "capture"])
        self.assertEqual(args.port, "COM12")

    def test_detects_active_box_at_car_destination(self):
        lines = [
            "[SDBG_AI] step=3/5 action=MOVE obj=- move=R1 "
            "car=(2,2)->(2,3) obj_move=none delivered=0 delta=none "
            "boxes=A@(2,3):on:v1:rA,B@(4,4):done:v1:rB "
            "bombs=none targets=none status=\"\""
        ]
        self.assertEqual(sdbg_capture.count_car_box_overlaps(lines), 1)

    def test_ignores_done_box_at_car_destination(self):
        lines = [
            "[SDBG_AI] step=3/5 action=PUSH_BOX obj=A move=R1 "
            "car=(2,2)->(2,3) obj_move=A:(2,3)->(2,4) delivered=1 "
            "delta=box:A:(2,3)->(2,4):on->done "
            "boxes=A@(2,3):done:v1:rA bombs=none targets=none status=\"\""
        ]
        self.assertEqual(sdbg_capture.count_car_box_overlaps(lines), 0)

    def test_detects_abnormal_solver_markers(self):
        markers = sdbg_capture.find_abnormal_markers(
            "Solve ended\n#FATAL# allocator assertion failed\n"
        )
        self.assertEqual(markers, ["#FATAL#", "assertion"])

    def test_canonical_ai_ignores_interleaved_background_log(self):
        clean = (
            "[SDBG_AI] schema=v1 coords=g0(row,col) map=1:map_1 solved=1 "
            "solving=0 frames=1 moves=0 idx=0 truncated=0\n"
            "[SDBG_AI] step=0/0 action=INIT obj=- move=S0 "
            "car=(6,1)->(6,1) obj_move=none delivered=0 delta=none "
            "boxes=A@(9,3):on:v1:rA bombs=*@(8,2) "
            "targets=0@(10,14):v1:r0 status=\"\"\n"
        )
        noisy = clean.replace(
            "delta=none",
            "delta[ALARM_DISPLAY] ready page=1 labels=1-14\nnone",
        )
        self.assertEqual(
            sdbg_capture.canonicalize_ai_replay(noisy),
            sdbg_capture.canonicalize_ai_replay(clean),
        )


class VerificationTests(unittest.TestCase):
    def test_accepts_exact_cold_start_results(self):
        self.assertEqual(
            verify_fast_solve.validate_records(passing_records(), BASELINE_HASHES),
            [],
        )

    def test_rejects_timing_drift(self):
        records = passing_records()
        records[0]["elapsed_ms"] = 491
        errors = verify_fast_solve.validate_records(records, BASELINE_HASHES)
        self.assertTrue(any("map_1" in error and "elapsed_ms" in error for error in errors))

    def test_accepts_faster_cold_start_results(self):
        records = passing_records()
        records[0]["elapsed_ms"] = 478
        records[1]["elapsed_ms"] = 447
        records[2]["elapsed_ms"] = 1042
        records[3]["elapsed_ms"] = 1016
        records[4]["elapsed_ms"] = 1037
        records[5]["elapsed_ms"] = 443
        self.assertEqual(
            verify_fast_solve.validate_records(records, BASELINE_HASHES),
            [],
        )

    def test_rejects_path_hash_drift(self):
        records = passing_records()
        records[1]["ai_sha256"] = "F" * 64
        errors = verify_fast_solve.validate_records(records, BASELINE_HASHES)
        self.assertTrue(any("map_2" in error and "ai_sha256" in error for error in errors))

    def test_rejects_overlap_and_abnormal_output(self):
        records = passing_records()
        records[4]["car_box_overlap_count"] = 1
        records[4]["abnormal_markers"] = ["stuck"]
        errors = verify_fast_solve.validate_records(records, BASELINE_HASHES)
        self.assertTrue(any("map_11" in error and "overlap" in error for error in errors))
        self.assertTrue(any("map_11" in error and "abnormal" in error for error in errors))

    def test_requires_two_identical_map9_runs(self):
        records = passing_records()[:-3] + passing_records()[-2:]
        errors = verify_fast_solve.validate_records(records, BASELINE_HASHES)
        self.assertTrue(any("map_9" in error and "2 runs" in error for error in errors))


if __name__ == "__main__":
    unittest.main()

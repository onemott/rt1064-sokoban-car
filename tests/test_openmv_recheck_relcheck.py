import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RELCHECK_C = ROOT / "Project" / "CODE" / "openmv_recheck_relcheck.c"
RELCHECK_H = ROOT / "Project" / "CODE" / "openmv_recheck_relcheck.h"
HOST_C = ROOT / "tests" / "test_openmv_recheck_relcheck_host.c"
SWITCHES = ROOT / "Project" / "CODE" / "project_compile_switches.h"
SOLVER = ROOT / "Project" / "CODE" / "semantic_solver_port.cpp"
UART = ROOT / "Project" / "CODE" / "serial_uart.c"
UART_H = ROOT / "Project" / "CODE" / "serial_uart.h"
CAMERA = ROOT / "openartplus_map" / "main.py"
UVPROJX = ROOT / "Project" / "MDK" / "RT106X.uvprojx"


def strip_comments(text):
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


class OpenmvRecheckRelcheckTests(unittest.TestCase):
    def test_host_match_and_streak_drive_shipped_c(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / (
                "recheck_host.exe" if sys.platform.startswith("win") else "recheck_host"
            )
            cmd = [
                "gcc",
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-DOPENMV_RECHECK_HOST_TEST",
                "-I",
                str(ROOT / "Project" / "CODE"),
                str(HOST_C),
                str(RELCHECK_C),
                "-o",
                str(exe),
            ]
            built = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(
                built.returncode,
                0,
                msg=f"gcc failed\nstdout:\n{built.stdout}\nstderr:\n{built.stderr}",
            )
            ran = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(
                ran.returncode,
                0,
                msg=f"host test failed\nstdout:\n{ran.stdout}\nstderr:\n{ran.stderr}",
            )
            self.assertIn("ok", ran.stdout)

    def test_pipeline_default_off_and_window_constants(self):
        switches = SWITCHES.read_text(encoding="utf-8", errors="replace")
        camera = CAMERA.read_text(encoding="utf-8", errors="replace")
        self.assertRegex(
            switches,
            r"#define\s+OPENART_RECHECK_PIPELINE_ENABLED\s+\(\s*0\s*\)",
        )
        self.assertRegex(
            switches,
            r"#define\s+LEVEL_TASK_VERIFY_ENABLED\s+\(\s*1\s*\)",
        )
        self.assertRegex(
            switches,
            r"#define\s+RECHECK_REL_FAIL_STREAK\s+\(\s*3\s*\)",
        )
        self.assertRegex(
            switches,
            r"#define\s+RECHECK_REL_WINDOW_RADIUS\s+\(\s*2\s*\)",
        )
        self.assertIn("ENABLE_RECHECK_PIPELINE = False", camera)
        self.assertIn("RECHECK_WINDOW_SIZE_GRID = 5", camera)
        self.assertIn("RECHECK_EVERY", camera)

    def test_analyze_only_forwards_and_never_remaps(self):
        uart = strip_comments(UART.read_text(encoding="utf-8", errors="replace"))
        analyze = re.search(
            r"void\s+openmv_recheck_analyze\s*\(\s*const\s+OpenmvRecheckSnapshot\s*\*\s*snapshot\s*\)\s*\{(?P<body>.*?)\n\}",
            uart,
            re.S,
        )
        self.assertIsNotNone(analyze)
        body = analyze.group("body")
        self.assertIn("openmv_recheck_relcheck_analyze", body)
        self.assertNotIn("start_zone_rearm_wait_map", body)
        self.assertNotIn("solve_now", body)
        self.assertNotIn("g_level_task_verify_pending", body)
        self.assertNotIn("semantic_level_task_verify_begin", body)

    def test_mid_recover_does_not_use_level_verify_pending(self):
        solver = SOLVER.read_text(encoding="utf-8", errors="replace")
        uart = UART.read_text(encoding="utf-8", errors="replace")
        solver_nc = strip_comments(solver)
        uart_nc = strip_comments(uart)

        self.assertIn("openmv_recheck_mid_recover_is_pending", solver_nc)
        self.assertIn("start_zone_rearm_wait_map_in_place_for_mid_recover", solver_nc)
        self.assertIn("try_recheck_mid_recover_exit", solver_nc)
        self.assertNotRegex(
            solver_nc,
            r"g_level_task_verify_pending\s*=\s*1\s*;[^;]*mid",
        )
        assignments = list(
            re.finditer(r"g_level_task_verify_pending\s*=\s*1\s*;", solver_nc)
        )
        self.assertGreaterEqual(len(assignments), 1)
        for match in assignments:
            window = solver_nc[max(0, match.start() - 240) : match.end() + 80]
            self.assertNotIn("mid_recover", window)
            self.assertNotIn("openmv_recheck", window)
        verify_block = re.search(
            r"stage_done\s*\(\s*\"phase2\"\s*\)\s*;"
            r".*?LEVEL_TASK_VERIFY_ENABLED"
            r".*?g_level_task_verify_pending\s*=\s*1\s*;"
            r".*?start_zone_rearm_wait_map_in_place_for_level_verify\s*\(\s*\)\s*;"
            r".*?return\s*;",
            solver_nc,
            re.S,
        )
        self.assertIsNotNone(verify_block)
        self.assertNotIn("g_auto_run_count++", verify_block.group(0))
        self.assertNotIn("mid_recover", verify_block.group(0))

        nomap = re.search(
            r"if\s*\(\s*semantic_level_task_verify_is_pending\s*\(\s*\)\s*&&",
            uart_nc,
        )
        self.assertIsNotNone(nomap)
        self.assertNotIn(
            "openmv_recheck_mid_recover_is_pending",
            uart_nc[nomap.start() : nomap.start() + 400],
        )

        reject = re.search(
            r"int\s+semantic_empty_map_should_reject\s*\(\s*void\s*\)\s*\{(?P<body>.*?)\n\}",
            solver_nc,
            re.S,
        )
        self.assertIsNotNone(reject)
        self.assertIn("g_level_task_verify_pending", reject.group("body"))
        self.assertNotIn("mid_recover", reject.group("body"))

        self.assertIn("start_zone_rearm_wait_map_in_place_for_mid_recover", uart_nc)
        self.assertIn("start_zone_rearm_wait_map_in_place_for_level_verify", uart_nc)

        arm = re.search(
            r"#if\s+OPENART_RECHECK_PIPELINE_ENABLED\s+"
            r"if\s*\(\s*control_run_push_class\s*&&"
            r"(?P<body>.*?)"
            r"openmv_recheck_pred_publish",
            solver_nc,
            re.S,
        )
        self.assertIsNotNone(arm)
        arm_body = arm.group("body")
        if "semantic_level_task_verify_is_pending" in arm_body:
            self.assertIn("LEVEL_TASK_VERIFY_ENABLED", arm_body)

        nomap_synth = re.search(
            r"#if\s+LEVEL_TASK_VERIFY_ENABLED\s+"
            r"if\s*\(\s*semantic_level_task_verify_is_pending\s*\(\s*\)\s*&&"
            r"(?P<body>.*?)"
            r"#endif",
            uart_nc,
            re.S,
        )
        self.assertIsNotNone(nomap_synth)
        self.assertIn("start_zone_build_level_verify_empty_map", nomap_synth.group("body"))
        self.assertNotIn("openmv_recheck_mid_recover", nomap_synth.group(0))

    def test_keil_project_lists_relcheck_c(self):
        proj = UVPROJX.read_text(encoding="utf-8", errors="replace")
        self.assertIn("openmv_recheck_relcheck.c", proj)
        self.assertIn("openmv_recheck_relcheck.h", proj)


if __name__ == "__main__":
    unittest.main()

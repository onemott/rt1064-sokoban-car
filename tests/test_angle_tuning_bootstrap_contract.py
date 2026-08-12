import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class AngleTuningBootstrapContractTests(unittest.TestCase):
    def test_chassis_angle_starts_heading_integration_before_latching_target(self) -> None:
        source = (ROOT / "Project/CODE/speed_control.c").read_text(encoding="utf-8")
        function_start = source.index("static void pid_tuning_bootstrap_if_needed(void)")
        branch_start = source.index("case PID_TUNING_MODE_CHASSIS_ANGLE:", function_start)
        branch_end = source.index("case PID_TUNING_MODE_WHEEL_POSITION:", branch_start)
        branch = source[branch_start:branch_end]

        self.assertIn("if (!motion_heading_source_ready())", branch)
        self.assertLess(
            branch.index("current_angle_start_flag = 1;"),
            branch.index("s_pid_tuning_angle_target_deg = pid_tuning_wrap_angle_deg(current_angle);")
        )
        self.assertIn("motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);", branch)
        self.assertIn("SysAnglePID_out = 0.0f;", branch)
        self.assertIn("SysAnglePID_flag = 1;", branch)


if __name__ == "__main__":
    unittest.main()

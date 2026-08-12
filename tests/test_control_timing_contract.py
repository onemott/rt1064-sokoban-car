import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def source(relative_path: str) -> str:
    return (ROOT / relative_path).read_text(encoding="utf-8")


class ControlTimingContractTests(unittest.TestCase):
    def test_control_periods_have_one_consistent_source(self) -> None:
        header = source("Project/CODE/motion_model.h")
        speed = source("Project/CODE/speed_control.c")

        self.assertIn("#define CONTROL_LOOP_PERIOD_MS (2u)", header)
        self.assertIn("#define CONTROL_LOOP_DT        (0.002f)", header)
        self.assertIn("#define ANGLE_PID_LOOP_DT      CONTROL_LOOP_DT", header)
        self.assertIn("#define PID_dT              CONTROL_LOOP_DT", header)
        self.assertIn("#define MOVE_OUTER_LOOP_DT_MS  (10u)", header)
        self.assertIn("#define MOVE_OUTER_LOOP_DT_S   (0.010f)", header)
        self.assertIn("pit_interrupt_ms(PIT_CH0, CONTROL_LOOP_PERIOD_MS)", speed)

    def test_imu_sampling_remains_one_millisecond(self) -> None:
        imu = source("Project/CODE/zf_device_imu963ra.h")

        self.assertIn("#define IMU_GYRO_SAMPLE_RATE_HZ                    (1000u)", imu)
        self.assertIn("#define IMU_GYRO_SAMPLE_US                         (1000u)", imu)
        self.assertIn("#define IMU_GYRO_SAMPLE_DT_S                       (0.001f)", imu)

    def test_mt_uses_raw_cycle_and_thresholds_follow_control_period(self) -> None:
        header = source("Project/CODE/wheel_speed_mt.h")
        implementation = source("Project/CODE/wheel_speed_mt.c")

        self.assertIn("WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS (PID_dT / 0.005f)", header)
        self.assertIn("ENCODER_COUNT_SCALE_FROM_DIR_1024 * WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS", header)
        self.assertIn("const float m_speed = (float)snapshot->m_pulse_cycle;", implementation)
        self.assertNotIn("m_window", header + implementation)
        self.assertNotIn("m_pulse_window_cycle", header + implementation)

    def test_mt_reversal_keeps_current_reverse_m_sample(self) -> None:
        mt = source("Project/CODE/wheel_speed_mt.c")
        reversal = re.search(
            r"if \(\(logical_delta != 0\).*?\n\s*}\n\n\s*if \(capture_changed\)",
            mt,
            re.DOTALL,
        )

        self.assertIsNotNone(reversal)
        block = reversal.group(0)
        self.assertIn("wheel_speed_mt_zero_estimate", block)
        self.assertNotIn("m_pulse_cycle = 0", block)
        self.assertNotIn("m_window", block)

    def test_t_baseline_reset_does_not_clear_current_m_sample(self) -> None:
        mt = source("Project/CODE/wheel_speed_mt.c")
        zero_estimate = re.search(
            r"static void wheel_speed_mt_zero_estimate\(.*?\n}\n",
            mt,
            re.DOTALL,
        )

        self.assertIsNotNone(zero_estimate)
        self.assertNotIn("m_pulse_cycle", zero_estimate.group(0))

    def test_motion_parameter_defaults_match_current_variants(self) -> None:
        defaults = source("Project/CODE/motion_parameter_defaults.h")

        self.assertEqual(defaults.count("{100.0f, 4.0f, 0.0f, 4000.0f}"), 16)
        self.assertEqual(defaults.count("{20.0f, 1.0f, 0.0f, 4000.0f}"), 16)
        for variant in ("NORMAL", "DUCT"):
            for direction in ("FWD", "BACK"):
                self.assertIn(
                    f"#define {variant}_BODY_STRAIGHT_{direction}_BIAS_DEG",
                    defaults,
                )
                self.assertRegex(
                    defaults,
                    rf"{variant}_BODY_STRAIGHT_{direction}_BIAS_DEG\s+\(0\.0f\)",
                )
        for direction in ("LEFT", "RIGHT"):
            self.assertRegex(
                defaults,
                rf"NORMAL_BODY_STRAIGHT_{direction}_BIAS_DEG\s+\(0\.0f\)",
            )
        self.assertRegex(defaults, r"DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG\s+\(0\.95f\)")
        self.assertRegex(defaults, r"DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG\s+\(0\.75f\)")
        self.assertEqual(defaults.count("POS_PROFILE_FF_GAIN_DEFAULT"), 4)
        self.assertIn("#define NORMAL_POS_PROFILE_FF_GAIN_DEFAULT               (0.20f)", defaults)
        self.assertIn("#define DUCT_POS_PROFILE_FF_GAIN_DEFAULT                 (0.40f)", defaults)


if __name__ == "__main__":
    unittest.main()

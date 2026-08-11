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

    def test_mt_window_and_thresholds_follow_control_period(self) -> None:
        header = source("Project/CODE/wheel_speed_mt.h")

        self.assertIn("#define WHEEL_SPEED_MT_M_WINDOW_CYCLES (4u)", header)
        self.assertIn("WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS (PID_dT / 0.005f)", header)
        self.assertIn("ENCODER_COUNT_SCALE_FROM_DIR_1024 * WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS", header)

    def test_mt_reversal_keeps_first_reverse_m_sample(self) -> None:
        mt = source("Project/CODE/wheel_speed_mt.c")
        reversal = re.search(
            r"if \(\(logical_delta != 0\).*?\n\s*}\n\n\s*if \(capture_changed\)",
            mt,
            re.DOTALL,
        )

        self.assertIsNotNone(reversal)
        block = reversal.group(0)
        reset = block.index("wheel_speed_mt_reset_m_window")
        keep_reverse = block.index("wheel_speed_mt_push_m_sample", reset)
        rebuild_t = block.index("wheel_speed_mt_zero_estimate", keep_reverse)
        self.assertLess(reset, keep_reverse)
        self.assertLess(keep_reverse, rebuild_t)

    def test_t_baseline_reset_does_not_clear_m_window(self) -> None:
        mt = source("Project/CODE/wheel_speed_mt.c")
        zero_estimate = re.search(
            r"static void wheel_speed_mt_zero_estimate\(.*?\n}\n",
            mt,
            re.DOTALL,
        )

        self.assertIsNotNone(zero_estimate)
        self.assertNotIn("m_pulse_window_cycle", zero_estimate.group(0))
        self.assertNotIn("wheel_speed_mt_reset_m_window", zero_estimate.group(0))

    def test_conservative_parameters_and_zero_direction_biases(self) -> None:
        defaults = source("Project/CODE/motion_parameter_defaults.h")

        self.assertEqual(defaults.count("{100.0f, 4.0f, 0.0f, 4000.0f}"), 32)
        self.assertEqual(
            len(re.findall(r"BODY_STRAIGHT_(?:FWD|BACK|LEFT|RIGHT)_BIAS_DEG\s+\(0\.0f\)", defaults)),
            8,
        )
        self.assertEqual(defaults.count("POS_PROFILE_FF_GAIN_DEFAULT"), 4)
        self.assertIn("#define NORMAL_POS_PROFILE_FF_GAIN_DEFAULT               (0.20f)", defaults)
        self.assertIn("#define DUCT_POS_PROFILE_FF_GAIN_DEFAULT                 (0.20f)", defaults)


if __name__ == "__main__":
    unittest.main()

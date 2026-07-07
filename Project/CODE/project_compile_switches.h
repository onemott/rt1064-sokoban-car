#ifndef _PROJECT_COMPILE_SWITCHES_H_
#define _PROJECT_COMPILE_SWITCHES_H_

/* ============================================================================
 * Project compile-time switches.
 *
 * Keep master feature switches here when they are used by multiple headers.
 * This avoids hidden fallback definitions that make different translation units
 * see different values depending on include order.
 * ========================================================================== */

/* PWA - Parameter WiFi Adjustment master switch.
 *   0 = remove PWA implementation, ISR sampling, PWA thread, PWA WiFi-SPI
 *       callbacks/diagnostics; WiFi-SPI falls back to the original UDP joystick.
 *   1 = enable PWA V1 seekfree_assistant tuning path.
 */
#ifdef PWA_ENABLED
#error "PWA_ENABLED is defined before project_compile_switches.h. Keep the single source in Project/CODE/project_compile_switches.h."
#endif
#define PWA_ENABLED  (1)

/* Gyro source selection.
 *
 *   IMU_GYRO_SOURCE_IMU1_ONLY  = init/sample IMU1 only (PIT_CH1), current_angle
 *                                is integrated from IMU1.
 *   IMU_GYRO_SOURCE_IMU2_ONLY  = init/sample IMU2 only (PIT_CH3), current_angle
 *                                is integrated from IMU2.
 *   IMU_GYRO_SOURCE_FUSION     = init/sample both. Normal path averages IMU1+IMU2;
 *                                if either init fails, fall back to the alive IMU.
 *
 * Default keeps the historical stable baseline: IMU1 only.
 * To use only IMU2, change the single IMU_GYRO_SOURCE line below.
 */
#define IMU_GYRO_SOURCE_IMU1_ONLY   (1)
#define IMU_GYRO_SOURCE_IMU2_ONLY   (2)
#define IMU_GYRO_SOURCE_FUSION      (3)

#ifdef IMU_GYRO_SOURCE
#error "IMU_GYRO_SOURCE is defined before project_compile_switches.h. Keep the single source in Project/CODE/project_compile_switches.h."
#endif
#define IMU_GYRO_SOURCE  IMU_GYRO_SOURCE_IMU1_ONLY

#if (IMU_GYRO_SOURCE != IMU_GYRO_SOURCE_IMU1_ONLY) && \
    (IMU_GYRO_SOURCE != IMU_GYRO_SOURCE_IMU2_ONLY) && \
    (IMU_GYRO_SOURCE != IMU_GYRO_SOURCE_FUSION)
#error "IMU_GYRO_SOURCE only supports IMU_GYRO_SOURCE_IMU1_ONLY / IMU_GYRO_SOURCE_IMU2_ONLY / IMU_GYRO_SOURCE_FUSION."
#endif

#ifdef IMU1_ENABLED
#error "IMU1_ENABLED is derived from IMU_GYRO_SOURCE. Do not define it manually."
#endif
#ifdef IMU2_ENABLED
#error "IMU2_ENABLED is derived from IMU_GYRO_SOURCE. Do not define it manually."
#endif
#define IMU1_ENABLED  ((IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY) || (IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION))
#define IMU2_ENABLED  ((IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY) || (IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION))

#if !IMU1_ENABLED && !IMU2_ENABLED
#error "At least one IMU must be enabled."
#endif

#endif /* _PROJECT_COMPILE_SWITCHES_H_ */

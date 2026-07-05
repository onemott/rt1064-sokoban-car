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

#endif /* _PROJECT_COMPILE_SWITCHES_H_ */

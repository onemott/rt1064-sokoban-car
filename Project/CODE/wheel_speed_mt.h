#ifndef _WHEEL_SPEED_MT_H_
#define _WHEEL_SPEED_MT_H_

#include "project_compile_switches.h"
#include "common.h"

typedef enum {
    WHEEL_SPEED_MT_LF = 0,
    WHEEL_SPEED_MT_RF,
    WHEEL_SPEED_MT_LB,
    WHEEL_SPEED_MT_RB,
    WHEEL_SPEED_MT_WHEEL_COUNT
} wheel_speed_mt_wheel_t;

typedef enum {
    WHEEL_SPEED_MT_WAIT_EDGE = 0,
    WHEEL_SPEED_MT_TRACKING,
    WHEEL_SPEED_MT_VALID,
    WHEEL_SPEED_MT_STALE
} wheel_speed_mt_state_t;

typedef enum {
    WHEEL_SPEED_METHOD_M = 0,
    WHEEL_SPEED_METHOD_T,
    WHEEL_SPEED_METHOD_FUSION
} wheel_speed_method_t;

typedef struct {
    int16  m_pulse_cycle;
    float  m_pulse_window_cycle;
    int32  mt_pulse_count;
    uint32 elapsed_ticks;
    uint32 age_ticks;
    float  equivalent_pulse_cycle;
    float  t_pulse_cycle;
    float  selected_pulse_cycle;
    float  m_weight;
    float  wheel_angular_rad_s;
    float  wheel_linear_m_s;
    uint8  valid;
    uint8  stale;
    wheel_speed_mt_state_t state;
    wheel_speed_method_t method;
} wheel_speed_mt_snapshot_t;

/*
 * Adaptive speed regions, in pulse/control-cycle units.
 * Low speed uses edge period (T), high speed uses fixed-window count (M), and
 * the interval between them blends continuously to avoid a switching step.
 */
/* Base values preserve the physical switch speeds calibrated on DIR_1024 at
 * 5ms. PID_dT rescales them when the control period changes. */
#define WHEEL_SPEED_T_ONLY_MAX_DIR_1024_PULSE_CYCLE (0.8f)
#define WHEEL_SPEED_M_ONLY_MIN_DIR_1024_PULSE_CYCLE (4.8f)
#define WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS (PID_dT / 0.005f)
#define WHEEL_SPEED_T_ONLY_MAX_PULSE_CYCLE \
    (WHEEL_SPEED_T_ONLY_MAX_DIR_1024_PULSE_CYCLE * \
     ENCODER_COUNT_SCALE_FROM_DIR_1024 * WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS)
#define WHEEL_SPEED_M_ONLY_MIN_PULSE_CYCLE \
    (WHEEL_SPEED_M_ONLY_MIN_DIR_1024_PULSE_CYCLE * \
     ENCODER_COUNT_SCALE_FROM_DIR_1024 * WHEEL_SPEED_MT_CONTROL_PERIOD_SCALE_FROM_5MS)
#define WHEEL_SPEED_MT_M_WINDOW_CYCLES (4u) /* 4 x 2ms = 8ms, refreshed every 2ms. */
#define WHEEL_SPEED_MT_STALE_MS (100u)

void   wheel_speed_mt_init(void);
void   wheel_speed_mt_reset(void);
void   wheel_speed_mt_sample(int16 m_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT],
                             float speed_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT]);
uint8  wheel_speed_mt_get(wheel_speed_mt_wheel_t wheel, wheel_speed_mt_snapshot_t *snapshot);
uint32 wheel_speed_mt_timer_hz(void);

#endif

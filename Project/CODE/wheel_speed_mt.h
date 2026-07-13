#ifndef _WHEEL_SPEED_MT_H_
#define _WHEEL_SPEED_MT_H_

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

typedef struct {
    int16  m_pulse_5ms;
    int32  mt_pulse_count;
    uint32 elapsed_ticks;
    uint32 age_ticks;
    float  equivalent_pulse_5ms;
    float  wheel_angular_rad_s;
    float  wheel_linear_m_s;
    uint8  valid;
    uint8  stale;
    wheel_speed_mt_state_t state;
} wheel_speed_mt_snapshot_t;

/* Interface-only timeout: the M/T estimate is not used by PID or odometry. */
#define WHEEL_SPEED_MT_STALE_MS (100u)

void   wheel_speed_mt_init(void);
void   wheel_speed_mt_reset(void);
void   wheel_speed_mt_sample(int16 m_pulse_5ms[WHEEL_SPEED_MT_WHEEL_COUNT]);
uint8  wheel_speed_mt_get(wheel_speed_mt_wheel_t wheel, wheel_speed_mt_snapshot_t *snapshot);
uint32 wheel_speed_mt_timer_hz(void);

#endif

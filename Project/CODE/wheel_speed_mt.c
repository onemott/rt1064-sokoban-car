#include "wheel_speed_mt.h"

#include "fsl_clock.h"
#include "fsl_qtmr.h"
#include "motion_model.h"
#include "rthw.h"
#include "rtthread.h"
#include "zf_qtimer.h"

#if WHEEL_SPEED_MT_ENABLED

typedef struct {
    TMR_Type *base;
    qtmr_channel_selection_t count_channel;
    qtmr_channel_selection_t time_channel;
    qtmr_input_source_t capture_input;
    int8 logical_sign;
} wheel_speed_mt_hw_t;

typedef struct {
    uint16 last_raw_count;
    uint16 last_time_count;
    uint32 time_count;
    uint32 position_count;
    uint32 capture_position;
    uint32 capture_time;
    uint16 capture_low;
    int8 last_direction;
    uint8 capture_seen;
    uint8 have_baseline;
    int16 m_window_samples[WHEEL_SPEED_MT_M_WINDOW_CYCLES];
    int32 m_window_pulse_sum;
    uint8 m_window_index;
    uint8 m_window_cycle_count;
} wheel_speed_mt_runtime_t;

/* Logical order must remain LF/RF/LB/RB, matching the speed-loop globals. */
static const wheel_speed_mt_hw_t s_wheel_hw[WHEEL_SPEED_MT_WHEEL_COUNT] = {
    {TMR2, kQTMR_Channel_2, kQTMR_Channel_3,
#if ENCODER_MODE_QUAD
     kQTMR_Counter3InputPin,
#else
     kQTMR_Counter2InputPin,
#endif
     1},
    {TMR2, kQTMR_Channel_0, kQTMR_Channel_1,
#if ENCODER_MODE_QUAD
     kQTMR_Counter1InputPin,
#else
     kQTMR_Counter0InputPin,
#endif
     1},
    {TMR1, kQTMR_Channel_2, kQTMR_Channel_3,
#if ENCODER_MODE_QUAD
     kQTMR_Counter3InputPin,
#else
     kQTMR_Counter2InputPin,
#endif
     1},
    {TMR1, kQTMR_Channel_0, kQTMR_Channel_1,
#if ENCODER_MODE_QUAD
     kQTMR_Counter1InputPin,
#else
     kQTMR_Counter0InputPin,
#endif
     1}
};

static wheel_speed_mt_runtime_t s_wheel_runtime[WHEEL_SPEED_MT_WHEEL_COUNT];
static wheel_speed_mt_snapshot_t s_wheel_snapshot[WHEEL_SPEED_MT_WHEEL_COUNT];
static uint32 s_timer_hz;
static uint32 s_stale_ticks;
static uint8 s_initialized;

static int8 wheel_speed_mt_sign(int32 value)
{
    if (value > 0) {
        return 1;
    }
    if (value < 0) {
        return -1;
    }
    return 0;
}

static float wheel_speed_mt_abs(float value)
{
    return (value < 0.0f) ? -value : value;
}

static void wheel_speed_mt_reset_m_window(wheel_speed_mt_runtime_t *runtime,
                                          wheel_speed_mt_snapshot_t *snapshot)
{
    uint8 i;

    runtime->m_window_pulse_sum = 0;
    runtime->m_window_index = 0u;
    runtime->m_window_cycle_count = 0u;
    for (i = 0u; i < WHEEL_SPEED_MT_M_WINDOW_CYCLES; ++i) {
        runtime->m_window_samples[i] = 0;
    }
    snapshot->m_pulse_window_cycle = 0.0f;
}

static void wheel_speed_mt_push_m_sample(wheel_speed_mt_runtime_t *runtime,
                                         wheel_speed_mt_snapshot_t *snapshot,
                                         int16 logical_delta)
{
    if (runtime->m_window_cycle_count == WHEEL_SPEED_MT_M_WINDOW_CYCLES) {
        runtime->m_window_pulse_sum -= runtime->m_window_samples[runtime->m_window_index];
    } else {
        runtime->m_window_cycle_count++;
    }
    runtime->m_window_samples[runtime->m_window_index] = logical_delta;
    runtime->m_window_pulse_sum += logical_delta;
    runtime->m_window_index = (uint8)((runtime->m_window_index + 1u) %
                                      WHEEL_SPEED_MT_M_WINDOW_CYCLES);
    snapshot->m_pulse_window_cycle =
        (float)runtime->m_window_pulse_sum /
        (float)runtime->m_window_cycle_count;
}

static void wheel_speed_mt_zero_estimate(wheel_speed_mt_snapshot_t *snapshot,
                                         wheel_speed_mt_state_t state,
                                         uint8 stale)
{
    snapshot->mt_pulse_count = 0;
    snapshot->elapsed_ticks = 0u;
    snapshot->equivalent_pulse_cycle = 0.0f;
    snapshot->t_pulse_cycle = 0.0f;
    snapshot->wheel_angular_rad_s = 0.0f;
    snapshot->wheel_linear_m_s = 0.0f;
    snapshot->valid = 0u;
    snapshot->stale = stale;
    snapshot->state = state;
}

static void wheel_speed_mt_select_feedback(wheel_speed_mt_snapshot_t *snapshot)
{
    const float m_speed = snapshot->m_pulse_window_cycle;
    float t_speed = snapshot->equivalent_pulse_cycle;
    float speed_magnitude;
    float m_weight;

    /* If the next edge is late, use the elapsed edge age as a lower-frequency
     * period measurement. This lets a stopped wheel decay instead of holding
     * its last T estimate until the stale timeout. */
    if (snapshot->valid && (snapshot->elapsed_ticks > 0u) &&
        (snapshot->age_ticks > snapshot->elapsed_ticks)) {
        t_speed *= (float)snapshot->elapsed_ticks / (float)snapshot->age_ticks;
    }
    snapshot->t_pulse_cycle = t_speed;

    if (!snapshot->valid || snapshot->stale ||
        ((m_speed != 0.0f) && (t_speed != 0.0f) &&
         ((m_speed < 0.0f) != (t_speed < 0.0f)))) {
        snapshot->selected_pulse_cycle = m_speed;
        snapshot->m_weight = 1.0f;
        snapshot->method = WHEEL_SPEED_METHOD_M;
        snapshot->wheel_angular_rad_s = pulse_to_regular(m_speed);
        snapshot->wheel_linear_m_s = snapshot->wheel_angular_rad_s * WHEEL_RADIUS;
        return;
    }

    speed_magnitude = wheel_speed_mt_abs(t_speed);
    if (speed_magnitude <= WHEEL_SPEED_T_ONLY_MAX_PULSE_CYCLE) {
        m_weight = 0.0f;
        snapshot->method = WHEEL_SPEED_METHOD_T;
    } else if (speed_magnitude >= WHEEL_SPEED_M_ONLY_MIN_PULSE_CYCLE) {
        m_weight = 1.0f;
        snapshot->method = WHEEL_SPEED_METHOD_M;
    } else {
        m_weight = (speed_magnitude - WHEEL_SPEED_T_ONLY_MAX_PULSE_CYCLE) /
                   (WHEEL_SPEED_M_ONLY_MIN_PULSE_CYCLE -
                    WHEEL_SPEED_T_ONLY_MAX_PULSE_CYCLE);
        snapshot->method = WHEEL_SPEED_METHOD_FUSION;
    }

    snapshot->m_weight = m_weight;
    snapshot->selected_pulse_cycle =
        t_speed + m_weight * (m_speed - t_speed);
    snapshot->wheel_angular_rad_s =
        pulse_to_regular(snapshot->selected_pulse_cycle);
    snapshot->wheel_linear_m_s = snapshot->wheel_angular_rad_s * WHEEL_RADIUS;
}

static void wheel_speed_mt_init_timer(const wheel_speed_mt_hw_t *hw)
{
    qtmr_config_t config;

    QTMR_GetDefaultConfig(&config);
    config.primarySource = kQTMR_ClockDivide_128;
    config.secondarySource = hw->capture_input;
    QTMR_Init(hw->base, hw->time_channel, &config);
    hw->base->CHANNEL[hw->time_channel].CNTR = 0u;

    QTMR_SetupInputCapture(hw->base,
                           hw->time_channel,
                           hw->capture_input,
                           false,
                           false,
#if ENCODER_MODE_QUAD
                           kQTMR_RisingAndFallingEdge);

    /* The count-channel capture supplies the encoder position at the same B edge. */
    QTMR_SetupInputCapture(hw->base,
                           hw->count_channel,
                           hw->capture_input,
                           false,
                           false,
                           kQTMR_RisingAndFallingEdge);
#else
                           kQTMR_RisingEdge);
#endif

    QTMR_ClearStatusFlags(hw->base, hw->time_channel,
                          (uint32)kQTMR_EdgeFlag | (uint32)kQTMR_OverflowFlag);
    QTMR_StartTimer(hw->base, hw->time_channel, kQTMR_PriSrcRiseEdge);
}

void wheel_speed_mt_init(void)
{
    uint8 wheel;

    s_timer_hz = CLOCK_GetFreq(kCLOCK_IpgClk) / 128u;
    s_stale_ticks = (uint32)(((uint64)s_timer_hz * WHEEL_SPEED_MT_STALE_MS) / 1000u);

    for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
        wheel_speed_mt_init_timer(&s_wheel_hw[wheel]);
    }

    s_initialized = 1u;
    wheel_speed_mt_reset();
}

void wheel_speed_mt_reset(void)
{
    rt_base_t level;
    uint8 wheel;

    if (!s_initialized) {
        return;
    }

    level = rt_hw_interrupt_disable();
    for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
        const wheel_speed_mt_hw_t *hw = &s_wheel_hw[wheel];
        wheel_speed_mt_runtime_t *runtime = &s_wheel_runtime[wheel];
        wheel_speed_mt_snapshot_t *snapshot = &s_wheel_snapshot[wheel];

        runtime->last_raw_count = hw->base->CHANNEL[hw->count_channel].CNTR;
        runtime->last_time_count = hw->base->CHANNEL[hw->time_channel].CNTR;
        runtime->time_count = 0u;
        runtime->position_count = 0u;
        runtime->capture_position = 0u;
        runtime->capture_time = 0u;
        runtime->capture_low = 0u;
        runtime->last_direction = 0;
        runtime->capture_seen = 0u;
        runtime->have_baseline = 0u;
        snapshot->m_pulse_cycle = 0;
        wheel_speed_mt_reset_m_window(runtime, snapshot);
        snapshot->age_ticks = 0u;
        wheel_speed_mt_zero_estimate(snapshot, WHEEL_SPEED_MT_WAIT_EDGE, 0u);
        snapshot->selected_pulse_cycle = 0.0f;
        snapshot->m_weight = 1.0f;
        snapshot->method = WHEEL_SPEED_METHOD_M;

        QTMR_ClearStatusFlags(hw->base, hw->time_channel,
                              (uint32)kQTMR_EdgeFlag | (uint32)kQTMR_OverflowFlag);
#if ENCODER_MODE_QUAD
        QTMR_ClearStatusFlags(hw->base, hw->count_channel, (uint32)kQTMR_EdgeFlag);
#endif
    }
    rt_hw_interrupt_enable(level);
}

static uint16 wheel_speed_mt_read_capture(const wheel_speed_mt_hw_t *hw,
                                          uint16 *raw_count,
                                          uint16 *captured_count)
{
    uint16 capture_before;
    uint16 capture_after;
    uint8 attempt;

    capture_after = hw->base->CHANNEL[hw->time_channel].CAPT;
    *captured_count = 0u;

    for (attempt = 0u; attempt < 3u; ++attempt) {
        capture_before = capture_after;
#if ENCODER_MODE_QUAD
        *captured_count = hw->base->CHANNEL[hw->count_channel].CAPT;
#endif
        *raw_count = hw->base->CHANNEL[hw->count_channel].CNTR;
        capture_after = hw->base->CHANNEL[hw->time_channel].CAPT;
        if (capture_before == capture_after) {
            break;
        }
    }

    return capture_after;
}

static void wheel_speed_mt_process_capture(uint8 wheel,
                                           uint32 capture_position,
                                           uint32 capture_time)
{
    wheel_speed_mt_runtime_t *runtime = &s_wheel_runtime[wheel];
    wheel_speed_mt_snapshot_t *snapshot = &s_wheel_snapshot[wheel];
    int32 pulse_count;
    uint32 elapsed_ticks;
    int8 direction;

    if (!runtime->have_baseline) {
        runtime->capture_position = capture_position;
        runtime->capture_time = capture_time;
        runtime->have_baseline = 1u;
        runtime->last_direction = 0;
        snapshot->age_ticks = 0u;
        wheel_speed_mt_zero_estimate(snapshot, WHEEL_SPEED_MT_TRACKING, 0u);
        return;
    }

    pulse_count = (int32)(capture_position - runtime->capture_position);
    elapsed_ticks = capture_time - runtime->capture_time;
    direction = wheel_speed_mt_sign(pulse_count);

    runtime->capture_position = capture_position;
    runtime->capture_time = capture_time;
    snapshot->age_ticks = 0u;

    if ((pulse_count == 0) || (elapsed_ticks == 0u) ||
        ((runtime->last_direction != 0) && (direction != runtime->last_direction))) {
        runtime->last_direction = direction;
        wheel_speed_mt_zero_estimate(snapshot, WHEEL_SPEED_MT_TRACKING, 0u);
        return;
    }

    snapshot->mt_pulse_count = pulse_count;
    snapshot->elapsed_ticks = elapsed_ticks;
    snapshot->equivalent_pulse_cycle =
        ((float)pulse_count * (float)s_timer_hz * PID_dT) / (float)elapsed_ticks;
    snapshot->wheel_angular_rad_s = pulse_to_regular(snapshot->equivalent_pulse_cycle);
    snapshot->wheel_linear_m_s = snapshot->wheel_angular_rad_s * WHEEL_RADIUS;
    snapshot->valid = 1u;
    snapshot->stale = 0u;
    snapshot->state = WHEEL_SPEED_MT_VALID;
    runtime->last_direction = direction;
}

static void wheel_speed_mt_sample_one(uint8 wheel,
                                      int16 *m_pulse_cycle,
                                      float *speed_pulse_cycle)
{
    const wheel_speed_mt_hw_t *hw = &s_wheel_hw[wheel];
    wheel_speed_mt_runtime_t *runtime = &s_wheel_runtime[wheel];
    wheel_speed_mt_snapshot_t *snapshot = &s_wheel_snapshot[wheel];
    uint16 raw_count;
    uint16 captured_count;
    uint16 capture_low;
    uint16 time_low;
    int16 raw_delta;
    int16 logical_delta;
    uint32 capture_position;
    uint32 capture_time;
    uint32 capture_status;
    uint8 capture_changed;

    capture_status = QTMR_GetStatus(hw->base, hw->time_channel);
    capture_low = wheel_speed_mt_read_capture(hw, &raw_count, &captured_count);
    raw_delta = (int16)(uint16)(raw_count - runtime->last_raw_count);
    logical_delta = (int16)((int32)raw_delta * (int32)hw->logical_sign);
    runtime->last_raw_count = raw_count;
    runtime->position_count += (uint32)(int32)logical_delta;

    time_low = hw->base->CHANNEL[hw->time_channel].CNTR;
    runtime->time_count += (uint16)(time_low - runtime->last_time_count);
    runtime->last_time_count = time_low;

    *m_pulse_cycle = logical_delta;
    snapshot->m_pulse_cycle = logical_delta;

    /* Keep raw delta for odometry; use a rolling 8ms average for M feedback. */
    wheel_speed_mt_push_m_sample(runtime, snapshot, logical_delta);

#if ENCODER_MODE_QUAD
    {
        int16 raw_after_capture = (int16)(uint16)(raw_count - captured_count);
        int32 logical_after_capture = (int32)raw_after_capture * (int32)hw->logical_sign;
        capture_position = runtime->position_count - (uint32)logical_after_capture;
    }
#else
    capture_position = runtime->position_count;
#endif
    capture_time = runtime->time_count - (uint16)(time_low - capture_low);

    capture_changed = (uint8)(!runtime->capture_seen ||
                              (capture_low != runtime->capture_low) ||
                              (capture_position != runtime->capture_position));

    if (!runtime->capture_seen) {
        if ((capture_status & (uint32)kQTMR_EdgeFlag) == 0u) {
            snapshot->age_ticks = 0u;
            wheel_speed_mt_select_feedback(snapshot);
            *speed_pulse_cycle = snapshot->selected_pulse_cycle;
            return;
        }
        runtime->capture_seen = 1u;
    }

    if ((logical_delta != 0) && (runtime->last_direction != 0) &&
        (wheel_speed_mt_sign(logical_delta) != runtime->last_direction)) {
        /* Drop old-direction M samples, then retain this first reverse sample. */
        runtime->have_baseline = 0u;
        runtime->last_direction = 0;
        wheel_speed_mt_reset_m_window(runtime, snapshot);
        wheel_speed_mt_push_m_sample(runtime, snapshot, logical_delta);
        /* Rebuilding the T baseline must not clear m_pulse_window_cycle. */
        wheel_speed_mt_zero_estimate(snapshot, WHEEL_SPEED_MT_TRACKING, 0u);
    }

    if (capture_changed) {
        runtime->capture_low = capture_low;
        wheel_speed_mt_process_capture(wheel, capture_position, capture_time);
        wheel_speed_mt_select_feedback(snapshot);
        *speed_pulse_cycle = snapshot->selected_pulse_cycle;
        return;
    }

    if (runtime->have_baseline) {
        snapshot->age_ticks = runtime->time_count - runtime->capture_time;
        if (snapshot->age_ticks >= s_stale_ticks) {
            runtime->have_baseline = 0u;
            runtime->last_direction = 0;
            wheel_speed_mt_zero_estimate(snapshot, WHEEL_SPEED_MT_STALE, 1u);
        }
    }

    wheel_speed_mt_select_feedback(snapshot);
    *speed_pulse_cycle = snapshot->selected_pulse_cycle;
}

void wheel_speed_mt_sample(int16 m_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT],
                           float speed_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT])
{
    uint8 wheel;

    if ((m_pulse_cycle == RT_NULL) || (speed_pulse_cycle == RT_NULL)) {
        return;
    }

    if (!s_initialized) {
        for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
            m_pulse_cycle[wheel] = 0;
            speed_pulse_cycle[wheel] = 0.0f;
        }
        return;
    }

    for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
        wheel_speed_mt_sample_one(wheel, &m_pulse_cycle[wheel],
                                  &speed_pulse_cycle[wheel]);
    }
}

uint8 wheel_speed_mt_get(wheel_speed_mt_wheel_t wheel, wheel_speed_mt_snapshot_t *snapshot)
{
    rt_base_t level;

    if ((!s_initialized) || (snapshot == RT_NULL) ||
        ((int)wheel < 0) || (wheel >= WHEEL_SPEED_MT_WHEEL_COUNT)) {
        return 0u;
    }

    level = rt_hw_interrupt_disable();
    *snapshot = s_wheel_snapshot[wheel];
    rt_hw_interrupt_enable(level);
    return 1u;
}

uint32 wheel_speed_mt_timer_hz(void)
{
    return s_timer_hz;
}

static const char *wheel_speed_mt_state_name(wheel_speed_mt_state_t state)
{
    switch (state) {
    case WHEEL_SPEED_MT_WAIT_EDGE:
        return "WAIT";
    case WHEEL_SPEED_MT_TRACKING:
        return "TRACK";
    case WHEEL_SPEED_MT_VALID:
        return "VALID";
    case WHEEL_SPEED_MT_STALE:
        return "STALE";
    default:
        return "UNKNOWN";
    }
}

static const char *wheel_speed_mt_method_name(wheel_speed_method_t method)
{
    switch (method) {
    case WHEEL_SPEED_METHOD_M:
        return "M";
    case WHEEL_SPEED_METHOD_T:
        return "T";
    case WHEEL_SPEED_METHOD_FUSION:
        return "FUSE";
    default:
        return "?";
    }
}

static void wheel_speed_mt_status(void)
{
    static const char *const names[WHEEL_SPEED_MT_WHEEL_COUNT] = {"LF", "RF", "LB", "RB"};
    wheel_speed_mt_snapshot_t snapshot;
    uint8 wheel;

    rt_kprintf("[WHEEL_MT] encoder=%s timer=%luHz stale=%ums T<=%.1f FUSE M>=%.1f\n",
#if ENCODER_MODE_QUAD
               "QUAD",
#else
               "DIR",
#endif
               (unsigned long)s_timer_hz, (unsigned int)WHEEL_SPEED_MT_STALE_MS,
               WHEEL_SPEED_T_ONLY_MAX_PULSE_CYCLE,
               WHEEL_SPEED_M_ONLY_MIN_PULSE_CYCLE);

    for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
        if (wheel_speed_mt_get((wheel_speed_mt_wheel_t)wheel, &snapshot)) {
            rt_kprintf("[WHEEL_MT] %s %-5s %-4s Mavg=%.3f raw=%d T=%.3f OUT=%.3f wm=%.2f MT=%ld/%lu v=%.4f age=%lu\n",
                       names[wheel], wheel_speed_mt_state_name(snapshot.state),
                       wheel_speed_mt_method_name(snapshot.method),
                       snapshot.m_pulse_window_cycle,
                       (int)snapshot.m_pulse_cycle,
                       snapshot.t_pulse_cycle,
                       snapshot.selected_pulse_cycle,
                       snapshot.m_weight,
                       (long)snapshot.mt_pulse_count,
                       (unsigned long)snapshot.elapsed_ticks,
                       snapshot.wheel_linear_m_s,
                       (unsigned long)snapshot.age_ticks);
        }
    }
}
MSH_CMD_EXPORT(wheel_speed_mt_status, show four-wheel M/T speed measurements);

#else

typedef struct {
    TMR_Type *base;
    qtmr_channel_selection_t count_channel;
    int8 logical_sign;
} wheel_speed_m_hw_t;

/* Logical order must remain LF/RF/LB/RB, matching the speed-loop globals. */
static const wheel_speed_m_hw_t s_wheel_m_hw[WHEEL_SPEED_MT_WHEEL_COUNT] = {
    {TMR2, kQTMR_Channel_2, 1},
    {TMR2, kQTMR_Channel_0, 1},
    {TMR1, kQTMR_Channel_2, 1},
    {TMR1, kQTMR_Channel_0, 1}
};

static uint16 s_wheel_m_last_raw[WHEEL_SPEED_MT_WHEEL_COUNT];
static uint8 s_wheel_m_initialized;

void wheel_speed_mt_init(void)
{
    s_wheel_m_initialized = 1u;
    wheel_speed_mt_reset();
}

void wheel_speed_mt_reset(void)
{
    rt_base_t level;
    uint8 wheel;

    if (!s_wheel_m_initialized) {
        return;
    }

    level = rt_hw_interrupt_disable();
    for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
        s_wheel_m_last_raw[wheel] =
            s_wheel_m_hw[wheel].base->CHANNEL[s_wheel_m_hw[wheel].count_channel].CNTR;
    }
    rt_hw_interrupt_enable(level);
}

void wheel_speed_mt_sample(int16 m_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT],
                           float speed_pulse_cycle[WHEEL_SPEED_MT_WHEEL_COUNT])
{
    uint8 wheel;

    if ((m_pulse_cycle == RT_NULL) || (speed_pulse_cycle == RT_NULL)) {
        return;
    }

    for (wheel = 0u; wheel < WHEEL_SPEED_MT_WHEEL_COUNT; ++wheel) {
        if (s_wheel_m_initialized) {
            const wheel_speed_m_hw_t *const hw = &s_wheel_m_hw[wheel];
            const uint16 raw_count = hw->base->CHANNEL[hw->count_channel].CNTR;
            const int16 raw_delta =
                (int16)(uint16)(raw_count - s_wheel_m_last_raw[wheel]);
            const int16 logical_delta =
                (int16)((int32)raw_delta * (int32)hw->logical_sign);

            s_wheel_m_last_raw[wheel] = raw_count;
            m_pulse_cycle[wheel] = logical_delta;
            speed_pulse_cycle[wheel] = (float)logical_delta;
        } else {
            m_pulse_cycle[wheel] = 0;
            speed_pulse_cycle[wheel] = 0.0f;
        }
    }
}

uint8 wheel_speed_mt_get(wheel_speed_mt_wheel_t wheel,
                         wheel_speed_mt_snapshot_t *snapshot)
{
    (void)wheel;
    (void)snapshot;
    return 0u;
}

uint32 wheel_speed_mt_timer_hz(void)
{
    return 0u;
}

static void wheel_speed_mt_status(void)
{
    rt_kprintf("[WHEEL_MT] disabled (WHEEL_SPEED_MT_ENABLED=0), pid_source=M\n");
}
MSH_CMD_EXPORT(wheel_speed_mt_status, show four-wheel M/T speed measurements);

#endif

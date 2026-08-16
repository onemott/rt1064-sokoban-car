#include "My_all_headfile.h"
#include "pwa_monitor_math.h"

/* ============================================================================
 * PWA implementation. See parameter_wifi_adjustment.h for design.
 * 使用 seekfree_assistant V1 官方协议 (匹配 V1 逐飞助手上位机):
 *   - 示波器: oscilloscope_send (帧 0xAA | 0x10|ch_num | check_sum | len | float...)
 *   - 参数:   debug_param_analysis (帧 0x55 | 0x20 | ch | check_sum | float)
 * PWA=1 时独占 wifi_spi (不创建 joystick 线程) + 独占 IPS200PRO (不创建原 display_demo 线程).
 * All code guarded by PWA_ENABLED in project_compile_switches.h.
 * ========================================================================== */

#if PWA_ENABLED

#include <string.h>
#include <math.h>

typedef char pwa_monitor_i_loop_sample_status_contract[
    ((int)PWA_MONITOR_SAMPLE_PWM_OFF == (int)I_LOOP_SAMPLE_PWM_OFF &&
     (int)PWA_MONITOR_SAMPLE_VALID == (int)I_LOOP_SAMPLE_VALID &&
     (int)PWA_MONITOR_SAMPLE_WINDOW_TOO_SHORT ==
         (int)I_LOOP_SAMPLE_WINDOW_TOO_SHORT &&
     (int)PWA_MONITOR_SAMPLE_TIMEOUT == (int)I_LOOP_SAMPLE_TIMEOUT) ? 1 : -1];

#define PWA_PARAM_POLL_DIV      (10u)   /* 10 x 2ms = 20ms parameter polling */
#define PWA_OSC_SEND_DIV        (10u)   /* 10 x 2ms = 20ms oscilloscope sending */
#define PWA_OSC_FAIL_LIMIT      (8u)    /* 连续 8 次发送失败后临时退避 */
#define PWA_OSC_BACKOFF_LOOPS   (250u)  /* 250 x 2ms = 500ms backoff */
#define PWA_OSC_VALUE_LIMIT     (100000.0f) /* 发给上位机前钳位, 防 NaN/Inf/离谱值卡解析 */

typedef enum
{
    PWA_STAGE_INIT = 0,
    PWA_STAGE_LOOP,
    PWA_STAGE_PARAM_RX,
    PWA_STAGE_PARAM_HANDLE,
    PWA_STAGE_OSC_SEND,
    PWA_STAGE_DELAY,
}pwa_stage_enum;

/* --------------------------------------------------------------------------
 * Globals
 * ------------------------------------------------------------------------ */
int g_pwa_combo = 0;                     /* current combo 0..29, set by ch8 */

static seekfree_assistant_oscilloscope_struct g_pwa_osc_cfg;
static float g_pwa_osc_buf[PWA_OSC_CHANNEL_NUM];
static seekfree_assistant_debug_param_struct g_pwa_debug_para = {0};

/* ---- 2ms interrupt sample ring (PIT_CH0 producer, PWA thread consumer) ---- */
static float g_pwa_osc_ring[PWA_OSC_RING_SIZE][PWA_OSC_CHANNEL_NUM];
static volatile uint8 g_pwa_osc_ring_head;  /* 中断写位置 (生产者) */
static volatile uint8 g_pwa_osc_ring_tail;  /* 线程读位置 (消费者) */

/* ---- IPS200PRO display (PWA 独占, 不与 display 线程并发) ---- */
static uint16 s_pwa_page_id = 0;
static uint16 s_pwa_label_ids[8] = {0};  /* [0]=title, [1..7]=ch1..7 */

static volatile uint32 s_pwa_loop_count;
static volatile uint32 s_pwa_last_tick;
static volatile uint32 s_pwa_param_polls;
static volatile uint32 s_pwa_param_updates;
static volatile uint32 s_pwa_osc_samples;
static volatile uint32 s_pwa_osc_drop_oldest;
static volatile uint32 s_pwa_osc_empty;
static volatile uint32 s_pwa_osc_sanitized;
static volatile uint32 s_pwa_osc_attempts;
static volatile uint32 s_pwa_osc_sent;
static volatile uint32 s_pwa_osc_fail;
static volatile uint32 s_pwa_osc_backoff_events;
static volatile uint16 s_pwa_osc_backoff_left;
static volatile uint8  s_pwa_osc_max_used;
static volatile uint8  s_pwa_stage = PWA_STAGE_INIT;

static const char *pwa_stage_name(uint8 stage)
{
    switch ((pwa_stage_enum)stage)
    {
    case PWA_STAGE_INIT:         return "INIT";
    case PWA_STAGE_LOOP:         return "LOOP";
    case PWA_STAGE_PARAM_RX:     return "PARAM_RX";
    case PWA_STAGE_PARAM_HANDLE: return "PARAM_HANDLE";
    case PWA_STAGE_OSC_SEND:     return "OSC_SEND";
    case PWA_STAGE_DELAY:        return "DELAY";
    default:                     return "UNKNOWN";
    }
}

/* --------------------------------------------------------------------------
 * pwa_decode_wheel_combo: combo 8-19 → (dir, param). param: 0=kp 1=ki 2=kd.
 *   combo = 8 + dir*3 + param (dir=0..3 FWD/BWD/LEFT/RIGHT, param=0..2 kp/ki/kd).
 *   非单轮 combo 返回 0. apply/get_info 共用, 消除三组 fallthrough 重复.
 * ------------------------------------------------------------------------ */
static int pwa_decode_wheel_combo(int combo, int *dir, int *param)
{
    if (combo < 8 || combo > 19) return 0;
    *dir   = (combo - 8) / 3;
    *param = (combo - 8) % 3;
    return 1;
}

/* --------------------------------------------------------------------------
 * pwa_apply_param: write val to the real parameter identified by (combo, ch).
 * ------------------------------------------------------------------------ */
static void pwa_apply_param(int combo, int ch, float val)
{
    switch (combo)
    {
    case 0: case 1: case 2: case 3:   /* per-direction PID kp/ki/kd (4-wheel sync) + 对角线增益 */
    {
        int dir = combo;
        /* [speed-pid-seg] PWA 无段选择通道: 写入经 broadcast 广播到全部 3 个
         * 距离段, 任意段切换后调参值仍生效; 分段差异化只在参数头按段改. */
        switch (ch)
        {
        case 1: for (int w=0; w<4; w++) speed_pid_params_broadcast(dir, w, SPEED_PID_FIELD_KP, val); break;
        case 2: for (int w=0; w<4; w++) speed_pid_params_broadcast(dir, w, SPEED_PID_FIELD_KI, val); break;
        case 3: for (int w=0; w<4; w++) speed_pid_params_broadcast(dir, w, SPEED_PID_FIELD_KD, val); break;
        case 4: speed_setpoint_bias_broadcast(dir, val); break;
        case 5: case 6: case 7: break;  /* 保留 (原 bRF/bLB/bRB 已并入对角线增益) */
        }
        speed_pid_apply_direction(g_speed_pid_direction);
        break;
    }
    case 4:   /* max_out 4 dirs (4-wheel sync) + start_zone */
    {
        switch (ch)
        {
        case 1: for (int w=0; w<4; w++) speed_pid_params_broadcast(0, w, SPEED_PID_FIELD_MAX_OUT, val); break;
        case 2: for (int w=0; w<4; w++) speed_pid_params_broadcast(1, w, SPEED_PID_FIELD_MAX_OUT, val); break;
        case 3: for (int w=0; w<4; w++) speed_pid_params_broadcast(2, w, SPEED_PID_FIELD_MAX_OUT, val); break;
        case 4: for (int w=0; w<4; w++) speed_pid_params_broadcast(3, w, SPEED_PID_FIELD_MAX_OUT, val); break;
        case 5: g_pwa_start_zone_distance_cm_first = val; break;
        }
        speed_pid_apply_direction(g_speed_pid_direction);
        break;
    }
    case 5:   /* profile[SEG0][FWD_BACK] + profile[SEG0][LATERAL] (0-50cm 档完整) */
    {
        switch (ch)
        {
        case 1: g_profile_grid[0][0].v_max = val; break;
        case 2: g_profile_grid[0][0].a_acc = val; break;
        case 3: g_profile_grid[0][0].a_dec = val; break;
        case 4: g_profile_grid[0][1].v_max = val; break;
        case 5: g_profile_grid[0][1].a_acc = val; break;
        case 6: g_profile_grid[0][1].a_dec = val; break;
        }
        break;
    }
    case 6:   /* profile[SEG1][FWD_BACK] + profile[SEG1][LATERAL] (50-100cm 档完整) */
    {
        switch (ch)
        {
        case 1: g_profile_grid[1][0].v_max = val; break;
        case 2: g_profile_grid[1][0].a_acc = val; break;
        case 3: g_profile_grid[1][0].a_dec = val; break;
        case 4: g_profile_grid[1][1].v_max = val; break;
        case 5: g_profile_grid[1][1].a_acc = val; break;
        case 6: g_profile_grid[1][1].a_dec = val; break;
        }
        break;
    }
    case 7:   /* profile[SEG2][FWD_BACK] + profile[SEG2][LATERAL] (>100cm 档完整) */
    {
        switch (ch)
        {
        case 1: g_profile_grid[2][0].v_max = val; break;
        case 2: g_profile_grid[2][0].a_acc = val; break;
        case 3: g_profile_grid[2][0].a_dec = val; break;
        case 4: g_profile_grid[2][1].v_max = val; break;
        case 5: g_profile_grid[2][1].a_acc = val; break;
        case 6: g_profile_grid[2][1].a_dec = val; break;
        }
        break;
    }
    case 27: case 28: case 29:   /* SEG0/SEG1/SEG2 独立 jerk */
    {
        int seg = combo - 27;
        /* [jerk-guard] jerk 必须为有限正值: 0/负/NaN/Inf 会被底层 S 曲线 sanitize
         * 成"无约束"(退化恒加速度), 但这里直接拒绝写入, 避免用户误以为"设 0 关掉
         * jerk"已生效而实际在跑退化曲线. */
        if (isnan(val) || isinf(val) || val <= 0.0f)
        {
            break;
        }
        switch (ch)
        {
        case 1: g_profile_grid[seg][0].j_acc = val; break;
        case 2: g_profile_grid[seg][0].j_dec = val; break;
        case 3: g_profile_grid[seg][1].j_acc = val; break;
        case 4: g_profile_grid[seg][1].j_dec = val; break;
        }
        break;
    }
    /* combo 8-19: 单轮 PID 微调. ch1-4 = LF/RF/LB/RB, param = kp/ki/kd */
    case 8: case 9: case 10: case 11: case 12: case 13:
    case 14: case 15: case 16: case 17: case 18: case 19:
    {
        int dir, param;
        pwa_decode_wheel_combo(combo, &dir, &param);
        if (ch >= 1 && ch <= 4)
        {
            /* [speed-pid-seg] 同 combo 0-3: 广播到全部距离段 */
            const int field = (param == 0) ? SPEED_PID_FIELD_KP :
                              (param == 1) ? SPEED_PID_FIELD_KI : SPEED_PID_FIELD_KD;
            speed_pid_params_broadcast(dir, ch-1, field, val);
            speed_pid_apply_direction(g_speed_pid_direction);
        }
        break;
    }
    case 20:   /* 涵道风扇档位脉宽 (ch1-6 = NfL/NfR/LfL/LfR/SfL/SfR, us 900-1980) */
    {
        int bucket = (ch - 1) / 2;   /* ch1-2→NORMAL(0), ch3-4→LONG(1), ch5-6→SHORT(2) */
        int side  = (ch - 1) % 2;    /* 奇数→LEFT(0), 偶数→RIGHT(1) */
        if (ch >= 1 && ch <= 6)      /* 边界保护: 防 bucket=(ch-1)/2 越界 g_duct_fan_pulse_us[3][2] */
        {
            float v = val;
            /* 边界限制 (电调协议 900-2100) + 最大限幅 (90%油门=1980us, 保护风扇) */
            if (v < (float)DUCT_FAN_PULSE_MIN_US)   v = (float)DUCT_FAN_PULSE_MIN_US;
            if (v > (float)DUCT_FAN_PULSE_LIMIT_US) v = (float)DUCT_FAN_PULSE_LIMIT_US;
            g_duct_fan_pulse_us[bucket][side] = v;
            duct_fan_refresh();   /* 改的是当前档 → 立即 pwm_duty 生效; 否则只更新表 */
        }
        break;
    }
    case 21:   /* 位置环 PD + 三档死区 */
    {
        switch (ch)
        {
        case 1: g_pos_kp = val; break;
        case 2: g_pos_kd = val; break;
        case 3: g_pos_kd_short = val; break;
        case 4: g_pos_deadband_cm_normal = val; break;
        case 5: g_pos_deadband_cm_long = val; break;
        case 6: g_pos_deadband_cm_short = val; break;
        }
        break;
    }
    case 22:   /* 位置环 KP taper 距离/倍率 */
    {
        switch (ch)
        {
        case 1: g_pos_taper_dist_1 = val; break;
        case 2: g_pos_taper_dist_2 = val; break;
        case 3: g_pos_taper_dist_3 = val; break;
        case 4: g_pos_kp_taper_scale_1 = val; break;
        case 5: g_pos_kp_taper_scale_2 = val; break;
        case 6: g_pos_kp_taper_scale_3 = val; break;
        }
        break;
    }
    case 23:   /* 位置环 KD taper 倍率 */
    {
        switch (ch)
        {
        case 1: g_pos_kd_taper_scale_1 = val; break;
        case 2: g_pos_kd_taper_scale_2 = val; break;
        case 3: g_pos_kd_taper_scale_3 = val; break;
        }
        break;
    }
    case 24:   /* HOLD 航向保持角度环 PID + 输出/积分限幅 + 输入死区 */
    {
        switch (ch)
        {
        case 1: SysAngleHoldPID_kp = val; break;
        case 2: SysAngleHoldPID_ki = val; break;
        case 3: SysAngleHoldPID_kd = val; break;
        case 4: SysAngleHoldPID_MaxI = val; break;
        case 5: SysAngleHoldPID_MaxO = val; break;
        case 6: SysAngleHoldPID_InputDeadZoneThr = val; break;
        }
        break;
    }
    case 25:   /* TURN 转向角度环 PID + 输出/积分限幅 + 输入死区 */
    {
        switch (ch)
        {
        case 1: SysAngleTurnPID_kp = val; break;
        case 2: SysAngleTurnPID_ki = val; break;
        case 3: SysAngleTurnPID_kd = val; break;
        case 4: SysAngleTurnPID_MaxI = val; break;
        case 5: SysAngleTurnPID_MaxO = val; break;
        case 6: SysAngleTurnPID_InputDeadZoneThr = val; break;
        }
        break;
    }
    case 26:   /* TURN 小误差段角度环 PID + 输出/积分限幅 */
    {
        switch (ch)
        {
        case 1: SysAngleTurnFinePID_kp = val; break;
        case 2: SysAngleTurnFinePID_ki = val; break;
        case 3: SysAngleTurnFinePID_kd = val; break;
        case 4: SysAngleTurnFinePID_MaxI = val; break;
        case 5: SysAngleTurnFinePID_MaxO = val; break;
        }
        break;
    }
    default: break;
    }
}

/* --------------------------------------------------------------------------
 * pwa_get_combo_title / pwa_get_param_info: 逆映射 (combo,ch) -> name + value.
 * ------------------------------------------------------------------------ */
static const char* pwa_get_combo_title(int combo)
{
    switch (combo)
    {
    case 0: return "前进 PID+对角增益";
    case 1: return "后退 PID+对角增益";
    case 2: return "左移 PID+对角增益";
    case 3: return "右移 PID+对角增益";
    case 4: return "限幅+发车距离";
    case 5: return "SEG0档 Profile(0-50cm)";
    case 6: return "SEG1档 Profile(50-100cm)";
    case 7: return "SEG2档 Profile(>100cm)";
    /* combo 8-19: 单轮 PID 微调 (4 方向 × 3 参数, ch1-4=LF/RF/LB/RB) */
    case 8:  return "前进 kp/轮";
    case 9:  return "前进 ki/轮";
    case 10: return "前进 kd/轮";
    case 11: return "后退 kp/轮";
    case 12: return "后退 ki/轮";
    case 13: return "后退 kd/轮";
    case 14: return "左移 kp/轮";
    case 15: return "左移 ki/轮";
    case 16: return "左移 kd/轮";
    case 17: return "右移 kp/轮";
    case 18: return "右移 ki/轮";
    case 19: return "右移 kd/轮";
    case 20: return "涵道风扇档位";
    case 21: return "位置环 PD+死区";
    case 22: return "位置环 KP Taper";
    case 23: return "位置环 KD Taper";
    case 24: return "航向保持角度环";
    case 25: return "转向角度环";
    case 26: return "转向小误差角度环";
    case 27: return "SEG0档 Jerk";
    case 28: return "SEG1档 Jerk";
    case 29: return "SEG2档 Jerk";
    default: return "保留";
    }
}

static void pwa_get_param_info(int combo, int ch, const char **name, float *value)
{
    *name = "(rsv)";
    *value = 0.0f;
    switch (combo)
    {
    case 0: case 1: case 2: case 3:
    {
        int dir = combo;
        /* [speed-pid-seg] 读当前生效距离段 (写入是广播, 各段一致; 参数头按段
         * 差异化后本读数 = 当前段实际生效值) */
        const int seg = speed_pid_segment_current();
        switch (ch)
        {
        case 1: *name = "kp";    *value = g_speed_pid_params_dir[dir][seg][0].kp; break;
        case 2: *name = "ki";    *value = g_speed_pid_params_dir[dir][seg][0].ki; break;
        case 3: *name = "kd";    *value = g_speed_pid_params_dir[dir][seg][0].kd; break;
        case 4: *name = "dGain"; *value = g_speed_setpoint_bias_dir[dir][seg]; break;
        case 5: *name = "(rsv)"; break;
        case 6: *name = "(rsv)"; break;
        case 7: *name = "(rsv)"; break;
        }
        break;
    }
    case 4:
    {
        switch (ch)
        {
        case 1: *name = "moF"; *value = g_speed_pid_params_dir[0][speed_pid_segment_current()][0].max_out; break;
        case 2: *name = "moB"; *value = g_speed_pid_params_dir[1][speed_pid_segment_current()][0].max_out; break;
        case 3: *name = "moL"; *value = g_speed_pid_params_dir[2][speed_pid_segment_current()][0].max_out; break;
        case 4: *name = "moR"; *value = g_speed_pid_params_dir[3][speed_pid_segment_current()][0].max_out; break;
        case 5: *name = "sZ";  *value = g_pwa_start_zone_distance_cm_first; break;
        }
        break;
    }
    case 5:
    {
        switch (ch)
        {
        case 1: *name = "0fv"; *value = g_profile_grid[0][0].v_max; break;
        case 2: *name = "0fa"; *value = g_profile_grid[0][0].a_acc; break;
        case 3: *name = "0fd"; *value = g_profile_grid[0][0].a_dec; break;
        case 4: *name = "0lv"; *value = g_profile_grid[0][1].v_max; break;
        case 5: *name = "0la"; *value = g_profile_grid[0][1].a_acc; break;
        case 6: *name = "0ld"; *value = g_profile_grid[0][1].a_dec; break;
        }
        break;
    }
    case 6:
    {
        switch (ch)
        {
        case 1: *name = "1fv"; *value = g_profile_grid[1][0].v_max; break;
        case 2: *name = "1fa"; *value = g_profile_grid[1][0].a_acc; break;
        case 3: *name = "1fd"; *value = g_profile_grid[1][0].a_dec; break;
        case 4: *name = "1lv"; *value = g_profile_grid[1][1].v_max; break;
        case 5: *name = "1la"; *value = g_profile_grid[1][1].a_acc; break;
        case 6: *name = "1ld"; *value = g_profile_grid[1][1].a_dec; break;
        }
        break;
    }
    case 7:
    {
        switch (ch)
        {
        case 1: *name = "2fv"; *value = g_profile_grid[2][0].v_max; break;
        case 2: *name = "2fa"; *value = g_profile_grid[2][0].a_acc; break;
        case 3: *name = "2fd"; *value = g_profile_grid[2][0].a_dec; break;
        case 4: *name = "2lv"; *value = g_profile_grid[2][1].v_max; break;
        case 5: *name = "2la"; *value = g_profile_grid[2][1].a_acc; break;
        case 6: *name = "2ld"; *value = g_profile_grid[2][1].a_dec; break;
        }
        break;
    }
    case 27: case 28: case 29:
    {
        int seg = combo - 27;
        static const char *names[3][4] = {
            {"0fJa", "0fJd", "0lJa", "0lJd"},
            {"1fJa", "1fJd", "1lJa", "1lJd"},
            {"2fJa", "2fJd", "2lJa", "2lJd"},
        };
        switch (ch)
        {
        case 1: *name = names[seg][0]; *value = g_profile_grid[seg][0].j_acc; break;
        case 2: *name = names[seg][1]; *value = g_profile_grid[seg][0].j_dec; break;
        case 3: *name = names[seg][2]; *value = g_profile_grid[seg][1].j_acc; break;
        case 4: *name = names[seg][3]; *value = g_profile_grid[seg][1].j_dec; break;
        }
        break;
    }
    /* combo 8-19: 单轮 PID 微调. ch1-4 = LF/RF/LB/RB, param = kp/ki/kd */
    case 8: case 9: case 10: case 11: case 12: case 13:
    case 14: case 15: case 16: case 17: case 18: case 19:
    {
        int dir, param;
        pwa_decode_wheel_combo(combo, &dir, &param);
        if (ch >= 1 && ch <= 4)
        {
            static const char *wn[3][4] = {
                {"LFkp","RFkp","LBkp","RBkp"},
                {"LFki","RFki","LBki","RBki"},
                {"LFkd","RFkd","LBkd","RBkd"},
            };
            SpeedPidParams *p = &g_speed_pid_params_dir[dir][speed_pid_segment_current()][ch-1];
            *name  = wn[param][ch-1];
            *value = (param == 0) ? p->kp : (param == 1) ? p->ki : p->kd;
        }
        break;
    }
    case 20:   /* 涵道风扇档位脉宽 (ch1-6 = NfL/NfR/LfL/LfR/SfL/SfR, us) */
    {
        int bucket = (ch - 1) / 2;
        int side  = (ch - 1) % 2;
        if (ch >= 1 && ch <= 6)
        {
            static const char *fan_names[3][2] = {
                {"NfL", "NfR"},  /* NORMAL 左/右 */
                {"LfL", "LfR"},  /* LONG   左/右 */
                {"SfL", "SfR"},  /* SHORT  左/右 */
            };
            *name  = fan_names[bucket][side];
            *value = g_duct_fan_pulse_us[bucket][side];
        }
        break;
    }
    case 21:
    {
        switch (ch)
        {
        case 1: *name = "pKp"; *value = g_pos_kp; break;
        case 2: *name = "pKd"; *value = g_pos_kd; break;
        case 3: *name = "kdS"; *value = g_pos_kd_short; break;
        case 4: *name = "dbN"; *value = g_pos_deadband_cm_normal; break;
        case 5: *name = "dbL"; *value = g_pos_deadband_cm_long; break;
        case 6: *name = "dbS"; *value = g_pos_deadband_cm_short; break;
        }
        break;
    }
    case 22:
    {
        switch (ch)
        {
        case 1: *name = "td1"; *value = g_pos_taper_dist_1; break;
        case 2: *name = "td2"; *value = g_pos_taper_dist_2; break;
        case 3: *name = "td3"; *value = g_pos_taper_dist_3; break;
        case 4: *name = "kpS1"; *value = g_pos_kp_taper_scale_1; break;
        case 5: *name = "kpS2"; *value = g_pos_kp_taper_scale_2; break;
        case 6: *name = "kpS3"; *value = g_pos_kp_taper_scale_3; break;
        }
        break;
    }
    case 23:
    {
        switch (ch)
        {
        case 1: *name = "kdS1"; *value = g_pos_kd_taper_scale_1; break;
        case 2: *name = "kdS2"; *value = g_pos_kd_taper_scale_2; break;
        case 3: *name = "kdS3"; *value = g_pos_kd_taper_scale_3; break;
        }
        break;
    }
    case 24:
    {
        switch (ch)
        {
        case 1: *name = "hKp"; *value = SysAngleHoldPID_kp; break;
        case 2: *name = "hKi"; *value = SysAngleHoldPID_ki; break;
        case 3: *name = "hKd"; *value = SysAngleHoldPID_kd; break;
        case 4: *name = "hMI"; *value = SysAngleHoldPID_MaxI; break;
        case 5: *name = "hMO"; *value = SysAngleHoldPID_MaxO; break;
        case 6: *name = "hDb"; *value = SysAngleHoldPID_InputDeadZoneThr; break;
        }
        break;
    }
    case 25:
    {
        switch (ch)
        {
        case 1: *name = "tKp"; *value = SysAngleTurnPID_kp; break;
        case 2: *name = "tKi"; *value = SysAngleTurnPID_ki; break;
        case 3: *name = "tKd"; *value = SysAngleTurnPID_kd; break;
        case 4: *name = "tMI"; *value = SysAngleTurnPID_MaxI; break;
        case 5: *name = "tMO"; *value = SysAngleTurnPID_MaxO; break;
        case 6: *name = "tDb"; *value = SysAngleTurnPID_InputDeadZoneThr; break;
        }
        break;
    }
    case 26:
    {
        switch (ch)
        {
        case 1: *name = "tfKp"; *value = SysAngleTurnFinePID_kp; break;
        case 2: *name = "tfKi"; *value = SysAngleTurnFinePID_ki; break;
        case 3: *name = "tfKd"; *value = SysAngleTurnFinePID_kd; break;
        case 4: *name = "tfMI"; *value = SysAngleTurnFinePID_MaxI; break;
        case 5: *name = "tfMO"; *value = SysAngleTurnFinePID_MaxO; break;
        }
        break;
    }
    default: break;
    }
}

/* --------------------------------------------------------------------------
 * pwa_handle_param: handle one param from official debug_param_analysis.
 *   ch=8: switch combo (0..29). ch=1..7: apply to current combo's parameter.
 * ------------------------------------------------------------------------ */
static void pwa_handle_param(uint8 ch, float val)
{
    if (PWA_MONITOR_ONLY_ENABLED) {
        (void)ch;
        (void)val;
        return;
    }

    if (ch == 8)
    {
        int combo = (int)val;
        if (combo < 0) combo = 0;
        if (combo >= PWA_COMBO_COUNT) combo = PWA_COMBO_COUNT - 1;
        g_pwa_combo = combo;
    }
    else if (ch >= 1 && ch <= PWA_PARAM_CHANNELS)
    {
        pwa_apply_param(g_pwa_combo, ch, val);
    }
}

/* --------------------------------------------------------------------------
 * pwa_oscilloscope_send: 从环形 buffer 取一帧发送.
 *   buffer 空则跳过 (中断还没采到). 数据 memcpy 到 g_pwa_osc_buf 后再 send
 *   (oscilloscope_config 时 data_buffer 指针定死 g_pwa_osc_buf).
 *   并发安全: 线程读 tail 时短暂关中断, 避免 ISR 满队列丢旧帧时同时改 tail.
 * ------------------------------------------------------------------------ */
static uint8 pwa_sum_u8(const uint8 *buffer, uint32 length)
{
    uint8 sum = 0;
    while (length--)
    {
        sum += *buffer++;
    }
    return sum;
}

static uint8 pwa_osc_ring_used(uint8 head, uint8 tail)
{
    return (head >= tail) ? (uint8)(head - tail)
                          : (uint8)(PWA_OSC_RING_SIZE + head - tail);
}

static uint8 pwa_osc_ring_next(uint8 index)
{
    return (uint8)((index + 1u) % PWA_OSC_RING_SIZE);
}

static float pwa_osc_sanitize_float(float value)
{
    if (isnan(value) || isinf(value))
    {
        s_pwa_osc_sanitized++;
        return 0.0f;
    }
    if (value > PWA_OSC_VALUE_LIMIT)
    {
        s_pwa_osc_sanitized++;
        return PWA_OSC_VALUE_LIMIT;
    }
    if (value < -PWA_OSC_VALUE_LIMIT)
    {
        s_pwa_osc_sanitized++;
        return -PWA_OSC_VALUE_LIMIT;
    }
    return value;
}

static void pwa_osc_sanitize_slot(float *slot)
{
    for (uint8 i = 0; i < PWA_OSC_CHANNEL_NUM; i++)
    {
        slot[i] = pwa_osc_sanitize_float(slot[i]);
    }
}

static uint8 pwa_oscilloscope_send(void)
{
    uint8 packet[4 + PWA_OSC_CHANNEL_NUM * sizeof(float)];
    uint8 packet_size = (uint8)(4u + PWA_OSC_CHANNEL_NUM * sizeof(float));
    uint32 remain;

    rt_base_t level = rt_hw_interrupt_disable();
    if (g_pwa_osc_ring_tail == g_pwa_osc_ring_head)
    {
        rt_hw_interrupt_enable(level);
        s_pwa_osc_empty++;
        return 1u;  /* buffer 空: 中断未采到新数据, 跳过本帧 */
    }
    memcpy(g_pwa_osc_buf, g_pwa_osc_ring[g_pwa_osc_ring_tail], sizeof(g_pwa_osc_buf));
    g_pwa_osc_ring_tail = pwa_osc_ring_next(g_pwa_osc_ring_tail);
    rt_hw_interrupt_enable(level);

    packet[0] = 0xAAu;
    packet[1] = (uint8)(0x10u | PWA_OSC_CHANNEL_NUM);
    packet[2] = 0u;
    packet[3] = packet_size;
    memcpy(&packet[4], g_pwa_osc_buf, sizeof(g_pwa_osc_buf));
    packet[2] = pwa_sum_u8(packet, packet_size);

    remain = wifi_spi_pwa_send_buffer(packet, packet_size);
    if (remain == 0u)
    {
        s_pwa_osc_sent++;
        return 1u;
    }

    s_pwa_osc_fail++;
    return 0u;
}

static float pwa_angle_debug_wrap_error(float error_deg)
{
    while (error_deg > 180.0f) error_deg -= 360.0f;
    while (error_deg < -180.0f) error_deg += 360.0f;
    return error_deg;
}

#if PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ANGLE_PID
static float pwa_angle_debug_gyro_z_dps(void)
{
    return motion_gyro_z_dps_get();
}
#endif /* PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ANGLE_PID */

#if PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SINGLE
static PidTuningWheel pwa_speed_step_view_wheel(void)
{
    int wheel = PID_TUNING_SPEED_STEP_VIEW_WHEEL;
    if (wheel < PID_TUNING_WHEEL_LF || wheel > PID_TUNING_WHEEL_RB) {
        wheel = PID_TUNING_SELECTED_WHEEL;
    }
    return (PidTuningWheel)wheel;
}
#endif /* PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SINGLE */

#if PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_IMU_RAW
typedef struct
{
    float gyro_z_dps;
    float acc_x_g;
    float acc_y_g;
    float acc_dist_x_cm;
    float acc_dist_y_cm;
} PwaImuRawSnapshot;

#if ACCEL_ODOM_ENABLED
static void pwa_imu_raw_fill_accel_odom(PwaImuRawSnapshot *snap)
{
    AccelOdomState odom = accel_odom_get();
    snap->acc_x_g = odom.acc_x_g;
    snap->acc_y_g = odom.acc_y_g;
    snap->acc_dist_x_cm = odom.dist_x_cm;
    snap->acc_dist_y_cm = odom.dist_y_cm;
}
#endif /* ACCEL_ODOM_ENABLED */

static void pwa_imu_raw_read_imu1(PwaImuRawSnapshot *snap)
{
    snap->gyro_z_dps = imu963ra_gyro_transition(imu963ra_gyro_z) - IMU_offset[2];
#if ACCEL_ODOM_ENABLED
    pwa_imu_raw_fill_accel_odom(snap);
#endif
}

#if IMU2_ENABLED
static void pwa_imu_raw_read_imu2(PwaImuRawSnapshot *snap)
{
    snap->gyro_z_dps = imu963ra_b_gyro_transition(imu963ra_b_gyro_z) - IMU_offset_b[2];
#if ACCEL_ODOM_ENABLED
    pwa_imu_raw_fill_accel_odom(snap);
#endif
}
#endif

static PwaImuRawSnapshot pwa_imu_raw_snapshot(void)
{
    PwaImuRawSnapshot snap = {0};
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY
    if (g_imu1_alive) {
        pwa_imu_raw_read_imu1(&snap);
    }
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
#if IMU2_ENABLED
    if (g_imu2_alive) {
        pwa_imu_raw_read_imu2(&snap);
    }
#endif
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
    if (g_imu1_alive && g_imu2_alive) {
        PwaImuRawSnapshot imu1 = {0};
        PwaImuRawSnapshot imu2 = {0};
        pwa_imu_raw_read_imu1(&imu1);
#if IMU2_ENABLED
        pwa_imu_raw_read_imu2(&imu2);
#endif
        snap.gyro_z_dps = (imu1.gyro_z_dps + imu2.gyro_z_dps) * 0.5f;
#if ACCEL_ODOM_ENABLED
        pwa_imu_raw_fill_accel_odom(&snap);
#endif
    } else if (g_imu1_alive) {
        pwa_imu_raw_read_imu1(&snap);
#if IMU2_ENABLED
    } else if (g_imu2_alive) {
        pwa_imu_raw_read_imu2(&snap);
#endif
    }
#endif
    return snap;
}
#endif /* PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_IMU_RAW */

/* --------------------------------------------------------------------------
 * pwa_osc_sample: 2ms interrupt sample entry (called by PIT_CH0).
 *   采 8 通道存 ring[head], 满则丢最旧帧保最新数据.
 *   Target/encoder 同属 PIT_CH0 上下文 → 同一拍配对, 无假相位差.
 *   注: float 4 字节对齐读写在 Cortex-M7 上 atomic, 示波器仅做调试观测.
 * ------------------------------------------------------------------------ */
void pwa_osc_sample(void)
{
    uint8 next = pwa_osc_ring_next(g_pwa_osc_ring_head);
    if (next == g_pwa_osc_ring_tail)
    {
        g_pwa_osc_ring_tail = pwa_osc_ring_next(g_pwa_osc_ring_tail);
        s_pwa_osc_drop_oldest++;  /* 发送慢于采样时保最新帧, 避免上位机看起来卡在旧数据 */
    }
    float *slot = g_pwa_osc_ring[g_pwa_osc_ring_head];
#if PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ADC_SPEED_MONITOR
    {
        uint8 sample_wheel = (uint8)pwa_monitor_adc_wheel_for_sample(
            (unsigned int)s_pwa_osc_samples);

        /* One PWM-synchronized ADC attempt per 2ms control tick. Each wheel
         * refreshes every 8ms; invalid attempts are sent as negative states. */
        i_loop_ctrl_sample_pwm_synchronized((i_loop_wheel_t)sample_wheel);
        for (uint8 wheel = 0u; wheel < I_LOOP_CHANNEL_COUNT; ++wheel)
        {
            i_loop_wheel_t i_loop_wheel = (i_loop_wheel_t)wheel;
            slot[wheel] = (float)pwa_monitor_adc_trace_value(
                (unsigned int)i_loop_ctrl_get_raw_adc(i_loop_wheel),
                (pwa_monitor_sample_status_t)
                    i_loop_ctrl_get_last_sample_status(i_loop_wheel));
        }
        slot[4] = (float)encoder_Left_F_speed;
        slot[5] = (float)encoder_Right_F_speed;
        slot[6] = (float)encoder_Left_B_speed;
        slot[7] = (float)encoder_Right_B_speed;
    }
#elif PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_ANGLE_PID
    slot[0] = current_angle;
    slot[1] = AngleSetpoint;
    slot[2] = pwa_angle_debug_wrap_error(AngleSetpoint - current_angle);
    slot[3] = pwa_angle_debug_gyro_z_dps();
    slot[4] = SysAnglePID_out;
    slot[5] = (float)g_motion_angle_pid_mode;
    slot[6] = (float)((current_angle_start_flag ? 1u : 0u) |
                      (SysAnglePID_flag ? 2u : 0u) |
                      (speed_static_ff_hold_gate_is_blocked() ? 4u : 0u));
    slot[7] = 0.0f;
#elif PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SUMMARY
    slot[0] = fabsf(pid_tuning_get_common_speed_target());
    slot[1] = fabsf(pid_tuning_get_wheel_feedback(PID_TUNING_WHEEL_LF));
    slot[2] = fabsf(pid_tuning_get_wheel_feedback(PID_TUNING_WHEEL_RF));
    slot[3] = fabsf(pid_tuning_get_wheel_feedback(PID_TUNING_WHEEL_LB));
    slot[4] = fabsf(pid_tuning_get_wheel_feedback(PID_TUNING_WHEEL_RB));
    slot[5] = (float)pid_tuning_speed_step_is_running();
    slot[6] = (float)pid_tuning_speed_step_remaining_ms();
    slot[7] = 0.0f;
#elif PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_SPEED_STEP_SINGLE
    {
        PidTuningWheel wheel = pwa_speed_step_view_wheel();
        slot[0] = pid_tuning_get_wheel_target(wheel);
        slot[1] = pid_tuning_get_wheel_feedback(wheel);
        slot[2] = pid_tuning_get_wheel_error(wheel);
        slot[3] = pid_tuning_get_wheel_output(wheel);
        slot[4] = (float)wheel;
        slot[5] = (float)pid_tuning_speed_step_is_running();
        slot[6] = (float)pid_tuning_speed_step_remaining_ms();
        slot[7] = (float)speed_control_get_applied_pwm(wheel);
    }
#elif PWA_OSC_LAYOUT_MODE == PWA_OSC_LAYOUT_IMU_RAW
    {
        PwaImuRawSnapshot imu = pwa_imu_raw_snapshot();
        slot[0] = imu.gyro_z_dps;
        slot[1] = imu.acc_x_g;
        slot[2] = imu.acc_y_g;
        slot[3] = current_angle;
        slot[4] = current_position.x;
        slot[5] = current_position.y;
        slot[6] = imu.acc_dist_x_cm;
        slot[7] = imu.acc_dist_y_cm;
    }
#else
    slot[0] = fabsf(g_pwa_move_speed_target_pulse);
    slot[1] = fabsf((float)encoder_Left_F_speed);    /* LF */
    slot[2] = fabsf((float)encoder_Right_F_speed);   /* RF */
    slot[3] = fabsf((float)encoder_Left_B_speed);    /* LB */
    slot[4] = fabsf((float)encoder_Right_B_speed);   /* RB */
    slot[5] = fabsf(g_pwa_move_delta_x_cm);
    slot[6] = fabsf(g_pwa_move_delta_y_cm);
    slot[7] = g_pwa_move_target_dist_cm;
#endif
    pwa_osc_sanitize_slot(slot);
    g_pwa_osc_ring_head = next;
    s_pwa_osc_samples++;
    {
        uint8 used = pwa_osc_ring_used(g_pwa_osc_ring_head, g_pwa_osc_ring_tail);
        if (used > s_pwa_osc_max_used)
        {
            s_pwa_osc_max_used = used;
        }
    }
}

/* --------------------------------------------------------------------------
 * pwa_display_init: IPS200PRO 初始化 + 创建调参页 + 8 个 label.
 * ------------------------------------------------------------------------ */
static void pwa_display_init(void)
{
    /* ips200pro_init 内部已 set_format/font/optimize. 传 NULL 不建首页 (避免与 PWA 页重名).
       set_direction 须在 page_create 前设才对该页有效 (ips200pro 注释). */
    ips200pro_init(NULL, IPS200PRO_TITLE_BOTTOM, 20);
    ips200pro_set_direction(IPS200PRO_CROSSWISE);  /* 横屏 320×240 (label 宽 320 需横屏) */
    s_pwa_page_id = ips200pro_page_create("PWA Tune");  /* 创建 PWA 页 (内部自动 page_switch) */
    if (s_pwa_page_id == 0) return;
    s_pwa_label_ids[0] = ips200pro_label_create(0, 0, 320, 24);
    for (int i = 0; i < 7; i++)
        s_pwa_label_ids[i+1] = ips200pro_label_create(0, 28 + i*24, 320, 24);
}

/* --------------------------------------------------------------------------
 * pwa_display_update: 刷新调参页 (标题 + 7 通道参数名 + 当前值).
 * ------------------------------------------------------------------------ */
static void pwa_display_update(void)
{
    if (s_pwa_page_id == 0) return;
    int combo = g_pwa_combo;
    ips200pro_label_printf(s_pwa_label_ids[0], "%s C%d: %s",
                           MOTION_PARAMETER_VARIANT_LABEL, combo, pwa_get_combo_title(combo));
    for (int i = 0; i < 7; i++)
    {
        const char *name;
        float value;
        pwa_get_param_info(combo, i+1, &name, &value);
        ips200pro_label_printf(s_pwa_label_ids[i+1], "ch%d %-6s=%9.3f", i+1, name, value);
    }
}

/* --------------------------------------------------------------------------
 * pwa_thread_entry: PWA 线程入口 (由 wifi_spi_demo 在 PWA_ENABLED=1 时创建).
 *   独占 wifi_spi (seekfree_assistant V1 协议) + 独占 IPS200PRO (调参页).
 * ------------------------------------------------------------------------ */
/* --------------------------------------------------------------------------
 * pwa_display_thread_entry: 显示刷新独立线程.
 *   label_printf 发软 SPI 包 (7 个) 阻塞几十-上百 ms, 若在 PWA 主线程会挤压
 *   参数解析的 read_buffer polling 时机 → 参数收不到. 独立线程优先级低 (20),
 *   不抢占 PWA 主线程 (15). WIFI_SPI(硬SPI1) 与 IPS200PRO(软SPI B14/15) 不共用.
 *   并发安全: 显示线程读 g_pwa_combo/g_speed_pid_params_dir (PWA 线程写),
 *   volatile float 4 字节对齐读 atomic 无撕裂.
 * ------------------------------------------------------------------------ */
static void pwa_display_thread_entry(void *parameter)
{
    (void)parameter;
    pwa_display_init();
    while (1)
    {
        pwa_display_update();
        rt_thread_mdelay(200);  /* 200ms 刷新 (独立线程, 不阻塞示波器/参数解析) */
    }
}

void pwa_thread_entry(void *parameter)
{
    (void)parameter;
    uint8 param_poll_div = PWA_PARAM_POLL_DIV - 1u;
    uint8 osc_send_div = PWA_OSC_SEND_DIV - 1u;
    uint8 osc_consecutive_fail = 0u;

    /* wifi_spi 回调挂载 + V1 示波器配置. PWA 使用短超时回调, 防止 WiFi-SPI 卡住调参线程. */
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI_PWA);
    seekfree_assistant_oscilloscope_config(&g_pwa_osc_cfg, PWA_OSC_CHANNEL_NUM, g_pwa_osc_buf);

    /* 显示刷新独立线程 (优先级 20 低于 PWA 主线程 15, label_printf 不再阻塞参数解析) */
    if (!PWA_MONITOR_ONLY_ENABLED && display_enabled)
    {
        rt_thread_t disp_tid = rt_thread_create("pwa_disp", pwa_display_thread_entry,
                                                 RT_NULL, 2048, 20, 10);
        if (disp_tid != RT_NULL)
            rt_thread_startup(disp_tid);
    }

    while (1)
    {
        s_pwa_stage = PWA_STAGE_LOOP;
        s_pwa_loop_count++;
        s_pwa_last_tick = rt_tick_get();

        /* 参数解析: 20ms 一次, 轮询发生时先收后发, 优先主动 polling WIFI_SPI RX */
        if (++param_poll_div >= PWA_PARAM_POLL_DIV)
        {
            param_poll_div = 0;
            s_pwa_stage = PWA_STAGE_PARAM_RX;
            s_pwa_param_polls++;
            seekfree_assistant_debug_param_analysis(&g_pwa_debug_para);

            s_pwa_stage = PWA_STAGE_PARAM_HANDLE;
            for (uint8 i = 0; i < SEEKFREE_ASSISTANT_DEBUG_PARAM_MAX; i++)
            {
                if (g_pwa_debug_para.update_flag[i])
                {
                    g_pwa_debug_para.update_flag[i] = 0;
                    pwa_handle_param(i + 1, g_pwa_debug_para.data[i]);  /* i=0→ch1 ... i=7→ch8 */
                    s_pwa_param_updates++;
                }
            }
        }

        /* 示波器发送: 默认 20ms 一帧. 采样按控制周期 (CONTROL_LOOP_PERIOD_MS), 发送降频避免 V1 TCP/WiFi-SPI 长跑压垮参数下行. */
        if (s_pwa_osc_backoff_left != 0u)
        {
            s_pwa_osc_backoff_left--;
        }
        else if (++osc_send_div >= PWA_OSC_SEND_DIV)
        {
            osc_send_div = 0u;
            s_pwa_stage = PWA_STAGE_OSC_SEND;
            s_pwa_osc_attempts++;
            if (pwa_oscilloscope_send())
            {
                osc_consecutive_fail = 0u;
            }
            else if (++osc_consecutive_fail >= PWA_OSC_FAIL_LIMIT)
            {
                osc_consecutive_fail = 0u;
                s_pwa_osc_backoff_left = PWA_OSC_BACKOFF_LOOPS;
                s_pwa_osc_backoff_events++;
            }
        }

        s_pwa_stage = PWA_STAGE_DELAY;
        rt_thread_mdelay(CONTROL_LOOP_PERIOD_MS);
    }
}

void pwa_status(void)
{
    LOG_I("[PWA] stage=%s(%u) loop=%u last_tick=%u poll=%u update=%u combo=%d start_zone=%d.%02d\r\n",
               pwa_stage_name(s_pwa_stage),
               (unsigned)s_pwa_stage,
               (unsigned)s_pwa_loop_count,
               (unsigned)s_pwa_last_tick,
               (unsigned)s_pwa_param_polls,
               (unsigned)s_pwa_param_updates,
               g_pwa_combo,
               (int)g_pwa_start_zone_distance_cm_first,
               (int)(fabsf(g_pwa_start_zone_distance_cm_first - (int)g_pwa_start_zone_distance_cm_first) * 100.0f));
    LOG_I("[PWA-OSC] div=%u attempt/sent/fail=%u/%u/%u backoff=%u left=%u\r\n",
               (unsigned)PWA_OSC_SEND_DIV,
               (unsigned)s_pwa_osc_attempts,
               (unsigned)s_pwa_osc_sent,
               (unsigned)s_pwa_osc_fail,
               (unsigned)s_pwa_osc_backoff_events,
               (unsigned)s_pwa_osc_backoff_left);
    LOG_I("[PWA-OSC-RING] sample=%u drop_old=%u empty=%u sanitize=%u used=%u max=%u head=%u tail=%u\r\n",
               (unsigned)s_pwa_osc_samples,
               (unsigned)s_pwa_osc_drop_oldest,
               (unsigned)s_pwa_osc_empty,
               (unsigned)s_pwa_osc_sanitized,
               (unsigned)pwa_osc_ring_used(g_pwa_osc_ring_head, g_pwa_osc_ring_tail),
               (unsigned)s_pwa_osc_max_used,
               (unsigned)g_pwa_osc_ring_head,
               (unsigned)g_pwa_osc_ring_tail);
    LOG_I("[PWA-WIFI] calls send/read=%u/%u timeout send/read=%u/%u busy send/read=%u/%u fifo=%u mutex=%u last=%02X/%u bytes=%u\r\n",
               (unsigned)wifi_spi_get_pwa_send_calls(),
               (unsigned)wifi_spi_get_pwa_read_calls(),
               (unsigned)wifi_spi_get_pwa_send_timeouts(),
               (unsigned)wifi_spi_get_pwa_read_timeouts(),
               (unsigned)wifi_spi_get_pwa_send_busy_skips(),
               (unsigned)wifi_spi_get_pwa_read_busy_skips(),
               (unsigned)wifi_spi_get_fifo_used(),
               (unsigned)wifi_spi_get_mutex(),
               (unsigned)wifi_spi_get_last_reply_cmd(),
               (unsigned)wifi_spi_get_last_reply_len(),
               (unsigned)wifi_spi_get_read_bytes());
}
MSH_CMD_EXPORT(pwa_status, print PWA runtime and WIFI-SPI safety counters);

#endif /* PWA_ENABLED */

#include "My_all_headfile.h"

/* ============================================================================
 * PWA implementation. See parameter_wifi_adjustment.h for design.
 * 使用 seekfree_assistant V2 官方协议 (匹配最新版逐飞助手上位机):
 *   - 示波器: oscilloscope_config + oscilloscope_send (帧 0xAA | check_sum | 0x10 | ...)
 *   - 参数:   debug_param_analysis (帧 0x55 | check_sum | 0x20 | ch | float)
 * PWA=1 时独占 wifi_spi (不创建 joystick 线程) + 独占 IPS200PRO (不创建 display 线程).
 * All code guarded by PWA_ENABLED (default 0 = empty translation unit).
 * ========================================================================== */

#ifndef PWA_ENABLED
#define PWA_ENABLED  (0)
#endif

#if PWA_ENABLED

#include <string.h>
#include <math.h>

/* --------------------------------------------------------------------------
 * Globals
 * ------------------------------------------------------------------------ */
int g_pwa_combo = 0;                     /* current combo 0..9, set by ch8 */

static seekfree_assistant_oscilloscope_struct g_pwa_osc_cfg;
static float g_pwa_osc_buf[PWA_OSC_CHANNEL_NUM];
static seekfree_assistant_debug_param_struct g_pwa_debug_para = {0};

/* ---- 5ms 中断采样环形 buffer (SPSC: PIT_CH0 中断生产, PWA 线程消费) ---- */
static float g_pwa_osc_ring[PWA_OSC_RING_SIZE][PWA_OSC_CHANNEL_NUM];
static volatile uint8 g_pwa_osc_ring_head;  /* 中断写位置 (生产者) */
static volatile uint8 g_pwa_osc_ring_tail;  /* 线程读位置 (消费者) */

/* ---- IPS200PRO display (PWA 独占, 不与 display 线程并发) ---- */
static uint16 s_pwa_page_id = 0;
static uint16 s_pwa_label_ids[8] = {0};  /* [0]=title, [1..7]=ch1..7 */
static int s_pwa_display_cnt = 0;

/* --------------------------------------------------------------------------
 * pwa_apply_param: write val to the real parameter identified by (combo, ch).
 * ------------------------------------------------------------------------ */
static void pwa_apply_param(int combo, int ch, float val)
{
    switch (combo)
    {
    case 0: case 1: case 2: case 3:   /* per-direction PID kp/ki/kd (4-wheel sync) + bias */
    {
        int dir = combo;
        switch (ch)
        {
        case 1: for (int w=0; w<4; w++) g_speed_pid_params_dir[dir][w].kp = val; break;
        case 2: for (int w=0; w<4; w++) g_speed_pid_params_dir[dir][w].ki = val; break;
        case 3: for (int w=0; w<4; w++) g_speed_pid_params_dir[dir][w].kd = val; break;
        case 4: g_speed_setpoint_bias_dir[dir][0] = val; break;
        case 5: g_speed_setpoint_bias_dir[dir][1] = val; break;
        case 6: g_speed_setpoint_bias_dir[dir][2] = val; break;
        case 7: g_speed_setpoint_bias_dir[dir][3] = val; break;
        }
        speed_pid_apply_direction(g_speed_pid_direction);
        break;
    }
    case 4:   /* max_out 4 dirs (4-wheel sync) + profile[NORMAL][FWD_BACK] */
    {
        switch (ch)
        {
        case 1: for (int w=0; w<4; w++) g_speed_pid_params_dir[0][w].max_out = val; break;
        case 2: for (int w=0; w<4; w++) g_speed_pid_params_dir[1][w].max_out = val; break;
        case 3: for (int w=0; w<4; w++) g_speed_pid_params_dir[2][w].max_out = val; break;
        case 4: for (int w=0; w<4; w++) g_speed_pid_params_dir[3][w].max_out = val; break;
        case 5: g_profile_grid[0][0].v_max = val; break;
        case 6: g_profile_grid[0][0].a_acc = val; break;
        case 7: g_profile_grid[0][0].a_dec = val; break;
        }
        speed_pid_apply_direction(g_speed_pid_direction);
        break;
    }
    case 5:   /* profile[NORMAL][LATERAL] + profile[LONG][FWD_BACK] + start_zone */
    {
        switch (ch)
        {
        case 1: g_profile_grid[0][1].v_max = val; break;
        case 2: g_profile_grid[0][1].a_acc = val; break;
        case 3: g_profile_grid[0][1].a_dec = val; break;
        case 4: g_profile_grid[1][0].v_max = val; break;
        case 5: g_profile_grid[1][0].a_acc = val; break;
        case 6: g_profile_grid[1][0].a_dec = val; break;
        case 7: g_pwa_start_zone_distance_cm_first = val; break;
        }
        break;
    }
    case 6:   /* profile[LONG][LATERAL] + profile[SHORT][FWD_BACK] */
    {
        switch (ch)
        {
        case 1: g_profile_grid[1][1].v_max = val; break;
        case 2: g_profile_grid[1][1].a_acc = val; break;
        case 3: g_profile_grid[1][1].a_dec = val; break;
        case 4: g_profile_grid[2][0].v_max = val; break;
        case 5: g_profile_grid[2][0].a_acc = val; break;
        case 6: g_profile_grid[2][0].a_dec = val; break;
        }
        break;
    }
    case 7:   /* profile[SHORT][LATERAL] */
    {
        switch (ch)
        {
        case 1: g_profile_grid[2][1].v_max = val; break;
        case 2: g_profile_grid[2][1].a_acc = val; break;
        case 3: g_profile_grid[2][1].a_dec = val; break;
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
    case 0: return "FWD PID+bias";
    case 1: return "BWD PID+bias";
    case 2: return "LEFT PID+bias";
    case 3: return "RIGHT PID+bias";
    case 4: return "max_out+N-FB";
    case 5: return "N-LAT+L-FB+SZ";
    case 6: return "L-LAT+S-FB";
    case 7: return "S-LAT";
    default: return "reserved";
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
        switch (ch)
        {
        case 1: *name = "kp";    *value = g_speed_pid_params_dir[dir][0].kp; break;
        case 2: *name = "ki";    *value = g_speed_pid_params_dir[dir][0].ki; break;
        case 3: *name = "kd";    *value = g_speed_pid_params_dir[dir][0].kd; break;
        case 4: *name = "bLF";   *value = g_speed_setpoint_bias_dir[dir][0]; break;
        case 5: *name = "bRF";   *value = g_speed_setpoint_bias_dir[dir][1]; break;
        case 6: *name = "bLB";   *value = g_speed_setpoint_bias_dir[dir][2]; break;
        case 7: *name = "bRB";   *value = g_speed_setpoint_bias_dir[dir][3]; break;
        }
        break;
    }
    case 4:
    {
        switch (ch)
        {
        case 1: *name = "moF"; *value = g_speed_pid_params_dir[0][0].max_out; break;
        case 2: *name = "moB"; *value = g_speed_pid_params_dir[1][0].max_out; break;
        case 3: *name = "moL"; *value = g_speed_pid_params_dir[2][0].max_out; break;
        case 4: *name = "moR"; *value = g_speed_pid_params_dir[3][0].max_out; break;
        case 5: *name = "Nfv"; *value = g_profile_grid[0][0].v_max; break;
        case 6: *name = "Nfa"; *value = g_profile_grid[0][0].a_acc; break;
        case 7: *name = "Nfd"; *value = g_profile_grid[0][0].a_dec; break;
        }
        break;
    }
    case 5:
    {
        switch (ch)
        {
        case 1: *name = "Nlv"; *value = g_profile_grid[0][1].v_max; break;
        case 2: *name = "Nla"; *value = g_profile_grid[0][1].a_acc; break;
        case 3: *name = "Nld"; *value = g_profile_grid[0][1].a_dec; break;
        case 4: *name = "Lfv"; *value = g_profile_grid[1][0].v_max; break;
        case 5: *name = "Lfa"; *value = g_profile_grid[1][0].a_acc; break;
        case 6: *name = "Lfd"; *value = g_profile_grid[1][0].a_dec; break;
        case 7: *name = "sZ";  *value = g_pwa_start_zone_distance_cm_first; break;
        }
        break;
    }
    case 6:
    {
        switch (ch)
        {
        case 1: *name = "Llv"; *value = g_profile_grid[1][1].v_max; break;
        case 2: *name = "Lla"; *value = g_profile_grid[1][1].a_acc; break;
        case 3: *name = "Lld"; *value = g_profile_grid[1][1].a_dec; break;
        case 4: *name = "Sfv"; *value = g_profile_grid[2][0].v_max; break;
        case 5: *name = "Sfa"; *value = g_profile_grid[2][0].a_acc; break;
        case 6: *name = "Sfd"; *value = g_profile_grid[2][0].a_dec; break;
        }
        break;
    }
    case 7:
    {
        switch (ch)
        {
        case 1: *name = "Slv"; *value = g_profile_grid[2][1].v_max; break;
        case 2: *name = "Sla"; *value = g_profile_grid[2][1].a_acc; break;
        case 3: *name = "Sld"; *value = g_profile_grid[2][1].a_dec; break;
        }
        break;
    }
    default: break;
    }
}

/* --------------------------------------------------------------------------
 * pwa_handle_param: handle one param from official debug_param_analysis.
 *   ch=8: switch combo (0..9). ch=1..7: apply to current combo's parameter.
 * ------------------------------------------------------------------------ */
static void pwa_handle_param(uint8 ch, float val)
{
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
 * pwa_oscilloscope_send: 从环形 buffer 取一帧发送 (SPSC 消费者).
 *   buffer 空则跳过 (中断还没采到). 数据 memcpy 到 g_pwa_osc_buf 后再 send
 *   (oscilloscope_config 时 data_buffer 指针定死 g_pwa_osc_buf).
 *   并发安全: 线程读 ring[tail] 期间, 中断只写 ring[head] (head!=tail 时不覆盖 tail).
 * ------------------------------------------------------------------------ */
static void pwa_oscilloscope_send(void)
{
    if (g_pwa_osc_ring_tail == g_pwa_osc_ring_head)
    {
        return;  /* buffer 空: 中断未采到新数据, 跳过本帧 */
    }
    memcpy(g_pwa_osc_buf, g_pwa_osc_ring[g_pwa_osc_ring_tail], sizeof(g_pwa_osc_buf));
    g_pwa_osc_ring_tail = (uint8)((g_pwa_osc_ring_tail + 1u) % PWA_OSC_RING_SIZE);
    seekfree_assistant_oscilloscope_send(&g_pwa_osc_cfg);
}

/* --------------------------------------------------------------------------
 * pwa_osc_sample: 5ms 中断采样入口 (PIT_CH0 调用, SPSC 生产者).
 *   采 7 通道存 ring[head], 满则丢新数据 (PWA 线程跟不上时保已有时序连续).
 *   Target/encoder 同属 PIT_CH0 上下文 → 同一拍配对, 无假相位差.
 *   注: ch5/6 距离在 motion_model 更新, float 4 字节对齐读 atomic 无撕裂.
 * ------------------------------------------------------------------------ */
void pwa_osc_sample(void)
{
    uint8 next = (uint8)((g_pwa_osc_ring_head + 1u) % PWA_OSC_RING_SIZE);
    if (next == g_pwa_osc_ring_tail)
    {
        return;  /* buffer 满: 丢新数据保时序连续 */
    }
    float *slot = g_pwa_osc_ring[g_pwa_osc_ring_head];
    slot[0] = fabsf(VLeft_F.Target);
    slot[1] = fabsf((float)encoder_Left_F_speed);    /* LF */
    slot[2] = fabsf((float)encoder_Right_F_speed);   /* RF */
    slot[3] = fabsf((float)encoder_Left_B_speed);    /* LB */
    slot[4] = fabsf((float)encoder_Right_B_speed);   /* RB */
    slot[5] = g_pwa_move_total_dist_cm - g_pwa_move_remain_dist_cm;
    slot[6] = g_pwa_move_total_dist_cm;
    g_pwa_osc_ring_head = next;
}

/* --------------------------------------------------------------------------
 * pwa_display_init: IPS200PRO 初始化 + 创建调参页 + 8 个 label.
 * ------------------------------------------------------------------------ */
static void pwa_display_init(void)
{
    ips200pro_init("PWA Tune", IPS200PRO_TITLE_BOTTOM, 20);
    s_pwa_page_id = ips200pro_page_create("PWA Tune");
    if (s_pwa_page_id == 0) return;
    ips200pro_page_switch(s_pwa_page_id, PAGE_ANIM_OFF);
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
    ips200pro_label_printf(s_pwa_label_ids[0], "Combo %d: %s", combo, pwa_get_combo_title(combo));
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
 *   独占 wifi_spi (seekfree_assistant V2 协议) + 独占 IPS200PRO (调参页).
 * ------------------------------------------------------------------------ */
void pwa_thread_entry(void *parameter)
{
    (void)parameter;
    uint8 osc_param_cnt = 0;  /* 参数解析降频计数 (每 20 次=100ms 解析一次) */

    /* wifi_spi 回调挂载 + V2 示波器配置 */
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    seekfree_assistant_oscilloscope_config(&g_pwa_osc_cfg, PWA_OSC_CHANNEL_NUM, g_pwa_osc_buf);

    /* IPS200PRO 调参页 (如果 display_enabled) */
    if (display_enabled)
        pwa_display_init();

    while (1)
    {
        /* 示波器发送: 5ms 一帧 (200Hz 匹配速度环, 从 5ms 中断 ring 取数据) */
        pwa_oscilloscope_send();

        /* 参数解析: 降频到 100ms (参数下发低频, 无需 5ms 解析, 省 SPI 带宽给示波器) */
        if (++osc_param_cnt >= 20)
        {
            osc_param_cnt = 0;
            seekfree_assistant_debug_param_analysis(&g_pwa_debug_para);
            for (uint8 i = 0; i < SEEKFREE_ASSISTANT_DEBUG_PARAM_MAX; i++)
            {
                if (g_pwa_debug_para.update_flag[i])
                {
                    g_pwa_debug_para.update_flag[i] = 0;
                    pwa_handle_param(i + 1, g_pwa_debug_para.data[i]);  /* i=0→ch1 ... i=7→ch8 */
                }
            }
        }

        /* IPS200PRO 调参页刷新 (200ms 一次, 不阻塞 5ms 示波器节拍) */
        if (display_enabled && ++s_pwa_display_cnt >= 40)
        {
            s_pwa_display_cnt = 0;
            pwa_display_update();
        }

        rt_thread_mdelay(5);  /* 5ms 节拍 (200Hz) */
    }
}

#endif /* PWA_ENABLED */

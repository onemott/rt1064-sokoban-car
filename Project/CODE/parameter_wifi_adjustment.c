#include "My_all_headfile.h"

/* ============================================================================
 * PWA implementation. See parameter_wifi_adjustment.h for design.
 * 使用 seekfree_assistant V1 官方协议 (与 E6_08_wifi_spi_oscilloscope_demo 例程一致):
 *   - 示波器: seekfree_assistant_oscilloscope_data (全局) + oscilloscope_send
 *   - 参数:   seekfree_assistant_data_analysis + seekfree_assistant_parameter[]/update_flag[]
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

/* ---- IPS200PRO display (PWA 独占, 不与 display 线程并发) ---- */
static uint16 s_pwa_page_id = 0;
static uint16 s_pwa_label_ids[8] = {0};  /* [0]=title, [1..7]=ch1..7 */
static int s_pwa_display_cnt = 0;

/* --------------------------------------------------------------------------
 * pwa_apply_param: write val to the real parameter identified by (combo, ch).
 *   See parameter_wifi_adjustment_README.txt for full mapping table.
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
        case 4: g_speed_setpoint_bias_dir[dir][0] = val; break;  /* LF */
        case 5: g_speed_setpoint_bias_dir[dir][1] = val; break;  /* RF */
        case 6: g_speed_setpoint_bias_dir[dir][2] = val; break;  /* LB */
        case 7: g_speed_setpoint_bias_dir[dir][3] = val; break;  /* RB */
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
 *   供 IPS200PRO 显示用. value 取代表轮 (LF, 4 轮同步时).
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
 * pwa_handle_param: handle one param from seekfree_assistant_data_analysis.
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
 * pwa_oscilloscope_send: 填全局 seekfree_assistant_oscilloscope_data + send (V1 API).
 *   与例程 E6_08 调用方式一致: 填 data[] + channel_num, 再 oscilloscope_send.
 * ------------------------------------------------------------------------ */
static void pwa_oscilloscope_send(void)
{
    /* ch0: |theoretical target| (4 wheels share same |target|, use LF) */
    seekfree_assistant_oscilloscope_data.data[0] = fabsf(VLeft_F.Target);
    /* ch1..4: |actual wheel speed| (encoder pulses/5ms) */
    seekfree_assistant_oscilloscope_data.data[1] = fabsf((float)encoder_Left_F_speed);    /* LF */
    seekfree_assistant_oscilloscope_data.data[2] = fabsf((float)encoder_Right_F_speed);   /* RF */
    seekfree_assistant_oscilloscope_data.data[3] = fabsf((float)encoder_Left_B_speed);    /* LB */
    seekfree_assistant_oscilloscope_data.data[4] = fabsf((float)encoder_Right_B_speed);   /* RB */
    /* ch5: traveled distance (cm) = total - remain */
    seekfree_assistant_oscilloscope_data.data[5] = g_pwa_move_total_dist_cm - g_pwa_move_remain_dist_cm;
    /* ch6: total set distance (cm) */
    seekfree_assistant_oscilloscope_data.data[6] = g_pwa_move_total_dist_cm;

    seekfree_assistant_oscilloscope_data.channel_num = PWA_OSC_CHANNEL_NUM;
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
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
 *   独占 wifi_spi (seekfree_assistant V1 协议) + 独占 IPS200PRO (调参页).
 *   调用方式与 E6_08 例程一致: oscilloscope_send → data_analysis.
 * ------------------------------------------------------------------------ */
void pwa_thread_entry(void *parameter)
{
    (void)parameter;

    /* wifi_spi 回调挂载 (V1: 不需 oscilloscope_config, 用全局 oscilloscope_data) */
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);

    /* IPS200PRO 调参页 (如果 display_enabled) */
    if (display_enabled)
        pwa_display_init();

    while (1)
    {
        /* 示波器发送 (V1: 填全局 data + send) */
        pwa_oscilloscope_send();

        /* 参数解析 (V1: data_analysis 填全局 parameter[]/update_flag[]) */
        seekfree_assistant_data_analysis();
        for (uint8 i = 0; i < SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT; i++)
        {
            if (seekfree_assistant_parameter_update_flag[i])
            {
                seekfree_assistant_parameter_update_flag[i] = 0;
                pwa_handle_param(i + 1, seekfree_assistant_parameter[i]);  /* i=0→ch1 ... i=7→ch8 */
            }
        }

        /* IPS200PRO 调参页刷新 (约 200ms 一次) */
        if (display_enabled && ++s_pwa_display_cnt >= 10)
        {
            s_pwa_display_cnt = 0;
            pwa_display_update();
        }

        rt_thread_mdelay(20);
    }
}

#endif /* PWA_ENABLED */

#include "My_all_headfile.h" 


void infor_test(void)
{
	    static float debug_rpm[4] = {0,0,0,0};
    static int sel = 0;
    static int step = 20;
    static uint8_t body_mode = 0;
    static int sel_body = 0; // 0:angle 1:speed 2:omega
    static float dbg_angle_deg = 0.0f, dbg_speed_mps = 0.0f, dbg_omega = 0.0f;
    static float step_angle = 5.0f;
    static float step_speed = 0.05f;
    static float step_omega = 0.1f;
			
        if(rt_sem_trytake(key1_sem) == RT_EOK)
        { 
            if(body_mode){ sel_body = (sel_body + 1) % 3; }
            else { sel = (sel + 1) & 3; }
            rt_mb_send(buzzer_mailbox, 1);
        }
        if(rt_sem_trytake(key2_sem) == RT_EOK)
        {
            if(body_mode){ if(sel_body==0) dbg_angle_deg += step_angle; else if(sel_body==1) dbg_speed_mps += step_speed; else dbg_omega += step_omega; }
            else { debug_rpm[sel] += step; mecanum_apply_wheel_speed_rpm(debug_rpm); }
            rt_mb_send(buzzer_mailbox, 1);
        }
        if(rt_sem_trytake(key3_sem) == RT_EOK)
        {
            if(body_mode){ if(sel_body==0) dbg_angle_deg -= step_angle; else if(sel_body==1) dbg_speed_mps -= step_speed; else dbg_omega -= step_omega; }
            else { debug_rpm[sel] -= step; mecanum_apply_wheel_speed_rpm(debug_rpm); }
            rt_mb_send(buzzer_mailbox, 1);
        }
        if(rt_sem_trytake(key4_sem) == RT_EOK)
        {
            if(body_mode){ if(sel_body==0) dbg_angle_deg=0.0f; else if(sel_body==1) dbg_speed_mps=0.0f; else dbg_omega=0.0f; }
            else { debug_rpm[0]=0;debug_rpm[1]=0;debug_rpm[2]=0;debug_rpm[3]=0; mecanum_apply_wheel_speed_rpm(debug_rpm); }
            rt_mb_send(buzzer_mailbox, 1);
        }
        if(rt_sem_trytake(key5_sem) == RT_EOK)
        {
            if(body_mode){ body_mode=0; }
            else { body_mode=1; }
            rt_mb_send(buzzer_mailbox, 1);
        }

        if(body_mode){
            move_omnidirectional(dbg_angle_deg, dbg_speed_mps, dbg_omega, 0);
        }

        ips200_show_string(0,160, sel==0?"FL":"  ");
        ips200_show_string(40,160, sel==1?"FR":"  ");
        ips200_show_string(80,160, sel==2?"RL":"  ");
        ips200_show_string(160,160, sel==3?"RR":"  ");
        ips200_show_int(0,176,(int)debug_rpm[0],4);
        ips200_show_int(40,176,(int)debug_rpm[1],4);
        ips200_show_int(80,176,(int)debug_rpm[2],4);
        ips200_show_int(160,176,(int)debug_rpm[3],4);
        ips200_show_string(0,192,"PWM");
        ips200_show_int(0,208,(int)VLeft_F.Out,5);
        ips200_show_int(40,208,(int)VRight_F.Out,5);
        ips200_show_int(80,208,(int)VLeft_B.Out,5);
        ips200_show_int(160,208,(int)VRight_B.Out,5);

        ips200_show_string(0,224, body_mode?"BV":"WS");
        ips200_show_string(24,224, sel_body==0?"ang":"   ");
        ips200_show_string(48,224, sel_body==1?"spd":"   ");
        ips200_show_string(72,224, sel_body==2?"om":"   ");
        ips200_show_int(0,240,(int)dbg_angle_deg,5);
        ips200_show_int(40,240,(int)(dbg_speed_mps*1000),6);
        ips200_show_int(80,240,(int)(dbg_omega*57.29578f),6);

}
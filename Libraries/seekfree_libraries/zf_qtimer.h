/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		qtimer
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/
 
#ifndef _zf_qtimer_h
#define _zf_qtimer_h



#include "common.h"
#include "fsl_qtmr.h"

// ============================================================================
// ENCODER_MODE_QUAD — 编码器模式总开关 (2026-06-27 增, 配合硬件由方向编码器
// 切换到正交编码器用).
//   0 = 方向编码器 (Count & Direction, QTIMER mode = kQTMR_PriSrcRiseEdgeSecDir)
//       保留 1 根 PULSE + 1 根 DIR 两路独立信号;
//   1 = 正交编码器 (Quadrature, QTIMER mode = kQTMR_QuadCountMode, 4x 解码)
//       需硬件已切换为 A/B 两相 90° 输出的编码器, 同时 motion_model.h
//       里的 ENCODER_LINES 必须从 1024 切到 4096 (= 1024 物理线 × 4x 解码).
//   默认 0: 不动现状, 行为完全等价于改动前.
// ============================================================================
#ifndef ENCODER_MODE_QUAD
#define ENCODER_MODE_QUAD  (0)
#endif

typedef enum
{
    QTIMER1_ENCODER1_CH1_C0  = 2 * 2, 
    QTIMER1_ENCODER2_CH1_C2  = 3 * 2,
                                    
    QTIMER2_ENCODER1_CH1_C3  = 4 * 2,                                            
    QTIMER2_ENCODER2_CH1_C5  = 5 * 2, 
                                    
    QTIMER3_ENCODER1_CH1_B16 = 6 * 2, QTIMER3_ENCODER1_CH1_C6,                        
    QTIMER3_ENCODER2_CH1_B18 = 7 * 2, QTIMER3_ENCODER2_CH1_C8,                         
                                    
    QTIMER4_ENCODER1_CH1_C9  = 8 * 2,
    QTIMER4_ENCODER2_CH1_C11 = 9 * 2,
}encoder_channel1_enum;             
                                    
typedef enum                        
{                                   
    QTIMER1_ENCODER1_CH2_C1  = 2 * 2,
    QTIMER1_ENCODER2_CH2_C24 = 3 * 2,
                                            
    QTIMER2_ENCODER1_CH2_C4  = 4 * 2, QTIMER2_ENCODER1_CH2_C25,
    QTIMER2_ENCODER2_CH2_C25 = 5 * 2,
                                   
    QTIMER3_ENCODER1_CH2_B17 = 6 * 2, QTIMER3_ENCODER1_CH2_C7,                         
    QTIMER3_ENCODER2_CH2_B19 = 7 * 2, QTIMER3_ENCODER2_CH2_C26,  
                                            
    QTIMER4_ENCODER1_CH2_C10 = 8 * 2,
    QTIMER4_ENCODER2_CH2_C27 = 9 * 2,
}encoder_channel2_enum;

typedef enum
{
    QTIMER1_ENCODER1 = 2,
    QTIMER1_ENCODER2,
    
    QTIMER2_ENCODER1,
    QTIMER2_ENCODER2,
    
    QTIMER3_ENCODER1,
    QTIMER3_ENCODER2,
    
    QTIMER4_ENCODER1,
    QTIMER4_ENCODER2,
}encoder_index_enum;

int16   encoder_get_count       (encoder_index_enum encoder_n);
void    encoder_clear_count     (encoder_index_enum encoder_n);

void    encoder_quad_init       (encoder_index_enum encoder_n, encoder_channel1_enum ch1_pin, encoder_channel2_enum ch2_pin);
void    encoder_dir_init        (encoder_index_enum encoder_n, encoder_channel1_enum ch1_pin, encoder_channel2_enum ch2_pin);





#endif
 

#ifndef _zf_device_imu963ra_h
#define _zf_device_imu963ra_h
#include "My_all_headfile.h" 

#ifdef __cplusplus
extern "C" {
#endif

//====================================================Hardware SPI Configuration====================================================
#define IMU963RA_SPI_SPEED                          (10 * 1000 * 1000)          
#define IMU963RA_SPI                                (SPI_4        )             
#define IMU963RA_SPC_PIN                            (SPI4_SCK_C23 )             
#define IMU963RA_SDI_PIN                            (SPI4_MOSI_C22)             
#define IMU963RA_SDO_PIN                            (SPI4_MISO_C21)             
//====================================================Hardware SPI Configuration====================================================

#define IMU963RA_CS_PIN                             C20                         
#define IMU963RA_CS(x)                              (x? (gpio_set(IMU963RA_CS_PIN,1)): (gpio_set(IMU963RA_CS_PIN,0)))

#define IMU963RA_TIMEOUT_COUNT                      0x00FF                      

// IMU1/IMU2 共用启动零漂校准策略.
#define IMU963RA_OFFSET_WARMUP_MS                   (500u)
#define IMU963RA_OFFSET_DISCARD_SAMPLES             (50u)
#define IMU963RA_OFFSET_SAMPLE_COUNT                (200u)
#define IMU963RA_OFFSET_SAMPLE_DELAY_MS             (10u)

// [gyro-recalib 2026-08-16] 关卡间静止窗口零漂复标定参数（总开关 IMU_GYRO_OFFSET_RECALIB_ENABLED
//   真源在 project_compile_switches.h）。与启动校准不同：复标定采样的是"已减旧零偏"的角速度残差，
//   新零偏 = 旧零偏 + 残差均值，不需要也不重读 SPI（避免与 1kHz PIT 采样抢总线）。
//   时序约束：丢弃 + 采样总时长 = (IMU_RECALIB_DISCARD_SAMPLES + IMU_RECALIB_SAMPLE_COUNT)
//   × IMU_RECALIB_SAMPLE_PERIOD_MS，必须完整落在发车停稳后"等有效图 + 求解"的静止窗口内。
#define IMU_RECALIB_DISCARD_SAMPLES                 (30u)
#define IMU_RECALIB_SAMPLE_COUNT                    (150u)
#define IMU_RECALIB_SAMPLE_PERIOD_MS                (10u)
// 旋转判定阈值 (dps)：静止时 |残差| 峰值远低于此值，求解器最慢旋转角速度高于此值；
// 采样中一旦超过即认为车在旋转，放弃本次复标定、保留旧零偏。数值属安全护栏，用户可调。
#define IMU_RECALIB_MOTION_ABORT_DPS                (5.0f)

// IMU1/IMU2 共用加速度计 ODR。CTRL1_XL 保持 +/-8G, 只由这里选择 ODR.
#ifndef IMU_ACCEL_SAMPLE_RATE_HZ
#define IMU_ACCEL_SAMPLE_RATE_HZ                    (833u)
#endif

#define IMU963RA_ACC_RANGE_8G_BITS                  (0x0C)

#if (IMU_ACCEL_SAMPLE_RATE_HZ == 52u)
#define IMU963RA_ACC_ODR_BITS                       (0x30)
#elif (IMU_ACCEL_SAMPLE_RATE_HZ == 833u)
#define IMU963RA_ACC_ODR_BITS                       (0x70)
#else
#error "IMU_ACCEL_SAMPLE_RATE_HZ 只支持 52u 或 833u"
#endif

#define IMU963RA_ACC_SAMPLE                         (IMU963RA_ACC_ODR_BITS | IMU963RA_ACC_RANGE_8G_BITS)

//================================================Internal Register Addresses of IMU963RA================================================
#define IMU963RA_DEV_ADDR                           0x6B                        
#define IMU963RA_SPI_W                              0x00
#define IMU963RA_SPI_R                              0x80

#define IMU963RA_FUNC_CFG_ACCESS                    0x01
#define IMU963RA_PIN_CTRL                           0x02
#define IMU963RA_S4S_TPH_L                          0x04
#define IMU963RA_S4S_TPH_H                          0x05
#define IMU963RA_S4S_RR                             0x06
#define IMU963RA_FIFO_CTRL1                         0x07
#define IMU963RA_FIFO_CTRL2                         0x08
#define IMU963RA_FIFO_CTRL3                         0x09
#define IMU963RA_FIFO_CTRL4                         0x0A
#define IMU963RA_COUNTER_BDR_REG1                   0x0B
#define IMU963RA_COUNTER_BDR_REG2                   0x0C
#define IMU963RA_INT1_CTRL                          0x0D
#define IMU963RA_INT2_CTRL                          0x0E
#define IMU963RA_WHO_AM_I                           0x0F
#define IMU963RA_CTRL1_XL                           0x10
#define IMU963RA_CTRL2_G                            0x11
#define IMU963RA_CTRL3_C                            0x12
#define IMU963RA_CTRL4_C                            0x13
#define IMU963RA_CTRL5_C                            0x14
#define IMU963RA_CTRL6_C                            0x15
#define IMU963RA_CTRL7_G                            0x16
#define IMU963RA_CTRL8_XL                           0x17
#define IMU963RA_CTRL9_XL                           0x18
#define IMU963RA_CTRL10_C                           0x19
#define IMU963RA_ALL_INT_SRC                        0x1A
#define IMU963RA_WAKE_UP_SRC                        0x1B
#define IMU963RA_TAP_SRC                            0x1C
#define IMU963RA_D6D_SRC                            0x1D
#define IMU963RA_STATUS_REG                         0x1E
#define IMU963RA_OUT_TEMP_L                         0x20
#define IMU963RA_OUT_TEMP_H                         0x21
#define IMU963RA_OUTX_L_G                           0x22
#define IMU963RA_OUTX_H_G                           0x23
#define IMU963RA_OUTY_L_G                           0x24
#define IMU963RA_OUTY_H_G                           0x25
#define IMU963RA_OUTZ_L_G                           0x26
#define IMU963RA_OUTZ_H_G                           0x27
#define IMU963RA_OUTX_L_A                           0x28
#define IMU963RA_OUTX_H_A                           0x29
#define IMU963RA_OUTY_L_A                           0x2A
#define IMU963RA_OUTY_H_A                           0x2B
#define IMU963RA_OUTZ_L_A                           0x2C
#define IMU963RA_OUTZ_H_A                           0x2D
#define IMU963RA_EMB_FUNC_STATUS_MAINPAGE           0x35
#define IMU963RA_FSM_STATUS_A_MAINPAGE              0x36
#define IMU963RA_FSM_STATUS_B_MAINPAGE              0x37
#define IMU963RA_STATUS_MASTER_MAINPAGE             0x39
#define IMU963RA_FIFO_STATUS1                       0x3A
#define IMU963RA_FIFO_STATUS2                       0x3B
#define IMU963RA_TIMESTAMP0                         0x40
#define IMU963RA_TIMESTAMP1                         0x41
#define IMU963RA_TIMESTAMP2                         0x42
#define IMU963RA_TIMESTAMP3                         0x43
#define IMU963RA_TAP_CFG0                           0x56
#define IMU963RA_TAP_CFG1                           0x57
#define IMU963RA_TAP_CFG2                           0x58
#define IMU963RA_TAP_THS_6D                         0x59
#define IMU963RA_INT_DUR2                           0x5A
#define IMU963RA_WAKE_UP_THS                        0x5B
#define IMU963RA_WAKE_UP_DUR                        0x5C
#define IMU963RA_FREE_FALL                          0x5D
#define IMU963RA_MD1_CFG                            0x5E
#define IMU963RA_MD2_CFG                            0x5F
#define IMU963RA_S4S_ST_CMD_CODE                    0x60
#define IMU963RA_S4S_DT_REG                         0x61
#define IMU963RA_I3C_BUS_AVB                        0x62
#define IMU963RA_INTERNAL_FREQ_FINE                 0x63
#define IMU963RA_INT_OIS                            0x6F
#define IMU963RA_CTRL1_OIS                          0x70
#define IMU963RA_CTRL2_OIS                          0x71
#define IMU963RA_CTRL3_OIS                          0x72
#define IMU963RA_X_OFS_USR                          0x73
#define IMU963RA_Y_OFS_USR                          0x74
#define IMU963RA_Z_OFS_USR                          0x75
#define IMU963RA_FIFO_DATA_OUT_TAG                  0x78
#define IMU963RA_FIFO_DATA_OUT_X_L                  0x79
#define IMU963RA_FIFO_DATA_OUT_X_H                  0x7A
#define IMU963RA_FIFO_DATA_OUT_Y_L                  0x7B
#define IMU963RA_FIFO_DATA_OUT_Y_H                  0x7C
#define IMU963RA_FIFO_DATA_OUT_Z_L                  0x7D
#define IMU963RA_FIFO_DATA_OUT_Z_H                  0x7E

//Sensor Hub Related Registers: FUNC_CFG_ACCESS and SHUB_REG_ACCESS bits must be set to 1 to access correctly
#define IMU963RA_SENSOR_HUB_1                       0x02 
#define IMU963RA_SENSOR_HUB_2                       0x03 
#define IMU963RA_SENSOR_HUB_3                       0x04 
#define IMU963RA_SENSOR_HUB_4                       0x05 
#define IMU963RA_SENSOR_HUB_5                       0x06 
#define IMU963RA_SENSOR_HUB_6                       0x07 
#define IMU963RA_SENSOR_HUB_7                       0x08 
#define IMU963RA_SENSOR_HUB_8                       0x09 
#define IMU963RA_SENSOR_HUB_9                       0x0A 
#define IMU963RA_SENSOR_HUB_10                      0x0B 
#define IMU963RA_SENSOR_HUB_11                      0x0C 
#define IMU963RA_SENSOR_HUB_12                      0x0D 
#define IMU963RA_SENSOR_HUB_13                      0x0E 
#define IMU963RA_SENSOR_HUB_14                      0x0F 
#define IMU963RA_SENSOR_HUB_15                      0x10 
#define IMU963RA_SENSOR_HUB_16                      0x11 
#define IMU963RA_SENSOR_HUB_17                      0x12 
#define IMU963RA_SENSOR_HUB_18                      0x13 
#define IMU963RA_MASTER_CONFIG                      0x14 
#define IMU963RA_SLV0_ADD                           0x15 
#define IMU963RA_SLV0_SUBADD                        0x16 
#define IMU963RA_SLV0_CONFIG                        0x17 
#define IMU963RA_SLV1_ADD                           0x18 
#define IMU963RA_SLV1_SUBADD                        0x19 
#define IMU963RA_SLV1_CONFIG                        0x1A 
#define IMU963RA_SLV2_ADD                           0x1B 
#define IMU963RA_SLV2_SUBADD                        0x1C 
#define IMU963RA_SLV2_CONFIG                        0x1D 
#define IMU963RA_SLV3_ADD                           0x1E 
#define IMU963RA_SLV3_SUBADD                        0x1F 
#define IMU963RA_SLV3_CONFIG                        0x20 
#define IMU963RA_DATAWRITE_SLV0                     0x21 
#define IMU963RA_STATUS_MASTER                      0x22

#define IMU963RA_MAG_ADDR                           0x0D                        
#define IMU963RA_MAG_OUTX_L                         0x00
#define IMU963RA_MAG_CONTROL1                       0x09
#define IMU963RA_MAG_CONTROL2                       0x0A
#define IMU963RA_MAG_FBR                            0x0B
#define IMU963RA_MAG_CHIP_ID                        0x0D

// 陀螺仪运行期采样率。支持值:
//   1000u: PIT 1ms, gyro ODR 1.66kHz (稳定基线)
//   2000u: PIT 500us, gyro ODR 3.33kHz (ISR/SPI 负载更高)
// RT-Thread tick 是 1ms, 因此亚毫秒采样必须通过 pit_interrupt_us()
// 使用硬件 PIT, 不能用 rt_timer / rt_thread_mdelay().
#ifndef IMU_GYRO_SAMPLE_RATE_HZ
#define IMU_GYRO_SAMPLE_RATE_HZ                    (1000u)
#endif

#if (IMU_GYRO_SAMPLE_RATE_HZ == 1000u)
#define IMU_GYRO_SAMPLE_US                         (1000u)
#define IMU_GYRO_SAMPLE_DT_S                       (0.001f)
#define IMU963RA_GYR_SAMPLE                        (0x8C)  // ODR 1.66kHz, +/-2000dps
#elif (IMU_GYRO_SAMPLE_RATE_HZ == 2000u)
#define IMU_GYRO_SAMPLE_US                         (500u)
#define IMU_GYRO_SAMPLE_DT_S                       (0.0005f)
#define IMU963RA_GYR_SAMPLE                        (0x9C)  // ODR 3.33kHz, +/-2000dps
#else
#error "IMU_GYRO_SAMPLE_RATE_HZ 只支持 1000u 或 2000u"
#endif

/* [gyro-integrity 2026-08-19] IMU1/IMU2 共用护栏。阈值属安全护栏不是 PID。
 * 总开关/子开关真源见 project_compile_switches.h 的 IMU_GYRO_*_ACTIVE；
 * 本块数值只在对应 ACTIVE 路径里被引用，关宏后不进入热路径。
 *   IMU_GYRO_FUSION_CROSSCHECK_DPS : |ω1-ω2| 超过则不平均。有 last 时：一只相对
 *     last 跳变超 IMU_GYRO_SPIKE_JUMP_MAX_DPS 则丢该只；两只都跳选距 last 更近；
 *     两只都没跳则选离 last 更远的跟转源（避免冻结尾随）。无 last 时选 |ω| 较小者。
 *   IMU_GYRO_SPIKE_ABS_MAX_DPS     : 去偏后 |ω| 超过则丢本拍（有 prev 保持 prev，
 *     无 prev 本拍按 0，不建立 prev）。首拍同时受 IMU_GYRO_SPIKE_JUMP_MAX_DPS
 *     约束，避免介于 JUMP 与 ABS 之间的坏帧写成 prev 后把真样本全部挡住。
 *   IMU_GYRO_SPIKE_JUMP_MAX_DPS    : |ω-ω_prev| 超过则保持 prev、不更新 prev。
 *   IMU_GYRO_DT_MIN_S / MAX_S      : 由 IMU_GYRO_SAMPLE_DT_S 派生。MAX 夹顶防
 *     长间隔一次灌入过大切片；MIN 只是预期下限说明，正间隔低于 MIN 仍用真实 dt，
 *     避免 PIT 补跑把过小间隔替换成 IMU_GYRO_SAMPLE_DT_S 而多积一拍。
 *   IMU963RA_STATUS_GDA_MASK       : STATUS_REG 陀螺数据就绪位。 */
#define IMU_GYRO_FUSION_CROSSCHECK_DPS              (50.0f)
#define IMU_GYRO_SPIKE_ABS_MAX_DPS                  (800.0f)
#define IMU_GYRO_SPIKE_JUMP_MAX_DPS                 (400.0f)
#define IMU_GYRO_DT_MIN_S                           (IMU_GYRO_SAMPLE_DT_S * 0.5f)
#define IMU_GYRO_DT_MAX_S                           (IMU_GYRO_SAMPLE_DT_S * 3.0f)
#define IMU963RA_STATUS_GDA_MASK                    (0x02u)

#define IMU963RA_MAG_SAMPLE                         (0x19)                      

//================================================Internal Register Addresses of IMU963RA================================================

extern int16 imu963ra_acc_x,  imu963ra_acc_y,  imu963ra_acc_z;
extern int16 imu963ra_gyro_x, imu963ra_gyro_y, imu963ra_gyro_z;
extern int16 imu963ra_mag_x,  imu963ra_mag_y,  imu963ra_mag_z;

void imu963ra_get_acc (void);
void imu963ra_get_gyro (void);
void imu963ra_get_mag (void);

uint8 imu963ra_init (void);

float imu963ra_acc_transition(int16 acc_value);
float imu963ra_gyro_transition(int16 gyro_value) ;
float imu963ra_mag_transition(int16 mag_value) ;

extern float IMU_offset[3];
extern float IMU_acc_offset[2];

extern float gyro_x_dps ;     // 物理单位：度/秒
extern float gyro_y_dps ;     // 物理单位：度/秒
/* 仅尖峰或互证 ACTIVE 时才 volatile：线程（PWA/复标定）与 ISR 同读去偏后 ω。
 * 两者都关则与历史一致，非 volatile，避免关宏后仍多一次内存屏障。 */
#if IMU_GYRO_SPIKE_GUARD_ACTIVE || IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
extern volatile float gyro_z_dps ;     // 物理单位：度/秒
#else
extern float gyro_z_dps ;     // 物理单位：度/秒
#endif

#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
/* 只 enable DWT CYCCNT，不清零（isr_timing 可能共用）。have_stamp=0 返回
 * IMU_GYRO_SAMPLE_DT_S 并记下 stamp；之后用真实间隔，夹到 IMU_GYRO_DT_MAX_S。 */
void imu_gyro_integrity_dwt_ensure(void);
float imu_gyro_integrate_dt_s(uint8 *have_stamp);
#endif
#if IMU_GYRO_SPIKE_GUARD_ACTIVE
/* 去偏后护栏。超 IMU_GYRO_SPIKE_ABS_MAX_DPS / IMU_GYRO_SPIKE_JUMP_MAX_DPS
 * 则不更新 prev。无 prev 且超幅值返回 0。 */
float imu_gyro_spike_guard(float now, float *prev, uint8 *have_prev);
#endif
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
/* |w1-w2|<=IMU_GYRO_FUSION_CROSSCHECK_DPS 则平均；否则按跳变/冻结规则选一只。
 * publish 给积分与 motion_gyro_z_dps_get() 共用。 */
float imu_gyro_fusion_crosscheck(float w1, float w2, float last_published, uint8 have_last);
void imu_gyro_publish_z_dps(float w);
extern volatile float g_gyro_z_published_dps;
extern volatile uint8 g_gyro_z_published_valid;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
/* 无 prev：矩形 w_now*dt 并记下 prev；有 prev：0.5*(w_now+w_prev)*dt。 */
float imu_gyro_trap_step(float w_now, float *w_prev, uint8 *have_prev, float dt);
#endif
#if IMU_GYRO_STATUS_READY_ACTIVE
/* 读 STATUS_REG，bit 见 IMU963RA_STATUS_GDA_MASK。全 1 当 fail-open。 */
uint8 imu963ra_gyro_data_ready(void);
#endif

// 默认放置朝向的统一配置口：
// 0=朝下，90=朝右，180/-180=朝上，-90=朝左。
// 写入时量化到最近整数倍 MOTION_HEADING_CARDINAL_STEP_DEG。
// 上层若需要查询或覆盖默认零点，只应通过这里访问。
float imu_heading_default_get_deg(void);
void imu_heading_default_set_deg(float heading_deg);
void imu_heading_apply_default_now(void);
void imu963ra_pit_handler(void *parm);
void imu963ra_thread(void) ;

// [gyro-recalib 2026-08-16] 关卡间静止窗口零漂复标定：非阻塞触发后台线程，
//   在发车停稳后的"等有效图 + 求解"窗口内并行采样残差并增量修正 IMU_offset[2] /
//   IMU_offset_b[2]。仅在 IMU_GYRO_OFFSET_RECALIB_ENABLED=1 时存在（见 project_compile_switches.h）。
#if IMU_GYRO_OFFSET_RECALIB_ENABLED
void imu_gyro_offset_recalib_request(void);
#endif

#ifdef __cplusplus
}
#endif
#endif

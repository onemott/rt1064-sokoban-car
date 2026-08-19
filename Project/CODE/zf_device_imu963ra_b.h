#ifndef _zf_device_imu963ra_b_h
#define _zf_device_imu963ra_b_h
#include "My_all_headfile.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================
// 第二套 IMU 开关引用 (2026-06-21 增, 2026-07-07 改为源选择派生)
//   ⚠ 此处不再定义 IMU2_ENABLED. 唯一真源是 project_compile_switches.h 的 IMU_GYRO_SOURCE.
//     IMU2_ENABLED 现在是派生兼容宏: IMU2_ONLY / FUSION 时为 1, IMU1_ONLY 时为 0.
//   想只用 IMU2: 改 project_compile_switches.h 里的 IMU_GYRO_SOURCE 为 IMU_GYRO_SOURCE_IMU2_ONLY.
// ============================================================
#ifndef IMU2_ENABLED
#error "IMU2_ENABLED 未定义. 唯一真源是 project_compile_switches.h, 请确认编译单元先包含 project_compile_switches.h / My_all_headfile.h."
#endif

// 引脚 / SPI / 量程宏: 永远可见 (宏定义不占内存, 仅文本替换).
// 这样 motion_model.c / imu963ra_b.c 可以无条件使用 IMU963RA_B_* 宏.
#define IMU963RA_B_SPI_SPEED                          (10 * 1000 * 1000)
#define IMU963RA_B_SPI                                (SPI_3        )
#define IMU963RA_B_SPC_PIN                            (SPI3_SCK_B0  )
#define IMU963RA_B_SDI_PIN                            (SPI3_MOSI_B1 )
#define IMU963RA_B_SDO_PIN                            (SPI3_MISO_B2 )

#define IMU963RA_B_CS_PIN                             B3
#define IMU963RA_B_CS(x)                              (x? (gpio_set(IMU963RA_B_CS_PIN,1)): (gpio_set(IMU963RA_B_CS_PIN,0)))

#define IMU963RA_B_TIMEOUT_COUNT                      0x00FF

// 与第一套同值: acc ODR/量程跟随 IMU_ACCEL_SAMPLE_RATE_HZ, gyro ODR 跟随 IMU_GYRO_SAMPLE_RATE_HZ.
#define IMU963RA_B_ACC_SAMPLE                         (IMU963RA_ACC_SAMPLE)
#define IMU963RA_B_GYR_SAMPLE                         (IMU963RA_GYR_SAMPLE)
#define IMU963RA_B_MAG_SAMPLE                         (0x19)

// 寄存器宏复用第一套 (IMU963RA_*), 同一型号芯片寄存器一致.
#include "zf_device_imu963ra.h"

#if IMU2_ENABLED
// extern + 函数原型: 仅 IMU2_ENABLED=1 时可见, 避免 IMU2_ENABLED=0 时 extern 找不到定义导致链接错.
extern int16 imu963ra_b_acc_x,  imu963ra_b_acc_y,  imu963ra_b_acc_z;
extern int16 imu963ra_b_gyro_x, imu963ra_b_gyro_y, imu963ra_b_gyro_z;
extern int16 imu963ra_b_mag_x,  imu963ra_b_mag_y,  imu963ra_b_mag_z;

void imu963ra_b_get_acc (void);
void imu963ra_b_get_gyro (void);
void imu963ra_b_get_mag (void);

uint8_t imu963ra_b_init (void);

float imu963ra_b_acc_transition(int16 acc_value);
float imu963ra_b_gyro_transition(int16 gyro_value);
float imu963ra_b_mag_transition(int16 mag_value);

extern float IMU_offset_b[3];
extern float IMU_acc_offset_b[2];
extern float gyro_x_dps_b;     // 物理单位: 度/秒
extern float gyro_y_dps_b;     // 物理单位: 度/秒
/* volatile 条件与 IMU1 相同，见 zf_device_imu963ra.h。 */
#if IMU_GYRO_SPIKE_GUARD_ACTIVE || IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
extern volatile float gyro_z_dps_b;     // 物理单位: 度/秒
#else
extern float gyro_z_dps_b;     // 物理单位: 度/秒
#endif

#if IMU_GYRO_STATUS_READY_ACTIVE
/* 关 IMU_GYRO_STATUS_READY_ACTIVE 时本原型不存在。 */
uint8 imu963ra_b_gyro_data_ready(void);
#endif

// 兼容第二套 IMU 的默认航向配置口:
// 0=朝下, 90=朝右, 180/-180=朝上, -90=朝左.
// 两套 IMU 共用 imu_heading_default_* 规范状态；这里的 *_b API 是兼容别名.
float imu_heading_b_default_get_deg(void);
void imu_heading_b_default_set_deg(float heading_deg);
// 使用规范默认航向钉回 IMU2 辅助状态 current_angle_b.
void imu_heading_b_apply_default_now(void);
void imu963ra_b_pit_handler(void *parm);
void imu963ra_b_thread(void);
#endif /* IMU2_ENABLED */

#ifdef __cplusplus
}
#endif
#endif

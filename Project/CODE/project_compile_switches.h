#ifndef _PROJECT_COMPILE_SWITCHES_H_
#define _PROJECT_COMPILE_SWITCHES_H_

/* ============================================================================
 * 项目级编译期开关。
 *
 * 被多个头文件共同使用的总开关放在这里统一维护。
 * 这样可以避免隐藏兜底定义导致不同编译单元因为 include 顺序不同而看到不同宏值。
 * ========================================================================== */

/* PWA 参数 WiFi 调参总开关。
 *   0 = 移除 PWA 主实现、ISR 采样、PWA 线程、PWA WiFi-SPI 回调/诊断；
 *       WiFi-SPI 回到原始 UDP joystick 链路。
 *   1 = 启用 PWA V1 逐飞助手调参链路。
 */
#ifdef PWA_ENABLED
#error "PWA_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define PWA_ENABLED  (0)

/* Classic 执行失败 IPS_phone 诊断总开关。
 *   0 = 移除诊断快照、失败点写入和 LINE14 详细原因显示，恢复原 ClsErr 数字显示；
 *   1 = ClsErr:5 时锁存并显示执行阶段、运动结果和关键坐标。
 */
#ifdef CLASSIC_EXEC_IPS_DIAG_ENABLED
#error "CLASSIC_EXEC_IPS_DIAG_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define CLASSIC_EXEC_IPS_DIAG_ENABLED  (1)

/* omvmap 卡死 watchdog 结构总开关。
 *   0 = 编译删除 omvwd 线程、心跳发布、watchdog 状态和 uart_status 对应输出；
 *       码 6 五来源诊断、IPS_PHONE 显示和 omvmap 正常收包逻辑仍保留。
 *   1 = 启用 omvmap 分阶段心跳与 2s 卡死长鸣监控。
 */
#ifdef OMVMAP_WATCHDOG_ENABLED
#error "OMVMAP_WATCHDOG_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OMVMAP_WATCHDOG_ENABLED  (1)

#if (OMVMAP_WATCHDOG_ENABLED != 0) && (OMVMAP_WATCHDOG_ENABLED != 1)
#error "OMVMAP_WATCHDOG_ENABLED 只支持 0 或 1。"
#endif

/* 加速度里程计总开关。
 *   0 = 不在 IMU PIT 中读取加速度计, 运动层加速度里程计保持 0。
 *   1 = 当前有效 IMU 源每 1ms 读取 acc_x/acc_y, 更新 motion_model 公共加速度里程计。
 *
 * 当前默认关闭: 不读取加速度计、不积分距离, 不定义公共状态/API,
 * 也不在 PWA 或定位复位路径调用任何加速度里程计函数。
 *
 * 这是结构性代码路径开关, 不是调参入口。PWA 仅在本开关打开时读取该公共状态。
 */
#ifdef ACCEL_ODOM_ENABLED
#error "ACCEL_ODOM_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define ACCEL_ODOM_ENABLED  (0)

/* 陀螺仪角速度源选择。
 *
 *   IMU_GYRO_SOURCE_IMU1_ONLY  = 只初始化/采样 IMU1 (PIT_CH1)，current_angle 由 IMU1 积分。
 *   IMU_GYRO_SOURCE_IMU2_ONLY  = 只初始化/采样 IMU2 (PIT_CH3)，current_angle 由 IMU2 积分。
 *   IMU_GYRO_SOURCE_FUSION     = 两套 IMU 都初始化/采样。正常路径取 IMU1+IMU2 平均；
 *                                任一套初始化失败时，自动退化为仍可用的 IMU。
 *
 * 默认保持历史稳定基线：只用 IMU1。
 * 如果要只用 IMU2，只改下面 IMU_GYRO_SOURCE 这一行。
 */
#define IMU_GYRO_SOURCE_IMU1_ONLY   (1)
#define IMU_GYRO_SOURCE_IMU2_ONLY   (2)
#define IMU_GYRO_SOURCE_FUSION      (3)

#ifdef IMU_GYRO_SOURCE
#error "IMU_GYRO_SOURCE 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_SOURCE  IMU_GYRO_SOURCE_IMU2_ONLY

#if (IMU_GYRO_SOURCE != IMU_GYRO_SOURCE_IMU1_ONLY) && \
    (IMU_GYRO_SOURCE != IMU_GYRO_SOURCE_IMU2_ONLY) && \
    (IMU_GYRO_SOURCE != IMU_GYRO_SOURCE_FUSION)
#error "IMU_GYRO_SOURCE 只支持 IMU_GYRO_SOURCE_IMU1_ONLY / IMU_GYRO_SOURCE_IMU2_ONLY / IMU_GYRO_SOURCE_FUSION。"
#endif

#ifdef IMU1_ENABLED
#error "IMU1_ENABLED 由 IMU_GYRO_SOURCE 自动派生，不要手动定义。"
#endif
#ifdef IMU2_ENABLED
#error "IMU2_ENABLED 由 IMU_GYRO_SOURCE 自动派生，不要手动定义。"
#endif
#define IMU1_ENABLED  ((IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY) || (IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION))
#define IMU2_ENABLED  ((IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY) || (IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION))

#if !IMU1_ENABLED && !IMU2_ENABLED
#error "至少必须启用一套 IMU。"
#endif

#endif /* _PROJECT_COMPILE_SWITCHES_H_ */

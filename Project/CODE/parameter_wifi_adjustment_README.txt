==============================================================
  PWA 调参系统使用说明 (Parameter WiFi Adjustment)
  基于 seekfree_assistant V2 官方协议, WIFI_SPI 通道
==============================================================

一、系统概述
  本系统通过 WiFi SPI 模块连接逐飞助手上位机, 提供:
    1. 示波器: 实时上传速度/距离波形 (7 通道)
    2. 参数调节: 上位机下发参数, 在线修改小车 PID / 速度偏置 /
       运动 profile / 发车距离等 (8 通道: 前 7 调参 + 第 8 切换组合)
    3. IPS200PRO 调参页: 屏幕实时显示当前组合的 7 个参数名 + 当前值

  设计原则: 完全使用 seekfree_assistant V2 官方协议, 不自创协议:
    - 参数接收: seekfree_assistant_debug_param_analysis (官方解析)
    - 示波器发送: seekfree_assistant_oscilloscope_send (官方)

  独占 WiFi-SPI 与 IPS200PRO:
    - PWA=1 时不创建 joystick 线程, PWA 线程独占 wifi_spi (单模块二选一)
    - PWA=1 且 display_enabled 时不创建 display 线程, PWA 线程独占 IPS200PRO
      (避免 soft SPI 并发冲突)

  系统完全由宏 PWA_ENABLED 控制:
    PWA_ENABLED = 0 (默认): 全部代码剔除, wifi_spi_demo 创建原 joystick 线程,
                              display_enabled 时创建原 display 线程
    PWA_ENABLED = 1:         启用调参系统, wifi_spi_demo 创建 pwa 线程,
                              display_enabled 时 PWA 线程独占 IPS200PRO 显示调参页

  启用方法: 编辑 Project/CODE/parameter_wifi_adjustment.h
    把 #define PWA_ENABLED 0 改为 1, 重新编译烧录


二、启用前提
  1. WiFi SPI 已初始化: 上电后通过 RT-Thread shell 执行 wifi_spi_demo
     - PWA=1: wifi_spi_init + 创建 pwa_thread_entry 线程 (调参, 独占 wifi_spi + IPS200PRO)
     - PWA=0: wifi_spi_init + 创建 wifi_spi_assistant_thread_entry 线程 (joystick 遥控, 原样)
  2. pwa_thread_entry 内部自动完成:
     - seekfree_assistant_interface_init (挂载 wifi_spi 回调)
     - seekfree_assistant_oscilloscope_config (配置示波器)
     - 若 display_enabled: ips200pro_init + 创建调参页 + 8 个 label
  3. 上位机: 使用逐飞助手 (seekfree_assistant) V2 版本
     连接 WiFi SPI 模块的 IP/端口 (见 zf_device_wifi_spi.h 配置)
  4. IPS200PRO 显示: display_enabled 由拨码开关 SWITCH2 决定 (main.c)


三、示波器通道 (7 通道, 上位机显示波形)
  ch0: |理论目标速度| (4 轮一致, 取绝对值发 1 个, 脉冲/5ms)
  ch1: |左前轮实测速度| (脉冲/5ms)
  ch2: |右前轮实测速度|
  ch3: |左后轮实测速度|
  ch4: |右后轮实测速度|
  ch5: 已走距离 (cm) = 设定距离 - 剩余距离
  ch6: 设定距离 (cm, 当前 move 段总距离)


四、参数调节通道 (8 通道, 官方协议)
  ch1..ch7: 调节当前组合的 7 个参数 (每通道 1 个)
  ch8:      切换参数组合 (发送 0-9 整数, 选择组合)

  协议: 完全使用 seekfree_assistant V2 官方 debug_param 协议.
  上位机 (逐飞助手) 按 V2 协议发送, MCU 用官方 debug_param_analysis 解析.


五、参数组合表 (10 个组合, 覆盖全部 99 个参数)

  ---- 组合 0: 前进 FORWARD PID + 偏置 ----
    ch1: kp (4 轮同步)   ch2: ki   ch3: kd
    ch4: 偏置 LF         ch5: 偏置 RF   ch6: 偏置 LB   ch7: 偏置 RB
  ---- 组合 1: 后退 BACKWARD (同 0, 方向=后退) ----
  ---- 组合 2: 左平移 LEFT (同 0, 方向=左) ----
  ---- 组合 3: 右平移 RIGHT (同 0, 方向=右) ----
  ---- 组合 4: max_out (4 方向) + profile[正常][纵] ----
    ch1-4: 前进/后退/左/右 max_out (4 轮同步)
    ch5-7: profile[正常][纵] v_max / a_acc / a_dec
  ---- 组合 5: profile[正常][横] + profile[长][纵] + 发车距离 ----
    ch1-3: profile[正常][横] v/a/d
    ch4-6: profile[长][纵] v/a/d
    ch7: START_ZONE_DISTANCE_CM_FIRST
  ---- 组合 6: profile[长][横] + profile[短][纵] ----
    ch1-3: profile[长][横] v/a/d
    ch4-6: profile[短][纵] v/a/d
    ch7: 预留
  ---- 组合 7: profile[短][横] ----
    ch1-3: profile[短][横] v/a/d
    ch4-7: 预留
  ---- 组合 8, 9: 全预留 ----


六、参数覆盖清单 (99 个, 不遗漏)
  PID 64 + bias 16 + profile 18 + start_zone 1 = 99, 全覆盖
  (详见 parameter_wifi_adjustment.c::pwa_apply_param)


七、调参流程示例
  1. 烧录 (PWA_ENABLED=1, SWITCH2 拨到 display_enabled=1)
  2. 上电, shell 执行 wifi_spi_demo (创建 pwa 线程, 独占 wifi_spi + IPS200PRO)
  3. IPS200PRO 显示调参页 (当前组合 + 7 通道参数名 + 值)
  4. 打开逐飞助手, 连接 WiFi SPI, 进入示波器 + 参数调试界面
  5. 示波器: ch0 (理论) vs ch1-4 (实测) 调 PID; ch5-6 看距离
  6. 调参: ch8 切组合 (屏幕同步切换显示), ch1-7 调参 (屏幕数值实时刷新)
  7. 满意后记录参数值, 写回源码永久固化


八、IPS200PRO 调参页 (display_enabled=1 且 PWA=1 时)
  PWA 线程独占 IPS200PRO (不创建 display 线程, 避免并发冲突).

  布局 (横屏 320×240, 字体 16):
    第 1 行 (y=0):   标题 "Combo N: <主题>" (如 "Combo 0: FWD PID+bias")
    第 2-8 行 (y=28,52,...,172): ch1..ch7 参数
      格式: "chN <参数名>=<当前值>"
      如 "ch1 kp       =   80.390"

  刷新: 约 200ms 一次 (pwa_thread_entry 每 10 次循环刷新, 不阻塞 20ms 节拍).
  组合切换 (ch8 发新值): 标题 + 7 行参数名立即同步切换.
  参数调节 (ch1-7 发新值): 数值实时刷新 (下次 200ms 刷新周期).

  显示的参数值来源 (pwa_get_param_info):
    - 4 轮同步参数 (kp/ki/kd/max_out): 取左前轮 LF 为代表
    - bias: 取对应轮
    - profile: 取对应 bucket/direction
    - start_zone: g_pwa_start_zone_distance_cm_first


九、注意事项
  1. PWA_ENABLED=0 (默认): 系统完全剔除, wifi_spi_demo 创建原 joystick 线程,
     display_enabled 时创建原 display 线程, 不影响任何原有功能
  2. PWA_ENABLED=1: wifi_spi_demo 创建 pwa 线程 (不创建 joystick 线程),
     display_enabled 时不创建 display 线程 (PWA 线程独占 IPS200PRO).
     调参期间无 joystick 遥控 (单 WiFi-SPI 模块二选一)
  3. 参数实时生效但断电丢失 (改 RAM), 需手动写回源码固化
  4. g_profile_grid 原 const 已去除 (支持在线改), 功能不变
  5. START_ZONE_DISTANCE_CM_FIRST 原 #define, 现改为运行时变量
     g_pwa_start_zone_distance_cm_first (初值 300.0f, 等于原宏)
  6. 完全使用 seekfree_assistant V2 官方协议, 不自创协议
  7. 扩展新增参数: 在 pwa_apply_param + pwa_get_param_info 里用预留组合添加 case

==============================================================

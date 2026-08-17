==============================================================
  PWA 调参系统完整说明 (Parameter WiFi Adjustment)
  基于 seekfree_assistant V1 官方协议, WIFI_SPI 通道
  合并自 README + combo 说明, 2026-07-05 V1 全链路已验证正常
==============================================================

【当前固件说明 2026-08-16】
  当前 PWA_MONITOR_ONLY_ENABLED=1，PWA 仅回传 ADC/轮速波形；本文后续参数页和
  combo 说明只作为关闭监视模式后的调参链参考。
  - CH0-CH3 = LF/RF/LB/RB 的 PWM 同步 12-bit ADC：0..4095=有效，
    -1=PWM关闭，-2=PWM有效窗口过短，-3=采样超时。
  - CH4-CH7 = LF/RF/LB/RB 当前带符号速度；当前 SPEED_LOOP_DOMAIN=RAD_S，
    因此单位为轮 rad/s。
  - PIT_CH0 每 2ms 轮询一路 ADC，每路 8ms 更新；四轮速度每 2ms 更新，PWA
    默认每 20ms 发送一帧。
  - 上位机参数帧会被消费但不应用，不切参数页、不接管 PWM；实体按键继续控制。
  - WiFi 启动不受 SWITCH1 阻断，目标 IP/端口仍使用 zf_device_wifi_spi.h 现值；
    IPS200PRO 继续运行原 display_demo。
  - ADC 映射：LF=B21，RF=B20，LB=B22，RB=B23。

一、系统概述
  本系统通过 WiFi SPI 模块连接逐飞助手上位机, 提供:
    1. 示波器: 实时上传速度/全局位移波形 (8 通道, 2ms 采样, 默认 20ms 一帧 50Hz 发送)
    2. 参数调节: 上位机下发参数, 在线修改小车 PID / 速度偏置 /
       运动 profile / 位置环 / 角度环 / 发车距离等 (8 通道: 前 7 调参 + 第 8 切换组合)
    3. IPS200PRO 调参页: 屏幕实时显示当前组合的 7 个参数名 + 当前值

  NORMAL / DUCT 编译期动力学参数变体:
    - 只构建 nor_sdram_zf_dtcm_v6; 在 project_compile_switches.h 手动修改
      MOTION_PARAMETER_VARIANT, 再全量编译同一个 target
    - combo 0-29 不复制页面, 只读写当前固件的 active RAM 参数
    - 标题前缀 NORM/DUCT 显示当前固件变体, 不跟随风扇 armed 状态变化
    - KEY2 只武装/解除涵道硬件, 不保存、载入或切换运动参数
    - PWA 修改断电丢失; 调稳后须写回对应参数区并重新构建同一个 target

  设计原则: 使用 seekfree_assistant V1 官方帧格式, 不自创协议:
    - 参数接收: seekfree_assistant_debug_param_analysis (内部已切 V1 解析)
    - 示波器发送: seekfree_assistant_oscilloscope_send (官方)
    - 2026-07-05 结论: V2 上位机/协议链路不稳定, 本项目默认使用 V1 上位机

  独占 WiFi-SPI 与 IPS200PRO:
    - PWA=1 时不创建 joystick 线程, PWA 线程独占 wifi_spi (单模块二选一)
    - PWA=1 时手机 APP 文本协议 (#IPS#/#MAP#/#POS#/#STUCK#) 不再走 WiFi-SPI,
      避免污染 V1 逐飞助手的 TCP 字节流
    - PWA=1 且 display_enabled 时 PWA 显示线程独占 IPS200PRO
      (独立线程 pwa_disp 优先级 20, 避免 soft SPI 阻塞参数解析)

  系统完全由宏 PWA_ENABLED 控制:
    PWA_ENABLED = 0: PWA 主实现 / ISR 采样 / PWA 线程 / PWA 专用 WiFi-SPI 回调与诊断接口剔除,
                     wifi_spi_demo 创建原 joystick 线程
    PWA_ENABLED = 1: 启用调参系统

  启用方法: 编辑 Project/CODE/project_compile_switches.h
    修改 #define PWA_ENABLED, 重新编译烧录


二、启用前提
  1. WiFi SPI 已初始化: 上电后通过 RT-Thread shell 执行 wifi_spi_demo
     - PWA=1: wifi_spi_init + 创建 pwa_thread_entry 线程 (调参, 独占 wifi_spi)
     - PWA=0: wifi_spi_init + 创建 wifi_spi_assistant_thread_entry 线程 (joystick)
  2. pwa_thread_entry 内部自动完成:
     - seekfree_assistant_interface_init (挂载 wifi_spi 回调)
     - seekfree_assistant_oscilloscope_config (记录通道数 / buffer, 发送时输出 V1 帧)
     - 若 display_enabled: 创建 pwa_disp 显示线程 + 创建调参页 + 8 个 label
  3. 上位机: 使用逐飞助手 (seekfree_assistant) V1 版本
     连接 WiFi SPI 模块的 IP/端口 (见 zf_device_wifi_spi.h 配置)
  4. IPS200PRO 显示: display_enabled 由拨码开关 SWITCH2 决定 (main.c)


三、架构 (2ms 中断采样 + 独立显示线程)
  采样: PIT_CH0 2ms 中断里 pwa_osc_sample() 采 8 通道存 ring buffer[20]
    - Target/encoder 同属 PIT_CH0 上下文, 同拍配对, 无假相位差
    - 满则丢最旧帧、保留最新采样, 避免发送慢于采样时上位机长期显示旧帧
    - 所有通道发出前过滤 NaN/Inf/极端值, 避免速度 PID 异常值卡住上位机解析
    - isr.c #if PWA_ENABLED 守门

  PWA 主线程 (优先级 15):
    - 20ms polling: seekfree_assistant_debug_param_analysis (参数接收, V1 帧)
    - 20ms 发送: pwa_oscilloscope_send (从 2ms ring 取一帧发送, 默认 50Hz)
    - 参数轮询发生时先收参数、再发示波器, 优先主动拉取 WiFi-SPI 下行
    - PWA 使用 WiFi-SPI 短超时回调: 允许丢示波器帧/跳过本次轮询, 不允许长时间卡住 pwa 线程
    - 连续示波器发送失败会短暂退避, 优先保住参数接收

  显示线程 pwa_disp (优先级 20, 低于主线程):
    - 200ms 刷新: pwa_display_update (标题 + 7 个参数 label_printf)
    - 独立线程避免 label_printf 软 SPI 阻塞参数解析 polling


四、示波器通道 (8 通道, 上位机显示波形)
  布局由 motion_model.h::PWA_OSC_LAYOUT_MODE 选择:
    PWA_OSC_LAYOUT_DEFAULT / ANGLE_PID / SPEED_STEP_SUMMARY / SPEED_STEP_SINGLE /
    IMU_RAW / ADC_SPEED_MONITOR

  当前普通按键监视布局 (PWA_OSC_LAYOUT_ADC_SPEED_MONITOR):
    ch0-3: LF/RF/LB/RB PWM同步raw ADC或负状态码
      0..4095=有效，-1=PWM关闭，-2=窗口过短，-3=超时；负数不是负电流。
      每拍轮询一路，每路8ms更新；轮到后若采样失败，立即发布负状态，避免旧raw
      继续形成假平台。
    ch4-7: LF/RF/LB/RB带符号速度（当前固件为轮rad/s，每2ms更新）
    WiFi参数帧只消费不应用，实体按键和正常运动链保持电机控制权。

  默认速度/全局位移布局 (PWA_OSC_LAYOUT_DEFAULT):
    ch0: |planner 等效 LF target| (按当前段方向经单轮反解/四向补偿, 脉冲/2ms)
    ch1: |左前轮实测速度| (脉冲/2ms)
    ch2: |右前轮实测速度|
    ch3: |左后轮实测速度|
    ch4: |右后轮实测速度|
    ch5: |本段全局 X 位移| (cm) = |current_x - start_x|
    ch6: |本段全局 Y 位移| (cm) = |current_y - start_y|
    ch7: 本段目标设定位移 (cm) = sqrt((target_x-start_x)^2 + (target_y-start_y)^2)

  角度环示波器布局 (PWA_OSC_LAYOUT_ANGLE_PID):
    ch0: current_angle (deg, 陀螺仪实时积分角度)
    ch1: AngleSetpoint (deg, 角度环设定值)
    ch2: angle error (deg, wrap 到 ±180)
    ch3: gyro_z_dps (deg/s, 跟随 IMU_GYRO_SOURCE 当前选择)
    ch4: SysAnglePID_out
    ch5: angle mode (0=HOLD, 1=TURN)
    ch6: flags (bit0=角度积分, bit1=角度 PID, bit2=静止 HOLD 静摩擦前馈门已关闭)
    ch7: reserved (固定 0)
    注: 这只是示波器布局, HOLD/TURN 共用. KEY1 TURN-only 测试入口由
        KEY_TURN_PID_DEBUG_ENABLED 单独控制; HOLD 调试建议打开 ENABLE_DEPART_DIR_KEYS,
        并将 PID_TUNING_SELECTED_MODE 设为 PID_TUNING_MODE_NONE,
        KEY1/KEY3 选发车方向后按 KEY5 发车.

  速度阶跃汇总布局 (PWA_OSC_LAYOUT_SPEED_STEP_SUMMARY):
    ch0: |common speed target| (pulse/2ms)
    ch1: |LF feedback|
    ch2: |RF feedback|
    ch3: |LB feedback|
    ch4: |RB feedback|
    ch5: step running (0/1)
    ch6: remaining_ms
    ch7: reserved (固定 0)
    注: 适合宏观看四轮响应是否一致. 阶跃驱动单轮/四轮由
        speed_control.h::PID_TUNING_SPEED_STEP_TARGET_MODE 选择. 汇总布局统一取绝对值,
        避免前后/左右平移时四轮目标符号不同影响宏观对比.

  速度阶跃单轮布局 (PWA_OSC_LAYOUT_SPEED_STEP_SINGLE):
    ch0: selected wheel target (actual signed pulse/2ms)
    ch1: selected wheel feedback (actual signed pulse/2ms)
    ch2: selected wheel error
    ch3: selected wheel PID out
    ch4: wheel id (0=LF, 1=RF, 2=LB, 3=RB)
    ch5: step running (0/1)
    ch6: remaining_ms
    ch7: applied PWM (PID + 动态前馈 + 静摩擦前馈后的实际电机输出)
    注: 观察轮由 speed_control.h::PID_TUNING_SPEED_STEP_VIEW_WHEEL 选择,
        可独立于 PID_TUNING_SELECTED_WHEEL.

  IMU 原始物理量布局 (PWA_OSC_LAYOUT_IMU_RAW):
    ch0: gyro_z_dps (deg/s, 最近一次陀螺仪 Z 轴角速度, 已扣对应 IMU 零偏)
    ch1: acc_x_g (g, 已扣启动静止 X offset, 1ms 一阶低通滤波后)
    ch2: acc_y_g (g, 已扣启动静止 Y offset, 1ms 一阶低通滤波后)
    ch3: current_angle (deg, 陀螺仪实时积分角度)
    ch4: current_position.x (cm, 轮子里程/位姿链路得到的全局 X)
    ch5: current_position.y (cm, 轮子里程/位姿链路得到的全局 Y)
    ch6: ACCEL_ODOM_ENABLED=1 时为 accel_odom.dist_x_cm, 关闭时固定 0
    ch7: ACCEL_ODOM_ENABLED=1 时为 accel_odom.dist_y_cm, 关闭时固定 0
    注: 加速度计 ODR 由 IMU_ACCEL_SAMPLE_RATE_HZ 统一派生, 当前默认 833Hz;
        IMU963RA_ACC_SAMPLE / IMU963RA_B_ACC_SAMPLE 均为 +/-8G, CTRL1_XL=0x7C.
        ACCEL_ODOM_ENABLED=1 时, 当前有效 IMU 源的 1ms PIT 会读取加速度计并更新
        motion_model 公共 accel_odom 状态; PWA 5ms 示波器只读取该公共状态,
        不再拥有私有积分逻辑, 也不额外拉取加速度计寄存器.
        ACCEL_ODOM_ENABLED=0 时, 加速度里程计状态/API/PWA 读取/定位复位调用均不编译,
        IMU PIT 不读取加速度计, ch6/ch7 由 snapshot 零初始化保持为 0.

  默认示波器布局 (2ms 采样, 默认 20ms 一帧发送):
    ch0 Target  ╭──────╮           ← 理论目标速度 (限 jerk S 曲线)
    ch1 LF      ┌──────┐           ← 4 轮实际速度应跟随 Target
    ch2 RF      ┌──────┐           ← 调 PID 时看跟随度
    ch3 LB      ┌──────┐           ← 调偏置时看 4 轮是否对齐
    ch4 RB      ┌──────┐
    ch5 dX(cm)  ─────────           ← 全局 X 方向本段位移
    ch6 dY(cm)  ─────────           ← 全局 Y 方向本段位移, 横移时可看前后偏移
    ch7 target  ─────────           ← 本段目标设定位移


五、参数调节通道 (8 通道) + 通道映射
  seekfree_assistant V1 协议: debug_param_analysis 解析 0x55 帧
    channel 1-based (1..8), data[channel-1]
    上位机显示通道 0..7 对应 channel 1..8

  上位机通道 7  =  ch8  =  切换 combo (发 0..29 选组合)
  上位机通道 0..6  =  ch1..ch7  =  调当前 combo 的 7 个参数

  协议: 使用 seekfree_assistant V1 官方参数帧:
    0x55 | 0x20 | channel | check_sum | float
  上位机 (逐飞助手) 按 V1 协议发送, MCU 用 debug_param_analysis 解析.


六、背景知识 (核心参数类型)

  1. 方向档 PID: g_speed_pid_params_dir[dir][seg][wheel]
     - dir 方向档: 0=FWD前进, 1=BWD后退, 2=LEFT左移, 3=RIGHT右移
     - seg 距离段: 0=SEG0(0-50cm), 1=SEG1(50-100cm), 2=SEG2(>100cm)
       与 body bias/correction 同一种分段 (BODY_COMP_SEGMENT_*, 阈值见 motion_model.h),
       运行期由 g_body_comp_segment 段初锁存, 2ms 速度环按 (方向,段) 懒加载
     - wheel 轮:   0=LF左前, 1=RF右前, 2=LB左后, 3=RB右后
     - 每组: kp / ki / kd / max_out

  2. 对角线轮速增益: g_speed_setpoint_bias_dir[dir][seg]  (无量纲)
     - dir/seg 同上维度, 每项 = 主对角线(LF+RB) 相对副对角线(RF+LB) 的轮速比,
       治两对角线摩擦不对称造成的横向/纵向漂移 (单轮 PID 修不掉的力矩差)
     - 语义: 零和重分配, 主对角线沿目标转向 +delta / 副对角线 -delta,
       delta=(gain-1)*平均|轮速|; 4 轮总轮速和与旋转不变, 不改变目标前进距离;
       gain>1 主对角线略快, gain<1 主对角线略慢; ref_target=0 时不注入

  3. 运动 profile: g_profile_grid[seg][axis]
     - seg 距离段: 0=SEG0(0-50cm), 1=SEG1(50-100cm), 2=SEG2(>100cm) (与 body bias/correction、速度 PID 同一种分段, 不再按动作类型分档)
     - axis 运动轴: 0=FWD_BACK前后, 1=LATERAL横移
     - 每组: v_max / a_acc / a_dec / j_acc / j_dec
       a_acc/a_dec 是 S 曲线峰值加/减速度，j_acc/j_dec 是可独立调整的加加速度(m/s^3)
       默认 jerk 仍用原公式 a^2/v_max 初始化，因此本次扩展不改变原 S 曲线默认行为

  4. 角度环: HOLD 与 TURN 两套独立参数
     - HOLD: SysAngleHoldPID_kp/ki/kd/MaxI/MaxO/InputDeadZoneThr
     - TURN: SysAngleTurnPID_kp/ki/kd/MaxI/MaxO/InputDeadZoneThr
     - TURN 小误差段: SysAngleTurnFinePID_kp/ki/kd/MaxI/MaxO
     - motion_parameter_defaults.h 对应 NORMAL/DUCT 区的 ANGLE_PID_*_DEFAULT
       是上电默认值, 也是 PWA 页面初次显示值
     - PWA 改 RAM 运行期变量, SysAnglePID_Control 每拍按当前模式刷新到对应内部 PID 结构体
     - PWA 改值实时生效但断电丢失; 调稳后写回唯一配置头的对应参数组合区固化
     - 控制模式分两类: 转向到指定角度时使用角度误差 PID; 航向保持时使用角度误差回正
       + 陀螺仪实时角速度阻尼, 其中 |kd| 在 HOLD 模式下作为角速度阻尼强度


七、30 个 Combo 参数映射表 (详细)

  ---- Combo 0-3: 4 向方向档 PID + 对角线轮速增益 ----
  Combo 0 = FWD PID+diag-gain  (前进)
  Combo 1 = BWD PID+diag-gain  (后退)
  Combo 2 = LEFT PID+diag-gain (左移)
  Combo 3 = RIGHT PID+diag-gain(右移)

    ch1 = kp    (4 轮同步写, speed_pid_params_broadcast 广播到全部距离段)
    ch2 = ki    (4 轮同步写, 同上广播)
    ch3 = kd    (4 轮同步写, 同上广播)
    ch4 = dGain (对角线轮速增益, speed_setpoint_bias_broadcast 广播 g_speed_setpoint_bias_dir[dir][seg])
    ch5 = (rsv) (原 bRF 已并入对角线增益)
    ch6 = (rsv) (原 bLB 已并入对角线增益)
    ch7 = (rsv) (原 bRB 已并入对角线增益)
    注: 写入后调 speed_pid_apply_direction() 立即生效 (段取 speed_pid_segment_current());
        PWA 无段选择通道, 写入广播到全部 3 个距离段 -> 任意段切换后调参值仍生效,
        分段差异化数值只在 motion_parameter_defaults.h 按段改;
        增益按目标符号零和注入 effective_target: 主对角线 +delta / 副对角线 -delta,
        默认 1.0 = 主/副对角线同速 (零回归)

  ---- Combo 4: max_out 4 向 + start_zone ----
  标题: max_out+发车
    ch1 = moF   (FWD max_out, 4 轮广播写全部距离段)
    ch2 = moB   (BWD max_out, 4 轮广播写全部距离段)
    ch3 = moL   (LEFT max_out, 4 轮广播写全部距离段)
    ch4 = moR   (RIGHT max_out, 4 轮广播写全部距离段)
    ch5 = sZ    (第一关发车距离, g_pwa_start_zone_distance_cm_first)
    ch6-7 = (保留未用)
    注: max_out 写入后调 speed_pid_apply_direction() 立即生效 (段取当前锁存段)

  ---- Combo 5: SEG0 档 (0-50cm, FWD_BACK + LATERAL) ----
  标题: SEG0档(0-50cm)
    ch1 = 0fv   (SEG0/FWD_BACK v_max, g_profile_grid[0][0].v_max)
    ch2 = 0fa   (SEG0/FWD_BACK a_acc, g_profile_grid[0][0].a_acc)
    ch3 = 0fd   (SEG0/FWD_BACK a_dec, g_profile_grid[0][0].a_dec)
    ch4 = 0lv   (SEG0/LATERAL v_max, g_profile_grid[0][1].v_max)
    ch5 = 0la   (SEG0/LATERAL a_acc, g_profile_grid[0][1].a_acc)
    ch6 = 0ld   (SEG0/LATERAL a_dec, g_profile_grid[0][1].a_dec)
    ch7 = (保留未用)

  ---- Combo 6: SEG1 档 (50-100cm, FWD_BACK + LATERAL) ----
  标题: SEG1档(50-100cm)
    ch1 = 1fv   (SEG1/FWD_BACK v_max, g_profile_grid[1][0].v_max)
    ch2 = 1fa   (SEG1/FWD_BACK a_acc, g_profile_grid[1][0].a_acc)
    ch3 = 1fd   (SEG1/FWD_BACK a_dec, g_profile_grid[1][0].a_dec)
    ch4 = 1lv   (SEG1/LATERAL v_max, g_profile_grid[1][1].v_max)
    ch5 = 1la   (SEG1/LATERAL a_acc, g_profile_grid[1][1].a_acc)
    ch6 = 1ld   (SEG1/LATERAL a_dec, g_profile_grid[1][1].a_dec)
    ch7 = (保留未用)

  ---- Combo 7: SEG2 档 (>100cm, FWD_BACK + LATERAL) ----
  标题: SEG2档(>100cm)
    ch1 = 2fv   (SEG2/FWD_BACK v_max, g_profile_grid[2][0].v_max)
    ch2 = 2fa   (SEG2/FWD_BACK a_acc, g_profile_grid[2][0].a_acc)
    ch3 = 2fd   (SEG2/FWD_BACK a_dec, g_profile_grid[2][0].a_dec)
    ch4 = 2lv   (SEG2/LATERAL v_max, g_profile_grid[2][1].v_max)
    ch5 = 2la   (SEG2/LATERAL a_acc, g_profile_grid[2][1].a_acc)
    ch6 = 2ld   (SEG2/LATERAL a_dec, g_profile_grid[2][1].a_dec)
    ch7 = (保留未用)

  ---- Combo 27-29: S 曲线独立 Jerk ----
  Combo 27 = SEG0 jerk
  Combo 28 = SEG1 jerk
  Combo 29 = SEG2 jerk

    ch1 = *fJa  (FWD_BACK j_acc, g_profile_grid[seg][0].j_acc)
    ch2 = *fJd  (FWD_BACK j_dec, g_profile_grid[seg][0].j_dec)
    ch3 = *lJa  (LATERAL j_acc, g_profile_grid[seg][1].j_acc)
    ch4 = *lJd  (LATERAL j_dec, g_profile_grid[seg][1].j_dec)
    ch5-7 = (保留未用)
    前缀 *=0/1/2，分别对应 SEG0/SEG1/SEG2；PWA 修改 active RAM，下一运动段生效
    注: 各格 jerk 的默认值 = a²/v_max (accel) / a_dec²/v_max (decel)，由 motion_parameter_defaults.h
        头部的 JERK_ACC(v,a)/JERK_DEC(v,d) 编译期宏推导；想单独调某格 jerk 时，可把该格的
        JERK_ACC(...)/JERK_DEC(...) 替换成手写数值，或直接用本 Combo 在运行时覆盖 active RAM。

  ---- Combo 8-19: 单轮 PID 微调 (4 方向 × 3 参数, ch1-4=LF/RF/LB/RB) ----
  编码: combo = 8 + dir×3 + param  (dir=0..3 FWD/BWD/LEFT/RIGHT, param=0..2 kp/ki/kd)

  Combo 8  = FWD kp/轮   ch1=LF kp  ch2=RF kp  ch3=LB kp  ch4=RB kp  ch5-7保留
  Combo 9  = FWD ki/轮   ch1=LF ki  ch2=RF ki  ch3=LB ki  ch4=RB ki
  Combo 10 = FWD kd/轮   ch1=LF kd  ch2=RF kd  ch3=LB kd  ch4=RB kd
  Combo 11 = BWD kp/轮   (同上, dir=1)
  Combo 12 = BWD ki/轮
  Combo 13 = BWD kd/轮
  Combo 14 = LEFT kp/轮  (dir=2)
  Combo 15 = LEFT ki/轮
  Combo 16 = LEFT kd/轮
  Combo 17 = RIGHT kp/轮 (dir=3)
  Combo 18 = RIGHT ki/轮
  Combo 19 = RIGHT kd/轮

  注: 单轮写入 speed_pid_params_broadcast 广播到 g_speed_pid_params_dir[dir][seg][wheel]
      的全部距离段, 立即 speed_pid_apply_direction 生效 (段取当前锁存段)
  用途: combo 0-3 4轮同步调到大致OK后, 用 combo 8-19 单轮微调修某轮差异

  ---- Combo 20: 涵道风扇档位脉宽 (NORMAL/LONG/SHORT × 左/右) ----
  标题: 涵道风扇档位
    ch1 = NfL   (NORMAL 左 脉宽 us, g_duct_fan_pulse_us[0][0])
    ch2 = NfR   (NORMAL 右 脉宽 us, g_duct_fan_pulse_us[0][1])
    ch3 = LfL   (LONG   左 脉宽 us, g_duct_fan_pulse_us[1][0])
    ch4 = LfR   (LONG   右 脉宽 us, g_duct_fan_pulse_us[1][1])
    ch5 = SfL   (SHORT  左 脉宽 us, g_duct_fan_pulse_us[2][0])
    ch6 = SfR   (SHORT  右 脉宽 us, g_duct_fan_pulse_us[2][1])
    ch7 = (保留未用)
    注: 写入后调 duct_fan_refresh(), 改的是当前生效档则立即 pwm_duty 生效,
        改的是其他档只更新表 (切档时 duct_fan_set_bucket 读新值).
        档位联动: 2ms ISR duct_fan_update 轮询 g_motion_profile_bucket 变化.
        电调协议: 50Hz PWM, 脉宽 900-2100us (中位 1500us, 900=最小油门 2100=最大).
        边界保护: 边界限制 900-2100us (电调协议) + 最大限幅 90%油门=1980us
                  (DUCT_FAN_THROTTLE_LIMIT_PCT, 保护风扇防止满载, 改宏调整).
        引脚 (DUCT_FAN_PIN_GROUP 宏切换, 默认 0):
          组0: C10=左 (QTIMER4 ch1) C9=右 (QTIMER4 ch0) — C10 实测控制左涵道
          组1: B18=左 (QTIMER3 ch2) B19=右 (QTIMER3 ch3) — 备用 (B18/B19 无 FLEXPWM 用 QTIMER3)
          都用 QTIMER 硬件 PWM, 不跟电机冲突; speed_control 不操作这些 QTIMER channel.
        用途: 涵道风扇产生下压力增大抓地力, 高速档(LONG)大脉宽, 精修档(SHORT)小脉宽.

  ---- Combo 21: 位置环 PD + 三档死区 ----
  标题: 位置环 PD+死区
    ch1 = pKp   (g_pos_kp, 初值 POS_KP)
    ch2 = pKd   (g_pos_kd, 初值 POS_KD)
    ch3 = kdS   (g_pos_kd_short, SHORT 桶 KD, 初值 POS_KD_SHORT)
    ch4 = dbN   (g_pos_deadband_cm_normal, NORMAL 桶到位死区 cm)
    ch5 = dbL   (g_pos_deadband_cm_long, LONG 桶到位死区 cm)
    ch6 = dbS   (g_pos_deadband_cm_short, SHORT 桶到位死区 cm)
    ch7 = (保留未用)

  ---- Combo 22: 位置环 KP Taper 距离/倍率 ----
  标题: 位置环 KP Taper
    ch1 = td1   (g_pos_taper_dist_1, 第 1 段软切换距离 cm)
    ch2 = td2   (g_pos_taper_dist_2, 第 2 段软切换距离 cm)
    ch3 = td3   (g_pos_taper_dist_3, 第 3 段软切换距离 cm)
    ch4 = kpS1  (g_pos_kp_taper_scale_1, 第 1 段 KP 倍率)
    ch5 = kpS2  (g_pos_kp_taper_scale_2, 第 2 段 KP 倍率)
    ch6 = kpS3  (g_pos_kp_taper_scale_3, 第 3 段 KP 倍率)
    ch7 = (保留未用)
    注: td1/td2/td3 默认按 6.0/3.0/1.5cm 由远到近使用; 倍率是分段绝对值,
        不累乘。dist<td3 时只用 kpS3, 不再额外乘 kpS1/kpS2.

  ---- Combo 23: 位置环 KD Taper 倍率 ----
  标题: 位置环 KD Taper
    ch1 = kdS1  (g_pos_kd_taper_scale_1, 第 1 段 KD 倍率)
    ch2 = kdS2  (g_pos_kd_taper_scale_2, 第 2 段 KD 倍率)
    ch3 = kdS3  (g_pos_kd_taper_scale_3, 第 3 段 KD 倍率)
    ch4-7 = (保留未用)
    注: 初始值来自 motion_parameter_defaults.h 当前固件的 taper 默认值; PWA 改的是 RAM, 断电丢失.

  ---- Combo 24: HOLD 航向保持角度环 PID + 限幅 + 死区 ----
  标题: 航向保持角度环
    ch1 = hKp   (SysAngleHoldPID_kp)
    ch2 = hKi   (SysAngleHoldPID_ki)
    ch3 = hKd   (SysAngleHoldPID_kd, 以 |hKd| 作为 gyro_z 阻尼强度)
    ch4 = hMI   (SysAngleHoldPID_MaxI, 积分限幅)
    ch5 = hMO   (SysAngleHoldPID_MaxO, 输出限幅)
    ch6 = hDb   (SysAngleHoldPID_InputDeadZoneThr, 输入死区 deg)
    ch7 = (保留未用)
    注: 初始值来自 motion_parameter_defaults.h 当前固件的 HOLD defaults; PWA 改的是 RAM, 断电丢失.
        HOLD 模式用于行进航向保持, Kp/Ki 按角度误差回正, |Kd| 直接阻尼陀螺仪实时角速度.
        角度误差接近 ±180° 归一化边界时, 回正项会连续衰减到 0, 只保留 gyro_z 阻尼,
        避免手动抬车旋转跨边界瞬间反向猛打.

  ---- Combo 25: TURN 转向角度环 PID + 限幅 + 死区 ----
  标题: 转向角度环
    ch1 = tKp   (SysAngleTurnPID_kp)
    ch2 = tKi   (SysAngleTurnPID_ki)
    ch3 = tKd   (SysAngleTurnPID_kd)
    ch4 = tMI   (SysAngleTurnPID_MaxI, 积分限幅)
    ch5 = tMO   (SysAngleTurnPID_MaxO, 输出限幅)
    ch6 = tDb   (SysAngleTurnPID_InputDeadZoneThr, 输入死区 deg)
    ch7 = (保留未用)
    注: 初始值来自 motion_parameter_defaults.h 当前固件的 TURN defaults; PWA 改的是 RAM, 断电丢失.
        TURN 模式用于旋转到指定绝对航向, 目标角按 360° 归一化 (400° 等价 40°,
        不表示多圈旋转), 保留角度误差 PID; 转向函数只打开独立运行门控,
        角度环每拍用 motion_model.h::ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT 限制有效 MaxO,
        不改写 active RAM/PWA tMO; 退出时只恢复门控状态.

  ---- Combo 26: TURN 小误差段角度环 PID + 限幅 ----
  标题: 转向小误差角度环
    ch1 = tfKp  (SysAngleTurnFinePID_kp)
    ch2 = tfKi  (SysAngleTurnFinePID_ki)
    ch3 = tfKd  (SysAngleTurnFinePID_kd)
    ch4 = tfMI  (SysAngleTurnFinePID_MaxI, 积分限幅)
    ch5 = tfMO  (SysAngleTurnFinePID_MaxO, 输出限幅)
    ch6-7 = (保留未用)
    注: TURN 模式下 |angle error| < 20 deg 时使用本组参数; |angle error| >= 20 deg
        仍使用 combo 25 的 TURN 参数. 初始值跟当前 TURN 默认值一致, PWA 改的是 RAM,
        断电丢失. TURN 两段共用 combo 25 的 tDb 作为统一输入死区. 转向运行门控
        会同时限制 tMO 与 tfMO 的有效 MaxO, 但不修改两项 active RAM/PWA 原值.


八、Profile 网格全览 (g_profile_grid[seg][axis])

                  FWD_BACK (前后)               LATERAL (横移)
  SEG0 (0-50cm)   combo 5 ch1-3 + combo 27 ch1-2  combo 5 ch4-6 + combo 27 ch3-4
  SEG1 (50-100cm) combo 6 ch1-3 + combo 28 ch1-2  combo 6 ch4-6 + combo 28 ch3-4
  SEG2 (>100cm) combo 7 ch1-3 + combo 29 ch1-2  combo 7 ch4-6 + combo 29 ch3-4

  每个格子: v_max / a_acc / a_dec / j_acc / j_dec 五个参数
  注: combo 5/6/7 保持原映射；combo 27/28/29 追加对应距离段的两轴 jerk


九、参数覆盖清单 (149 个, 不遗漏)
  PID 64 (4方向×4轮×4参数kp/ki/kd/max_out)
  + bias 16 (4方向×4轮)
  + profile 30 (3距离档×2轴×5参数)
  + start_zone 1
  + 涵道风扇 6 (3档×左右)
  + 位置环 PD/死区 6
  + 位置环 KP taper 6
  + 位置环 KD taper 3
  + HOLD 角度环 PID/限幅/死区 6
  + TURN 角度环 PID/限幅/死区 6
  + TURN 小误差角度环 PID/限幅 5
  = 137, 全覆盖
  (详见 parameter_wifi_adjustment.c::pwa_apply_param)


十、调参流程示例
  1. 烧录 (PWA_ENABLED=1, SWITCH2 拨到 display_enabled=1)
  2. 上电, shell 执行 wifi_spi_demo (创建 pwa 线程, 独占 wifi_spi + IPS200PRO)
  3. IPS200PRO 显示调参页 (当前组合 + 7 通道参数名 + 值)
  4. 打开 V1 逐飞助手, 连接 WiFi SPI, 进入示波器 + 参数调试界面
  5. 示波器: ch0 (理论) vs ch1-4 (实测) 调 PID; ch5-6 看全局 X/Y 位移; ch7 看目标设定位移
  6. 调参: ch8 切组合 (屏幕同步切换显示), ch1-7 调参 (屏幕数值实时刷新)
  7. 满意后记录参数值, 写回 Project/CODE/motion_parameter_defaults.h 对应参数组合区永久固化

  操作示例:
    - 调前进 PID:  通道 7 发 0 (选 combo 0) → 通道 0/1/2 调 kp/ki/kd
    - 调左移对角线增益: 通道 7 发 2 (选 combo 2) → 通道 3 调 dGain (主/副对角线轮速比)
    - 调 SEG0 档 profile: 通道 7 发 5 (选 combo 5) → 通道 0-2 调 FWD_BACK, 通道 3-5 调 LATERAL
    - 调 SEG1 档 profile:   通道 7 发 6 (选 combo 6) → 通道 0-2 调 FWD_BACK, 通道 3-5 调 LATERAL
    - 调 SEG0 档 jerk:   通道 7 发 27 → 通道 0/1 调 FWD_BACK j_acc/j_dec,
       通道 2/3 调 LATERAL j_acc/j_dec；SEG1/SEG2 对应 combo 28/29
    - 调发车距离:  通道 7 发 4 (选 combo 4) → 通道 4 调 sZ
    - 调 4 向 PID 限幅: 通道 7 发 4 (选 combo 4) → 通道 0-3 调 moF/moB/moL/moR
    - 调航向保持角度环: 通道 7 发 24 (选 combo 24) → 通道 0/1/2 调 hKp/hKi/hKd,
       通道 3/4/5 调 hMI/hMO/hDb
      调 HOLD 时建议: PWA_OSC_LAYOUT_MODE=PWA_OSC_LAYOUT_ANGLE_PID, ENABLE_DEPART_DIR_KEYS=1,
      PID_TUNING_SELECTED_MODE=PID_TUNING_MODE_NONE, KEY_TURN_PID_DEBUG_ENABLED=0;
      KEY1/KEY3 选方向, KEY5 发车, 示波器看 mode=0.
    - 调转向角度环: 通道 7 发 25 (选 combo 25) → 通道 0/1/2 调 tKp/tKi/tKd,
       通道 3/4/5 调 tMI/tMO/tDb
    - 调转向小误差角度环: 通道 7 发 26 (选 combo 26) → 通道 0/1/2 调 tfKp/tfKi/tfKd,
       通道 3/4 调 tfMI/tfMO
    - 看 IMU Z 角速度 + X/Y 加速度: PWA_OSC_LAYOUT_MODE=PWA_OSC_LAYOUT_IMU_RAW,
       ch0=gyro_z, ch1/ch2=扣零漂后的 acc_x/acc_y, ch3=current_angle,
       ch4/ch5=轮子里程 current_position.x/y, ch6/ch7=acc_x/acc_y 二次积分距离


十一、IPS200PRO 调参页 (display_enabled=1 且 PWA=1 时)
  显示刷新独立线程 pwa_disp (优先级 20, 低于 PWA 主线程 15):
    避免 label_printf 软 SPI (GPIO busy loop) 阻塞参数解析 polling.

  布局 (横屏 320×240, set_direction(IPS200PRO_CROSSWISE), 字体 16):
    第 1 行 (y=0):   标题 "NORMAL/DUCT CN: <主题>" (如 "NORMAL C0: 前进 PID+偏置")
    第 2-8 行 (y=28,52,...,172): ch1..ch7 参数
      格式: "chN <参数名>=<当前值>"
      如 "ch1 kp       =   80.390"

  刷新: 200ms 一次 (pwa_disp 线程 rt_thread_mdelay(200)).
  组合切换 (ch8 发新值): 标题 + 7 行参数名立即同步切换.
  参数调节 (ch1-7 发新值): 数值实时刷新 (下次 200ms 刷新周期).

  显示的参数值来源 (pwa_get_param_info):
    - 4 轮同步参数 (kp/ki/kd/max_out): 取左前轮 LF 为代表
    - bias: 取对应轮
    - profile: 取对应 bucket/direction
    - start_zone: g_pwa_start_zone_distance_cm_first

  初始化 (pwa_display_init):
    - ips200pro_init(NULL, ...) 不建首页 (避免与 PWA 页重名)
    - ips200pro_set_direction(IPS200PRO_CROSSWISE) 横屏 (label 宽 320 需横屏)
    - ips200pro_page_create("PWA Tune") 创建 PWA 页 (内部自动 page_switch)


十二、注意事项
  1. PWA_ENABLED=0: PWA 主实现 / ISR 采样 / PWA 线程 / PWA 专用 WiFi-SPI 回调与诊断接口剔除,
     wifi_spi_demo 创建原 joystick 线程, display_enabled 时创建原 display 线程, 不影响任何原有功能
  2. PWA_ENABLED=1: wifi_spi_demo 创建 pwa 线程 (不创建 joystick 线程),
     display_enabled 时创建 pwa_disp 显示线程 (PWA 独占 IPS200PRO).
     调参期间无 joystick 遥控 (单 WiFi-SPI 模块二选一)
  3. 参数写入 RAM, 断电丢失, 需手动写回 motion_parameter_defaults.h 对应参数组合区固化。
     生效时机按参数类型不同:
     - 所有动力学 combo 只写标题所示编译期参数组合的 active RAM; KEY2 仅控制风扇硬件,
       不保存、载入或切换 NORMAL/DUCT 参数。要调另一组必须修改头文件选择宏、全量构建
       nor_sdram_zf_dtcm_v6 并重新刷入
     - 当前方向 PID / 当前方向 bias / 当前方向 max_out: 写入后调用 speed_pid_apply_direction()
       (段取 speed_pid_segment_current()), 2ms 速度环下一拍生效; 写入广播到全部距离段
     - 非当前方向 PID / bias / max_out: 写入表后保存, 切到对应方向时生效
     - profile 速度/加减速/jerk: 在 move_to_position_internal 段入口生成一次 MotionSCurvePlan,
       PWA 修改 active RAM 后从下一运动段生效，当前段保持同一条曲线
     - start_zone: 只影响下一次第一次发车距离, 已经开始的发车动作不会回头改距离
     - 涵道风扇: 写入后 duct_fan_refresh(), 当前档且已武装时立即刷新 PWM; 未武装或非当前档只更新表
     - 位置环 PD/死区/taper: move_to_position_internal 每个 10ms 外环重新读取, 当前运动段下一外环可生效
  4. g_profile_grid 原 const 已去除 (支持在线改), 功能不变
  5. START_ZONE_DISTANCE_CM_FIRST 仍是第一次发车距离的上电默认值
     PWA 开启时复制到运行时变量 g_pwa_start_zone_distance_cm_first; 上位机 sZ 改的是 RAM, 断电丢失
  6. 位置环 POS_KP/POS_KD/死区/taper 原宏值保留为默认值, PWA 读取运行时变量 g_pos_*
     taper 已拆成 KP/KD 两组倍率, 且使用分段绝对倍率, 不做累乘.
  7. 使用 seekfree_assistant V1 官方帧格式, 不自创协议; V2 上位机已判定不稳定, 不作为默认链路
  8. 扩展新增参数: 在 pwa_apply_param + pwa_get_param_info 里用预留组合添加 case


十三、关键点
  1. ch8 (上位机通道7) 是元通道: 不发参数值, 发 0..29 切换 combo
  2. combo 0-3 的 PID 4 轮同步写: 一次写 4 个轮, 不能单独调某轮
     (要单独调某轮需改 pwa_apply_param case 0-3 代码)
  3. combo 0-3 写入后立即 speed_pid_apply_direction(): PID 参数实时生效
  4. combo 4-7 与 27-29 的 profile 不自动生效: 写入全局变量, 下次运动规划时使用
  5. 偏置单位: 脉冲/2ms, 与 encoder 反馈同单位 (不是百分比), 一般 ±10 以内;
     偏置按目标符号调幅值, 不是直接加到带符号 Target 上
  6. 采样: 2ms PIT_CH0 中断采样 + ring buffer[20] + 默认 20ms 线程发送 (50Hz);
     发送慢于采样时丢最旧帧保最新, 并过滤 NaN/Inf/极端值, 防上位机示波器卡在坏帧/旧帧
  7. PWA 诊断: shell 执行 pwa_status 可看 pwa 阶段、心跳、参数更新、示波器尝试/成功/失败/退避、
     ring sample/drop_old/empty/sanitize/used/max 与 WiFi-SPI 短超时/忙跳过计数
  8. 速度阶跃测试: PID_TUNING_SELECTED_MODE=PID_TUNING_MODE_WHEEL_SPEED 时,
     KEY4 空闲触发一次有限时长阶跃, 运行中再次按 KEY4 立即归零取消;
     KEY1/KEY3 保留给 ENABLE_DEPART_DIR_KEYS 方向选择语义, 不再触发速度阶跃;
     速度阶跃方向: KEY3=FWD, KEY1=BACK; 未按 KEY1/KEY3 时,
     SWITCH3=HIGH 按小车自身 LEFT 平移, SWITCH3=LOW 按小车自身 RIGHT 平移;
     注: KEY4 速度阶跃直接写四轮 PID Target, 是独立于正式发车运动学的实测方向矩阵;
     KEY4 启动时会消费一次 KEY1/KEY3 方向选择并清零, 下次不按方向键则回到 SWITCH3 默认方向;
     KEY5 在 PID 独占调参中不启动发车, KEY2 始终只保留涵道风扇硬件 toggle.


十四、相关文件
  - project_compile_switches.h    : 项目级编译开关唯一入口 (PWA_ENABLED / MOTION_PARAMETER_VARIANT)
  - parameter_wifi_adjustment.c  : PWA 主实现 (pwa_apply_param/pwa_handle_param/pwa_thread_entry/pwa_display_thread_entry)
  - parameter_wifi_adjustment.h  : PWA 接口 (PWA_COMBO_COUNT/PWA_PARAM_CHANNELS)
  - seekfree_assistant.c         : V1 协议 (oscilloscope_send/debug_param_analysis)
  - seekfree_assistant_interface.c : 传输层 (WIFI_SPI 回调挂载)
  - zf_device_wifi_spi.c         : WIFI_SPI 驱动 (send_buffer/read_buffer + RX 诊断辅助函数)
  - zf_device_ips200pro.c        : IPS200PRO 屏幕 (label_printf/page_create/set_direction)
  - isr.c                        : PIT_CH0 2ms 中断 (pwa_osc_sample)
  - WIFI_SPI.c                   : wifi_spi_demo (PWA=1 创建 pwa 线程 + TCP 连接)

十五、平移起步静摩擦 PWM 前馈 (speed-static-ff)
  1. 参数接口位置:
     - Project/CODE/motion_parameter_defaults.h
     - NORMAL_SPEED_STATIC_FF_PWM_INITIALIZER / DUCT_SPEED_STATIC_FF_PWM_INITIALIZER
     - 形状: [direction][segment][wheel]
       行顺序: FORWARD / BACKWARD / LEFT / RIGHT
       中段:   SEG0(0-50cm) / SEG1(50-100cm) / SEG2(>100cm) - 与 body
               bias/correction 同一种距离分段, 运行期由 g_body_comp_segment 段初锁存
       列顺序: LF / RF / LB / RB
     - 单位: PWM 幅值；只填非负数，代码按该轮 ref_target 自动添加正负号
     - 初值由对应 *_INITIALIZER 决定（当前三段一致 = 原单段值，零回归）；
       全 0 等价于未启用补偿，只用于下方临时纯 PID 基线
  2. 结构开关:
     - SPEED_STATIC_FF_ENABLED=1: 编译静摩擦前馈结构；全零参数仍无行为变化
     - SPEED_STATIC_FF_TUNING_ENABLED=0: PID 独占调参时绕开补偿，先测纯 PID 基线
     - 测 kS 对比时临时设 SPEED_STATIC_FF_TUNING_ENABLED=1；完成后恢复 0，正式
       PID_TUNING_MODE_NONE 运行仍会使用参数表
  3. 输出公式:
       applied_pwm = PID_out + accel_ff + sign(ref_target) * static_ff_pwm
     补偿不写回增量式 PID 的 Out；ref_target=0 时 static_ff_pwm 自动为 0。
     wifi_display_speed_loop_debug 中 out 是 PID 内部输出，pwm 是实际送给电机的输出；
     默认 SPEED_FF_ENABLED=0 时，两者差值就是静摩擦前馈（未触发限幅时）。
  4. 基线测量 (LEFT 和 RIGHT 必须分开):
     a) g_speed_static_ff_pwm 保持全 0，SPEED_STATIC_FF_TUNING_ENABLED=0；
     b) PID_TUNING_SELECTED_MODE 设 WHEEL_SPEED，TARGET_MODE 设 ALL；
     c) 用 SWITCH3 选择 LEFT/RIGHT，KEY4 触发四轮同向阶跃；
     d) 对每轮记录反馈连续两拍非零时的 |pwm|，重复多次取中位数，得到该方向
        LF/RF/LB/RB 的起转阈值 T_i；不要用单拍编码器毛刺作为起转点。
  5. 生成初始补偿:
     - 取该方向四轮起转阈值的最小值 T_min；
     - 每轮初值 kS_i = T_i - T_min；最早起转轮为 0，越晚起转的轮补偿越大；
     - 把四个非负 kS_i 写入对应 LEFT 或 RIGHT 行，不改 PID、setpoint bias、CC；
     - 临时设 SPEED_STATIC_FF_TUNING_ENABLED=1，重复 KEY4 阶跃比较四轮首次非零反馈时刻。
  6. 收敛与安全检查:
     - 每次只改一轮，目标是缩小首次有效反馈的拍数差，不追求四轮 PWM 数字相等；
     - 起步同步后检查目标归零无爬行、左右反向切换无反冲、持续平移不新增跑偏；
     - 若稳态开始跑偏，优先减小对应 kS，不要再叠加 g_speed_setpoint_bias_dir 掩盖；
     - 紧急回退: 对应行恢复全 0，或将 SPEED_STATIC_FF_ENABLED 置 0。

  9. 静止 HOLD 小角误差滞回门（只门控静摩擦 PWM 前馈）
     参数位置:
     - NORMAL_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT / DUCT_SPEED_STATIC_FF_HOLD_ENTER_DEG_DEFAULT
     - NORMAL_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT / DUCT_SPEED_STATIC_FF_HOLD_EXIT_DEG_DEFAULT
     - 均位于 Project/CODE/motion_parameter_defaults.h
     单位: deg。仅 exit > enter > 0 时启用；两项默认 0.0，保持现有行为。
     生效条件必须同时满足: 角度环开启、模式为 HOLD、joystick/manual 三轴命令为 0、
     ramp 后 last_body_vx/vy/omega 全为 0。平移起步、运动中 HOLD、减速未归零和纯 TURN
     都不经过该门，因此仍保留逐轮静摩擦前馈。
     滞回规则:
     - |angle error| <= enter: 关闭 static_ff_pwm；
     - 已关闭后，|angle error| >= exit: 重新打开 static_ff_pwm；
     - 一旦离开静止 HOLD: 清除锁存，立即恢复 static_ff_pwm。
     建议实板从 enter=0.20、exit=0.50 起测（参数数值由用户修改），观察静止 HOLD
     时 ch6 flags 的 bit2 是否稳定置位、是否停止 +180/-180 周期翻转，同时复测
     平移起步同步与纯 TURN 到位能力。

==============================================================

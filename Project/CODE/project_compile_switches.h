#ifndef _PROJECT_COMPILE_SWITCHES_H_
#define _PROJECT_COMPILE_SWITCHES_H_

/* ============================================================================
 * 项目级编译期开关。
 *
 * 被多个头文件共同使用的总开关放在这里统一维护。
 * 这样可以避免隐藏兜底定义导致不同编译单元因为 include 顺序不同而看到不同宏值。
 * ========================================================================== */

/* 运动动力学参数固件变体。
 *   NORMAL = 涵道关闭时标定参数；DUCT = 涵道开启时标定参数。
 *
 * 只使用 Keil target nor_sdram_zf_dtcm_v6。需要切换参数组合时，手动把下方
 * MOTION_PARAMETER_VARIANT 改成 NORMAL 或 DUCT，再全量编译同一个 target。
 * 不允许由 Keil/compiler Define 覆盖。该选择只发生在预处理阶段，运行时不读取
 * 涵道 armed 状态、不保存参数 bank，也不产生参数组选档分支。
 */
#define MOTION_PARAMETER_VARIANT_NORMAL  (0)
#define MOTION_PARAMETER_VARIANT_DUCT    (1)

#define MOTION_PARAMETER_VARIANT  MOTION_PARAMETER_VARIANT_DUCT

#if (MOTION_PARAMETER_VARIANT != MOTION_PARAMETER_VARIANT_NORMAL) && \
    (MOTION_PARAMETER_VARIANT != MOTION_PARAMETER_VARIANT_DUCT)
#error "MOTION_PARAMETER_VARIANT 只支持 NORMAL(0) 或 DUCT(1)。"
#endif

#if MOTION_PARAMETER_VARIANT == MOTION_PARAMETER_VARIANT_DUCT
#define MOTION_PARAMETER_VARIANT_NAME     "DUCT"
#define MOTION_PARAMETER_VARIANT_LABEL    "DUCT"
#define MOTION_PARAMETER_VARIANT_IS_DUCT  (1)
#else
#define MOTION_PARAMETER_VARIANT_NAME     "NORMAL"
#define MOTION_PARAMETER_VARIANT_LABEL    "NORM"
#define MOTION_PARAMETER_VARIANT_IS_DUCT  (0)
#endif

/* 编码器硬件变体总开关（一键切换）。
 *   DIR_1024  = 现役 1024线 方向编码器（DIR, 1x 解码）→ ENCODER_MODE_QUAD=0, ENCODER_LINES=1024
 *   QUAD_4096 = 新购 4096线 正交编码器（QUAD, 4x 解码）→ ENCODER_MODE_QUAD=1, ENCODER_LINES=16384
 * 只改下方 ENCODER_HARDWARE_VARIANT 这一个宏即可整仓切换；不允许由 Keil/compiler Define 覆盖。
 * 默认保持 DIR_1024，行为与现状字节级等价；换 4096 线正交编码器时再翻 QUAD_4096。 */
#define ENCODER_HARDWARE_VARIANT_DIR_1024   (0)
#define ENCODER_HARDWARE_VARIANT_QUAD_4096  (1)
#define ENCODER_HARDWARE_VARIANT  ENCODER_HARDWARE_VARIANT_QUAD_4096   // 已换 4096 线正交编码器(2026-08-11)

#if (ENCODER_HARDWARE_VARIANT != ENCODER_HARDWARE_VARIANT_DIR_1024) && \
    (ENCODER_HARDWARE_VARIANT != ENCODER_HARDWARE_VARIANT_QUAD_4096)
#error "ENCODER_HARDWARE_VARIANT 只支持 DIR_1024(0) 或 QUAD_4096(1)。"
#endif

#ifdef ENCODER_MODE_QUAD
#error "ENCODER_MODE_QUAD 的唯一真源必须保留在 project_compile_switches.h。"
#endif
#if ENCODER_HARDWARE_VARIANT == ENCODER_HARDWARE_VARIANT_QUAD_4096
#define ENCODER_MODE_QUAD        (1)
#define ENCODER_COUNTS_PER_REV   (16384.0f)  /* 实际 QTIMER CNTR 每转计数 (4096 物理线 × 4x 解码) */
#else
#define ENCODER_MODE_QUAD        (0)
#define ENCODER_COUNTS_PER_REV   (1024.0f)
#endif

/* 编码器计数缩放系数（相对 DIR_1024 基线），M/T 测速阈值换算依赖 (wheel_speed_mt.h)。 */
#define ENCODER_COUNT_SCALE_FROM_DIR_1024    (ENCODER_COUNTS_PER_REV / 1024.0f)

/* ==========================================================================
 * 速度环闭环单位域 (2026-08-14)
 *   SPEED_LOOP_DOMAIN_PULSE : 脉冲/控制周期 (历史行为)。速度环的 PID 目标、
 *     反馈、误差、FF/CC/bias/死区/调参阶跃全部工作在"脉冲每控制周期"域，
 *     换编码器分辨率或改控制周期会等比例缩放 PID 误差量级，必须重调增益。
 *   SPEED_LOOP_DOMAIN_RAD_S : 轮 rad/s 物理域 (推荐)。速度环闭环单位从
 *     "脉冲每控制周期"迁移到"轮 rad/s"，增量式 PID 显式 dt 归一化。
 *     给定同一套增益数值时两域产生完全相同的 PWM (精确等价，可 A/B 对比)；
 *     换编码器/改控制周期带来的脉冲域误差缩放被显式吸收进
 *     pulse_to_regular() 与增益换算系数，回路内部量纲变为物理单位。
 *   默认 RAD_S。一键回退对比：改为 PULSE 后全量编译同一 target。
 *   结构性代码路径开关，不改变任何 PID/系数数值 (数值仍以 pulse 域存储在
 *   motion_parameter_defaults.h，运行时由 speed_control.c 按域换算)。
 * ========================================================================== */
#define SPEED_LOOP_DOMAIN_PULSE  (0)
#define SPEED_LOOP_DOMAIN_RAD_S  (1)
#define SPEED_LOOP_DOMAIN        SPEED_LOOP_DOMAIN_RAD_S

#if (SPEED_LOOP_DOMAIN != SPEED_LOOP_DOMAIN_PULSE) &&     (SPEED_LOOP_DOMAIN != SPEED_LOOP_DOMAIN_RAD_S)
#error "SPEED_LOOP_DOMAIN 只支持 PULSE(0) 或 RAD_S(1)。"
#endif

/* 物理段 profile 策略追踪。只用于板测，正式固件保持关闭。 */
#ifdef MOTION_PROFILE_TRACE_ENABLED
#error "MOTION_PROFILE_TRACE_ENABLED 的唯一真源必须保留在 project_compile_switches.h。"
#endif
#define MOTION_PROFILE_TRACE_ENABLED  (0)

#if (MOTION_PROFILE_TRACE_ENABLED != 0) && (MOTION_PROFILE_TRACE_ENABLED != 1)
#error "MOTION_PROFILE_TRACE_ENABLED 只支持 0 或 1。"
#endif

/* 航向坐标帧一致性修复。
 *   0 = 保留 raw current_angle 直接参与现有坐标变换的历史路径。
 *   1 = raw 航向只供 IMU/PID/TURN；二维坐标变换统一消费 canonical frame heading，
 *       OMNI 四向实验使用同一位姿/航向快照并隔离实验控制器状态。
 */
#define MOTION_HEADING_FRAME_FIX_ENABLED           (1)

/* BODY correction 物理方向选档。
 *   0 = 保留控制侧按 legacy 反号、里程计侧按 physical 符号选档的历史非对称路径。
 *   1 = 控制除法与里程计乘法通过一拍 selection 流水统一按真实物理
 *       FWD/BACK/LEFT/RIGHT 选取同名 BODY/DUCT correction。
 */
#define BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED (1)

/* PWA 参数 WiFi 调参总开关。
 *   0 = 移除 PWA 主实现、ISR 采样、PWA 线程、PWA WiFi-SPI 回调/诊断；
 *       WiFi-SPI 回到原始 UDP joystick 链路。
 *   1 = 启用 PWA V1 逐飞助手调参链路。
 */
#ifdef PWA_ENABLED
#error "PWA_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define PWA_ENABLED  (0)

/* 视觉引导物理段结束后的 ABS 复检。
 *   0 = 跳过段后目标到位复检；下一动作段前只按新序号 ABS 坐标变化等待视觉端
 *       连续停稳，再使用最后一帧进行视觉锚定和里程计移动。
 *   1 = 保留段后等待新 committed ABS、稳定窗口、离群检查和短段 ABS 重置。
 *
 * 这是结构性执行路径开关，不改变运动参数。
 */
#ifdef VIS_GUIDE_POSTCHECK_ENABLED
#error "VIS_GUIDE_POSTCHECK_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_POSTCHECK_ENABLED  (0)

#if (VIS_GUIDE_POSTCHECK_ENABLED != 0) && (VIS_GUIDE_POSTCHECK_ENABLED != 1)
#error "VIS_GUIDE_POSTCHECK_ENABLED 只支持 0 或 1。"
#endif

/* 绕箱转折段跳过视觉复检总开关。
 *  0 = 关闭：所有视觉引导段都按既有路径做段前判稳等待（POSTCHECK=0 时）或
 *      段后完整 ABS 复检（POSTCHECK=1 时），行为与现状完全一致。
 *  1 = 开启：对求解器标记为"绕箱转折"（当前段结束后紧接方向变化，即
 *      MoveSegmentPreview.allow_corner_keep_speed=1）的视觉引导段，同时跳过
 *      - 段前视觉 ABS 判稳等待（POSTCHECK=0 时的主要提速点，省 400ms 判稳）；
 *      - 段后完整 ABS 复检（POSTCHECK=1 时的稳定窗口/离群/stale/短段重置）。
 *      转折段短距离移动、频繁换向，跳过视觉复检可提速；非转折段不受影响。
 *
 * 这是结构性执行路径开关，不改变运动参数；关闭态把新增分支从编译边界剔除。
 */
#ifdef VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED
#error "VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED  (1)

#if (VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED != 0) && \
    (VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED != 1)
#error "VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED 只支持 0 或 1。"
#endif

/* 连续纯里程计转折段的停稳视觉矫正门控。
 *   0 = 关闭：所有 allow_corner_keep_speed 段继续按原逻辑走纯里程计旁路。
 *   1 = 开启：连续纯里程计旁路达到上限后，下一段改走现有段前 ABS 判稳和
 *       observer 重锚路径；实际取得视觉锚点后重新开始计数。
 *
 * 仅在 VIS_GUIDE_POSTCHECK_ENABLED=0 且转折旁路开启时参与编译。
 *
 * 状态机（visual_guide_odom_recheck_policy.h）运作方式：
 *   - 每成功走完一段纯里程计旁路，consecutive_odom_segments 计数 +1；
 *   - 下一段若计数已 ≥ VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS（上限），
 *     不再旁路，强制改走段前 ABS 判稳 + observer 重锚（日志打印
 *     "force stable ABS correction after %u pure-odom segments"），
 *     避免绕箱链上的里程计误差无限累积；
 *   - 以下任一情况清零计数并重新开始：实际取得视觉锚点（视觉矫正成功）、
 *     移动失败/取消、新任务（motion_cancel_clear）。
 */
#ifdef VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED
#error "VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED  (1)

#if (VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED != 0) && \
    (VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED != 1)
#error "VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED 只支持 0 或 1。"
#endif

/* 允许连续走纯里程计旁路的段数上限：达到上限后，第 (上限+1) 段强制
 * 走段前 ABS 停稳 + observer 重锚。与 VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
 * 分工：本宏管"连续旁路的总次数上限"，后者管"斜向 MOVE 后的下一段必检"，
 * 二者最终都落在 allow_corner_odom_bypass 门控上。 */
#ifdef VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS
#error "VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS  (3u)

#if VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED && \
    (VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS < 1u)
#error "VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS 开启时必须至少为 1。"
#endif

/* 斜线 MOVE 段完成后的下一段强制视觉停稳矫正。
 *   0 = 关闭：不编译斜线完成后拦下一段的状态、判断和日志，保持原有旁路行为。
 *   1 = 开启：仅当当前物理段是 MOVE 且同时有行/列位移时，在该段完成后
 *       阻止下一段的纯里程计转折旁路，复用既有段前 ABS 停稳等待与 observer 重锚。
 *       PUSH/EXPLODE、轴向 MOVE、规划融合和运动参数均不参与该判断。
 *  与 VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED 分工：本宏管斜线成功后的下一段，
 *  后者管斜线本段入口；二者最终都落在 allow_corner_odom_bypass 门控上。
 *  该功能依赖 VIS_GUIDE_POSTCHECK_ENABLED=0 且
 *  VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED=1；依赖条件不满足时不改变既有后检链路。 */
#ifdef VIS_GUIDE_DIAGONAL_RECHECK_ENABLED
#error "VIS_GUIDE_DIAGONAL_RECHECK_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_DIAGONAL_RECHECK_ENABLED  (1)

#if (VIS_GUIDE_DIAGONAL_RECHECK_ENABLED != 0) && \
    (VIS_GUIDE_DIAGONAL_RECHECK_ENABLED != 1)
#error "VIS_GUIDE_DIAGONAL_RECHECK_ENABLED 只支持 0 或 1。"
#endif

/* 斜线 MOVE 本段开始前强制段前 ABS 停稳 + observer 重锚。
 *   0 = 关闭：不编译斜线本段强制段前锚定分支，行为与现状一致。
 *   1 = 开启：当前物理段是 MOVE 且同时有行/列位移（is_diagonal_segment）时，
 *       拒绝本段纯里程计转折旁路，复用既有段前 ABS 停稳等待与
 *       pose_observer_reset 重锚。PUSH/EXPLODE、轴向 MOVE、规划融合和
 *       运动参数均不参与该判断。
 *  与 VIS_GUIDE_DIAGONAL_RECHECK_ENABLED 分工：本宏管斜线本段入口，
 *  后者管斜线成功后的下一段；二者最终都落在 allow_corner_odom_bypass 门控上。
 *  该功能依赖 VIS_GUIDE_POSTCHECK_ENABLED=0 且
 *  VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED=1；依赖条件不满足时不改变既有链路。
 *  这是结构性执行路径开关，不改变任何运动参数/系数。 */
#ifdef VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED
#error "VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED  (1)

#if (VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED != 0) && \
    (VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED != 1)
#error "VIS_GUIDE_DIAGONAL_PREMOVE_ABS_ANCHOR_ENABLED 只支持 0 或 1。"
#endif

/* 每次发车交接后的首个真实计划执行前，先把当前物理位姿对齐到最近整数格中心。
 *   0 = 关闭：不编译 pending 状态、对齐分支和日志，保持原首段执行流程。
 *   1 = 开启：有效地图交接后挂起一次；非 dry-run 的首个执行计划先按当前
 *       observer 位姿投影最近整数格，确认它与地图 player 格一致后走现有
 *       move_to_grid() 到格心。成功后才清 pending 并继续原第一段；失败则原地
 *       返回 Move failed，不执行第一段。后续计划、PUSH、规划和参数不受影响。 */
#ifdef START_ZONE_INTEGER_GRID_ALIGN_ENABLED
#error "START_ZONE_INTEGER_GRID_ALIGN_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define START_ZONE_INTEGER_GRID_ALIGN_ENABLED  (1)

#if (START_ZONE_INTEGER_GRID_ALIGN_ENABLED != 0) && \
    (START_ZONE_INTEGER_GRID_ALIGN_ENABLED != 1)
#error "START_ZONE_INTEGER_GRID_ALIGN_ENABLED 只支持 0 或 1。"
#endif

/* 子开关：第一关是否跳过上述整数格对齐。
 *   0 = 维持现状：每关（含第一关）接受有效地图后都挂起一次对齐。
 *   1 = 仅跳过第一关：第一关（g_auto_run_count == 0）不挂起对齐，
 *       第二/三关维持现状始终执行。
 *   仅当主开关 START_ZONE_INTEGER_GRID_ALIGN_ENABLED=1 时参与编译。 */
#ifdef START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED
#error "START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED  (1)

#if (START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED != 0) && \
    (START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED != 1)
#error "START_ZONE_INTEGER_GRID_ALIGN_SKIP_FIRST_LEVEL_ENABLED 只支持 0 或 1。"
#endif

/* 发车后第一个箱子原地旋转 N 圈实验总开关。
 *   0 = 关闭：不编译旋转分支、pending 状态与专用计算，行为与现状完全一致。
 *   1 = 开启：小车从发车区出发、经发车交接接受有效地图后，移动到第一个箱子
 *       （首次观察位）时，先原地旋转 EXPERIMENT_SPIN_AFTER_FIRST_BOX_TURNS 圈，
 *       再继续原有观察转向与识别链路。
 *
 * 旋转速度对齐要求：每圈拆成 4 个 +90° 虚拟航向步，逐段复用观察阶段的
 * turn_to_angle()（同一 TURN 角度环、ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT 限幅、
 * TURN_ARRIVAL_THRESHOLD_DEG 到位阈值），因此旋转速度与正式执行任务链路中
 * 观察阶段触发的旋转完全一致，不引入第二套旋转参数。
 *
 * 触发时机：发车交接接受有效地图后挂起一次；首次非 dry-run 观察转向
 * （execute_observation_turn）消费。仅 Semantic/观察链路存在观察转向；
 * Classic 模式地图自带 ID 不观察，本实验自然不触发。下一轮交接清理旧状态。
 */
#ifdef EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED
#error "EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED  (0)

#if (EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED != 0) && \
    (EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED != 1)
#error "EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED 只支持 0 或 1。"
#endif

/* 发车后第一个箱子原地旋转圈数（N 圈）。
 * 仅在本实验总开关 EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED=1 时参与编译。
 * 独立宏便于单独调 N，不碰旋转速度相关参数。 */
#ifdef EXPERIMENT_SPIN_AFTER_FIRST_BOX_TURNS
#error "EXPERIMENT_SPIN_AFTER_FIRST_BOX_TURNS 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define EXPERIMENT_SPIN_AFTER_FIRST_BOX_TURNS  (5u)

#if EXPERIMENT_SPIN_AFTER_FIRST_BOX_ENABLED && \
    (EXPERIMENT_SPIN_AFTER_FIRST_BOX_TURNS < 1u)
#error "EXPERIMENT_SPIN_AFTER_FIRST_BOX_TURNS 开启时必须至少为 1。"
#endif

/* 多格推箱换向 run 也走纯 odom 旁路（孤立旁路段）总开关。
 *  0 = 关闭：多格推箱换向 run（移动 2/3 格仍换向）走原有主循环（判稳+ABS 锚定），
 *      只有单格换向 run 走纯 odom 旁路。
 *  1 = 开启：多格推箱换向 run 也标记 allow_corner_keep_speed=1 走纯 odom 旁路提速。
 *      它是“孤立旁路段”：不依赖、也不延续单格换向链，跑完把链标志重置为 false，
 *      因此它之后的单格换向 run 仍走主循环（判稳+ABS 锚定，安全重建基准）。
 *
 * 依赖：仅在 VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED=1 时才有意义（否则旁路整体关闭）。
 * 这是结构性执行路径开关，不改变运动参数；关闭态把新增分支从编译边界剔除。
 */
#ifdef VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED
#error "VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED  (1)

#if (VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED != 0) && \
    (VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED != 1)
#error "VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED 只支持 0 或 1。"
#endif

/* 仅在 VIS_GUIDE_POSTCHECK_ENABLED=0 时生效的段前视觉 ABS 判稳策略。
 *   0 = 有界等待：最多等待 VIS_GUIDE_POSTCHECK_HARD_TIMEOUT_MS；视觉坐标
 *       未稳定时，使用当前可用 ABS 继续原视觉锚定和里程计移动链。
 *   1 = 无限等待：取消 VIS_GUIDE_POSTCHECK_HARD_TIMEOUT_MS 截止；一直等待新序号
 *       ABS 坐标连续稳定，判稳后才进行视觉锚定和里程计移动。
 *
 * VIS_GUIDE_POSTCHECK_ENABLED=1 时，段前等待实现整体不参与编译，本宏不改变
 * 原段前视觉引导或完整段后 ABS 复检链。
 */
#ifdef VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED
#error "VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED  (0)

#if (VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED != 0) && \
    (VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED != 1)
#error "VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED 只支持 0 或 1。"
#endif

/* 视觉引导物理段中的虚拟车卡住回退。
 *   0 = 关闭：不编译段中偏差核对、回退腿和求解器重试，行为与加该功能前一致。
 *   1 = 开启：正式视觉引导物理段的位置环每拍非阻塞读新序号 ABS；连续
 *       VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES 帧相对本簇首帧几乎不变
 *       （单轴差 <= VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_MAX_GRID），且观察器相对
 *       该稳定 ABS 的欧氏格距超过 VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_GRID 时，
 *       本段提前以 MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH 结束。视觉层按本段起点
 *       沿里程计原路回退，求解器不提交状态，再走既有段前 ABS 停稳 +
 *       pose_observer_reset 后重试同一段。回退腿自身不参与这段中核对。
 *       等不到稳定 ABS 或缺口未超阈值：本段仍按里程计到位。回退失败或重试耗尽
 *       走既有 Move failed。不改规划搜索、运动参数或段前锚定语义。
 *  这是结构性执行路径开关，不改变运动参数/系数。 */
#ifdef VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED  (1)

#if (VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED != 0) && \
    (VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED != 1)
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED 只支持 0 或 1。"
#endif

/* 同一物理段回退后允许再走的次数上限。计数从 0 起；达到本宏后下一次
 * MOVE_RESULT_VISUAL_ODOM_ABS_MISMATCH 走既有 Move failed，不再重试。
 * 仅当 VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED=1 时参与编译与校验。 */
#ifdef VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_RETRIES
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_RETRIES 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_RETRIES  (3u)

#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED && \
    (VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_RETRIES < 1u)
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_RETRIES 开启时必须至少为 1。"
#endif

/* 回退后、重走同一段前，先把物理位姿对齐到规划器记录的本段起点格心。
 *   0 = 关闭：回退后直接走既有段前 ABS 停稳 + pose_observer_reset 再重试。
 *   1 = 开启：回退成功且规划器尚未推进时，用现有 move_to_grid() 走到本段
 *       起点整数格心（player 尚未提交，即规划器该段起点）。成功后才清
 *       pending 并继续重走该段；失败则 Move failed，不重试。对齐腿关闭
 *       段中 live watch，避免把自己再判成卡住。仅当
 *       VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED=1 时参与编译。
 *  这是结构性执行路径开关，不改变运动参数/系数。 */
#ifdef VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED  (1)

#if (VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED != 0) && \
    (VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED != 1)
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED 只支持 0 或 1。"
#endif

#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED && \
    !VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_RETRY_ALIGN_ENABLED 依赖 VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED=1。"
#endif

/* 稳定 ABS 与当前观察器位姿的欧氏格距阈值（格）。段中 ABS 已冻住且缺口超过
 * 本宏才提前结束本段并回退；不超过则继续按里程计走。仅当总开关开启时参与核对。 */
#ifdef VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_GRID
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_GRID 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_GRID  (1.50f)

/* 段中判定虚拟车冻住所需的连续新序号 ABS 帧数。相对本簇首帧，单轴差不超过
 * VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_MAX_GRID 才计入；跳变则重新起簇。
 * 攒满本宏后再拿该簇去比观察器。仅当总开关开启时参与编译与校验。 */
#ifdef VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES  (60u)

#if VIS_GUIDE_ODOM_ABS_MISMATCH_RETREAT_ENABLED && \
    (VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES < 1u)
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_FRAMES 开启时必须至少为 1。"
#endif

/* ABS 帧间“几乎不变”的单轴阈值（格）。当前帧相对本簇首帧的 |d_row|、|d_col|
 * 均不超过本宏才并入同一簇，否则重置簇。与偏差阈值
 * VIS_GUIDE_ODOM_ABS_MISMATCH_MAX_GRID 分工：本宏判视觉是否停住，后者判
 * 停住后的 ABS 与里程计是否差得过大。 */
#ifdef VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_MAX_GRID
#error "VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_MAX_GRID 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_ODOM_ABS_MISMATCH_SETTLE_MAX_GRID  (0.10f)

/* 段入口 ABS 补偿融合总开关 (2026-08-16；theo 语义 2026-08-19 改为求解器出发格)。
 *   0 = 关闭：段入口保持现有行为 —— 直接 pose_observer_reset(abs) 把位姿锚定到
 *       当前 ABS（视觉位姿直接覆盖观测器，不做物理补偿）。
 *   1 = 开启：本条动作第一段 theo = MoveSegmentPreview 锁存的求解器出发格
 *       (1 基整数格)；基准增量按出发格心起算 (tgt − 出发格)，再用出发格心与 ABS
 *       求单轴差 d_row/d_col；单轴 |d| > 对应阈值 ABS_COMPENSATION_MIN_GRID_X/Y 时，
 *       把补偿量 D = (出发格心 − ABS)*GRID（同一 cm 量纲）乘增益
 *       ABS_COMPENSATION_MOVE_GAIN_X/Y，先锚定 ABS 再单独移动到出发格心
 *       (abs + D*gain)，到位后再走本段 (tgt − 出发格)，拆成两段避免箱旁切角；
 *       未触发直接锚定 ABS*GRID（pose 可为非整数格）。
 *       单轴 |d| ≥ ABS_COMPENSATION_SAME_CELL_MAX_GRID（半格，ABS 与出发格跨格）
 *       时该轴禁用出发格基准与补偿，只锚定 ABS，该轴行为退回 0 态，防止补偿把车
 *       跨格拖离求解器规划路径。
 *       无有效出发格（贴边回中、Phase3 返航等未填 preview 出发格）或已不是本条
 *       动作第一段时，只锚定 ABS，不走补偿腿，本段 base 用 ABS。
 *
 * 补偿量 D 只由“求解器出发格心 − 视觉 ABS”求差得到；关闭态把新增分支从编译
 * 边界剔除，段入口行为与现状字节级一致。
 * 触发阈值 ABS_COMPENSATION_MIN_GRID_X/Y、补偿增益 ABS_COMPENSATION_MOVE_GAIN_X/Y、
 * 同格边界 ABS_COMPENSATION_SAME_CELL_MAX_GRID（半格几何常量，非调参入口）
 * 见 motion_model.h（阈值与增益数值均由用户板测修改）。
 * 这是结构性执行路径开关，不改变运动参数/系数。
 */
#ifdef ABS_COMPENSATION_MOVE_ENABLED
#error "ABS_COMPENSATION_MOVE_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define ABS_COMPENSATION_MOVE_ENABLED  (0)

#if (ABS_COMPENSATION_MOVE_ENABLED != 0) && (ABS_COMPENSATION_MOVE_ENABLED != 1)
#error "ABS_COMPENSATION_MOVE_ENABLED 只支持 0 或 1。"
#endif

/* 安全任意角 MOVE 路径选择总开关。
 *  0 = 关闭：保留既有轴向低转折 BFS 与 U/D/L/R 分段执行链。
 *  1 = 开启：连续 MOVE run 统一走动态可见图；依次比较转折数、物理距离、物理段数
 *      和 waypoint 数。墙、active box、bomb 都进入同一矩形扫掠包络，禁止穿越和
 *      斜向擦角；PUSH/EXPLODE 后按新占用继续规划。目标贴障碍时仍以“安全接近格 +
 *      最后一格轴向”证明终端安全；同向完整扫掠安全时连续通过接近格，否则保留硬
 *      停车。待观察点始终是不可跨越的动作边界。执行仍复用现有视觉引导与位置环，
 *      不增加方向参数或另一套运动底层。
 *
 * 这是结构性执行路径开关，不改变任何运动参数/系数；关闭态把新增分支从编译边界剔除。
 */
#ifdef DIAGONAL_MOVE_ENABLED
#error "DIAGONAL_MOVE_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define DIAGONAL_MOVE_ENABLED  (1)

#if (DIAGONAL_MOVE_ENABLED != 0) && (DIAGONAL_MOVE_ENABLED != 1)
#error "DIAGONAL_MOVE_ENABLED 只支持 0 或 1。"
#endif

/* 四路驱动电流 ADC 总开关。
 *   0 = 不初始化 ADC 引脚、不执行周期采样、不刷新报警页 ADC 两行；
 *   1 = 初始化 LF/RF/LB/RB 四路 ADC，并在报警页周期显示原始值。
 *
 * 这是结构性代码路径开关，不改变 ADC 分辨率、滤波次数、引脚映射或电流环参数。
 */
#ifdef DRIVER_CURRENT_ADC_ENABLED
#error "DRIVER_CURRENT_ADC_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define DRIVER_CURRENT_ADC_ENABLED  (0)

#if (DRIVER_CURRENT_ADC_ENABLED != 0) && (DRIVER_CURRENT_ADC_ENABLED != 1)
#error "DRIVER_CURRENT_ADC_ENABLED 只支持 0 或 1。"
#endif

/* KEY2 模拟发送物体+数字模型识别请求总开关。
 *   0 = 关闭：KEY2 保持现有涵道风扇 toggle 行为，编译剔除请求分支（零运行开销）。
 *   1 = 开启：按 KEY2 时依次调用 openmv_request_object_identification()（UART5 物体）
 *       与 openmv_request_digit_identification()（UART4 数字），并在 IPS 显示
 *       "request Both"，用于板上模拟手动触发模型识别请求。
 *
 * 这是结构性执行路径开关，不改变运动参数/系数；关闭态不改变现有 KEY2 行为。
 */
#ifdef KEY2_MODEL_REQ_ENABLED
#error "KEY2_MODEL_REQ_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define KEY2_MODEL_REQ_ENABLED  (0)

#if (KEY2_MODEL_REQ_ENABLED != 0) && (KEY2_MODEL_REQ_ENABLED != 1)
#error "KEY2_MODEL_REQ_ENABLED 只支持 0 或 1。"
#endif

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
 *       码 6 五来源诊断、IPS200PRO 报警详情和 omvmap 正常收包逻辑仍保留。
 *   1 = 启用 omvmap 分阶段心跳与 2s 卡死长鸣监控。
 */
#ifdef OMVMAP_WATCHDOG_ENABLED
#error "OMVMAP_WATCHDOG_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OMVMAP_WATCHDOG_ENABLED  (1)

#if (OMVMAP_WATCHDOG_ENABLED != 0) && (OMVMAP_WATCHDOG_ENABLED != 1)
#error "OMVMAP_WATCHDOG_ENABLED 只支持 0 或 1。"
#endif

/* IPS200PRO 报警详情显示链路总开关。
 *   0 = 编译删除报警事件 FIFO、来源文本格式化、独立报警页、显示线程轮询和
 *       alarm_display_clear 命令；蜂鸣器报码行为保持原样。
 *   1 = 首次报警切入锁存页，后续报警逐行追加，直到命令清除或重启。
 *
 * 这是结构性代码路径开关。正式比赛不需要屏幕诊断时可设为 0，关闭后不产生
 * 任何报警详情运行开销；watchdog 本体仍由
 * OMVMAP_WATCHDOG_ENABLED 独立控制。
 */
#ifdef BUZZER_IPS200PRO_DETAIL_ENABLED
#error "BUZZER_IPS200PRO_DETAIL_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define BUZZER_IPS200PRO_DETAIL_ENABLED  (0)

#if (BUZZER_IPS200PRO_DETAIL_ENABLED != 0) && (BUZZER_IPS200PRO_DETAIL_ENABLED != 1)
#error "BUZZER_IPS200PRO_DETAIL_ENABLED 只支持 0 或 1。"
#endif

/* IPS200PRO 报警主页面显示模式。
 *   0 = 保留原多页面显示；
 *   1 = 只创建一个报警页和 14 个事件标签，按顺序显示报警及模型识别结果，
 *       不创建其他普通页面。
 * 两种模式都由启动时采样的 SWITCH2 决定是否创建 display 线程；运行中拨动
 * SWITCH2 不会动态创建或销毁线程。
 *
 * 该模式依赖报警详情链路，并与 PWA 独占显示互斥。正式关闭报警详情时，需要
 * 同时把本开关和 BUZZER_IPS200PRO_DETAIL_ENABLED 设为 0。
 */
#ifdef IPS200PRO_ALARM_ONLY_ENABLED
#error "IPS200PRO_ALARM_ONLY_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IPS200PRO_ALARM_ONLY_ENABLED  (0)

#if (IPS200PRO_ALARM_ONLY_ENABLED != 0) && (IPS200PRO_ALARM_ONLY_ENABLED != 1)
#error "IPS200PRO_ALARM_ONLY_ENABLED 只支持 0 或 1。"
#endif

#if IPS200PRO_ALARM_ONLY_ENABLED && !BUZZER_IPS200PRO_DETAIL_ENABLED
#error "IPS200PRO_ALARM_ONLY_ENABLED=1 需要 BUZZER_IPS200PRO_DETAIL_ENABLED=1。"
#endif

#if IPS200PRO_ALARM_ONLY_ENABLED && PWA_ENABLED
#error "IPS200PRO_ALARM_ONLY_ENABLED 与 PWA_ENABLED 不能同时为 1。"
#endif

/* 模型请求蜂鸣提示总开关 (调试用, 临时)。
 *   0 = 编译删除: 发送物体/数字模型首次请求时不响蜂鸣, 零运行开销。
 *   1 = 每次进入物体/数字模型识别请求 (openmv_request_object_identification /
 *       openmv_request_digit_identification, 即每次观测发起首次 REQ:ID) 时
 *       buzzer_try_send(1) 响一声。omvmap 后台周期重发 (每 ~100ms 的 REQ:ID)
 *       不响, 避免模型响应慢时连续噪声。
 *
 * 这是结构性代码路径开关, 不是调参入口。正式比赛可置 0, 关闭后编译剔除。
 */
#ifdef MODEL_REQ_BEEP_ENABLED
#error "MODEL_REQ_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MODEL_REQ_BEEP_ENABLED  (0)

#if (MODEL_REQ_BEEP_ENABLED != 0) && (MODEL_REQ_BEEP_ENABLED != 1)
#error "MODEL_REQ_BEEP_ENABLED 只支持 0 或 1。"
#endif

/* 每段移动到位蜂鸣提示总开关 (调试用, 临时)。
 *   0 = 编译删除: 每段移动到位时不响蜂鸣, 零运行开销。
 *   1 = 每段移动 (move_to_position_internal 死区 REACHED) 到位时 buzzer_try_send(1)
 *       响一声, 用于板上听声确认"这一段确实走完了"。所有求解器移动
 *       (Classic/Semantic/Bomb 的 execute_plan_step_by_step 及各 move_to_* 入口)
 *       都汇聚到这一处 REACHED 分支, 一次到位 = 一声。
 *
 * 这是结构性代码路径开关, 不是调参入口。正式比赛可置 0, 关闭后编译剔除。
 */
#ifdef MOVE_ARRIVE_BEEP_ENABLED
#error "MOVE_ARRIVE_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ARRIVE_BEEP_ENABLED  (0)

#if (MOVE_ARRIVE_BEEP_ENABLED != 0) && (MOVE_ARRIVE_BEEP_ENABLED != 1)
#error "MOVE_ARRIVE_BEEP_ENABLED 只支持 0 或 1。"
#endif

/* 视觉段后复检第一帧命中蜂鸣提示总开关 (调试用, 临时)。
 *   0 = 编译删除: 复检命中帧不响蜂鸣, 零运行开销。
 *   1 = 段后复检 (VIS_GUIDE_POSTCHECK_ENABLED=1 时) 采到第一帧命中样本
 *       (consecutive_hits 由 0 变为 1) 时 buzzer_try_send(1) 响一声,
 *       用于板上听声确认视觉复检开始命中; 后续连续命中不再重复响,
 *       是否判定到位仍由 VIS_GUIDE_POSTCHECK_REQUIRED_HITS 决定。
 *       本开关依赖 VIS_GUIDE_POSTCHECK_ENABLED=1 才参与编译。
 *
 * 这是结构性代码路径开关, 不是调参入口。正式比赛可置 0, 关闭后编译剔除。
 */
#ifdef VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED
#error "VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED  (0)

#if (VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED != 0) && (VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED != 1)
#error "VIS_GUIDE_POSTCHECK_HIT_BEEP_ENABLED 只支持 0 或 1。"
#endif

/* 接收到有效地图蜂鸣提示总开关 (调试用, 临时)。
 *   0 = 编译删除: 收到并接受有效地图时不响蜂鸣, 零运行开销。
 *   1 = 发车交接接受有效地图 (start_zone_handoff_accept_valid_map_payload, 即
 *       UART8 收到稳定真实地图并通过防抖后) 时 buzzer_try_send(1) 响一声,
 *       用于板上听声确认"确实拿到图了"。
 *
 * 这是结构性代码路径开关, 不是调参入口。正式比赛可置 0, 关闭后编译剔除。
 */
#ifdef VALID_MAP_BEEP_ENABLED
#error "VALID_MAP_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define VALID_MAP_BEEP_ENABLED  (1)

#if (VALID_MAP_BEEP_ENABLED != 0) && (VALID_MAP_BEEP_ENABLED != 1)
#error "VALID_MAP_BEEP_ENABLED 只支持 0 或 1。"
#endif

/* Phase 1 识别成功蜂鸣提示总开关 (调试用, 临时)。
 *   0 = 编译删除: Phase 1 收到合法 ID 时不响蜂鸣, 零运行开销。
 *   1 = Semantic 模式 Phase 1 观察收到合法 ID (物体 A-J / 数字 0-9,
 *       mark_semantic_observation_success 接受, 即 [OBS-P1] accepted)
 *       且非 dry_run 时 buzzer_try_send(1) 响一声成功提示。
 *       识别失败警告 (2 声) 与致命 abort (3 声) 不受本开关影响。
 *
 * 这是结构性代码路径开关, 不是调参入口。正式比赛可置 0, 关闭后编译剔除。
 */
#ifdef SEMANTIC_ID_OK_BEEP_ENABLED
#error "SEMANTIC_ID_OK_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define SEMANTIC_ID_OK_BEEP_ENABLED  (0)

#if (SEMANTIC_ID_OK_BEEP_ENABLED != 0) && (SEMANTIC_ID_OK_BEEP_ENABLED != 1)
#error "SEMANTIC_ID_OK_BEEP_ENABLED 只支持 0 或 1。"
#endif

/* 到位穿越过冲总开关。
 *   0 = 关闭：到位判定维持"双轴进死区(±POS_TOLERANCE)"，车通常停在目标前(欠冲侧)。
 *   1 = 开启：平移段闭环目标点沿移动方向偏移 POS_OVERSHOOT_CM，旋转段目标角
 *       沿旋转方向偏移 TURN_OVERSHOOT_DEG —— 车必然穿越原目标后才判到位，
 *       停在目标后过冲侧 (落点 = 目标 + 偏移量 ± 到位阈值)。
 *
 * 只改目标点，不动死区判定/位置环/S 曲线结构；过冲量由偏移值精确决定，
 * 不依赖穿越瞬间速度。默认开 (1)，正式调参可关或直接改偏移值。
 */
#ifdef MOVE_ARRIVE_OVERSHOOT_ENABLED
#error "MOVE_ARRIVE_OVERSHOOT_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ARRIVE_OVERSHOOT_ENABLED  (1)

#if (MOVE_ARRIVE_OVERSHOOT_ENABLED != 0) && (MOVE_ARRIVE_OVERSHOOT_ENABLED != 1)
#error "MOVE_ARRIVE_OVERSHOOT_ENABLED 只支持 0 或 1。"
#endif

/* 位置环末端最小推进总开关 (数值 POS_MIN_PUSH_CMPS 在 motion_parameter_defaults.h)。
 *   0 = 关闭：位置环死区外末端速度 = err×kp, 速度过小时轮子可能因静摩擦推不动。
 *   1 = 开启：死区外合成速度低于 POS_MIN_PUSH_CMPS 时沿方向提升到最小推进, 蠕动进死区判到位。
 *   结构性代码路径开关, 非调参入口。 */
#ifdef POS_MIN_PUSH_ENABLED
#error "POS_MIN_PUSH_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define POS_MIN_PUSH_ENABLED  (1)

#if (POS_MIN_PUSH_ENABLED != 0) && (POS_MIN_PUSH_ENABLED != 1)
#error "POS_MIN_PUSH_ENABLED 只支持 0 或 1。"
#endif

/* 旋转死区最小角速度推进总开关 (数值 TURN_MIN_ANG_SPEED_RADPS 在 motion_parameter_defaults.h)。
 *   0 = 关闭：TURN 角度环死区 (0.2°) 内 PID Error 清零 → Out=0, 若 |err| 仍 > 到位阈值会卡死。
 *   1 = 开启：死区内输出 sign(锁存方向)×TURN_MIN_ANG_SPEED_RADPS, 把车推到位阈值内判到位。
 *   结构性代码路径开关, 非调参入口。 */
#ifdef TURN_MIN_ANG_SPEED_ENABLED
#error "TURN_MIN_ANG_SPEED_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define TURN_MIN_ANG_SPEED_ENABLED  (1)

#if (TURN_MIN_ANG_SPEED_ENABLED != 0) && (TURN_MIN_ANG_SPEED_ENABLED != 1)
#error "TURN_MIN_ANG_SPEED_ENABLED 只支持 0 或 1。"
#endif

/* 观察阶段等代价转向对称（不增加路程或 quarter 数）。
 *   0 = 关闭：不编译累计有符号转角、等代价邻格并列打破与 180° 平局选向，
 *       观察规划/执行与关闭前完全一致。
 *   1 = 开启：仅在观察站位 route_cost、unsigned quarter、推位/走廊/侧向
 *       启发式都打平后，优先选能对冲累计有符号转角的邻格；仅当最短角
 *       正好是 180° 平局时，按累计符号选反向。90° 仍走唯一最短方向，
 *       不引入 270° 或更远站位。
 * 结构性执行路径开关，不改变任何运动参数/系数；关闭态从编译边界剔除。 */
#ifdef OBS_TURN_BALANCE_ENABLED
#error "OBS_TURN_BALANCE_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OBS_TURN_BALANCE_ENABLED  (0)

#if (OBS_TURN_BALANCE_ENABLED != 0) && (OBS_TURN_BALANCE_ENABLED != 1)
#error "OBS_TURN_BALANCE_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转总开关（观察接近段 move-rotate combined）。
 *   0 = 关闭：不编译挂起状态、TURN 分支与独立限幅，观察接近段行为与现状完全一致
 *       （先平移到位、再 execute_observation_turn 原地转向）。
 *   1 = 开启：执行 Semantic 观察任务前往观察位（phase0/phase1/bomb 预推观察）的
 *       MOVE 接近链期间，角度环并行 TURN 到"正对目标"航向，到位时旋转已同步完成，
 *       后续 execute_observation_turn 仅剩微小余量校准。角度接近到位（|err| <=
 *       TURN_ARRIVAL_THRESHOLD_DEG 旋转到位阈值，距离可能尚未到位）后改由航向保持环
 *       HOLD 接管剩余平移，clear 时交还 HOLD。mecanum 平移/旋转解耦，
 *       直线轨迹不变，只改变行进过程中的航向；旋转速度由独立的
 *       MOVE_ROTATE_TURN_MAXO_LIMIT 限幅（区别于 solver TURN 的
 *       ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT 银行门控）。
 *
 * 这是结构性执行路径开关，不改变任何运动参数/系数；关闭态把新增分支从编译边界剔除。
 */
#ifdef MOVE_ROTATE_COMBINED_ENABLED
#error "MOVE_ROTATE_COMBINED_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_COMBINED_ENABLED  (0)

#if (MOVE_ROTATE_COMBINED_ENABLED != 0) && (MOVE_ROTATE_COMBINED_ENABLED != 1)
#error "MOVE_ROTATE_COMBINED_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转：单格接近链强制顺序执行。
 *   0 = 关闭：不编译单格判定与跳过 prepare 分支，观察接近链与当前一致
 *       （MOVE_ROTATE_COMBINED_ENABLED=1 时单格也边移边转）。
 *   1 = 开启：仅 MOVE_ROTATE_COMBINED_ENABLED=1 时，若本条观察接近链
 *       MOVE 格子路程之和 == 1，不调用 motion_move_rotate_prepare，
 *       平移到位后再走既有 execute_observation_turn（先移后转）。
 *       路程 0（已在观察位）或多格接近链的路程判定不变。
 *       已对准（最短航向误差 <= TURN_ARRIVAL_THRESHOLD_DEG）由
 *       semantic_move_rotate_should_prepare 单独跳过 prepare，与本开关无关。
 *  仅 MOVE_ROTATE_COMBINED_ENABLED=1 时参与编译。
 *  这是结构性执行路径开关，不改变任何运动参数/系数。 */
#ifdef MOVE_ROTATE_SINGLE_CELL_SERIAL_ENABLED
#error "MOVE_ROTATE_SINGLE_CELL_SERIAL_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_SINGLE_CELL_SERIAL_ENABLED  (1)

#if (MOVE_ROTATE_SINGLE_CELL_SERIAL_ENABLED != 0) && \
    (MOVE_ROTATE_SINGLE_CELL_SERIAL_ENABLED != 1)
#error "MOVE_ROTATE_SINGLE_CELL_SERIAL_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转的角度环运行期独立限幅（目前暂定 3）。
 * 仅 MOVE_ROTATE_COMBINED_ENABLED=1 时参与编译。单位与 PID MaxO 一致（rad/s），
 * 作用域 = 观察接近段移动期的 TURN 模式每拍输出上限；数值独立于
 * ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT（= motion_parameter_defaults.h 银行 active alias），
 * 便于只调本特性旋转速度而不碰正式转向。 */
#ifdef MOVE_ROTATE_TURN_MAXO_LIMIT
#error "MOVE_ROTATE_TURN_MAXO_LIMIT 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_TURN_MAXO_LIMIT  (3.0f)

/* 边移动边旋转动作开始时强制段前 ABS 停稳 + observer 重锚。
 *   0 = 关闭：不编译链首锚定标志与旁路拒绝分支，行为与现状一致。
 *   1 = 开启：仅 MOVE_ROTATE_COMBINED_ENABLED=1（挂起期）时，观察接近链的
 *       首个物理移动 run 拒绝纯里程计转折旁路，复用既有段前 ABS 停稳等待
 *       与 pose_observer_reset 重锚建立基准；链内后续 run 行为不变。
 *       链首 run 本就不命中旁路时自然走锚定路径，本宏无额外作用。
 *  实际作用依赖 VIS_GUIDE_POSTCHECK_ENABLED=0 且
 *  VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED=1；依赖不满足时不改变既有链路。
 *  这是结构性执行路径开关，不改变任何运动参数/系数。 */
#ifdef MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED
#error "MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED  (1)

#if (MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED != 0) && \
    (MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED != 1)
#error "MOVE_ROTATE_PREMOVE_ABS_ANCHOR_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转动作结束时的一次 ABS 补偿。
 *   0 = 关闭：不编译链末补偿函数、目标捕获与调用点，行为与现状一致。
 *   1 = 开启：观察接近链成功结束（execute_plan_step_by_step 返回真、clear 之前）
 *       执行一次 ABS 补偿：读最新有效 ABS 快照 -> 先 pose_observer_reset 锚定 ->
 *       逐轴按 ABS_COMPENSATION_MIN_GRID 死区 / ABS_COMPENSATION_SAME_CELL_MAX_GRID
 *       同格守卫 / ABS_COMPENSATION_MOVE_GAIN 增益决定是否走补偿腿（复用
 *       ABS_COMPENSATION_MOVE_ENABLED 链路的全部数值宏与结构，即使该开关为 0）。
 *       基准差异：链末补偿基准 = 本链最终引导目标（观察格心 + 防撞余量偏移），
 *       而非段入口链的整数格心 theo，避免补偿腿抹掉观察余量把车拖向箱子。
 *  仅 MOVE_ROTATE_COMBINED_ENABLED=1 时参与编译；失败路径（链 abort）不补偿。
 *  这是结构性执行路径开关，不改变任何运动参数/系数。 */
#ifdef MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED
#error "MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED  (0)

#if (MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED != 0) && \
    (MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED != 1)
#error "MOVE_ROTATE_END_ABS_COMPENSATION_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转挂起期独立距离系数。
 *   0 = 关闭：不编译独立 SEG×方向表与选表分支，控制/里程计全程使用原
 *       MOTION_ACTIVE_BODY_*_CORRECTION_*，行为与现状完全一致。
 *   1 = 开启：仅 MOVE_ROTATE_COMBINED_ENABLED=1 且挂起期（prepare 至 clear）
 *       使用独立 SEG×FWD/BACK/LEFT/RIGHT 距离系数；分段与原表相同
 *       （SEG0/SEG1/SEG2，阈值见 motion_model.h BODY_COMP_SEGMENT_*）。
 *       表源随 correction selection 一拍流水交给里程计，避免 prepare/clear
 *       边界控制除法与里程计乘法各用一张表。非挂起动作仍走原表。
 *  仅 MOVE_ROTATE_COMBINED_ENABLED=1 时参与编译。数值入口在
 *  motion_parameter_defaults.h 的 *_MOVE_ROTATE_BODY_*_CORRECTION_SEG*。
 *  这是结构性执行路径开关，默认关闭。 */
#ifdef MOVE_ROTATE_BODY_CORRECTION_ENABLED
#error "MOVE_ROTATE_BODY_CORRECTION_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_BODY_CORRECTION_ENABLED  (0)

#if (MOVE_ROTATE_BODY_CORRECTION_ENABLED != 0) && \
    (MOVE_ROTATE_BODY_CORRECTION_ENABLED != 1)
#error "MOVE_ROTATE_BODY_CORRECTION_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转开始蜂鸣（调试用）。
 *   0 = 编译删除：prepare 不响蜂鸣，零运行开销。
 *   1 = 仅 MOVE_ROTATE_COMBINED_ENABLED=1 时，motion_move_rotate_prepare
 *       挂起边移边转时 buzzer_try_send(1) 响一声。
 * 这是结构性代码路径开关，不是调参入口。正式比赛可置 0。 */
#ifdef MOVE_ROTATE_START_BEEP_ENABLED
#error "MOVE_ROTATE_START_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_START_BEEP_ENABLED  (0)

#if (MOVE_ROTATE_START_BEEP_ENABLED != 0) && (MOVE_ROTATE_START_BEEP_ENABLED != 1)
#error "MOVE_ROTATE_START_BEEP_ENABLED 只支持 0 或 1。"
#endif

/* 边移动边旋转结束蜂鸣（调试用）。
 *   0 = 编译删除：clear 不响蜂鸣，零运行开销。
 *   1 = 仅 MOVE_ROTATE_COMBINED_ENABLED=1 且本次 clear 确实结束一条挂起链
 *       （g_move_rotate_pending 仍为 1）时 buzzer_try_send(1) 响一声。
 *       成功与 abort 的 clear 都算动作结束；已 clear 后再调
 *       execute_observation_turn 入口的防御性 clear 不响。
 * 这是结构性代码路径开关，不是调参入口。正式比赛可置 0。 */
#ifdef MOVE_ROTATE_END_BEEP_ENABLED
#error "MOVE_ROTATE_END_BEEP_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define MOVE_ROTATE_END_BEEP_ENABLED  (0)

#if (MOVE_ROTATE_END_BEEP_ENABLED != 0) && (MOVE_ROTATE_END_BEEP_ENABLED != 1)
#error "MOVE_ROTATE_END_BEEP_ENABLED 只支持 0 或 1。"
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
 * 当前生效值以本文件 IMU_GYRO_SOURCE 宏为准。切换
 * IMU1_ONLY / IMU2_ONLY / FUSION 时，只改 IMU_GYRO_SOURCE 这一行，
 * 业务层继续统一读取 current_angle。
 */
#define IMU_GYRO_SOURCE_IMU1_ONLY   (1)
#define IMU_GYRO_SOURCE_IMU2_ONLY   (2)
#define IMU_GYRO_SOURCE_FUSION      (3)

#ifdef IMU_GYRO_SOURCE
#error "IMU_GYRO_SOURCE 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_SOURCE  IMU_GYRO_SOURCE_FUSION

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

/* [gyro-integrity 2026-08-19] 陀螺积分完整性（结构性总开关 + 子开关）。
 *
 * 总开关 IMU_GYRO_INTEGRITY_ENABLED:
 *   1 = 允许下面各子开关各自进入代码路径（仍须子开关自己为 1）。
 *   0 = 下列全部 *_ACTIVE 恒为 0，与加入本特性前的热路径同构：
 *       积分 `ω * IMU_GYRO_SAMPLE_DT_S`、FUSION 裸平均、ISR 先 CH1 再 CH3、
 *       不读 STATUS_REG、无尖峰、gyro_z_dps 非 volatile。
 *       这是编译期剔除，不是运行期 if：关总开关后 helper / 静态量 / published ω /
 *       额外 SPI / DWT / 互证 / 同拍换序全部消失，零周期、零 RAM、零 ROM。
 *
 * 子开关（仅当总开关为 1 时才可能 ACTIVE）:
 *   IMU_GYRO_FUSION_CROSSCHECK_ENABLED
 *     1 = FUSION 下 |ω1-ω2| 超过 IMU_GYRO_FUSION_CROSSCHECK_DPS 时不裸平均；
 *         一只相对已发布 ω 跳变超 IMU_GYRO_SPIKE_JUMP_MAX_DPS 则丢该只，
 *         两只都没跳则选跟转源（避免冻结尾随）。HOLD 经
 *         motion_gyro_z_dps_get() 读 g_gyro_z_published_dps，与积分同一 ω。
 *     0 = FUSION 仍 (ω1+ω2)/2，get() 走历史三路 alive 分支。
 *   IMU_GYRO_FUSION_SAME_TICK_ENABLED
 *     1 = PIT_IRQHandler 先 CH3 再 CH1，本拍融合用本拍 IMU2（仍须 IMU2_ENABLED）。
 *     0 = 保持历史 CH1→CH3（融合用上一拍 IMU2）。
 *   IMU_GYRO_INTEGRATE_REAL_DT_ENABLED
 *     1 = 真正执行积分的那个 handler 用 DWT 间隔；超过 IMU_GYRO_DT_MAX_S 夹顶，
 *         正间隔低于 IMU_GYRO_DT_MIN_S 仍用真实 dt（避免补跑多积），
 *         非正才回退 IMU_GYRO_SAMPLE_DT_S。第一拍 / start_flag 0→1 用标称 dt。
 *     0 = 固定乘 IMU_GYRO_SAMPLE_DT_S。
 *   IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED
 *     1 = 0.5*(ω+ω_prev)*dt；无 prev 的第一拍仍矩形。
 *     0 = 矩形 ω*dt。
 *   IMU_GYRO_STATUS_READY_ENABLED
 *     1 = 读 IMU963RA_STATUS_REG 的 IMU963RA_STATUS_GDA_MASK，未就绪则保持上一帧
 *         raw（首拍无 raw 时强制读）。总线读成全 1 视为 fail-open，照常读数据。
 *     0 = 每拍无条件 get_gyro()。
 *   IMU_GYRO_SPIKE_GUARD_ENABLED
 *     1 = 去偏后 |ω| 超 IMU_GYRO_SPIKE_ABS_MAX_DPS 或相对上一拍跳变超
 *         IMU_GYRO_SPIKE_JUMP_MAX_DPS 则保持上一拍；无 prev 时 |ω| 超 JUMP 或
 *         ABS 则本拍按 0、不建 prev。
 *     0 = 去偏后直接积分。
 *
 * 业务代码只测 *_ACTIVE（= 总开关 && 子开关 && 必要的源条件），不要直接测
 * *_ENABLED。护栏阈值唯一入口 zf_device_imu963ra.h。一键回退只改总开关为 0。
 * 这是控制代码路径开关，不是调参。 */
#ifdef IMU_GYRO_INTEGRITY_ENABLED
#error "IMU_GYRO_INTEGRITY_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_INTEGRITY_ENABLED           (1)

#ifdef IMU_GYRO_FUSION_CROSSCHECK_ENABLED
#error "IMU_GYRO_FUSION_CROSSCHECK_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_FUSION_CROSSCHECK_ENABLED   (1)

#ifdef IMU_GYRO_FUSION_SAME_TICK_ENABLED
#error "IMU_GYRO_FUSION_SAME_TICK_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_FUSION_SAME_TICK_ENABLED    (1)

#ifdef IMU_GYRO_INTEGRATE_REAL_DT_ENABLED
#error "IMU_GYRO_INTEGRATE_REAL_DT_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_INTEGRATE_REAL_DT_ENABLED   (1)

#ifdef IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED
#error "IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED (1)

#ifdef IMU_GYRO_STATUS_READY_ENABLED
#error "IMU_GYRO_STATUS_READY_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_STATUS_READY_ENABLED        (0)

#ifdef IMU_GYRO_SPIKE_GUARD_ENABLED
#error "IMU_GYRO_SPIKE_GUARD_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_SPIKE_GUARD_ENABLED         (0)

#if (IMU_GYRO_INTEGRITY_ENABLED != 0) && (IMU_GYRO_INTEGRITY_ENABLED != 1)
#error "IMU_GYRO_INTEGRITY_ENABLED 只支持 0 或 1。"
#endif
#if (IMU_GYRO_FUSION_CROSSCHECK_ENABLED != 0) && (IMU_GYRO_FUSION_CROSSCHECK_ENABLED != 1)
#error "IMU_GYRO_FUSION_CROSSCHECK_ENABLED 只支持 0 或 1。"
#endif
#if (IMU_GYRO_FUSION_SAME_TICK_ENABLED != 0) && (IMU_GYRO_FUSION_SAME_TICK_ENABLED != 1)
#error "IMU_GYRO_FUSION_SAME_TICK_ENABLED 只支持 0 或 1。"
#endif
#if (IMU_GYRO_INTEGRATE_REAL_DT_ENABLED != 0) && (IMU_GYRO_INTEGRATE_REAL_DT_ENABLED != 1)
#error "IMU_GYRO_INTEGRATE_REAL_DT_ENABLED 只支持 0 或 1。"
#endif
#if (IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED != 0) && (IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED != 1)
#error "IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED 只支持 0 或 1。"
#endif
#if (IMU_GYRO_STATUS_READY_ENABLED != 0) && (IMU_GYRO_STATUS_READY_ENABLED != 1)
#error "IMU_GYRO_STATUS_READY_ENABLED 只支持 0 或 1。"
#endif
#if (IMU_GYRO_SPIKE_GUARD_ENABLED != 0) && (IMU_GYRO_SPIKE_GUARD_ENABLED != 1)
#error "IMU_GYRO_SPIKE_GUARD_ENABLED 只支持 0 或 1。"
#endif

/* 业务侧只测这些 ACTIVE。总开关为 0 时全部为 0，子开关写 1 也不进路径。 */
#define IMU_GYRO_FUSION_CROSSCHECK_ACTIVE   ((IMU_GYRO_INTEGRITY_ENABLED) && (IMU_GYRO_FUSION_CROSSCHECK_ENABLED) && (IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION))
#define IMU_GYRO_FUSION_SAME_TICK_ACTIVE    ((IMU_GYRO_INTEGRITY_ENABLED) && (IMU_GYRO_FUSION_SAME_TICK_ENABLED) && IMU2_ENABLED)
#define IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE   ((IMU_GYRO_INTEGRITY_ENABLED) && (IMU_GYRO_INTEGRATE_REAL_DT_ENABLED))
#define IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE ((IMU_GYRO_INTEGRITY_ENABLED) && (IMU_GYRO_INTEGRATE_TRAPEZOID_ENABLED))
#define IMU_GYRO_STATUS_READY_ACTIVE        ((IMU_GYRO_INTEGRITY_ENABLED) && (IMU_GYRO_STATUS_READY_ENABLED))
#define IMU_GYRO_SPIKE_GUARD_ACTIVE         ((IMU_GYRO_INTEGRITY_ENABLED) && (IMU_GYRO_SPIKE_GUARD_ENABLED))
/* 真实 dt 与梯形任一打开才走 dt/dth 中间变量；两者都关则 handler 保持
 * `current_angle += ω * IMU_GYRO_SAMPLE_DT_S` 原式，无额外局部量。 */
#define IMU_GYRO_INTEGRATE_STEPPED_ACTIVE   ((IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE) || (IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE))

/* [gyro-recalib 2026-08-16] 关卡间静止窗口陀螺 Z 零漂复标定（结构性总开关）。
 *   1 = 第二/三次发车驶出发车区停稳后（serial_uart.c move_stop 之后，g_auto_run_count != 0），
 *       在"等有效图 + 求解"约 2s 静止窗口内并行复标定陀螺零漂：采样已去零漂角速度残差均值，
 *       增量修正 IMU_offset[2] / IMU_offset_b[2]，不重读 SPI、不阻塞发车线程。
 *       采样中检测到车在旋转则放弃本次，保留旧零偏。
 *   0 = 挂接点与复标定实现全部编译剔除，行为与本特性加入前完全一致。
 * 采样点数/周期/旋转判定阈值见 zf_device_imu963ra.h 的 IMU_RECALIB_* 宏。
 * 这是控制代码路径开关，不是调参；当前生效取值以本行为准。 */
#ifdef IMU_GYRO_OFFSET_RECALIB_ENABLED
#error "IMU_GYRO_OFFSET_RECALIB_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define IMU_GYRO_OFFSET_RECALIB_ENABLED  (0)

#if (IMU_GYRO_OFFSET_RECALIB_ENABLED != 0) && (IMU_GYRO_OFFSET_RECALIB_ENABLED != 1)
#error "IMU_GYRO_OFFSET_RECALIB_ENABLED 只支持 0 或 1。"
#endif

/* 四主动轮自适应 M/T 测速总开关。
 *   0 = 仅按每个 2ms 控制周期的真实编码器脉冲使用 M 法反馈；不初始化时间捕获通道，
 *       不编译 T 法、M/T 融合、快照及其专用计算。位置累计仍使用同一真实整数脉冲。
 *   1 = 低速使用 T 法、高速使用 M 法、中间连续融合；控制周期保持 2ms。
 *
 * 这是结构性测速路径开关，不修改控制周期、PID 或运动参数。
 */
#ifdef WHEEL_SPEED_MT_ENABLED
#error "WHEEL_SPEED_MT_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define WHEEL_SPEED_MT_ENABLED  (0)

#if (WHEEL_SPEED_MT_ENABLED != 0) && (WHEEL_SPEED_MT_ENABLED != 1)
#error "WHEEL_SPEED_MT_ENABLED 只支持 0 或 1。"
#endif

/* [isr-realtime 2026-08-16] PIT 控制中枢 NVIC 抢占优先级。
 * PIT_IRQHandler 承载 IMU 采样积分 + 2ms 速度/角度环, 是全系统最不允许被拖慢的中断。
 * 历史上 zf_pit.c 硬编码优先级 8, 低于 LPUART8 (OpenART ABS 链路, serial_uart.c 置 6),
 * 串口逐字节 RX 中断可抢占整个控制中枢: 拉长 IMU 采样抖动, 并放大"到期落在
 * handler 执行期内被句尾 W1C 吞掉"的丢样窗口。
 * 当前取值语义 (数值越小优先级越高):
 *   5 = 高于 LPUART8(6) / LPUART1 控制台(14) / SysTick(15), 低于 USB(3, 当前未启用)。
 * 只改抢占先后, 不改任何控制逻辑/参数; zf_pit.c 首行已注入本头, 与 zf_qtimer.c 同一先例。
 */
#ifdef PIT_IRQ_PRIORITY
#error "PIT_IRQ_PRIORITY 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define PIT_IRQ_PRIORITY  (5)

#if (PIT_IRQ_PRIORITY < 0) || (PIT_IRQ_PRIORITY > 15)
#error "PIT_IRQ_PRIORITY 只支持 0-15 (NVIC 4 bit 抢占优先级)。"
#endif

/* [isr-realtime 2026-08-16] PIT 中断实时性诊断 (DWT CYCCNT)。
 *   1 = isr.c 内维护每通道 handler 耗时 max/avg、两次服务间隔 max、丢拍(间隔>1.5x周期)
 *       计数器, 用 FinSH 命令 isr_timing_status 按需打印; 稳态零输出, 开销为每次
 *       IRQ 若干次整数读 DWT->CYCCNT 与计数器更新。
 *   0 = 全部计数器/命令编译剔除, 零开销。
 * 不改变任何控制行为, 仅观测。真源在本头文件, 不允许 Keil target define 覆盖。
 */
#ifdef ISR_TIMING_DIAG_ENABLED
#error "ISR_TIMING_DIAG_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define ISR_TIMING_DIAG_ENABLED  (0)

#if (ISR_TIMING_DIAG_ENABLED != 0) && (ISR_TIMING_DIAG_ENABLED != 1)
#error "ISR_TIMING_DIAG_ENABLED 只支持 0 或 1。"
#endif

/* OpenART 找图帧率显示链路总开关 (2026-08-18 增, 双端配套观测功能)。
 *   1 = serial_uart.c 编入 UART8 "MFPS:<fps>" 解析分支 (OpenART 地图端找图阶段
 *       完整识别管线的吞吐帧率——角点可用即计数, 缓存/锁定/自动检测三种来源
 *       均算, 与正式使用 PREFER_CACHED_MAP_CORNERS=True 保持一致),
 *       display_demo.c 编入 IPS200PRO 帧率监控页 (逻辑页 14, **独立物理页**——
 *       同日删除 11 个逐飞 demo 遗留页 page2-12 腾出配额, 不与编码器监控页
 *       共用宿主页), 且**开机默认页自动切到帧率页**显示 (运行期仍可
 *       display_page_switch 手动翻页)。
 *   0 = 解析分支/页/label 全部编译剔除, 零 RAM 零运行开销; UART8 收到
 *       "MFPS:" 行落入未知行静默忽略 (与现状行为一致); 开机默认页维持
 *       编码器监控页 (13)。
 * 需与 OpenART 端 openartplus_map/main.py 的 ENABLE_FINDMAP_FPS_UART 同时
 * 开启才有数据; 单端开启时另一端零行为差异。真源在本头文件, 不允许覆盖。 */
#ifdef OPENART_FINDMAP_FPS_ENABLED
#error "OPENART_FINDMAP_FPS_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OPENART_FINDMAP_FPS_ENABLED  (0)

#if (OPENART_FINDMAP_FPS_ENABLED != 0) && (OPENART_FINDMAP_FPS_ENABLED != 1)
#error "OPENART_FINDMAP_FPS_ENABLED 只支持 0 或 1。"
#endif

/* OpenART TRACK 复检管线总开关 (2026-08-18 增, 方案 B 抽帧 5x5)。
 *   1 = serial_uart.c 编入 UART8 "RCHK:" 解析 + 每帧分析入口
 *       openmv_recheck_analyze() (判断条件/复推待定, 当前为空壳)。
 *   0 = 解析/快照/分析全部编译剔除, "RCHK:" 落入未知行静默忽略。
 * 需与 OpenART 端 ENABLE_RECHECK_PIPELINE 同时开启才有数据。
 * 真源在本头文件, 不允许覆盖。 */
#ifdef OPENART_RECHECK_PIPELINE_ENABLED
#error "OPENART_RECHECK_PIPELINE_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OPENART_RECHECK_PIPELINE_ENABLED  (0)

#if (OPENART_RECHECK_PIPELINE_ENABLED != 0) && (OPENART_RECHECK_PIPELINE_ENABLED != 1)
#error "OPENART_RECHECK_PIPELINE_ENABLED 只支持 0 或 1。"
#endif

/* OpenART 复检管线帧率显示链路 (2026-08-18 增)。
 *   1 = serial_uart.c 编入 "RFPS:<fps>" 解析, 帧率页增加 Recheck 行。
 *   0 = 解析/getter/页上行全部剔除, "RFPS:" 未知行静默忽略。
 * 需与 OpenART 端 ENABLE_RECHECK_FPS_UART 同时开启才有数据。 */
#ifdef OPENART_RECHECK_FPS_ENABLED
#error "OPENART_RECHECK_FPS_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OPENART_RECHECK_FPS_ENABLED  (0)

#if (OPENART_RECHECK_FPS_ENABLED != 0) && (OPENART_RECHECK_FPS_ENABLED != 1)
#error "OPENART_RECHECK_FPS_ENABLED 只支持 0 或 1。"
#endif

/* OpenART 复检元素坐标显示 (2026-08-18 增)。
 *   1 = 帧率页显示最近一帧 RCHK 的 C/B/T 浮点格坐标。
 *   0 = 页上坐标区剔除。依赖 PIPELINE 收包; 仅开本宏不开 PIPELINE 时无数据。 */
#ifdef OPENART_RECHECK_DISPLAY_ENABLED
#error "OPENART_RECHECK_DISPLAY_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OPENART_RECHECK_DISPLAY_ENABLED  (0)

#if (OPENART_RECHECK_DISPLAY_ENABLED != 0) && (OPENART_RECHECK_DISPLAY_ENABLED != 1)
#error "OPENART_RECHECK_DISPLAY_ENABLED 只支持 0 或 1。"
#endif

#if (OPENART_RECHECK_DISPLAY_ENABLED == 1) && (OPENART_RECHECK_PIPELINE_ENABLED == 0)
#error "OPENART_RECHECK_DISPLAY_ENABLED=1 需要同时打开 OPENART_RECHECK_PIPELINE_ENABLED。"
#endif

/* OpenART 复检坐标显示用离散格还是浮点格心 (2026-08-18 增)。
 *   1 = 页 14 显示 0 基离散格 (与 ABS/求解器同一套 floor(coord-0.5))。
 *   0 = 页 14 显示 1 基浮点格心。
 * 浮点快照与离散换算始终保留, 本宏只切显示, 不改收包/分析。
 * 依赖 OPENART_RECHECK_DISPLAY_ENABLED。 */
#ifdef OPENART_RECHECK_DISPLAY_DISCRETE_ENABLED
#error "OPENART_RECHECK_DISPLAY_DISCRETE_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OPENART_RECHECK_DISPLAY_DISCRETE_ENABLED  (1)

#if (OPENART_RECHECK_DISPLAY_DISCRETE_ENABLED != 0) && (OPENART_RECHECK_DISPLAY_DISCRETE_ENABLED != 1)
#error "OPENART_RECHECK_DISPLAY_DISCRETE_ENABLED 只支持 0 或 1。"
#endif

/* OpenART ABS 坐标显示 (2026-08-20 增)。
 *   1 = 帧率页显示最近一次已提交 ABS 的 1 基浮点格心 + 派生离散格 + 年龄。
 *       只读既有 committed 快照, 不改 UART8 解析/提交/位姿链路。
 *   0 = 页上 ABS 行/label/刷新全部编译剔除, 零额外 RAM 与运行开销。
 * 本宏单独为 1 时也会挂页 14 (与 Find/Recheck 子宏相同)。
 * 真源在本头文件, 不允许覆盖。 */
#ifdef OPENART_ABS_DISPLAY_ENABLED
#error "OPENART_ABS_DISPLAY_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define OPENART_ABS_DISPLAY_ENABLED  (0)

#if (OPENART_ABS_DISPLAY_ENABLED != 0) && (OPENART_ABS_DISPLAY_ENABLED != 1)
#error "OPENART_ABS_DISPLAY_ENABLED 只支持 0 或 1。"
#endif

#if (OPENART_FINDMAP_FPS_ENABLED == 1) || (OPENART_RECHECK_FPS_ENABLED == 1) || (OPENART_RECHECK_DISPLAY_ENABLED == 1) || (OPENART_ABS_DISPLAY_ENABLED == 1)
#define OPENART_FPS_MONITOR_PAGE_ENABLED  (1)
#else
#define OPENART_FPS_MONITOR_PAGE_ENABLED  (0)
#endif

/* 关卡任务完成核验 (2026-08-19 增, 双端配套)。
 *   1 = Phase 2 求解认为推完后结束本次 solve(), 不返航、不计关;
 *       原地 $REMAP$ + REQ:MAP, 走既有 accept → 等 fresh ABS → solve_now();
 *       新图仍有箱子则同关完整再解 (g_auto_run_count 不变, 模式仍由 count 决定);
 *       新图无箱才进 Phase 3 返航, 返航后再 g_auto_run_count++。
 *       核验图仍有箱但求解器无法完成时, 同样 Phase 3 返航, 发车区额外停留
 *       LEVEL_VERIFY_UNSOLVABLE_DOCK_DWELL_MS 后再计关进下一关。
 *       核验态空图是合法完成态, 不走 empty-map-guard 拦截。
 *   0 = 编译剔除核验门禁, Phase 2 结束后直接 Phase 3, 与历史行为一致。
 * dry_run / SDBG 不进入核验 (无真实地图端)。
 * 需与 OpenART 端 openartplus_map/main.py 的 ENABLE_LEVEL_TASK_VERIFY 配套;
 * 协议仍是 $REMAP$ / REQ:MAP / OK:MAP, 不新加命令。单端开启时另一端零新协议。
 * 真源在本头文件, 不允许覆盖。 */
#ifdef LEVEL_TASK_VERIFY_ENABLED
#error "LEVEL_TASK_VERIFY_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define LEVEL_TASK_VERIFY_ENABLED  (1)

#if (LEVEL_TASK_VERIFY_ENABLED != 0) && (LEVEL_TASK_VERIFY_ENABLED != 1)
#error "LEVEL_TASK_VERIFY_ENABLED 只支持 0 或 1。"
#endif

/* 三关核验完成后的终场动作 (2026-08-21 增)。
 *   1 = 第 GAME_LEVEL_COUNT 关核验完成并 Phase 3 返航后, 再发一次车;
 *       发车停稳后原地旋转 POST_LEVEL_SPIN_RETURN_TURNS 圈 (默认 1=360°),
 *       再视觉导引返回发车区, 然后停机。这次发车不取图、不进求解、不计关。
 *   0 = 编译剔除终场动作, 仍走 MAX_AUTO_RUN_LIMIT 查漏连跑 (历史行为)。
 * dry_run / SDBG 不进入该路径 (无真实发车)。
 * 真源在本头文件, 不允许覆盖。 */
#ifdef POST_LEVEL_SPIN_RETURN_ENABLED
#error "POST_LEVEL_SPIN_RETURN_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define POST_LEVEL_SPIN_RETURN_ENABLED  (1)

#if (POST_LEVEL_SPIN_RETURN_ENABLED != 0) && (POST_LEVEL_SPIN_RETURN_ENABLED != 1)
#error "POST_LEVEL_SPIN_RETURN_ENABLED 只支持 0 或 1。"
#endif

/* 终场原地旋转圈数。仅 POST_LEVEL_SPIN_RETURN_ENABLED=1 时参与编译。
 * 每圈拆成 4 个 +90° 虚拟航向步, 复用观察阶段 turn_to_angle()。 */
#ifdef POST_LEVEL_SPIN_RETURN_TURNS
#error "POST_LEVEL_SPIN_RETURN_TURNS 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define POST_LEVEL_SPIN_RETURN_TURNS  (1u)

#if POST_LEVEL_SPIN_RETURN_ENABLED && (POST_LEVEL_SPIN_RETURN_TURNS < 1u)
#error "POST_LEVEL_SPIN_RETURN_TURNS 开启时必须至少为 1。"
#endif

/* 日志总开关 (下沉自 My_all_headfile.h, 让底层模块也能统一走 LOG_I):
 *   1 = LOG_I(...) 展开为 rt_kprintf(...), 正常输出;
 *   0 = LOG_I(...) 展开为 ((void)0), 比赛静音 (编译期消失, 零开销)。
 * 规范: 业务/sdbg 日志一律用 LOG_I(...), 禁止裸 rt_kprintf;
 * 设计例外 (允许直接 rt_kprintf): FinSH 命令回显 / 屏幕控制 /
 * SDBG_PERF_ALWAYS 性能标记 (semantic_solver_port.cpp 的 PERF_LOG)。
 */
#ifndef RTT_LOG_ENABLED
#define RTT_LOG_ENABLED 0
#endif
#if RTT_LOG_ENABLED
#define LOG_I(...) rt_kprintf(__VA_ARGS__)
#else
#define LOG_I(...) ((void)0)
#endif

#endif /* _PROJECT_COMPILE_SWITCHES_H_ */

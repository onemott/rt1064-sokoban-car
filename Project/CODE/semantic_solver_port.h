#pragma once

// ============================================================
// 旋转陀螺仪漂移补偿 (2026-06-03):
// 背景: 旋转时陀螺仪积分 current_angle 会产生微小漂移, 推箱时车会"歪着推",
//       累积漂移越大, 后续推箱越歪, 严重时撞墙。
// 方案: 在 execute_observation_turn() 入口记录右从动轮 (ENCODER_5) 编码器积分
//       值 + 旋转前的 current_angle 作锚点。摄像头识别完成 → 拿到 ID → 继续
//       推箱之前, 读取当前右从动轮积分值, 与锚点作差, 乘以 TURN_DRIFT_K 加到
//       current_angle 上, 同时把 AngleSetpoint 设回 anchor_angle, 让角度环把
//       车带回旋转前的航向, 直到 |AngleSetpoint - current_angle| < 阈值
//       或达到超时, 归位结束再继续后续任务。
// 关闭: ENABLE_TURN_DRIFT_CORRECTION = 0 → 整段宏内代码不编译, 行为回退。
// 注意: K 和阈值都是经验值, 用宏集中在文件顶部方便调整和回退。
//   - TURN_DRIFT_K               : 编码器差(脉冲) → 角度(度) 的转换系数
//   - TURN_DRIFT_RETURN_THRESHOLD_DEG : 归位结束判据(与 turn_to_angle 的 2.0f 一致)
//   - TURN_DRIFT_RETURN_TIMEOUT_MS    : 归位兜底超时, 防止卡死
//
// 宏唯一权威位置: motion_model.h 顶部 (C 兼容路径, My_all 链可见)。
// 这里**不**再 define 4 个宏 — 否则 semantic_solver_port.cpp 在 line 1
// include 本头时会先把宏 define 为默认 0, 抢在 My_all/motion_model.h 之前,
// 导致 user 在 motion_model.h 改的值无效。
// 详细说明见上方 "旋转陀螺仪漂移补偿 (2026-06-03):" 注释块。

// 校准开关：设置为 1 启用 Phase 0（首点观察） 视觉校准，0 则跳过校准直接使用里程计位置
#define ENABLE_PHASE0_CALIBRATION 0

// Phase 0 模式识别跳过开关 (2026-07-06):
//   0 = 当前行为: Phase 0 找最近可达箱子 → 移动 → REQ:ID → 按返回值判定 Classic/Semantic
//   1 = 按关卡号自动设定模式, 跳过 Phase 0 观察识别:
//       g_auto_run_count == 0 (第一关) → Classic
//       g_auto_run_count >  0 (第二关+) → Semantic (炸弹由 bomb_count 数据驱动)
//   注意: 开启后真车 solve 会在入口按关卡号覆写实例 game_mode;
//         dry_run/sdbg 没有关卡递增语义, 仍按地图真值判定模式。
#define PHASE0_AUTO_MODE_BY_LEVEL 1

// （运行时被 SWITCH4 拨码开关覆盖）
//自动执行开关：设置为 1 启用接收地图后自动执行任务，0 则等待手动调试指令
#define ENABLE_AUTO_SOLVE 1

// 全自动连续发车次数限制：0=不限次数，>0=限制最大发车次数
#define MAX_AUTO_RUN_LIMIT 3

// 按键单步调试开关（运行时被 SWITCH4 拨码开关覆盖）：
// 1 = 启用“按键5发车拿图 / 按键4启动 Phase0 / 按键3继续下一断点”
// 0 = 关闭按键单步调试，求解器不在断点处暂停
#define ENABLE_BUTTON_STEP_DEBUG 1

// Phase 1 单目标识别失败（超时/坏 ID）后允许的最大重试次数。
// 达到上限后不再继续重试该目标；若剩余目标也无法通过闭包唯一补全收敛，
// 则明确报错退出，避免无限重试或把失败目标伪装成 verified。
#define SEMANTIC_OBSERVE_MAX_RETRIES   3

// 观察候选先按信息/几何等级排序，再以路径代价打破同等级并列。
#define SEMANTIC_OBSERVE_GEOMETRIC_RANK_SCALE  100

// Phase 1 观察排序启发式:
// - 优先观察能增加 confirmed[k]=max(box_obs[k], target_obs[k]) 的一侧；
// - 已知 slot 已经一侧领先时，观察另一侧只是在补平，不会发现新 pair 类型，
//   仅在闭包所需时保留较低优先级；
// - 小权重偏向箱子侧，因为观察箱子后车辆通常更接近 Phase2 推箱起点。
// 这些分数只使用已观察计数和几何位置，不读取 sdbg 地图里的原始 ID。
#define SEMANTIC_OBSERVE_INFO_WEIGHT           6
#define SEMANTIC_OBSERVE_SIDE_GAP_WEIGHT       4
#define SEMANTIC_OBSERVE_BOX_ANCHOR_BONUS      1
#define SEMANTIC_OBSERVE_PHASE2_ANCHOR_DIVISOR 4

// Phase 1 观察点不可达时的炸弹开路候选限制。
// 只评估目标周边观察位的穿墙路径前若干个墙，保持 RT1064 上计算有界。
#define SEMANTIC_OBSERVE_BOMB_CAND_LIMIT       64

// 未完全识别阶段只执行所有候选目标都同意的短推箱公共前缀。
// 每次物理提交后立即回到 Phase 1 规划入口，禁止消费旧计划尾部。
#define ENABLE_SEMANTIC_UNCERTAIN_BOX_PREFIX   1
#define SEMANTIC_PREFIX_BOX_CAND_LIMIT         3
#define SEMANTIC_PREFIX_TARGET_CAND_LIMIT      4
#define SEMANTIC_PREFIX_MIN_PUSHES             1
#define SEMANTIC_PREFIX_MAX_ACTIONS            24
// ========================================================================
// frommao decision-graph + PreID 移植 (Phase 1, 2026-06-23)
// 默认 3 个总开关全 1 (生产配置, 2026-06-23 烧板 #2 验证 C 档 map_2/3/4 全 PASS).
// 移植期 (Phase 1-6) 默认全 0 作字节码增量基线对照, 现已退役该基线.
// 见 docs/plans/v30-port-staged-investigation.md 7 节 + frommao-port-progress.md +
// fastcode-merge-plan.md 烧板 #2 全档全图对比表.
// ========================================================================
#define ENABLE_DECISION_GRAPH       1   // decision_* graph 基础设施 (Phase 2)
#define ENABLE_PREID_PLANNING       1   // semantic_preid_* PreID 主体 (Phase 4-6)
#define ENABLE_PHASE2_GRAPH_RERANK  1   // decision_rank_phase2_tasks 接入 (Phase 3)

// PreID 5 个限值 (照抄 frommao .h L73-77，全部对齐原值)
#define ENABLE_SEMANTIC_PREID_PLANNING     1
#define SEMANTIC_PREID_MAX_ITER            16
#define SEMANTIC_PREID_MAX_BOMBS_USED      16
#define SEMANTIC_PREID_MIN_REMAINING_BOMBS 0
#define SEMANTIC_PREID_MAX_BOMB_COST       120
#define SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS   7
#define SEMANTIC_PREID_NEAR_BOMB_WALL_LIMIT    8
#define SEMANTIC_PREID_GRAPH_PERFECT_VERIFY_LIMIT 4
#define SEMANTIC_ROLL_PREID_MIN_OBS_COST       8
#define SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST 64

// 观察路径优化: 1=尝试 L 形路径 (行列/列行优先) 替代 BFS, 0=原 BFS 路径
// L 形路径保证最少转弯 (≤1 次) 且步数不变, 对开放地图可减少路径抖动
#define SEMANTIC_OBSERVE_PATH_OPT      1

// --- 返回发车区配置 ---

// 返航复检补偿开关：
// 0 = 一段式返航：视觉引导直达 dock 目标后直接进入 handoff，不再发 REMAP 做 NOMAP 复检，
//     也不再因 OpenART 返回有地图而沿 +1.0 G0 方向补偿位移（避免把已在发车区的小车
//     再推出发车区）。默认推荐 0。
// 1 = 旧两段式：到达 dock 后额外做 NOMAP 复检，如仍有地图则最多补偿
//     RETURN_RECHECK_MAX_COMPENSATIONS 次（每次目标 +1.0 G0）。
#define ENABLE_RETURN_RECHECK_COMPENSATION 0

// 返航终点策略：
// 0 = 返回最近发车区（从 LEFT/RIGHT 中选距离当前位置更近的，当前默认）
// 1 = 返回原出发区

#define RETURN_TO_ORIGINAL_ZONE 1

// 二次发车保持航向 (2026-06-01):
//   1 = 继承第一关完成后的 current_angle，不主动 turn 回第一次发车录制的
//       g_start_zone_recorded_heading (避免"返航完成角度"和"开机录制角度"冲突
//       导致发车前原地转任意角)。
//   0 = 旧行为:若与录制航向差 >2° 则 turn_to_physical_angle(recorded_heading)。
#define ENABLE_KEEP_HEADING_ON_SECOND_DEPARTURE 1

#define RETURN_TARGET_RIGHT_ROW  5
#define RETURN_TARGET_RIGHT_COL  14
#define RETURN_TARGET_LEFT_ROW   5
#define RETURN_TARGET_LEFT_COL   1

// 返回发车区浮点视觉终点偏移（相对所选整数锚点，单位：G0 网格）
// 规划层仍使用上面的整数锚点；执行层最终目标 = anchor + offset。
#define RETURN_DOCK_RIGHT_ROW_OFFSET_G0  (0.5f)
#define RETURN_DOCK_RIGHT_COL_OFFSET_G0  (0.5f)
#define RETURN_DOCK_LEFT_ROW_OFFSET_G0   (0.5f)
#define RETURN_DOCK_LEFT_COL_OFFSET_G0   (-0.0f)

// --- 碰撞距离补偿：四种移动类型独立可调 ---
// Type A: 观察阶段(首点+逐点) — 小车格子中心与目标箱子格子中心距 
#define OBSERVE_COLLISION_MARGIN_GRID              (0.0f)//(0.25f)
// Type B: 推箱到位前(未送达) — 自然推箱，无额外补偿，保持标准 1 格(20cm)中心距
#define PUSH_NORMAL_COLLISION_MARGIN_GRID          (0.0f)
// Type C: 绕箱转折点 — 只在最终逼近段前的最后一个正交转折点多退
#define REPOSITION_LEAVE_COLLISION_MARGIN_GRID     (0.0f)//(0.5f)
// Type D: 推箱送达目的地 — 反向压入 ， 确保箱子完全推入目标
#define PUSH_DELIVER_COLLISION_MARGIN_GRID        (-0.0f)//(-0.5f)

// 观察 margin 障碍物夹紧 (2026-06-03 加, 2026-06-04 修订):
//   1 = 当 observe_pos 之外、margin 方向上 1 grid 内有 box / 墙时,
//       把 OBSERVE_COLLISION_MARGIN_GRID 临时降为 0, 避免车体 0.20 grid(4cm)
//       物理覆盖下一个 box / 撞墙
//   注: target(目的地)不算障碍 — target 在物理属性上相当于空地, 可以经过;
//       只有"观察 target"时需保持 1+OBSERVE_COLLISION_MARGIN_GRID 距
//       (那是观察 target 的约束, 不是 margin 方向的障碍约束)
//   0 = 关闭(默认,行为与历史一致 — 省赛 4 天倒计时, 先保持现状, 等用户拍板翻 1)
// 修一类碰撞漏洞:
//   1) 邻箱单格 box(3,5) box(5,5) gap(4,5) → 观察 A 时 margin 推车啃 B 4cm
//   2) box 外侧是墙 → 推车撞墙 (越界也算)
// 注意: B/C/D 三类 margin 不动; 只针对 Type A 观察阶段
#define OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED  1

// 观察完成后回观察格中心:
//   1 = Type A 观察 offset 只用于保持识别距离; ID 完成后退回 observe_pos 整数格中心,
//       避免下一轮 BFS 仍按整数格规划、实车却残留在半格点。
#define OBSERVE_MARGIN_RECENTER_AFTER_ID_ENABLED  1

// 碰撞 margin 安全护栏 (2026-07-09/10):
//   margin 是执行层半格浮点偏移,规划层仍按整数格中心 BFS。
//   1 = 按 offset 实际长度检查方向上全部跨入格、进入 offset 时的斜侧格、
//       offset 后转向的斜前格是否有墙/箱/bomb；Type C 只允许单个转折点补偿。
//       不安全则本步临时降为 0,避免"整数格可达,半格偏移撞墙/卡墙"。
//   只改变是否应用补偿,不改变上面的补偿数值。
#define COLLISION_MARGIN_PATH_GUARD_ENABLED  1

// 非零 PUSH 补偿后回中心:
//   1 = Type B 或 Type D 补偿生效后,登记退回 action.player_to 整数格中心,
//       让下一段规划起点与物理起点重新一致。
//   0 = 保持历史半格残留行为。
#define PUSH_COLLISION_MARGIN_RECENTER_ENABLED  1

// A/B/D 回中心固定使用事务式 pending:
//   A 观察完成 / B、D 推动补偿后先记录"待回中心"状态;
//   下一段首步若与回中心方向同向,先 arm,承接运动成功后才提交清除;
//   若不同向或没有下一段,再独立回中心。
//   solve 任意提前退出都会统一清算仍有效的 pending。
// 不再提供立即回中心分支,避免 Type A 在识别前丢失观察距离。

// ============================================================================
// 2026-06-18 [pairdriven-physical-removal] PD 链路已物理删除 (commit 353685e + 本 commit).
//   历史: SEM_INCREMENTAL_PAIRDRIVEN 2026-06-17 [pairdriven-deprecation] 默认改 0
//   强制 #if 跳过; 本 commit 进一步把 PD 声明区 (.h L743-L820) + PD 块 2
//   (.cpp L10763-L11592) + 4 个 PD 死宏 (SEM_BOMB_LSHAPE_CANDIDATES /
//   SEM_PAIR_BOMB_HARD_CHECKS / SEM_LSHAPE_TOPK_PER_DIR / SEM_BOMB_CAND_LIMIT)
//   全部物理删除. 宏本身保留 (块 1 L7908-L8507 #if/else 仍引用作结构性切换).
//   详见 CHANGELOG "pair-driven-physical-removal" 里程碑.
#define SEM_INCREMENTAL_PAIRDRIVEN 0

// ============================================================================
// Classic Solver — 优化开关（集中管理，按需调整）
// ============================================================================

// 无穷大哨兵，大于任何可行路径代价
#define CLASSIC_INF_COST            999999

// SHORT 桶判定的欧几里得距离阈值定义在 motion_model.h (跟 MOTION_BUCKET_* 同区),
//   serial_uart.c 通过 My_all_headfile.h 链拿, semantic_solver_port.cpp 通过
//   line 39 #include "My_all_headfile.h" 间接拿. 这里不重复定义.

// ── 1. 代价函数 ───────────────────────────────────────────────────────
// 空走惩罚：子任务首次推箱前，玩家初始步行的倍率。
//   匈牙利基于单一玩家位置对所有箱→目标计费，但仅首箱真正支付空走，
//   后续箱起点不同。倍率让近箱在分配中占优，减少跨图来回奔波。
//   0 = 关闭    1 = 推荐（初始步数按原值计入）
#define CLASSIC_TRAVEL_PENALTY_FACTOR  1

// 统一动作代价：用于 Classic/Semantic 的任务排序和 lookahead。
// P2P 实际执行中普通移动、推箱、推箱换向的耗时/距离不同，不能只用 path.size。
#define PLAN_COST_MOVE_STEP             1
#define PLAN_COST_PUSH_STEP             3
#define PLAN_COST_PUSH_DIR_CHANGE       CLASSIC_TURN_PENALTY
#define PLAN_COST_INITIAL_WALK_FACTOR   1
#define PLAN_COST_OBJECT_TURN_SEARCH_BIAS 12

// 2026-06-15: 推 box 后 m1==0 表示该方向推到死区 (后续无法继续推),
// A* 仍会迭代但会反复回退 (来回振荡, 如 box B idx 6 L+RR 净位移 0).
// 除非 box 已经到达 target (h_after==0), 此时 A* 自然终止.
// 100 = 推 1 步代价 3 + 后续绕回 ~30 步 walk ≈ 同量级, 抑制选推后死路
#define PLAN_COST_DOOMED_PUSH_PENALTY   100

// 复合推额外惩罚：单次 subtask 内出现 ≥2 个独立 PUSH 段（即"中间穿插 MOVE"
//   的 L 型/Z 型复合推，例如把箱子先 D 再 L 推进角点），每多一段 + 此值。
//   1-step lookahead 仅看 cost_now + remaining，可能误选"先做复合推让 player
//   停在目标附近"的策略；本惩罚让 cost_now 本身更贴合"推一次到位的简单推
//   优于绕路复合推"的人工直觉。
//   0 = 关闭    3-5 = 推荐范围    5 = 当前默认（map_2 验证可反转下→上→下的偏好）
#define PLAN_COST_COMPOUND_PUSH_PENALTY 5

// Classic 炸弹收益前瞻：只做一阶评估，限制候选数量，避免 RT1064 上爆算力。
#define CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT 40
#define CLASSIC_BOMB_GAIN_EVAL_LIMIT      16
#define CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT 8
#define CLASSIC_BOMB_GAIN_MIN_SCORE       8
#define CLASSIC_POST_PUSH_BOMB_MIN_GAIN   CLASSIC_BOMB_GAIN_MIN_SCORE
#define CLASSIC_POST_PUSH_BOMB_GAIN_NUM   1
#define CLASSIC_POST_PUSH_BOMB_GAIN_DEN   2
#define CLASSIC_POST_PUSH_BOMB_PAIR_LIMIT 2
#define CLASSIC_POST_PUSH_BOMB_EVAL_LIMIT 3
#define CLASSIC_POST_PUSH_BOMB_NEAR_PRI   980
#define CLASSIC_INITIAL_ROUTE_BOMB_GAIN_NUM 3
#define CLASSIC_INITIAL_ROUTE_BOMB_GAIN_DEN 1
#define CLASSIC_BOMB_GAIN_MIN_BASE_TOTAL  200
#define CLASSIC_BOMB_PUSH_COST_NUM        6
#define CLASSIC_BOMB_PUSH_COST_DEN        5
#define CLASSIC_BOMB_FEASIBILITY_BONUS    200000
#define ENABLE_CLASSIC_OPTIONAL_BOMB_GAIN 1
#define CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT   4

// ===== 炸弹参数集中区 (用户手动调参, 比赛时可快速切换 1×1 / 3×3) =====
//
// 用法:
//   1. 比赛时切爆炸半径: 改 BOMB_BLAST_RADIUS 1 个数字 (0=1×1, 1=3×3, 2=5×5),
//      下面 7 个参数自动按 #if 设置对应经验默认值. 重编译即可.
//   2. 想锁某个值不跟随: 取消下方 BOMB_*_FIXED 注释 + 改值 (优先级最高, 覆盖 #if).
//   3. 改 #if 块里的值: 也行, 但下次切 BOMB_BLAST_RADIUS 会被覆盖. 推荐用 FIXED.
//
// 历史:
//   - 2026-06-14 [bomb-radius] 1×1 切换, 5 处走 collect_blast_tiles 统一入口.
//   - 2026-06-18 [bomb-params-centralize] 7 个 bomb 评估/优先级系数集中到 .h,
//     #if 自动跟随半径 + BOMB_*_FIXED 用户覆盖. 6 处常量 + 3 处 chain-bomb
//     所有执行和模拟统一走 collect_blast_tiles/apply_blast_to_grid.

// 爆炸半径: 0=1×1, 1=3×3, 2=5×5
#define BOMB_BLAST_RADIUS              1

#if BOMB_BLAST_RADIUS == 0
    // ---- 1×1 模式默认值 (跟当前测试基线一字不差, 改这里会破坏 map_2/3/4 baseline) ----
    #define BOMB_BENEFIT_PER_WALL          50    // 单墙收益系数 (cpp:2391 / cpp:3205)
    #define BOMB_BENEFIT_UNLOCK_MULT       800   // 解锁增益: 死锁 0->1 (cpp:3205)
    #define BOMB_TASK_BASE_PRIO            5000  // bomb 任务基础优先级 (cpp:3214)
    #define BOMB_TASK_DIST_PENALTY         10    // 距离惩罚系数 (cpp:3214)
    #define BOMB_CHAIN_WALL_SCORE_GAIN     3     // chain gain 评分 (cpp:9610)
    #define BOMB_CHAIN_WALL_SCORE_EST      3     // chain estimate 评分 (cpp:9767)
    #define BOMB_CHAIN_WALL_SCORE_PATH     4     // chain path unblock 评分 (cpp:10036)
#elif BOMB_BLAST_RADIUS == 1
    // ---- 3×3 模式默认值 (typical removed.size~3-5, 系数按等效 ~50/颗 bomb 缩 5x 防过度偏好) ----
    //   这些值是经验估计, 用户刷板后按实际效果微调.
    //   BOMB_BENEFIT_PER_WALL=10: 3-5 walls × 10 = 30-50 / bomb ≈ 跟 1×1 同量级
    //   BOMB_TASK_DIST_PENALTY=20: 3×3 评估机会多, 距离惩罚加倍让算法别乱炸远处
    //   BOMB_CHAIN_*_SCORE=1: chain 评估保守, 避免 1 颗 bomb 触发大规模 chain
    #define BOMB_BENEFIT_PER_WALL          10
    #define BOMB_BENEFIT_UNLOCK_MULT       800
    #define BOMB_TASK_BASE_PRIO            5000
    #define BOMB_TASK_DIST_PENALTY         20
    #define BOMB_CHAIN_WALL_SCORE_GAIN     1
    #define BOMB_CHAIN_WALL_SCORE_EST      1
    #define BOMB_CHAIN_WALL_SCORE_PATH     1
#else
    // ---- 5×5+ 模式默认值 (typical removed.size~13) ----
    #define BOMB_BENEFIT_PER_WALL          4
    #define BOMB_BENEFIT_UNLOCK_MULT       800
    #define BOMB_TASK_BASE_PRIO            5000
    #define BOMB_TASK_DIST_PENALTY         40
    #define BOMB_CHAIN_WALL_SCORE_GAIN     0
    #define BOMB_CHAIN_WALL_SCORE_EST      0
    #define BOMB_CHAIN_WALL_SCORE_PATH     0
#endif

// ===== 用户手动覆盖区 (单点微调, 优先级最高, 不会被 #if 自动覆盖) =====
//   留空所有 = 纯 #if 默认值
//   比赛时微调某项: 取消对应行注释 + 改值 (覆盖 #if 默认, 不论 BOMB_BLAST_RADIUS)
//   例: 改 BOMB_BENEFIT_PER_WALL_FIXED = 30, 不论 BOMB_BLAST_RADIUS = 0 还是 1 都强制 30.
// #define BOMB_BENEFIT_PER_WALL_FIXED          30
// #define BOMB_BENEFIT_UNLOCK_MULT_FIXED       600
// #define BOMB_TASK_BASE_PRIO_FIXED            4500
// #define BOMB_TASK_DIST_PENALTY_FIXED         15
// #define BOMB_CHAIN_WALL_SCORE_GAIN_FIXED     2
// #define BOMB_CHAIN_WALL_SCORE_EST_FIXED      2
// #define BOMB_CHAIN_WALL_SCORE_PATH_FIXED     3

#ifdef BOMB_BENEFIT_PER_WALL_FIXED
    #undef BOMB_BENEFIT_PER_WALL
    #define BOMB_BENEFIT_PER_WALL       BOMB_BENEFIT_PER_WALL_FIXED
#endif
#ifdef BOMB_BENEFIT_UNLOCK_MULT_FIXED
    #undef BOMB_BENEFIT_UNLOCK_MULT
    #define BOMB_BENEFIT_UNLOCK_MULT    BOMB_BENEFIT_UNLOCK_MULT_FIXED
#endif
#ifdef BOMB_TASK_BASE_PRIO_FIXED
    #undef BOMB_TASK_BASE_PRIO
    #define BOMB_TASK_BASE_PRIO         BOMB_TASK_BASE_PRIO_FIXED
#endif
#ifdef BOMB_TASK_DIST_PENALTY_FIXED
    #undef BOMB_TASK_DIST_PENALTY
    #define BOMB_TASK_DIST_PENALTY      BOMB_TASK_DIST_PENALTY_FIXED
#endif
#ifdef BOMB_CHAIN_WALL_SCORE_GAIN_FIXED
    #undef BOMB_CHAIN_WALL_SCORE_GAIN
    #define BOMB_CHAIN_WALL_SCORE_GAIN  BOMB_CHAIN_WALL_SCORE_GAIN_FIXED
#endif
#ifdef BOMB_CHAIN_WALL_SCORE_EST_FIXED
    #undef BOMB_CHAIN_WALL_SCORE_EST
    #define BOMB_CHAIN_WALL_SCORE_EST   BOMB_CHAIN_WALL_SCORE_EST_FIXED
#endif
#ifdef BOMB_CHAIN_WALL_SCORE_PATH_FIXED
    #undef BOMB_CHAIN_WALL_SCORE_PATH
    #define BOMB_CHAIN_WALL_SCORE_PATH  BOMB_CHAIN_WALL_SCORE_PATH_FIXED
#endif

// 3-5 箱目标场景：启用轻量 beam/一阶后续代价评估来改善任务顺序。
#define PHASE2_BEAM_TOPK                3
#define PHASE2_LOOKAHEAD_REMAIN_WEIGHT  1
#define PHASE2_SEQUENCE_LOOKAHEAD_DEPTH 2

#define SEMANTIC_RESIDUAL_BOMB_MIN_GAIN        6
#define SEMANTIC_RESIDUAL_NEAR_BOMB_MIN_GAIN   24
#define SEMANTIC_RESIDUAL_NEAR_BOMB_SAVE_RATIO 2
#define ENABLE_SEMANTIC_RESIDUAL_BOMB_GAIN     1
#define SEMANTIC_RESIDUAL_BOMB_EVAL_LIMIT      4

// 转向惩罚：A* 每次变换推箱方向，g-cost 加此值。
//   让 A* 代价函数本身偏好 L 型直行路径，而非仅依赖搜索顺序的弱 tiebreaker。
//   L 型（1 转）g=N+1，zigzag（N-1 转）g=2N-1，差距随路径线性放大。
//   0 = 关闭    1 = 推荐（轻微偏好）    2 = 激进（可能多走一步以换取少转）
#define CLASSIC_TURN_PENALTY  1

// 子任务 A* 方向排序权重（仅影响 4 个推箱方向的"扩展先后/并列打破"，
//   不进入 g/h/f，故不影响 A* 最优性——真正的弹出顺序由 f=g+h 决定，
//   这些只是 tie-break 启发）。提宏自原内联字面量，数值与历史一致：
//   h_after[d] = GOAL_H(nb) * H_WEIGHT + aligned;
//   score      = (同向 ? CONTINUITY_BONUS : 0) - h_after * H_AFTER_WEIGHT + mobility;
#define SUBTASK_DIR_H_WEIGHT          2  // h_after 里 GOAL_H 的权重
#define SUBTASK_DIR_CONTINUITY_BONUS  8  // 保持上次推向的连续性奖励
#define SUBTASK_DIR_H_AFTER_WEIGHT    4  // 排序打分里 h_after 的权重

// 箱子/TNT 路线评分。只影响规划候选排序，不改变运动层参数。
#define BOMB_ROUTE_REVERSE_PENALTY    14
#define BOMB_ROUTE_AWAY_PENALTY        8
#define BOMB_ROUTE_SIDEWAYS_PENALTY    2
#define BOMB_ROUTE_OFF_AXIS_PENALTY   10

#define BOX_ROUTE_AWAY_PENALTY         9
#define BOX_ROUTE_REVERSE_PENALTY     16
#define BOX_ROUTE_DIR_CHANGE_PENALTY   3

// ── 子任务 A* 三个核心容器静态化容量上限 (2026-06-25 P2 优化) ──────────────
//   原实现: solve_subtask_by_pos 入口 SimpleVector(1024)/(1024)/(4096) 三个
//   动态容器, 每次调用 solver_malloc + memset(92KB) + ctor; 困难 subtask 还
//   会多轮 grow (倍增) 叠加 SDRAM memset/memcpy 流量。每 level 调用 ~100 次
//   → ~9MB SDRAM memset, 是 OTHER 段最大头。
//
//   改: 三个 file-static 数组 + size 计数器, AT_SDRAM_SECTION 落 SDRAM 段,
//   零 malloc, 零 memset (POD push_back 直接写)。保守容量, 困难 subtask 也
//   无 grow; 极端溢出按"跳过该子节点"降级 (best-g 表已剪掉绝大多数状态,
//   实际现场 N+M ~ 5-15, 远小于 cap)。
//
//   预算: 16384*32 + 4096*12 + 32768*12 = 512+48+384 = 944KB SDRAM 静态区,
//   SDRAM 总量充足 (>10MB 余)。不放 OCRAM, 避开与 best-g 144KB 表竞争。
#define SUBTASK_NODE_POOL_CAP     16384   // StateNode (32B): 512KB
#define SUBTASK_OPEN_LIST_CAP      4096   // OpenEntry (12B):  48KB
#define SUBTASK_ACTION_POOL_CAP   32768   // Action    (12B): 384KB

// ── 子任务 best-g 去重表:键控 + 存储区 A/B 开关 (2026-06-21) ─────────────
//   背景: 推箱后玩家恒落箱后 → 玩家位 = 箱位 - 推动方向, 故 (箱位,玩家位) 与
//         (箱位,dir∈0..3) 一一对应。据此把表从 [12][16][12][16](144KB) 重新
//         键控成 [12][16][4](3KB)。dedup 行为逐位等价(同状态同槽), 不改最优性。
//   下面两个开关用于硬件实测 A/B, 默认 = 新实现:
//
//   SOLVER_BESTG_REKEY:
//     1 = 新: [12][16][4] 键(箱位, 推动方向)。
//     0 = 旧基线: [12][16][12][16] 键(箱位, 玩家位), 144KB —— 本次改动前的原实现,
//         用于回退测原始基线。(此模式强制走 OCRAM, 144KB 放不进 DTCM。)
//
//   SOLVER_BESTG_USE_DTCM (仅 REKEY==1 时有效):
//     1 = 3KB 小表放 DTCM(恒 1-cycle, 不走 cache, 无 miss/写回)——理论最快。
//     0 = 放 OCRAM(走 cache, 命中~1cy / miss~30-50cy)——与旧基线同区, 便于
//         单独隔离"仅键控"这一变量(REKEY=1,DTCM=0 对比 REKEY=0)。
//   三种组合可三方对比, 钉死耗时差到底来自"键控"还是"存储区":
//     A) REKEY=0            : 原始基线   (144KB, OCRAM, 箱位+玩家位)
//     B) REKEY=1, DTCM=0    : 仅换键控   (3KB,  OCRAM, 箱位+方向)
//     C) REKEY=1, DTCM=1    : 键控+迁区  (3KB,  DTCM,  箱位+方向)
//   2026-06-21 硬件实测(map_box/map2): A/B/C 三组差异仅 ~0.3-0.6%(代码布局抖动量级),
//     B vs C 几乎为 0 → 此表存储区不是性能杠杆。默认取 A(基线, 零回归);
//     OCRAM 当前不紧张, 暂不需要省那 144KB。需要时切 C 即可。
#define SOLVER_BESTG_REKEY     0
#define SOLVER_BESTG_USE_DTCM  1

// ── 子任务 A* 分段计时 profiling 开关 (2026-06-21) ───────────────────────
//   默认 0 = 完全关闭: 所有 PROF_* 宏展开为空, 不增加任何指令, 二进制与未加
//   profiling 时逐字节一致 —— 求解性能零影响。
//   置 1 = profiling 构建: 在 solve_subtask_by_pos 热循环里用 DWT->CYCCNT 累计
//   各段周期(SCAN/BFS/DIR/EXPAND/REDUCE), 配合 shell 命令 `sdbg_prof` 打印占比。
//   ⚠ 置 1 会让求解变慢(每节点多 ~8-12 次 CYCCNT 读), 仅用于定位热点, 测完改回 0。
#define SOLVER_PROFILE_SEGMENTS 0

#if SOLVER_PROFILE_SEGMENTS
#include <stdint.h>   /* 本头在 .cpp line 1 被 include, 早于 My_all_headfile.h;
                         需自带 stdint 以解析下面的 uint32_t */
enum {
    PROF_SCAN = 0,   // open_list 线性找最小 F
    PROF_BFS,        // 玩家可达多源 BFS(含 player_dist 重置 + player_obs 复制)
    PROF_DIR,        // 4 方向 mobility + 评分排序
    PROF_EXPAND,     // 4 方向扩展循环整体(含 REDUCE + 去重 + 建节点)
    PROF_REDUCE,     // └ 其中 reduce_path_turns(EXPAND 的子集, 不计入合计)
    PROF_GOAL,       // 每子任务一次的 goal-dist BFS(启发式表, while 循环之前)
    PROF_SCORE,      // score_plan_actions(规划层, lookahead 反复调用)
    PROF_SUBTASK,    // 整个 solve_subtask_by_pos 函数体(聚合, 含上面 SCAN/BFS/DIR/EXPAND/GOAL;
                     //   不计入 leaf 合计, 仅用于把 OTHER 拆成"子任务内未细分"vs"子任务外")
    // solve()/classic_solve_greedy 外层 exclusive profiling: 通过 PROF_OUT_SCOPE +
    // solve_subtask_by_pos 入口 PROF_PAUSE_OUTER 实现, 不把 subtask 时间重复计入外层。
    PROF_OUT_MATRIX,     // 代价矩阵外壳(不含 solve_subtask_by_pos)
    PROF_OUT_HUNGARIAN,  // Hungarian 分配
    PROF_OUT_LOOKAHEAD,  // lookahead 外层(不含 solve_subtask_by_pos)
    PROF_OUT_BOMB,       // bomb/unblock/chain 评估
    PROF_OUT_REPLAY,     // execute_plan_step_by_step / replay capture / dry_run 模拟
    PROF_OUT_OBS,        // PREID / OBS / phase0 观察模拟
    PROF_OUT_REST,       // solve 层其它零碎(兜底)
    // Semantic Phase2 专用外层细分: 均通过 PROF_OUT_SCOPE, 内部若调用
    // solve_subtask_by_pos 会被 PROF_PAUSE_OUTER 自动剔除, 不重复计入 SUBTASK。
    PROF_SEM_EVAL_TASKS, // evaluate_tasks(pending_tasks)
    PROF_SEM_SELECT_TASK,// select_phase2_box_task(...)
    PROF_SEM_TASK_LOOP,  // tasks 遍历/调度外壳
    PROF_SEM_BOMB,       // execute_bomb_task / chain bomb / unblock
    PROF_SEM_EXEC,       // execute_plan_step_by_step / buffer 执行
    PROF_SEM_REPLAY,     // capture_replay_frame / print_grid
    PROF_SEM_BUFFER,     // find_buffer_move
    // OBS/Phase0/Phase1 专用外层细分: 最保守 #if PROF 插桩版 / #else 原代码。
    PROF_OBS_PHASE0,     // Phase0 最近观察点/PreID/模式识别外壳
    PROF_OBS_P1_PLAN,    // plan_next_semantic_observation
    PROF_OBS_P1_MOVE,    // 移动到观察点 / 后退重校
    PROF_OBS_P1_TURN,    // execute_observation_turn
    PROF_OBS_P1_ID,      // dry_run ID / 等待 OpenMV ID
    PROF_OBS_P1_APPLY,   // mark observation + closure + capture/print
    PROF_N
};
#ifdef __cplusplus
extern "C" {
#endif
extern volatile uint32_t g_solver_prof_cyc[PROF_N];  // 各段累计周期
extern volatile uint32_t g_solver_prof_cnt[PROF_N];  // 各段进入次数
void     solver_prof_reset(void);   // 启用 DWT 周期计数器 + 清零累加器
uint32_t solver_prof_now(void);     // 读 DWT->CYCCNT(供调用方测 solve 总时长)
#ifdef __cplusplus
}
#endif
#endif

// ── 子任务玩家可达 BFS 早停开关 (2026-06-21) ─────────────────────────────
//   1 = 早停(默认): 玩家可达 BFS 一旦把 curr.b_pos 的 ≤4 个推位(候选 push_pos)
//       全部发现即停, 不再泛洪到用不到的远端格子。BFS 先发现即最短(FIFO),
//       推位及其父链在发现时已定 -> 路径重建/可达判定逐位不变, 不降路径质量。
//   0 = 旧行为: 每次泛洪铺满全图(回退用)。
//   profiling 实测 BFS 占 ~39%, 此项专门压它; 若个别图反而变慢可置 0 回退。
#define SOLVER_BFS_EARLY_EXIT 1

// ── 2. 算法策略 ───────────────────────────────────────────────────────
// 推箱顺序：定义此宏 → 完整 1-step lookahead（模拟每候选首推后对剩余箱
//   重跑 Hungarian，选全局最优）；注释掉 → 纯贪心（直接挑最便宜箱→目标，
//   lookahead 仅在无候选时兜底）。复杂地图 N≥3 时 lookahead 更优，
//   代价 O(N²×A*) 每轮迭代。
#define CLASSIC_USE_FULL_LOOKAHEAD

// Phase 0 观察偏置（作用在 LA total 上）：首点观察到的 box 强制优先推。
//   原实现仅 `cost_now -= 3`，当 cost_now=0 时偏置被 cap 失效（map_7
//   "明明首点先到左上但被绕开"）。本宏直接减到 total，覆盖 cost_now=0
//   的边界。值需 ≥ 典型候选间 total 差距（map_2/7 经验值 5-6）。
//   0 = 关闭    15 = 当前推荐（足以覆盖大多数地图的 1-step 视差）
#define CLASSIC_PHASE0_TOTAL_BIAS 15

// ── 3. 性能优化 ───────────────────────────────────────────────────────
// BFS 距离表缓存：按 target_pos 缓存纯墙 BFS 表（不回避箱子，使缓存与
//   箱状态无关）。Hungarian 阶段同一目标被 N 次 subtask 重复 BFS，
//   缓存后仅首次执行，后续 O(rows×cols) 内存拷贝。N=5 时 25→5 次 BFS。
//   注释掉 → 每次 subtask 重建 BFS（旧行为，避箱启发）。
#define CLASSIC_BFS_CACHE

// 开放地图快检：箱→目标 L 型直线上无墙且无其他箱时，跳过 A*，
//   直接用 Manhattan + 步行估算返回代价（语义与 classic_compute_real_cost
//   一致）。快检失败时自动回退 A*，零风险。
//   注释掉 → 每次走完整 A*（旧行为）。
#define CLASSIC_FAST_PATH

// lookahead 候选剪枝：先以 sum-of-min-Manhattan 估算剩余代价下界，
//   若 cost_now + 下界 ≥ best_total，则跳过昂贵的 (N-1)×(M-1) 次 A* +
//   Hungarian 重算（true_total ≥ 下界 ≥ best_total，safe prune）。
//   注释掉 → 每候选都完整重算（旧行为）。
#define CLASSIC_LOOKAHEAD_PRUNE

// 【行为开关 · 默认关闭】A* 内部 g 与外层 score_plan_actions 口径对齐。
//   背景: A* 用 g 找"它认为最优"的路径, 外层却用 score_plan_actions 重新评分
//         挑箱/挑目标, 两把尺子不同 —— A* 返回的路径未必是 score 口径下最便宜的。
//   差异三处: ① 换向罚 g 用 CLASSIC_TURN_PENALTY(1), score 用 PLAN_COST_PUSH_DIR_CHANGE(2);
//             ② score 有复合推段罚 PLAN_COST_COMPOUND_PUSH_PENALTY, g 没有;
//             ③ g 有 PLAN_COST_DOOMED_PUSH_PENALTY(搜索剪枝用), score 没有。
//   开启后 (仅 g 侧改动, score 不动):
//     · 换向罚改用 PLAN_COST_PUSH_DIR_CHANGE, 与 score 同值;
//     · g 内按与 score 完全一致的"新段判据"累加复合推段罚;
//     · doomed 罚保留 —— 它只在 mobility==0 的死推上触发, 不会出现在最终最优
//       路径里, 故不破坏 g≈score; 仅作搜索期避坑剪枝。
//   admissible 不变 (h 仍只估推动步数, 是新 g 的下界 → A* 仍最优)。
//   ⚠ 这是行为改变, 会改 A* 返回的路径与外层选箱; 当前无离线测试可验证,
//      故默认注释关闭, 默认构建字节等价于历史。需在硬件上 A/B 验证后再决定是否常开。
//#define SUBTASK_G_ALIGN_SCORE

// ── 4. 地图常量 ───────────────────────────────────────────────────────

// 游戏模式常量（与 SemanticSolver::game_mode 一致）
#define GAME_MODE_CLASSIC  0  // Classic：无 ID，推箱子+炸弹
#define GAME_MODE_SEMANTIC 1  // Semantic：有 ID，纯观察配对推箱子
#define GAME_MODE_BOMB     2  // Bomb：手动覆盖用，炸弹由 bomb_count>0 数据驱动，不再自动判定

// Classic 模式错误码 —— 在 classic_solve_greedy() 各 return false 分支设置，
// 由 main.c LINE14 显示，用于快速定位"箱子未推完就返回发车区"的触发原因。
// 对应关系（错误码 → 触发点）：
//   0 CLS_ERR_NONE           无错误，正常完成（初始值 / greedy 成功退出）
//   1 CLS_ERR_DEMO_DISABLED  demo 未启用 (g_demo_enabled==0) 且非 dry_run → line 6902
//   2 CLS_ERR_NO_FREE_TARGETS 自由目标耗尽(nt==0) 但仍有活跃箱子(nb>0) → line 6922
//   3 CLS_ERR_NO_ASSIGNMENT   Hungarian 分配无可行 box→target 配对 → line 6958
//   4 CLS_ERR_SUBTASK_FAIL    A* 子任务路径求解失败 (solve_subtask_by_pos) → line 6974
//   5 CLS_ERR_EXEC_FAIL       动作执行失败 (execute_plan_step_by_step) → line 7009
//                               具体原因见 last_action_status: "Pose desync -> abort"
//                               / "Move failed: TIMEOUT|STUCK|..." / 视觉引导失败 等
#define CLS_ERR_NONE            0
#define CLS_ERR_DEMO_DISABLED   1
#define CLS_ERR_NO_FREE_TARGETS 2
#define CLS_ERR_NO_ASSIGNMENT   3
#define CLS_ERR_SUBTASK_FAIL    4
#define CLS_ERR_EXEC_FAIL       5

// 导出宏供其他文件使用
#define IS_AUTO_SOLVE_ENABLED() (ENABLE_AUTO_SOLVE)

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "point.h"
#include "motion_model.h"

// SDRAM Allocation Helpers (Declared here, defined in cpp)
extern "C" {
    void* solver_malloc(size_t size);
    void solver_free(void* ptr);
}

extern "C" void semantic_preview_map_openmv(const char* map_16x12);
extern "C" void semantic_solve_openmv_path(const char* map_16x12);
extern "C" void semantic_preview_map_openmv_wifi(const char* map_16x12);
extern "C" void semantic_update_map_cache(const char* map_data);
extern "C" void semantic_init_pos_from_map(const char* map_data);
extern "C" int semantic_auto_solve_is_enabled(void);
extern "C" int semantic_manual_is_enabled(void);
extern "C" void semantic_config_from_switch4(int switch4_level);
extern "C" void semantic_manual_on_wait_map(void);
extern "C" void semantic_manual_on_map_ready(void);
extern "C" int semantic_manual_phase0_start(void);
extern "C" int semantic_manual_continue(void);
extern "C" int semantic_manual_get_state(void);
extern "C" const char* semantic_manual_get_state_name(void);
extern "C" const char* semantic_manual_get_hint(void);
extern "C" int semantic_manual_is_waiting_visual_segment(void);
extern "C" void semantic_debug_cycle_game_mode(void);  // 调试：循环切换 g_game_mode 0→1→2→0
extern "C" int semantic_manual_request_phase0_start_from_source(const char* source_tag, uint32_t now_tick_ms);
extern "C" void semantic_set_demo_enabled(int enabled);
extern "C" void semantic_set_mode(int argc, char** argv); // 0=Classic, 1=Semantic

// Global Placement New
inline void* operator new(size_t, void* ptr) { return ptr; }
inline void operator delete(void*, void*) {}

// -----------------------------------------------------------------------------
// Minimal Container Implementations (No STL)
// -----------------------------------------------------------------------------

// Simple Vector (Dynamic Array)
template <typename T>
class SimpleVector {
public:
    T* data;
    int size;
    int capacity;

    SimpleVector(int initial_cap = 16) {
        size = 0;
        capacity = initial_cap;
        data = (T*)solver_malloc(sizeof(T) * capacity);
        if (data) memset(data, 0, sizeof(T) * capacity);
    }

    // Copy Constructor
    SimpleVector(const SimpleVector& other) {
        size = other.size;
        capacity = other.capacity;
        data = (T*)solver_malloc(sizeof(T) * capacity);
        if (data) {
            memset(data, 0, sizeof(T) * capacity);
            for(int i=0; i<size; ++i) data[i] = other.data[i];
        }
    }

    // Assignment Operator
    SimpleVector& operator=(const SimpleVector& other) {
        if (this != &other) {
            // Reallocate only if needed, or free then alloc
            // For simplicity/safety with current heap issues:
            if (data) {
                 for(int i=0; i<size; ++i) data[i].~T();
                 solver_free(data);
                 data = NULL;
            }

            size = other.size;
            capacity = other.capacity;
            if (capacity > 0) {
                data = (T*)solver_malloc(sizeof(T) * capacity);
                if (data) {
                    memset(data, 0, sizeof(T) * capacity);
                    for(int i=0; i<size; ++i) data[i] = other.data[i];
                }
            } else {
                data = NULL;
            }
        }
        return *this;
    }

    ~SimpleVector() {
        if (data) {
            for(int i=0; i<size; ++i) data[i].~T();
            solver_free(data);
            data = NULL; // Mark as freed
        }
    }

    void push_back(const T& val) {
        if (size >= capacity) {
            int new_capacity = capacity == 0 ? 16 : capacity * 2;
            T* new_data = (T*)solver_malloc(sizeof(T) * new_capacity);
            if (new_data) {
                memset(new_data, 0, sizeof(T) * new_capacity);
                for(int i=0; i<size; ++i) {
                    new_data[i] = data[i];
                    data[i].~T(); // Destroy old instance after copy
                }
                if (data) solver_free(data);
                data = new_data;
                capacity = new_capacity;
            } else {
                // Allocation failed, handling?
                return;
            }
        }
        if (data) data[size++] = val;
    }

    void clear() {
        for(int i=0; i<size; ++i) data[i].~T();
        size = 0;
    }
    bool empty() const { return size == 0; }

    T& operator[](int index) { return data[index]; }
    const T& operator[](int index) const { return data[index]; }
};

// Simple Queue (Deque wrapper)
template <typename T>
class SimpleQueue {
public:
    SimpleVector<T> container;
    int front_idx;

    SimpleQueue() : front_idx(0) {}

    void push(const T& val) { container.push_back(val); }

    void pop() {
        if (front_idx < container.size) front_idx++;
        // Optional: periodic cleanup/memmove if needed, but for BFS usually fine if memory allows
    }

    T front() {
        return container[front_idx];
    }

    bool empty() { return front_idx >= container.size; }
    void clear() { container.clear(); front_idx = 0; }
};

// -----------------------------------------------------------------------------
// Semantic Solver Definitions
// -----------------------------------------------------------------------------

enum class ActionType {
    MOVE,
    PUSH,
    EXPLODE
};

struct Action {
    ActionType type;
    point pos;
    char box_char;
    point player_to;
};

// Fixed size limits for static maps to avoid complex map implementation
#define MAX_BOXES 16
#define MAX_TARGETS 16
#define SOLVER_REPLAY_MAX_ROWS 12
#define SOLVER_REPLAY_MAX_COLS 16

struct SolverReplayBoxSnap {
    char id;
    point pos;
    bool active;
    bool show_id;
    bool verified;
    char real_id;
};

struct SolverReplayTargetSnap {
    char id;
    point pos;
    bool show_id;
    bool verified;
    char real_id;
};

struct SolverReplayFrame {
    int rows;
    int cols;
    point player;
    char grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    SolverReplayBoxSnap boxes[MAX_BOXES];
    int box_count;
    SolverReplayTargetSnap targets[MAX_TARGETS];
    int target_count;
    point bombs[MAX_BOXES];
    int bomb_count;
    int16_t player_moves;
    int16_t player_turns;
    int16_t push_count;
    int16_t push_dir_changes;
};

typedef void (*SolverReplayCaptureFn)(const SolverReplayFrame* frame, void* user_ctx);

struct BoxEntry {
    char id;
    point pos;
    bool active;
    bool show_id;
    bool verified;     // New: Has been identified by camera
    char real_id;      // New: The actual ID ('A'-'J')
    bool obs_failed;   // 最近一次观察失败，允许后续降权重试
    uint8_t obs_attempts; // 已发生的失败次数
};

struct TargetEntry {
    char id;
    point pos;
    bool show_id;
    bool verified;     // New: Has been identified by camera
    char real_id;      // New: The actual ID ('0'-'9')
    bool obs_failed;   // 最近一次观察失败，允许后续降权重试
    uint8_t obs_attempts; // 已发生的失败次数
};

class SemanticSolver {
public:
    int rows, cols;
    // Map data: fixed size 2D array pointer (allocated in parse_map)
    char** grid;

    // Simple Arrays for objects
    BoxEntry boxes[MAX_BOXES];
    int box_count;

    TargetEntry targets[MAX_TARGETS];
    int target_count;

    point bombs[MAX_BOXES]; // Treat bombs like boxes for storage
    int bomb_count;

    point player;

    // Mapping: Box Char -> Target Char
    struct { char box; char target; } mapping[MAX_BOXES];
    int mapping_count;

    // Identification State
    volatile bool waiting_for_id;
    volatile char incoming_id;

    // Game Mode: 0 = Classic (No ID), 1 = Semantic (With ID)
    int game_mode;

    // Phase 0 → Classic 桥梁：记录首点观察的箱子索引和观察站位，
    // Classic 贪心求解时优先推该箱，避免"下方观察→绕到上方推"的浪费。
    int phase0_observed_box_idx;
    point phase0_observe_pos;
    int phase1_recent_box_idx;

    bool dry_run;    // dry-run mode: skip all hardware interaction, keep planning logic
    bool debug_stats; // sdbg 专用：打印 subtask iters/max_open 统计到串口；默认 false 不加负担
    int last_subtask_deadlock_prunes; // 最近一次 subtask 中被死锁剪枝的扩展数
    point last_subtask_deadlock_box;
    point last_subtask_deadlock_target;

    SemanticSolver(const char* map_str);
    ~SemanticSolver();

    void parse_map(const char* map_str);
    void infer_mapping();
    void print_grid() const;
    void draw_grid_lcd() const; // LCD drawing
    void solve();
    void set_replay_capture(SolverReplayCaptureFn capture_fn, void* user_ctx);
    void notify_id(char id); // Callback for WiFi/UART
    void prepare_dry_run_identification(); // sdbg dry-run: simulate Phase 1 ID results
    bool simulate_phase0_observation();   // Phase 0 观察模拟（仅 SDBG dry_run 时执行）

private:
    mutable bool grid_drawn;

    // Helper methods
    bool is_wall(int r, int c) const;
    bool is_bomb(point p) const;

    // 收集 centre 周围 BOMB_BLAST_RADIUS Chebyshev 距离内实际会被炸掉的
    // 内墙（已剔除越界 / 外圈边界墙 / player / active box / 非墙格）。
    // 返回值只含原本为 '#' 的格，模拟调用方可安全逐项恢复为墙。
    //   2026-06-14 [bomb-radius] 1x1 改后 0-radius 列表通常 = 1 项 (centre 本身)，
    //   但仍保留半径/边界/player/box 过滤的统一入口，避免 4 处重复写。
    void collect_blast_tiles(point centre,
                             SimpleVector<point>* tiles,
                             bool skip_player,
                             bool skip_boxes) const;

    // 把 tiles 列表里的墙('#') 改为 '-'。
    //   调用方负责：如果需要"评估后复原"，把 tiles 备份后再调此函数；
    //   如果是"实际执行"（EXPLODE action handler），调完不还原。
    //   本身不检查越界 / player / box — 上游 collect_blast_tiles 已做。
    //   grid 是 SemanticSolver 内部的 char**（动态分配），传指针 + rows/cols。
    static void apply_blast_to_grid(char** grid,
                                    int rows, int cols,
                                    const SimpleVector<point>& tiles);

    // 模拟炸 wall (BOMB_BLAST_RADIUS 半径), 返回"实际被炸的墙"列表 (供 restore 用).
    //   2026-06-18 [bomb-restore-fix] 修复 3×3 模式 "墙体莫名出现" bug.
    //   collect_blast_tiles 已只返回实际内墙；本函数统一执行 collect -> apply
    //   -> cache invalidation，并返回同一墙列表供模拟调用方恢复。
    //   调用方负责在评估后用返回列表回填墙: grid[walls[i]] = '#'.
    //   1×1 模式: 返回 1 项 (centre 本身, 必是墙).
    //   3×3 模式: 返回 0-5 项 (实际 3×3 内的墙数).
    SimpleVector<point> simulate_blast_inplace(point centre);
    bool dry_run_map_has_semantic_truth() const;
    bool box_reached_completion_target(int box_idx, point pos) const;
    point get_box_pos(char id) const;
    void set_box_pos(char id, point p);

    // 观察 margin 障碍物夹紧: 返回 (observe -> target) 方向 1 grid 内
    // 无 box / 墙时的安全 margin; 否则返回 0.0f
    // (target 是空地, 不算障碍)
    // OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED = 0 时直接返回 proposed_margin
    float clamp_observe_margin_for_obstacles(point observe_pos,
                                             point target_pos,
                                             float proposed_margin_grid) const;
    float clamp_observe_margin_for_motion(point observe_pos,
                                          point target_pos,
                                          float proposed_margin_grid,
                                          point approach_dir,
                                          const char* tag) const;

    bool get_push_collision_margin_offset(const SimpleVector<Action>& plan,
                                          point initial_player,
                                          int action_index,
                                          float* row_offset_grid,
                                          float* col_offset_grid,
                                          const char** margin_tag) const;
    bool execute_observe_margin_recenter(point observe_pos,
                                         point target_pos,
                                         float applied_margin_grid);
    bool collision_margin_cell_blocked(point cell, point allowed_occupied) const;
    bool collision_margin_offset_is_safe(point base_pos,
                                         point offset_dir,
                                         float offset_distance_grid,
                                         point next_dir,
                                         point allowed_occupied,
                                         const char* tag) const;
    bool collision_margin_entry_is_safe(point base_pos,
                                        point offset_dir,
                                        float offset_distance_grid,
                                        point approach_dir,
                                        point allowed_occupied,
                                        const char* tag) const;
    bool execute_collision_margin_recenter(point center_pos,
                                           point recenter_dir,
                                           const char* tag);
    void clear_pending_collision_margin_recenter();
    bool defer_collision_margin_recenter(point center_pos,
                                         point recenter_dir,
                                         const char* tag);
    bool flush_pending_collision_margin_recenter(const char* reason);
    bool consume_pending_collision_margin_recenter_for_absolute_return(const char* reason);
    bool prepare_pending_collision_margin_recenter_for_plan(const SimpleVector<Action>& plan,
                                                            int start_index,
                                                            float final_offset_x,
                                                            float final_offset_y,
                                                            const char* reason);
    void commit_pending_collision_margin_recenter_merge(const char* reason);
    void solve_impl();

    // Mapping-index-based accessors for duplicate-ID safety.
    int  get_box_index_by_map_idx(int map_idx) const;
    point get_box_pos_by_map_idx(int map_idx) const;
    void set_box_pos_by_map_idx(int map_idx, point p);
    point get_target_pos_by_map_idx(int map_idx) const;
    bool deactivate_box_by_map_idx(int map_idx);
    int  get_map_idx_for_box_index(int box_idx) const;

    // Search
    void get_neighbors(point p, point* out, int& out_count);
    SimpleVector<point> bfs_path(point start, point end,
                                 const SimpleVector<point>& obstacles,
                                 int initial_dir = -1);
    SimpleVector<point> reduce_path_turns(const SimpleVector<point>& path, const SimpleVector<point>& obstacles);
    bool validate_L_path(point from, point to, bool row_first, const SimpleVector<point>& obstacles);
    int heuristic(point a, point b);

    SimpleVector<point> astar_path_through_walls(point start, point end);

    // Task System
    enum class TaskType { TASK_BOX, TASK_BOMB };
    struct Task {
        TaskType type;
        char id;
        int map_idx;
        point target;
        int priority;
        int cost;
        int benefit;
    };

    SimpleVector<Task> evaluate_tasks(const SimpleVector<int>& pending_tasks);
    int calculate_bomb_benefit(point wall_pos, point box_pos, point box_target);
    SolverReplayCaptureFn replay_capture_fn;
    void* replay_capture_ctx;

    // Plan path metrics accumulated by execute_plan_step_by_step, consumed by capture_replay_frame
    mutable int16_t last_plan_player_moves;
    mutable int16_t last_plan_player_turns;
    mutable int16_t last_plan_push_count;
    mutable int16_t last_plan_push_dir_changes;
    void capture_replay_frame() const;

    struct SubtaskResult {
        bool success;
        char box_char;
        int map_idx;
        point new_box_pos;
        SimpleVector<Action> path;
        point new_player_pos;
    };

    SubtaskResult solve_subtask(char box_char, int map_idx = -1, point target_pos_override = point(-1, -1));
    SubtaskResult solve_subtask_ignoring_inactive_boxes(char box_char,
                                                        int map_idx = -1,
                                                        point target_pos_override = point(-1, -1));
    SubtaskResult solve_subtask_by_pos(point start_pos, point target_pos);
    SubtaskResult solve_subtask_by_pos_with_inactive_retry(point start_pos,
                                                           point target_pos);
    int score_vehicle_grid_distance(const SimpleVector<Action>& path) const;
    int score_vehicle_turns(const SimpleVector<Action>& path) const;
    int score_plan_actions(const SimpleVector<Action>& path) const;
    int score_subtask_result(const SubtaskResult& res) const;
    int score_box_subtask_result(const SubtaskResult& res,
                                 point box_start,
                                 point target_pos) const;
    int score_bomb_subtask_result(const SubtaskResult& res,
                                  point bomb_start,
                                  point target_wall) const;
    bool build_direct_bomb_push_plan(point bomb_start,
                                     point target_wall,
                                     SubtaskResult* out);
    void classic_apply_enroute_target_truncate(SubtaskResult* res) const;
    int estimate_remaining_assignment_cost(const SimpleVector<int>& pending_tasks,
                                           int skip_map_idx,
                                           point simulated_player,
                                           int* best_next_map_idx);
    int estimate_phase2_sequence_cost(const SimpleVector<int>& pending_tasks,
                                      int depth_limit,
                                      int* best_next_map_idx);
    int estimate_phase2_after_task_cost(const SimpleVector<int>& pending_tasks,
                                        int completed_map_idx,
                                        const SubtaskResult& completed_res,
                                        int* best_next_map_idx);
    int semantic_estimate_pending_total_cost(const SimpleVector<int>& pending_tasks,
                                             bool* all_solvable);
    bool semantic_try_residual_bomb_gain(const SimpleVector<int>& pending_tasks);
    bool semantic_try_phase1_residual_bomb_gain(int next_observation_cost);
    bool select_phase2_box_task(const SimpleVector<int>& pending_tasks,
                                const SimpleVector<Task>& tasks,
                                Task* selected,
                                SubtaskResult* selected_result);
    int rebuild_verified_semantic_mapping(bool require_all);
    bool truncate_to_first_push_segment(const SimpleVector<Action>& full_path,
                                        SimpleVector<Action>* truncated,
                                        point* final_box_pos,
                                        point* final_player_pos) const;
    bool truncate_to_common_push_prefix(const SimpleVector<Action>& reference,
                                        const SimpleVector<Action>& candidate,
                                        int* common_push_count,
                                        int* common_action_count) const;
    bool semantic_try_uncertain_box_prefix(const char* reason,
                                           int focus_box_index = -1,
                                           int focus_target_index = -1);
    bool semantic_try_enroute_observation_prefix(const SimpleVector<Action>& plan,
                                                 const char* reason);
    bool semantic_box_prefix_preserves_known_reachability(const SimpleVector<int>& pending_tasks,
                                                          int changed_map_idx,
                                                          point changed_box_pos,
                                                          point changed_player);
    bool semantic_try_interleaved_progress(const char* reason,
                                           int focus_box_index = -1,
                                           int focus_target_index = -1,
                                           bool allow_box_push = true);

    struct BufferResult {
        bool success;
        char box_char;
        int map_idx;
        point target_pos;
        SimpleVector<Action> path;
        point new_player_pos;
    };
    BufferResult find_buffer_move();

    enum class ObservationTargetType {
        BOX = 0,
        TARGET = 1
    };

    struct ObservationPlan {
        bool exists;
        bool skip_inference;
        bool reachable;
        bool synth_box;
        bool synth_target;
        ObservationTargetType type;
        int index;
        int peer_index;
        int box_index;
        int target_index;
        point target_pos;
        point observe_pos;
        int path_cost;
        int object_path_cost;
        char synthetic_box_real_id;
        char synthetic_target_real_id;
        SimpleVector<point> path;

        ObservationPlan()
            : exists(false),
              skip_inference(false),
              reachable(false),
              synth_box(false),
              synth_target(false),
              type(ObservationTargetType::BOX),
              index(-1),
              peer_index(-1),
              box_index(-1),
              target_index(-1),
              target_pos(-1, -1),
              observe_pos(-1, -1),
              path_cost(999999),
              object_path_cost(999999),
              synthetic_box_real_id(0),
              synthetic_target_real_id(0),
              path(0) {}
    };

    bool execute_bomb_task(point target_wall,
                           bool allow_observation_prefix = false,
                           bool* interrupted_for_observation = RT_NULL);
    bool phase2_bomb_unlocks_pending(point target_wall,
                                     const SimpleVector<int>& pending_tasks,
                                     int* unlock_score);
    bool execute_plan_step_by_step(const SimpleVector<Action>& plan, float final_offset_x = 0.0f, float final_offset_y = 0.0f);

    // Helpers
    bool is_occupied(point p) const;
    bool is_dead_end(point p);
    bool is_box_deadlocked_for_target(point box_pos, point target_pos) const;
    SimpleVector<point> bfs_path_ignore_boxes(point start, point end);
    SimpleVector<point> get_walls_in_path(const SimpleVector<point>& path);
    int get_path_cost(point start, point end);
    void build_identification_obstacles(SimpleVector<point>& obstacles);
    bool find_best_observation_path(point current_pos, point target_pos,
                                    const SimpleVector<point>& obstacles,
                                    point* best_neighbor,
                                    SimpleVector<point>* best_path,
                                    int* best_cost);
    bool find_best_observation_plan_for_target(point current_pos,
                                               point target_pos,
                                               const SimpleVector<point>& obstacles,
                                               ObservationPlan* candidate);
    bool semantic_has_unverified_objects() const;
    bool collect_verified_semantic_slot_counts(int box_slot_count[10],
                                               int target_slot_count[10]) const;
    bool apply_semantic_closure_inference();
    bool infer_closure_unique_semantic_slots(bool infer_box_slot,
                                             bool infer_target_slot,
                                             int* inferred_box_idx,
                                             int* inferred_target_idx) const;
    int semantic_observation_retry_penalty(bool is_box, int index) const;
    bool semantic_observation_retry_exhausted(bool is_box, int index) const;
    void mark_semantic_observation_success(bool is_box, int index, char real_id);
    void mark_semantic_observation_failure(bool is_box, int index);
    bool plan_next_semantic_observation(ObservationPlan* plan);
    bool semantic_find_current_observation(ObservationPlan* out_plan);
    bool semantic_box_verified_at(point pos) const;
    bool semantic_target_verified_at(point pos) const;
    bool semantic_should_defer_bomb_for_observation(int next_observation_cost) const;
    bool semantic_find_enroute_box_observation(const ObservationPlan& plan,
                                               ObservationPlan* out_plan,
                                               int* out_path_index,
                                               int* out_near_dist);
    bool semantic_find_enroute_observation(const ObservationPlan& plan,
                                           bool include_targets,
                                           ObservationPlan* out_plan,
                                           int* out_path_index,
                                           int* out_near_dist);
    bool semantic_try_phase1_enroute_observation_prefix(const ObservationPlan& plan);
    char get_dry_run_observed_id(const ObservationPlan& plan) const;
    bool try_observation_bomb_unblock(const ObservationPlan& blocked_plan);
    bool execute_observation_turn(point target_pos, const char* pause_reason);

    // Mobility Analysis
    void compute_reachable(point start, bool visited[32][32]);
    int count_pushable_moves_for_box(char box_id, int map_idx = -1);

    // Chain Bomb Evaluator (2026-06-14 [chain-bomb-unlock-v2.1])
    //   物理正确 chain 评估: 临时改 grid + bombs[], 用 solve_subtask A* 物理验证
    //   输出最少 bomb 数解的 wall 序列. 0 = 未找到.
    // 2026-06-15 [chain-bomb-unlock-v3.5] essential_bomb_mask:
    //   bitmask 标识 "哪些 bomb 是 box 死锁墙唯一能撞的来源", chain 评估跳过用 essential bomb 撞的 wall.
    //   0 表示不限制 (全 bomb 可用).
    void eval_chain_for_box(int box_idx,
                            char** grid, int rows, int cols,
                            uint32_t essential_bomb_mask,
                            int* out_bomb_count, point* out_walls);

    // Compute Essential Bombs (2026-06-15 [chain-bomb-unlock-v3.5])
    //   对每个 active box (排除 exclude_box_idx) 跑 eval_chain_for_box,
    //   收集 "box 死锁墙" 候选, 对每个 wall 算哪颗 bomb 能撞.
    //   唯一撞源 -> 该 bomb essential, 应留给对应 box 死锁墙, 不消耗给别的 box chain.
    //   排除 exclude_box_idx: box 自己跑 chain 时不算 essential (自己的死锁墙需 essential bomb 撞).
    //   返回 bitmask: bit b=1 表示 bomb b essential.
    uint32_t compute_essential_bombs(int exclude_box_idx);

    // Chain Bomb Unlock Executor (2026-06-15 [chain-bomb-unlock-v3])
    //   mode-agnostic 兜底: 对单个 stuck box 找 chain wall 序列,
    //   执行第 1 颗 bomb (execute_bomb_task), 成功返回 true (grid 已变).
    //   主循环 continue 滚动重评估, 自然续上第 2 颗.
    //   classic / semantic 两路通用. reason 仅用于日志.
    bool try_chain_bomb_unlock(int box_idx, const char* reason);

    // Classic wrapper: 对 all-inf box 批量调 try_chain_bomb_unlock
    bool classic_try_chain_bomb_unblock(const int* box_indices, int nb,
                                        const int* target_indices, int nt,
                                        const char* reason);

    // Logging System
    static const int LOG_HISTORY = 20;
    static const int LOG_WIDTH = 128;
    char log_buffer[LOG_HISTORY][LOG_WIDTH];
    int log_head = 0; // Index of the NEWEST message
    void solver_log(const char* fmt, ...);

    // Solver pose sync state machine:
    // WAIT_RELOCALIZE means ">1 grid mismatch without fresh global confirmation", so the solver
    // must stop discrete execution and request one explicit relocalization check before hard desync.
    enum class PoseSyncState {
        ALIGNED = 0,
        SOFT_SYNCED,
        WAIT_RELOCALIZE,
        DESYNC_LATCHED
    };
    PoseSyncState pose_sync_state;
    point pose_sync_last_expected;
    point pose_sync_last_observed;
    bool pending_margin_recenter_valid;
    bool pending_margin_recenter_merge_armed;
    bool pending_margin_recenter_flush_failed;
    point pending_margin_recenter_center;
    point pending_margin_recenter_dir;
    const char* pending_margin_recenter_tag;
    void reset_pose_sync_state();
    bool handle_pose_sync_after_motion(point& player_pos, point expected_pos, const char* stage_tag,
                                          float sync_offset_x = 0.0f, float sync_offset_y = 0.0f);

    // Dead Loop Prevention
    char last_buffer_id = 0;
    point last_buffer_from = point(-1, -1);

    // =========================================================================
    // Classic Solver (game_mode == 0) — Independent solve path
    //   Configuration constants (CLASSIC_*) are at the top of this header.
    // =========================================================================

    // Target occupation tracking for Classic mode
    bool classic_target_occupied[MAX_TARGETS];

    // Classic Phase 2 entry point (梯度3 dispatcher)
    bool classic_solve_phase2();

    // 梯度1: Greedy assignment with replanning
    bool classic_solve_greedy();

    // Cost computation
#if ENABLE_DECISION_GRAPH
    struct DecisionGraph;
    struct DecisionBombDelta;
    bool classic_decision_pair_allowed(int box_idx,
                                       int target_idx,
                                       const DecisionGraph* graph = RT_NULL) const;
    bool classic_decision_pair_allowed_with_delta(int box_idx,
                                                  int target_idx,
                                                  const DecisionGraph& graph,
                                                  const DecisionBombDelta& delta) const;
#endif
    int classic_compute_real_cost(int box_idx, int target_idx);
    int classic_compute_raw_cost(int box_idx, int target_idx);
    int classic_try_fast_cost(int box_idx, int target_idx);  // 开放地图快检，失败返回-1
    void classic_build_cost_matrix(int* cost, int* box_indices, int nb, int* target_indices, int nt);
    bool classic_assignment_has_finite_solution(const int* box_indices, int nb,
                                                const int* target_indices, int nt,
                                                int* total_cost);
#if ENABLE_DECISION_GRAPH
    bool classic_assignment_has_finite_solution_with_delta(
        const int* box_indices, int nb,
        const int* target_indices, int nt,
        const DecisionGraph& graph,
        const DecisionBombDelta& delta,
        int* total_cost);
#endif
    bool classic_try_path_bomb_unblock(const int* box_indices, int nb,
                                       const int* target_indices, int nt,
                                       const char* reason);
    bool classic_try_bomb_gain_unblock(const int* box_indices, int nb,
                                       const int* target_indices, int nt,
                                       const int* base_cost, int base_n,
                                       const char* reason);
    bool classic_estimate_bomb_unblock_cost(const int* box_indices, int nb,
                                            const int* target_indices, int nt,
                                            int* estimated_cost);
    bool classic_try_bomb_unblock_assignment(const int* box_indices, int nb,
                                             const int* target_indices, int nt,
                                             const char* reason);

    // Buffer unblock: 当 1-step lookahead 报全 infeasible、且无 bomb
    // 可用时,扫"全 INF 行"找 stuck box,把挡路的箱子推到中转格让路。
    // 推到非目标、非死胡同的相邻格,execute 后让主循环重建 cost 矩阵。
    // 用于解 caged box 链式锁死(map_6 等)。
    bool classic_try_buffer_unblock(const int* box_indices, int nb,
                                    const int* target_indices, int nt);

    // Hungarian algorithm (min-cost assignment, O(n^3))
    void classic_hungarian(const int* cost, int n, int* assignment);

    // Check if pos is an unoccupied target; returns target index or -1
    int classic_find_free_target_at(point pos) const;

    // Status Reporting
    char last_action_status[64];
#if ENABLE_DECISION_GRAPH
    // ============================================================
    // frommao decision-graph + PreID 数据结构 + 函数原型
    // 照抄自 frommao_Project/.../semantic_solver_port.h L664-928
    // (不含已存在的 Task/SubtaskResult/evaluate_tasks/select_phase2_box_task/
    //  execute_bomb_task/phase2_bomb_unlocks_pending/capture_replay_frame
    //  等我们已经有的部分)
    // ============================================================

    struct PreIdReachabilityReport {
        bool perfect_matching;
        int active_box_count;
        int target_count;
        int reachable_count;
        int matched_count;
        int active_box_indices[MAX_BOXES];
        int can_reach[MAX_BOXES][MAX_TARGETS];
        int match_target_to_box_slot[MAX_TARGETS];
    };

    struct PreIdBombCandidate {
        bool found;
        int bomb_index;
        point wall;
        int score;
        int bomb_cost;
        int gain_box_any;
        int gain_target_any;
        int gain_reach;
        PreIdReachabilityReport after;
    };

    enum {
        DECISION_MAX_NODES = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS,
        DECISION_MAX_NODE_EDGES = 32,
        DECISION_MAX_DELTA_EDGES = 96,
        DECISION_MAX_BLAST_TILES = 25,
        DECISION_MAX_BOMB_DELTAS = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS,
        DECISION_MAX_REACH_NODES = DECISION_MAX_NODES + DECISION_MAX_BLAST_TILES * (MAX_BOXES + 1),
        DECISION_NEW_NODE_BASE = 1000
    };

    enum DecisionCellType {
        DECISION_CELL_WALL = 0,
        DECISION_CELL_FREE = 1,
        DECISION_CELL_HORIZ = 2,
        DECISION_CELL_VERT = 3,
        DECISION_CELL_TRAP = 4
    };

    struct DecisionNode {
        bool valid;
        int id;
        uint8_t type;
        uint8_t out_count;
        uint8_t in_count;
        int out_edges[DECISION_MAX_NODE_EDGES];
        int in_edges[DECISION_MAX_NODE_EDGES];
    };

    struct DecisionGraph {
        int node_count;
        int node_ids[DECISION_MAX_NODES];
        int cell_node[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        int node_index_by_cell[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        uint8_t cell_type[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        DecisionNode nodes[DECISION_MAX_NODES];
    };

    struct DecisionEdge {
        int from;
        int to;
    };

    struct DecisionBombDelta {
        bool valid;
        point wall;
        uint8_t removed_count;
        point removed[DECISION_MAX_BLAST_TILES];
        uint8_t edge_count;
        DecisionEdge edges[DECISION_MAX_DELTA_EDGES];
    };

    struct DecisionBombTable {
        int count;
        int delta_index_by_cell[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        DecisionBombDelta deltas[DECISION_MAX_BOMB_DELTAS];
    };

    mutable DecisionGraph* decision_graph_cache;
    mutable DecisionBombTable* decision_bomb_table_cache;
    mutable uint32_t decision_cache_hash;
    mutable bool decision_cache_valid;
    uint32_t planning_state_epoch;

    bool semantic_preid_run_loop(bool* action_taken = RT_NULL,
                                 int max_candidate_cost = 100000000);
    PreIdReachabilityReport semantic_preid_evaluate_reachability();
    PreIdReachabilityReport semantic_preid_evaluate_physical_reachability();
    bool semantic_preid_augment_match(int box_slot,
                                      const PreIdReachabilityReport& report,
                                      int seen_targets[MAX_TARGETS],
                                      int match_target_to_box_slot[MAX_TARGETS]) const;
    void semantic_preid_log_report(const PreIdReachabilityReport& report,
                                   const char* tag);
    bool semantic_preid_candidate_rejected(point wall,
                                           const SimpleVector<point>& rejected) const;
    bool semantic_preid_pick_bomb_candidate(const PreIdReachabilityReport& before,
                                            const SimpleVector<point>& rejected,
                                            const DecisionBombDelta* applied_deltas,
                                            int applied_delta_count,
                                            PreIdBombCandidate* out);

    uint32_t decision_compute_cache_hash() const;
    void decision_invalidate_cache() const;
    void invalidate_planning_caches_after_state_change();
    bool decision_ensure_cache(DecisionGraph** graph,
                               DecisionBombTable** table,
                               bool allow_stale = false) const;
    bool decision_build_graph(DecisionGraph* graph) const;
    bool decision_grid_is_wall(int r, int c,
                               const point* removed,
                               int removed_count) const;
    uint8_t decision_classify_cell(int r, int c,
                                   const point* removed,
                                   int removed_count) const;
    bool decision_merge_allowed(uint8_t type, int dr, int dc) const;
    bool decision_push_allowed(uint8_t type, int dr, int dc) const;
    int decision_node_index(const DecisionGraph& graph, int node_id) const;
    int decision_node_for_cell(const DecisionGraph& graph, point p) const;
    void decision_add_graph_edge(DecisionGraph* graph, int from, int to) const;
    bool decision_graph_has_edge(const DecisionGraph& graph, int from, int to) const;
    void decision_collect_reachable(const DecisionGraph& graph,
                                    int start_node,
                                    bool forward,
                                    int* out_nodes,
                                    int* out_count,
                                    int max_count) const;
    void decision_collect_reachable_with_deltas(const DecisionGraph& graph,
                                                const int* start_nodes,
                                                int start_count,
                                                const DecisionBombDelta* deltas,
                                                int delta_count,
                                                bool forward,
                                                int* out_nodes,
                                                int* out_count,
                                                int max_count,
                                                const DecisionBombDelta* extra_delta = RT_NULL) const;
    int decision_graph_distance(const DecisionGraph& graph,
                                int start_node,
                                int target_node) const;
    bool decision_build_bomb_delta(const DecisionGraph& graph,
                                   point wall,
                                   DecisionBombDelta* delta) const;
    bool decision_build_bomb_table(const DecisionGraph& graph,
                                   DecisionBombTable* table) const;
    const DecisionBombDelta* decision_find_bomb_delta(const DecisionBombTable& table,
                                                      point wall) const;
    bool decision_delta_overlaps(const DecisionBombDelta& a,
                                 const DecisionBombDelta& b) const;
    bool decision_node_in_set(const int* nodes,
                              int count,
                              int node) const;
    int decision_score_delta_expansion(const DecisionGraph& graph,
                                       const DecisionBombDelta& delta,
                                       const DecisionBombDelta* applied_deltas,
                                       int applied_delta_count,
                                       const int* box_nodes,
                                       int box_count,
                                       const int* target_nodes,
                                       int target_count,
                                       bool* direct_bridge) const;
    bool decision_delta_pushable_from_reach(const DecisionBombDelta& delta,
                                            const int* reach_nodes,
                                            int reach_count) const;
    bool decision_delta_bridges(const DecisionGraph& graph,
                                const DecisionBombDelta& delta,
                                const int* box_nodes,
                                int box_count,
                                const int* target_nodes,
                                int target_count,
                                int* added_box_nodes,
                                int* added_target_nodes) const;
    bool decision_rank_phase2_tasks(const SimpleVector<int>& pending_tasks,
                                    int ordered_maps[MAX_BOXES],
                                    int* ordered_count);
#endif // ENABLE_DECISION_GRAPH
};


#pragma once

#include "planning_state_transaction.h"
#include "classic_runtime_plan_cache_policy.h"
#include "classic_competition_plan_library.h"
#include "semantic_action_scheduler.h"
#include "simple_vector.h"
#include "solver_robustness_policy.h"

// 校准开关：设置为 1 启用 Phase 0（首点观察） 视觉校准，0 则跳过校准直接使用里程计位置
#define ENABLE_PHASE0_CALIBRATION 0

// Phase 0 mode-selection gate:
//   0 = keep the current observation + REQ:ID detection flow.
//   1 = real runs use the round counter (first Classic, later Semantic), while
//       dry_run/SDBG continues to use map truth.
#define PHASE0_AUTO_MODE_BY_LEVEL 1

// （运行时被 SWITCH4 拨码开关覆盖）
//自动执行开关：设置为 1 启用接收地图后自动执行任务，0 则等待手动调试指令
#define ENABLE_AUTO_SOLVE 1

// 全自动连续发车次数限制：0=不限次数，>0=限制最大发车次数
#define MAX_AUTO_RUN_LIMIT 5

// 真实比赛关卡数（第 1 关 Classic + 其后 Semantic 关）。
// POST_LEVEL_SPIN_RETURN_ENABLED=1 时: 3 关核验完成并 Phase 3 返航后,
//   再发一次车做原地旋转 + 返航, 然后停机; 该次不取图、不进求解、不计关,
//   MAX_AUTO_RUN_LIMIT 的查漏连跑被终场路径截获, 不会出现第 5 次发车。
// POST_LEVEL_SPIN_RETURN_ENABLED=0 时: MAX_AUTO_RUN_LIMIT(5) =
//   GAME_LEVEL_COUNT(3) 关 + 2 次查漏发车（历史行为）。
// 语义约束: GAME_LEVEL_COUNT <= MAX_AUTO_RUN_LIMIT（相等=无查漏期；
//   大于=空图永放行，防护失效）。empty-map-guard 消费语义:
//   发车次数 <  GAME_LEVEL_COUNT = 正常关卡期，空图必为识别异常 → 拦截不计关;
//   发车次数 >= GAME_LEVEL_COUNT = 查漏期，全场无箱是合法完成态
//     → 放行走既有“无任务→Phase 3 返航计关”路径，直到 MAX_AUTO_RUN_LIMIT 停机。
// LEVEL_TASK_VERIFY_ENABLED=1 时, 正常关卡期内还有求解后原地核验例外:
//   核验态空图是本关完成态, 不拦截, 直接 Phase 3; 有箱则同关再解且不计关。
//   核验图箱多于点 (车压住目的地, '@' 盖掉 '.') 时先按当前图几何挪一格内圈
//   空地再原地 remap, 不计关; 仍非法则 fail-closed。
//   核验图仍有箱但求解器无法完成 (贴墙死锁/无解) 时, 主动 Phase 3 返航,
//   在发车区停留 LEVEL_VERIFY_UNSOLVABLE_DOCK_DWELL_MS 后再计关进下一关。
#define GAME_LEVEL_COUNT 3

// [level-task-verify] 车压目的地导致箱多于点时, 挪一格再重取图的上限。
#define LEVEL_VERIFY_UNCOVER_MAX_RETRIES 2

// [level-task-verify] 核验图无解返航后, 发车区额外停留。须大于 3 秒罚时窗口。
#define LEVEL_VERIFY_UNSOLVABLE_DOCK_DWELL_MS 3500u

// [empty-map-guard] 正常关卡期空图拦截后的自动重取图上限:
// 每轮重取 = $REMAP$ + OpenART 重识别 commit(3 帧) + MCU 两帧防抖 + 等 fresh ABS,
// 一轮约数秒; 超过上限后 fail-closed 停住 (ClsErr:8 + 蜂鸣), 不再自动重试。
// 收到有箱图进入正常求解时计数自动清零 (每关独立计数)。
#define EMPTY_MAP_REARM_MAX_RETRIES 5

// 按键单步调试开关（运行时被 SWITCH4 拨码开关覆盖）：
// 1 = 启用“按键5发车拿图 / 按键4启动 Phase0 / 按键3继续下一断点”
// 0 = 关闭按键单步调试，求解器不在断点处暂停
#define ENABLE_BUTTON_STEP_DEBUG 1

// Phase 1 单目标识别失败（超时/坏 ID）后允许的最大重试次数。
// 达到上限后不再继续重试该目标；若剩余目标也无法通过闭包唯一补全收敛，
// 则明确报错退出，避免无限重试或把失败目标伪装成 verified。
#define SEMANTIC_OBSERVE_MAX_RETRIES   3

// Semantic identity closure:
// - verified means the identity is available to planning.
// - inferred distinguishes a uniquely deduced identity from a camera observation.
// Closure only fills a unique multiset deficit after the complete identity
// multiset is proven by one complete side or pair-count cardinality, or aliases
// the final unknown 1:1 pair after all verified type counts already balance.

// Phase 1 识别对象选择:
// - 唯一排序键是车辆到物体格的最短可行路径距离；计算时临时排除物体自身。
// - 观察站位只在对象选定后用于执行，不参与对象排序。
// - 等距离保持输入注册顺序；失败重试、对象类型、ID 和坐标均不改变优先级。

// Phase 1 观察炸弹会评估所有去重后的合法墙候选；候选内容完全由当前地图派生。

// Rolling semantic interleave:
// allow a verified box to move a short common route prefix before every object
// is identified.  The prefix is executed only when all currently possible
// target candidates agree on the first push segment, then Phase 1 replans.
#define ENABLE_SEMANTIC_UNCERTAIN_BOX_PREFIX   1
#define SEMANTIC_PREFIX_MIN_PUSHES             1
#define SEMANTIC_PREFIX_MAX_ACTIONS            24

// Pre-identification bomb planning:
// plan a wall before full ID, then verify/execute it with the existing
// source-level bomb subtask solver. 0 disables the new pre-ID loop.
#define ENABLE_SEMANTIC_PREID_PLANNING         1
#define SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS   7
// PreID route admission is controlled by the caller's vehicle-distance gate;
// mixed action cost is never an admission threshold. Search terminates from
// current-state exhaustion (no candidate/no bomb), not a fixed attempt count.

// 观察路径优化: 1=尝试 L 形路径 (行列/列行优先) 替代 BFS, 0=原 BFS 路径
// L 形路径保证最少转弯 (≤1 次) 且步数不变, 对开放地图可减少路径抖动
#define SEMANTIC_OBSERVE_PATH_OPT      1

// --- 返回发车区配置 ---
#define ENABLE_RETURN_OBSTACLE_AVOID  0   // 0=不考虑障碍直接返回(默认), 1=BFS路径规划绕障返回

// 返航复检补偿开关：
// 0 = 一段式返航：尝试直达 dock 后，不论 MoveResult 均继续进入 handoff；不再发 REMAP
//     做 NOMAP 复检，也不再因 OpenART 返回有地图而沿 +1.0 G0 方向补偿位移
//     （避免把已在发车区的小车再推出发车区）。默认推荐 0。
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

// DIR_SCORE 逐节点详细日志: 1=输出每节点方向评分, 0=安静模式
// 仅当 debug_stats 开启时生效; 日常调试建议置 0 以减少日志噪音
#define SDBG_DIR_SCORE_VERBOSE         0

#define RETURN_TARGET_RIGHT_ROW  5
#define RETURN_TARGET_RIGHT_COL  14
#define RETURN_TARGET_LEFT_ROW   5
#define RETURN_TARGET_LEFT_COL   0

// 返回发车区浮点视觉终点偏移（相对所选整数锚点，单位：G0 网格）
// 规划层仍使用上面的整数锚点；执行层最终目标 = anchor + offset。
#define RETURN_DOCK_RIGHT_ROW_OFFSET_G0  (0.5f)
#define RETURN_DOCK_RIGHT_COL_OFFSET_G0  (0.0f)
#define RETURN_DOCK_LEFT_ROW_OFFSET_G0   (0.5f)
#define RETURN_DOCK_LEFT_COL_OFFSET_G0   (0.5f)

// --- 碰撞距离补偿：四种移动类型独立可调 ---
// Type A-box: 观察箱子阶段(首点+逐点) — 小车格子中心与箱子格子中心距
#define OBSERVE_BOX_COLLISION_MARGIN_GRID          (0.0f)//(0.5f)
// Type A-target: 观察目的地阶段 — 小车格子中心与目的地格子中心距
#define OBSERVE_TARGET_COLLISION_MARGIN_GRID       (0.0f)//(0.15f)
// Type B: 推箱到位前(未送达) — 自然推箱，无额外补偿，保持标准 1 格(20cm)中心距
#define PUSH_NORMAL_COLLISION_MARGIN_GRID          (0.0f)
// Type C Segment 1: 绕箱离开段 — 侧向绕行段多退 ，确保逼近箱子时保持安全距离
#define REPOSITION_LEAVE_COLLISION_MARGIN_GRID     (0.0f)//(0.5f)
// Type D: 推箱送达目的地 — 反向压入 ， 确保箱子完全推入目标
#define PUSH_DELIVER_COLLISION_MARGIN_GRID         (0.0f)//(-0.5f)

// 观察 margin 障碍物夹紧 (2026-06-03 加, 2026-06-04 修订):
//   1 = 当 observe_pos 之外、margin 方向上 1 grid 内有 box / 墙时,
//       把当前观察对象对应的 collision margin 临时降为 0, 避免车体 0.20 grid(4cm)
//       物理覆盖下一个 box / 撞墙
//   注: target(目的地)不算障碍 — target 在物理属性上相当于空地, 可以经过;
//       只有"观察 target"时需保持 1+OBSERVE_TARGET_COLLISION_MARGIN_GRID 距
//       (那是观察 target 的约束, 不是 margin 方向的障碍约束)
//   0 = 关闭(默认,行为与历史一致 — 省赛 4 天倒计时, 先保持现状, 等用户拍板翻 1)
// 修一类碰撞漏洞:
//   1) 邻箱单格 box(3,5) box(5,5) gap(4,5) → 观察 A 时 margin 推车啃 B 4cm
//   2) box 外侧是墙 → 推车撞墙 (越界也算)
// 注意: B/C/D 三类 margin 不动; 只针对 Type A 观察阶段
#define OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED  1

// Margin offsets are applied in the float execution layer while planning stays
// on integer cells. Reject only the unsafe offset; keep the plan itself alive.
#define COLLISION_MARGIN_PATH_GUARD_ENABLED  1

// 观察后退重校 (2026-06-04 加, 2026-06-04 修订后退量):
//   1 = target(目的地) 观察完后, 车主动前进 2×applied_margin 量 (worst case
//       同 cell 反向), 走到 (observe + margin × dir) 物理 = "自然观察位",
//       防 empty path 残留(下一轮 BFS 选同侧 cell 时 cost=0+path 空,
//       margin 偏移被吞, 车在错误物理位置, 离下个 target < 1 grid,
//       车体覆盖 target 数字 → 识别失败)
//   0 = 关闭(默认,行为与历史一致 — 省赛 4 天, 等用户拍板翻 1)
// 只对 target 生效 — box/wall 由 BFS 路径 + OBSERVE_MARGIN_OBSTACLE_GUARD 处理
// 后退量 = 2 × safe_margin (worst case: 上一轮和本轮同 cell 反向):
//   例 box(5,5) from (4,5) margin -X → (3.75, 5) 物理
//   例 target(3,5) from (4,5) margin +X → (4.25, 5) 物理
//   后退 = 0.5 grid = 2 × margin
// GUARD 拦了 safe_margin=0, 后退量=0, 车不白动
#define OBSERVE_RECALIBRATE_ON_RESIDUAL_ENABLED  1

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
//   该混合成本只作车辆距离相同后的平局项，不得覆盖更短的车辆路线。
#define PLAN_COST_COMPOUND_PUSH_PENALTY 5

// Classic 炸弹收益前瞻：对通用拓扑生成的去重候选做完整距离比较。
// 下列阈值只决定是否值得消耗炸弹，不截断候选集合，也不改变距离主键。
#define CLASSIC_BOMB_GAIN_MIN_SCORE       8
#define CLASSIC_POST_PUSH_BOMB_MIN_GAIN   CLASSIC_BOMB_GAIN_MIN_SCORE
#define CLASSIC_POST_PUSH_BOMB_GAIN_NUM   1
#define CLASSIC_POST_PUSH_BOMB_GAIN_DEN   2
#define CLASSIC_POST_PUSH_BOMB_NEAR_PRI  980
#define CLASSIC_INITIAL_ROUTE_BOMB_GAIN_NUM 3
#define CLASSIC_INITIAL_ROUTE_BOMB_GAIN_DEN 1
#define CLASSIC_BOMB_GAIN_MIN_BASE_TOTAL  200
#define CLASSIC_BOMB_FEASIBILITY_BONUS    200000
#define ENABLE_CLASSIC_OPTIONAL_BOMB_GAIN 1
#define SEMANTIC_RESIDUAL_BOMB_MIN_GAIN        6
#define SEMANTIC_RESIDUAL_NEAR_BOMB_MIN_GAIN   24
#define SEMANTIC_RESIDUAL_NEAR_BOMB_SAVE_RATIO 2
#define ENABLE_SEMANTIC_RESIDUAL_BOMB_GAIN     1

// 炸弹爆炸半径（Chebyshev 距离，单位 = 1 grid）。
//  0 = 1x1（只炸中心格）  1 = 3x3  2 = 5x5 ...
// 评估与逐步执行器的 EXPLODE 处理统一读取该配置。
#define BOMB_BLAST_RADIUS  1

// 炸弹推入墙体后的爆炸结算延时（ms）。爆炸在虚拟游戏里需要时间，
// 小车在下一次移动前先等待该独立延时，等爆炸结算完成再走。
// 仅逐步执行器实际执行（非 dry_run）时生效；数值由用户板测修改。
#define BOMB_EXPLODE_MOVE_DELAY_MS  450

// Phase 2 对全部剩余箱任务做实际车辆距离前瞻。
#define PHASE2_LOOKAHEAD_REMAIN_WEIGHT  1

// 转向惩罚：A* 每次变换推箱方向，g-cost 加此值。
//   让 A* 代价函数本身偏好 L 型直行路径，而非仅依赖搜索顺序的弱 tiebreaker。
//   L 型（1 转）g=N+1，zigzag（N-1 转）g=2N-1，差距随路径线性放大。
//   0 = 关闭    1 = 推荐（轻微偏好）    2 = 激进（可能多走一步以换取少转）
#define CLASSIC_TURN_PENALTY  1

#define SUBTASK_DIR_H_WEIGHT          2
#define SUBTASK_DIR_CONTINUITY_BONUS  8
#define SUBTASK_DIR_H_AFTER_WEIGHT    4

#define SUBTASK_GRID_CELL_CAP \
    (SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS)
#define SUBTASK_NODE_POOL_CAP \
    (SUBTASK_GRID_CELL_CAP * SUBTASK_GRID_CELL_CAP)
// Keep the hot binary heap in the 512 KiB OCRAM region. The remaining OCRAM
// globals leave room for 28,672 12-byte entries; overflow is reported as a
// resource limit rather than mathematical unreachability.
#define SUBTASK_OPEN_LIST_CAP     28672
#define SUBTASK_ACTION_POOL_CAP   131072

#define BOMB_ROUTE_REVERSE_PENALTY    14
#define BOMB_ROUTE_AWAY_PENALTY        8
#define BOMB_ROUTE_SIDEWAYS_PENALTY    2
#define BOMB_ROUTE_OFF_AXIS_PENALTY   10

#define BOX_ROUTE_AWAY_PENALTY         9
#define BOX_ROUTE_REVERSE_PENALTY     16
#define BOX_ROUTE_DIR_CHANGE_PENALTY   3
/* Crossing the selected target row/column and then returning is a much
 * stronger detour signal than an ordinary one-step approach adjustment. */
#define BOX_ROUTE_TARGET_CROSS_PENALTY 64

// ── 2. 算法策略 ───────────────────────────────────────────────────────
// 推箱顺序：默认速度优先，不启用完整 1-step lookahead。
//   完整 lookahead 会对每个首推候选模拟后续 Hungarian，并重跑大量 A*，
//   典型复杂度从每轮 N²×A* 放大到 N³×A*。当前保留 Hungarian 贪心 +
//   无可行候选时的 fallback lookahead，更接近 Path_Plan 的“先筛选再求真路径”策略。
//   需要质量优先排查复杂死锁时，可临时打开下面宏。
// #define CLASSIC_USE_FULL_LOOKAHEAD

// ── 3. 性能优化 ───────────────────────────────────────────────────────
// BFS 距离表缓存：按 target_pos 缓存纯墙 BFS 表（不回避箱子，使缓存与
//   箱状态无关）。Hungarian 阶段同一目标被 N 次 subtask 重复 BFS，
//   缓存后仅首次执行，后续 O(rows×cols) 内存拷贝。N=5 时 25→5 次 BFS。
//   注释掉 → 每次 subtask 重建 BFS（旧行为，避箱启发）。
#define CLASSIC_BFS_CACHE

// Exact joint sequencing is exponential.  For larger live sets, use the
// existing exact pair-cost matrix + Hungarian assignment + remainder
// feasibility guard; switch to complete joint sequencing for the small tail.
// This is a uniform runtime-input budget shared by physical runs and SDBG.
#define CLASSIC_JOINT_EXACT_MAX_ACTIVE 3
/* Shared by every optional large-set route search in one Classic solve.
 * Exact small tails and correctness/recovery paths remain outside this
 * budget; expiry only falls back to the existing executable assignment. */
#define CLASSIC_OPTIONAL_SEARCH_TOTAL_BUDGET_MS 1000U

// Semantic ranking runs repeatedly during recognition and bomb replanning.
// Keep one exact next action, then price the remaining assignment with the
// existing feasibility-aware suffix estimate. Classic retains its separate
// three-task exact budget above.
#define SEMANTIC_PHASE2_EXACT_MAX_ACTIVE 1

// The legacy fast-cost helper below is not a decision gate and must not be
// reintroduced as one.

// lookahead 候选剪枝：先以 sum-of-min-Manhattan 估算剩余代价下界，
//   若 cost_now + 下界 ≥ best_total，则跳过昂贵的 (N-1)×(M-1) 次 A* +
//   Hungarian 重算（true_total ≥ 下界 ≥ best_total，safe prune）。
//   注释掉 → 每候选都完整重算（旧行为）。
#define CLASSIC_LOOKAHEAD_PRUNE

#define SOLVER_BFS_EARLY_EXIT 1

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
//   8 CLS_ERR_EMPTY_MAP       地图无任何箱子字符 (box_count==0，两模式通用)。
//                               识别链路在发车延时窗口内可能 commit 一张“无箱空图”
//                               (border 已过、箱子未识别)，该图绝不能当“无需推箱=完成”
//                               进入 Phase 3 返航计关。触发点: solve() 入口统一拦截
//                               + classic_solve_phase2() 防御分支，均 fail-closed。
#define CLS_ERR_NONE            0
#define CLS_ERR_DEMO_DISABLED   1
#define CLS_ERR_NO_FREE_TARGETS 2
#define CLS_ERR_NO_ASSIGNMENT   3
#define CLS_ERR_SUBTASK_FAIL    4
#define CLS_ERR_EXEC_FAIL       5
#define CLS_ERR_INCOMPLETE      6
#define CLS_ERR_RESOURCE_EXHAUSTED 7
#define CLS_ERR_EMPTY_MAP       8

// 导出宏供其他文件使用
#define IS_AUTO_SOLVE_ENABLED() (ENABLE_AUTO_SOLVE)

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "point.h"
#include "motion_model.h"

#if GAME_LEVEL_COUNT != MOTION_PROFILE_GAME_LEVEL_COUNT
#error "GAME_LEVEL_COUNT must match MOTION_PROFILE_GAME_LEVEL_COUNT."
#endif

// SDRAM Allocation Helpers (Declared here, defined in cpp)
extern "C" {
    void* solver_malloc(size_t size);
    void solver_free(void* ptr);
}

extern "C" void semantic_preview_map_openmv(const char* map_16x12);
extern "C" void semantic_solve_openmv_path(const char* map_16x12);
extern "C" void semantic_preview_map_openmv_wifi(const char* map_16x12);
extern "C" void semantic_solve_openmv_path_wifi(const char* map_16x12);
extern "C" void semantic_update_map_cache(const char* map_data);
extern "C" void semantic_init_solver_position_from_map(const char* map_data);
extern "C" int semantic_reanchor_map_player_from_abs_grid(int row_g0, int col_g0);
// Diagnostic planning epoch. Goal-distance caching deliberately does not read it.
extern "C" uint32_t semantic_planning_committed_epoch(void);
extern "C" int semantic_auto_solve_is_enabled(void);
extern "C" int semantic_empty_map_should_reject(void);
extern "C" int semantic_level_task_verify_is_pending(void);
extern "C" void semantic_level_task_verify_begin(void);
extern "C" void semantic_level_task_verify_clear(void);
#if POST_LEVEL_SPIN_RETURN_ENABLED
extern "C" int semantic_post_level_spin_return_should_run(void);
extern "C" void semantic_post_level_spin_return_begin(void);
#endif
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

struct ClassicRuntimePlanChunk {
    uint16_t action_begin;
    uint16_t action_count;
    uint16_t boundary_begin;
    uint16_t boundary_count;
    float final_offset_x;
    float final_offset_y;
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
    bool consumed;
};

struct SolverReplayFrame {
    int rows;
    int cols;
    point player;
    SemanticHeading player_heading;
    char grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    SolverReplayBoxSnap boxes[MAX_BOXES];
    int box_count;
    SolverReplayTargetSnap targets[MAX_TARGETS];
    int target_count;
    point bombs[MAX_BOXES];
    int bomb_count;
    uint32_t planned_grid_distance;
    int16_t player_moves;
    int16_t player_turns;
    int16_t push_count;
    int16_t push_dir_changes;
    int16_t task_span_batch_count;
    int16_t task_span_max_chain;
    int16_t task_span_physical_merge_count;
    int16_t task_span_boundary_split_count;
    int16_t partial_pair_push_count;
};

typedef void (*SolverReplayCaptureFn)(const SolverReplayFrame* frame, void* user_ctx);

struct BoxEntry {
    char id;
    point pos;
    bool active;
    bool show_id;
    bool verified;     // Identity is known to planning
    bool inferred;     // Identity came from unique closure, not camera observation
    char real_id;      // New: The actual ID ('A'-'J')
    bool obs_failed;   // 最近一次观察失败，允许后续降权重试
    uint8_t obs_attempts; // 已发生的失败次数
};

struct TargetEntry {
    char id;
    point pos;
    bool show_id;
    bool verified;     // Identity is known to planning
    bool inferred;     // Identity came from unique closure, not camera observation
    char real_id;      // New: The actual ID ('0'-'9')
    bool consumed;     // Semantic completion consumes the matching target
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
    SemanticHeading player_heading;
#if OBS_TURN_BALANCE_ENABLED
    int obs_turn_signed_quarters;
#endif

    struct SemanticMappingEntry {
        char box;
        char target;
        int box_index;
        int target_index;
    };
    SemanticMappingEntry mapping[MAX_BOXES];
    int mapping_count;
    int forced_target_by_box[MAX_BOXES];
    int forced_box_by_target[MAX_TARGETS];

    // Identification State
    volatile bool waiting_for_id;
    volatile char incoming_id;

    // Game Mode: 0 = Classic (No ID), 1 = Semantic (With ID)
    int game_mode;

    bool dry_run;    // dry-run mode: skip all hardware interaction, keep planning logic
    int dry_run_mode_override; // -1=map truth; 0/1/2=explicit SDBG matrix mode
    bool debug_stats; // sdbg 专用：打印 subtask iters/max_open 统计到串口；默认 false 不加负担
    uint32_t total_start_tick; // Includes construction and map parsing.
    int last_subtask_deadlock_prunes; // 最近一次 subtask 中被死锁剪枝的扩展数
    point last_subtask_deadlock_box;
    point last_subtask_deadlock_target;
    bool last_subtask_resource_exhausted;
    bool classic_cost_only_requested;
    bool last_subtask_classic_cost_hit;
    int last_subtask_classic_cost;
    bool last_execution_resource_exhausted;
    bool classic_optional_search_budget_active;
    bool classic_optional_search_budget_exhausted;
    rt_tick_t classic_optional_search_budget_start_tick;
    rt_tick_t classic_optional_search_budget_ticks;
    rt_tick_t classic_optional_search_budget_consumed_ticks;
    int* classic_relaxed_vehicle_work_cache;
    bool classic_relaxed_vehicle_work_cache_ready;

    SemanticSolver(const char* map_str);
    ~SemanticSolver();

    SolverMapValidationResult map_validation;
    const char* source_map_str;

    void parse_map(const char* map_str);
    void print_grid() const;
    void draw_grid_lcd() const; // LCD drawing
    void solve();
    void set_path_capture(SimpleVector<point>* capture);
    void set_replay_capture(SolverReplayCaptureFn capture_fn, void* user_ctx);
    void notify_id(char id); // Callback for WiFi/UART
    uint32_t planning_transaction_overflow_count() const {
        return planning_state_transaction.overflow_count();
    }
    size_t planning_transaction_max_records() const {
        return planning_state_transaction.max_record_count();
    }
    size_t planning_transaction_max_depth() const {
        return planning_state_transaction.max_depth();
    }
    uint32_t bomb_grid_delta_overflow_count() const {
        return planning_bomb_grid_delta.overflow_count();
    }
    size_t bomb_grid_delta_max_records() const {
        return planning_bomb_grid_delta.max_record_count();
    }
    uint32_t mapping_delta_overflow_count() const {
        return planning_mapping_delta.overflow_count();
    }
    size_t mapping_delta_max_records() const {
        return planning_mapping_delta.max_record_count();
    }
    bool simulate_phase0_observation();   // Phase 0 观察模拟（仅 SDBG dry_run 时执行）

private:
    // Migrated-path maximum: partial candidate 4 + 16 * 6 = 100 records.
    // The outer scope records box/player coordinates; each retained task can
    // record player/box coordinates, box activity, and target consumption.
    typedef FixedPlanningStateTransaction<100, 20, 4>
        SolverPlanningStateTransaction;
    SolverPlanningStateTransaction planning_state_transaction;
    // One simulated blast: up to 9 wall cells, 2 swap-slot coordinates,
    // and one bomb-count field. This journal is separate from recursion state.
    typedef FixedPlanningStateTransaction<12, 4, 4> SolverBombGridDelta;
    SolverBombGridDelta planning_bomb_grid_delta;
    // Full logical mapping snapshot: count plus four scalar fields for each
    // of the 16 entries. Kept separate from recursive planning state.
    typedef FixedPlanningStateTransaction<65, 4, 4> SolverMappingDelta;
    SolverMappingDelta planning_mapping_delta;
    mutable bool grid_drawn;

    // Helper methods
    bool is_wall(int r, int c) const;
    bool is_bomb(point p) const;

    // 收集 centre 周围 BOMB_BLAST_RADIUS Chebyshev 距离内的"应被炸"
    // 格子（已剔除越界 / 外圈边界墙 / player 站立 / 有 active box 占的格）。
    // 返回 tiles 列表。调用方根据 needs_save_restore 决定是否要
    // apply_blast_to_grid() 后回填墙。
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
    bool apply_bomb_grid_simulation(
        SolverPlanningStateTransaction::Scope& planning_scope,
        SolverBombGridDelta::Scope& bomb_scope,
        int bomb_index,
        point next_player,
        const SimpleVector<point>& removed_walls);
    bool capture_mapping_simulation(SolverMappingDelta::Scope& mapping_scope);
    bool apply_grid_simulation(
        SolverBombGridDelta::Scope& bomb_scope,
        const SimpleVector<point>& removed_walls);
    bool dry_run_map_has_semantic_truth() const;
    /** Returns the unconsumed physical target at a cell, or -1. */
    int find_available_target_index(point pos) const;
    /** Returns whether the identified box matches the available target at a cell. */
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
    bool collision_margin_cell_blocked(point cell, point allowed_occupied) const;
#if DIAGONAL_MOVE_ENABLED
    /* 统一安全任意角 MOVE 规划：动态回放箱/炸弹/爆破墙状态，以可执行物理段数、
     * 物理距离、waypoint 数的字典序重排连续 MOVE；终点贴障碍时保留显式一格
     * 轴向接近段，并把紧随其后的 PUSH 方向纳入终点比较。 */
    bool safe_any_angle_rebuild_move_runs(SimpleVector<Action>& plan,
                                          point initial_player,
                                          float final_offset_x,
                                          float final_offset_y);
#endif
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
    bool get_push_collision_margin_offset(const SimpleVector<Action>& plan,
                                          point initial_player,
                                          int action_index,
                                          float* row_offset_grid,
                                          float* col_offset_grid,
                                          const char** margin_tag) const;

    // Legacy compatibility shell. Observation residuals are now handled by
    // the pending recenter transaction and never by a 2x-margin move.
    bool execute_observe_back_up(point observe_pos,
                                point target_pos,
                                float applied_margin_grid);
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
    bool execute_phase3_return_and_advance(uint32_t extra_dock_dwell_ms);
    void solve_impl();

    // Mapping-index-based accessors for duplicate-ID safety.
    int  get_box_index_by_map_idx(int map_idx) const;
    point get_box_pos_by_map_idx(int map_idx) const;
    void set_box_pos_by_map_idx(int map_idx, point p);
    int  get_target_index_by_map_idx(int map_idx) const;
    point get_target_pos_by_map_idx(int map_idx) const;
    int  find_completion_target_index(int box_idx, point pos) const;
    bool complete_box_at_target(int box_idx, point pos);
    bool deactivate_box_by_map_idx(int map_idx);
    int  get_map_idx_for_box_index(int box_idx) const;
    /** Advances the diagnostic planning epoch at a committed real-state boundary. */
    void planning_cache_commit_real_state_change() const;

    // Search
    SimpleVector<point> get_neighbors(point p);
    // Non-owning result for immediate cache-hit consumption. A view into the
    // BFS cache must not survive another bfs_path() call.
    struct BfsPathView {
        const point* data;
        int size;
        bool allocation_failed;

        BfsPathView()
            : data(RT_NULL), size(0), allocation_failed(false) {}
        explicit BfsPathView(const SimpleVector<point>& path)
            : data(path.data),
              size(path.size),
              allocation_failed(path.failed()) {}
        void reset() {
            data = RT_NULL;
            size = 0;
            allocation_failed = false;
        }
        void bind(const SimpleVector<point>& path) {
            data = path.data;
            size = path.size;
            allocation_failed = path.failed();
        }
        bool bound() const { return data != RT_NULL; }
        bool empty() const { return size == 0; }
        bool failed() const { return allocation_failed; }
        const point& operator[](int index) const { return data[index]; }
    };
    SimpleVector<point> bfs_path(point start, point end,
                                 const SimpleVector<point>& obstacles,
                                 int initial_dir = -1,
                                 bool price_turns_as_steps = false,
                                 uint32_t known_layout_epoch = 0u,
                                 BfsPathView* borrowed_path = RT_NULL);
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

    struct PreIdReachabilityReport {
        bool perfect_matching;
        bool resource_exhausted;
        int active_box_count;
        int target_count;
        int available_target_count;
        int reachable_count;
        int matched_count;
        int active_box_indices[MAX_BOXES];
        int can_reach[MAX_BOXES][MAX_TARGETS];
        int match_target_to_box_slot[MAX_TARGETS];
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
        DECISION_CELL_HORIZ = 2,  // up/down wall nearby: push left/right only
        DECISION_CELL_VERT = 3,   // left/right wall nearby: push up/down only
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
    mutable uint32_t decision_cache_layout_epoch;
    mutable bool decision_cache_valid;

    SimpleVector<Task> evaluate_tasks(const SimpleVector<int>& pending_tasks);
    int calculate_bomb_benefit(point wall_pos, point box_pos, point box_target);
    SimpleVector<point>* path_capture;
    SolverReplayCaptureFn replay_capture_fn;
    void* replay_capture_ctx;

    // Plan path metrics accumulated by execute_plan_step_by_step, consumed by capture_replay_frame
    mutable int16_t last_plan_player_moves;
    mutable int16_t last_plan_player_turns;
    mutable int16_t last_plan_push_count;
    mutable int16_t last_plan_push_dir_changes;
    uint32_t committed_grid_distance_total;
    ClassicRuntimePlanKey classic_runtime_plan_record_key;
    SimpleVector<Action> classic_runtime_plan_record_actions;
    SimpleVector<point> classic_runtime_plan_record_boundaries;
    SimpleVector<ClassicRuntimePlanChunk> classic_runtime_plan_record_chunks;
    bool classic_runtime_plan_recording;
    bool classic_runtime_plan_record_failed;
    int task_span_batch_count;
    int task_span_max_chain;
    int task_span_physical_merge_count;
    int task_span_boundary_split_count;
    int partial_pair_push_count;
    void capture_replay_frame() const;

    struct SubtaskResult {
        bool success;
        char box_char;
        int map_idx;
        point new_box_pos;
        SimpleVector<Action> path;
        point new_player_pos;
    };

    enum class ResidualGainResult : uint8_t {
        NONE,
        ACTION_TAKEN,
        EXECUTION_FAILED
    };

    enum class BombRouteObjective : uint8_t {
        DISTANCE_FIRST,
        DEPENDENCY_FIRST
    };

    struct BombRouteSelection {
        bool found;
        int bomb_index;
        point bomb_start;
        point player_start;
        point required_wall;
        point actual_wall;
        int route_score;
        int route_cost;
        int route_distance;
        int route_order;
        int dependency_gain;
        bool used_direct_route;
        SubtaskResult result;

        BombRouteSelection()
            : found(false),
              bomb_index(-1),
              bomb_start(-1, -1),
              player_start(-1, -1),
              required_wall(-1, -1),
              actual_wall(-1, -1),
              route_score(CLASSIC_INF_COST),
              route_cost(CLASSIC_INF_COST),
              route_distance(CLASSIC_INF_COST),
              route_order(CLASSIC_INF_COST),
              dependency_gain(0),
              used_direct_route(false),
              result{false, 0, -1, point(), SimpleVector<Action>(0), point()} {}
    };

    struct Phase2ReadyAction {
        SemanticActionKind kind;
        Task box_task;
        SubtaskResult box_result;
        BombRouteSelection bomb_route;
        point bomb_wall;
        int total_vehicle_distance;
        uint32_t dependency_mask;
        uint32_t affected_mask;

        Phase2ReadyAction()
            : kind(SemanticActionKind::NONE),
              box_task{TaskType::TASK_BOX, 0, -1, point(-1, -1), 0, 0, 0},
              box_result{false, 0, -1, point(), SimpleVector<Action>(0), point()},
              bomb_wall(-1, -1),
              total_vehicle_distance(CLASSIC_INF_COST),
              dependency_mask(0),
              affected_mask(0) {}
    };

    struct ObservationBombCandidate {
        bool found;
        SemanticActionKind kind;
        BombRouteSelection route;
        point wall;
        int baseline_suffix_cost;
        int after_suffix_cost;
        int total_vehicle_distance;
        int net_gain;
        bool related_to_observation;

        ObservationBombCandidate()
            : found(false),
              kind(SemanticActionKind::NONE),
              wall(-1, -1),
              baseline_suffix_cost(CLASSIC_INF_COST),
              after_suffix_cost(CLASSIC_INF_COST),
              total_vehicle_distance(CLASSIC_INF_COST),
              net_gain(0),
              related_to_observation(false) {}
    };

    struct UncertainBoxPrefixPlan {
        bool found;
        int box_index;
        point final_box;
        point final_player;
        int vehicle_distance;
        int mixed_score;
        int push_count;
        SimpleVector<Action> path;

        UncertainBoxPrefixPlan()
            : found(false),
              box_index(-1),
              final_box(-1, -1),
              final_player(-1, -1),
              vehicle_distance(CLASSIC_INF_COST),
              mixed_score(CLASSIC_INF_COST),
              push_count(0),
              path(0) {}
    };

    struct PreIdBombCandidate {
        bool found;
        int bomb_index;
        point wall;
        int score;
        int bomb_cost;
        int bomb_distance;
        int gain_box_any;
        int gain_target_any;
        int gain_reach;
        int dependency_gain;
        PreIdReachabilityReport after;
        BombRouteSelection route;
    };

    SubtaskResult solve_subtask(char box_char, int map_idx = -1, point target_pos_override = point(-1, -1));
    SubtaskResult solve_phase2_box_route(char box_char, int map_idx);
    SubtaskResult solve_phase2_box_route_ignoring_inactive(char box_char,
                                                           int map_idx);
    SubtaskResult solve_subtask_ignoring_inactive_boxes(char box_char,
                                                         int map_idx = -1,
                                                         point target_pos_override = point(-1, -1));
    SolverSearchTermination subtask_reachable_by_pos(point start_pos,
                                                      point target_pos);
    SubtaskResult solve_subtask_by_pos(point start_pos, point target_pos);
    SubtaskResult solve_subtask_by_pos_with_inactive_retry(point start_pos,
                                                           point target_pos);
    int score_vehicle_grid_distance(const SimpleVector<Action>& path) const;
    int score_vehicle_turns(const SimpleVector<Action>& path) const;
    int score_classic_box_route_penalty(const SubtaskResult& res,
                                        point box_start,
                                        point target_pos) const;
    int score_classic_box_route_incoherent_cells(
        const SubtaskResult& res,
        point box_start,
        point target_pos) const;
    int score_classic_box_route(const SubtaskResult& res,
                                point box_start,
                                point target_pos) const;
    int score_classic_pairing_work(const SubtaskResult& res) const;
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
    bool select_bomb_route(point required_wall,
                           bool allow_equivalent_blast,
                           const int* bomb_order,
                           int bomb_order_count,
                           BombRouteObjective objective,
                           BombRouteSelection* selected,
                           const bool* dependency_before_solvable = RT_NULL,
                           const SimpleVector<point>* rejected_walls = RT_NULL,
                           int max_vehicle_distance = CLASSIC_INF_COST);
    bool select_distance_first_bomb_route(point required_wall,
                                          bool allow_equivalent_blast,
                                          BombRouteSelection* selected);
    bool execute_bomb_route(const BombRouteSelection& route,
                            bool allow_observation_prefix = false,
                            bool* interrupted_for_observation = RT_NULL);
    ResidualGainResult classic_try_bomb_route_completion_prefix(
        const BombRouteSelection& route);
    /** Rejects a box route that would be delivered before its selected target. */
    void apply_box_target_entry_policy(SubtaskResult* res,
                                       point intended_target) const;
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
    ResidualGainResult semantic_try_residual_bomb_gain(
        SimpleVector<int>& pending_tasks,
        int max_vehicle_distance = CLASSIC_INF_COST);
    ResidualGainResult semantic_try_scored_residual_bomb_gain(
        int next_observation_cost);
    bool select_phase2_box_task(const SimpleVector<int>& pending_tasks,
                                const SimpleVector<Task>& tasks,
                                Task* selected,
                                SubtaskResult* selected_result,
                                int* selected_total_vehicle_distance = RT_NULL);
    bool select_phase2_ready_action(const SimpleVector<int>& pending_tasks,
                                    const SimpleVector<Task>& tasks,
                                    Phase2ReadyAction* selected);
    bool execute_semantic_ready_action(
        SimpleVector<int>& pending_tasks,
        const Phase2ReadyAction& selected_action,
        const char* reason,
        bool* action_taken);
    bool extend_task_spanning_execution_plan(
        const SimpleVector<int>& pending_tasks,
        const Phase2ReadyAction& first_action,
        SimpleVector<Action>* execution_path,
        SimpleVector<point>* task_boundary_points,
        SimpleVector<int>* batched_map_indices,
        int* physical_merge_count,
        int* boundary_split_count);
    bool semantic_build_improving_box_progress(
        const SimpleVector<int>& pending_tasks,
        const SimpleVector<Task>& preparation_tasks,
        int map_idx,
        SubtaskResult* result);
    int rebuild_verified_semantic_mapping(bool require_all);
    bool truncate_to_first_push_segment(const SimpleVector<Action>& full_path,
                                        SimpleVector<Action>* truncated,
                                        point* final_box_pos,
                                        point* final_player_pos,
                                        char expected_box = 0) const;
    bool truncate_to_common_push_prefix(const SimpleVector<Action>& reference,
                                        const SimpleVector<Action>& candidate,
                                        int* common_push_count,
                                        int* common_action_count) const;
    bool semantic_select_uncertain_box_prefix(
        int max_vehicle_distance,
        UncertainBoxPrefixPlan* selected);
    bool semantic_execute_uncertain_box_prefix(
        const char* reason,
        const UncertainBoxPrefixPlan& selected);
    bool semantic_try_uncertain_box_prefix(
        const char* reason,
        int max_vehicle_distance = CLASSIC_INF_COST);
    bool semantic_try_enroute_observation_prefix(
        const SimpleVector<Action>& plan,
        const char* reason,
        int* executed_push_count = RT_NULL,
        bool* execution_failed = RT_NULL);
    bool semantic_known_box_prefix_target_safe(
        int map_idx,
        const SimpleVector<Action>& path,
        bool* completes_pair = RT_NULL) const;
    bool semantic_observation_tail_after_box_progress(
        int map_idx,
        point changed_box_pos,
        point changed_player,
        int* tail_cost);
    bool semantic_box_prefix_preserves_known_reachability(const SimpleVector<int>& pending_tasks,
                                                           int changed_map_idx,
                                                           point changed_box_pos,
                                                           point changed_player,
                                                           point required_bomb_wall = point(-1, -1),
                                                           bool preserve_only_existing_routes = false,
                                                           const SimpleVector<point>* bomb_preparation_walls = RT_NULL);
    SemanticProgressOutcome semantic_try_interleaved_progress(
        const char* reason,
        bool allow_box_push = true,
        bool allow_closed_bomb_progress = false);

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
        bool reachable;
        ObservationTargetType type;
        int index;
        point target_pos;
        point observe_pos;
        int path_cost;
        int object_path_cost;
        SimpleVector<point> path;

        ObservationPlan()
            : exists(false),
              reachable(false),
              type(ObservationTargetType::BOX),
              index(-1),
              target_pos(-1, -1),
              observe_pos(-1, -1),
              path_cost(999999),
              object_path_cost(999999),
              path(0) {}
    };

    bool execute_bomb_task(point target_wall,
                           bool allow_observation_prefix = false,
                           bool* interrupted_for_observation = RT_NULL,
                           bool allow_equivalent_blast = false,
                           int max_vehicle_distance = CLASSIC_INF_COST,
                           bool* execution_failed = RT_NULL);
    bool phase2_bomb_unlocks_pending(point target_wall,
                                     const SimpleVector<int>& pending_tasks,
                                     int* unlock_score);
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
                                            const int initial_physical_box_any[MAX_BOXES],
                                            const int initial_physical_target_any[MAX_TARGETS],
                                            int max_candidate_cost,
                                            PreIdBombCandidate* out);
    uint32_t decision_compute_cache_hash() const;
    void decision_invalidate_cache() const;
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
    bool execute_plan_step_by_step(
        const SimpleVector<Action>& plan,
        float final_offset_x = 0.0f,
        float final_offset_y = 0.0f,
        const SimpleVector<point>* task_boundary_points = RT_NULL,
        const point* observation_boundary = RT_NULL);
    /** Validates physical target delivery before executing any motion. */
    bool validate_plan_target_entries(const SimpleVector<Action>& plan) const;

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
    int semantic_observation_turn_cost(const ObservationPlan& plan) const;
    int semantic_observation_equivalent_cost(
        const ObservationPlan& plan) const;
    bool semantic_has_unverified_objects() const;
    bool collect_verified_semantic_slot_counts(int box_slot_count[10],
                                               int target_slot_count[10]) const;
    bool semantic_verified_counts_closed() const;
    bool reopen_semantic_closure_conflicts();
    bool apply_semantic_closure_inference();
    bool apply_semantic_forced_pair_inference();
    bool semantic_box_has_forced_pair(int box_index) const;
    bool semantic_target_has_forced_pair(int target_index) const;
    int semantic_box_target_entry_type(int box_index) const;
    int semantic_target_target_entry_type(int target_index) const;
    bool semantic_box_completion_known(int box_index) const;
    bool semantic_target_completion_known(int target_index) const;
    bool semantic_box_requires_observation(int box_index) const;
    bool semantic_target_requires_observation(int target_index) const;
    bool mark_semantic_single_pair_closure(int box_index,
                                           int target_index,
                                           int semantic_slot);
    bool mark_semantic_closure_inference(bool is_box, int index, char real_id);
    bool semantic_observation_retry_exhausted(bool is_box, int index) const;
    bool semantic_observation_pose_is_valid(point observe_pos,
                                            point object_pos) const;
    bool mark_semantic_observation_success(bool is_box, int index,
                                           char real_id, point observe_pos,
                                           bool real_state_commit = true);
    void mark_semantic_observation_failure(bool is_box, int index);
    bool plan_next_semantic_observation(ObservationPlan* plan);
    bool estimate_semantic_observation_suffix_cost(int exclusive_cost_limit,
                                                   int* out_cost,
                                                   int* out_count);
    bool semantic_find_current_observation(ObservationPlan* out_plan);
    bool semantic_box_verified_at(point pos) const;
    bool semantic_target_verified_at(point pos) const;
    bool semantic_should_defer_bomb_for_observation() const;
    bool semantic_find_enroute_box_observation(const ObservationPlan& plan,
                                               ObservationPlan* out_plan,
                                               int* out_path_index,
                                               int* out_near_dist);
    bool semantic_find_enroute_observation(const ObservationPlan& plan,
                                           bool include_targets,
                                           ObservationPlan* out_plan,
                                           int* out_path_index,
                                           int* out_near_dist);
    char get_dry_run_observed_id(const ObservationPlan& plan) const;
    bool select_observation_bomb_candidate(
        const ObservationPlan& blocked_plan,
        bool allow_suffix_only_optional,
        ObservationBombCandidate* selected);
    bool execute_observation_bomb_candidate(
        const ObservationBombCandidate& selected,
        const ObservationPlan& blocked_plan);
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
                            int* out_bomb_count,
                            point* out_walls,
                            point required_target = point(-1, -1));

    // Compute Essential Bombs (2026-06-15 [chain-bomb-unlock-v3.5])
    //   对每个 active box (排除 exclude_box_idx) 跑 eval_chain_for_box,
    //   收集 "box 死锁墙" 候选, 对每个 wall 算哪颗 bomb 能撞.
    //   唯一撞源 -> 该 bomb essential, 应留给对应 box 死锁墙, 不消耗给别的 box chain.
    //   排除 exclude_box_idx: box 自己跑 chain 时不算 essential (自己的死锁墙需 essential bomb 撞).
    //   返回 bitmask: bit b=1 表示 bomb b essential.
    uint32_t compute_essential_bombs(int exclude_box_idx);
    bool collect_bomb_requirement_matching(int exclude_box_idx,
                                           uint32_t requirement_masks[32],
                                           point requirement_walls[32],
                                           int* requirement_count);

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

    enum class ClassicRuntimePlanReplayStatus : uint8_t {
        MISS,
        HIT,
        EXECUTION_FAILED
    };

    bool classic_runtime_plan_build_key(ClassicRuntimePlanKey* key) const;
    void classic_runtime_plan_begin_recording(
        const ClassicRuntimePlanKey& key);
    bool classic_runtime_plan_record_chunk(
        const SimpleVector<Action>& expanded_plan,
        float final_offset_x,
        float final_offset_y,
        const SimpleVector<point>* task_boundary_points);
    void classic_runtime_plan_stop_recording();
    bool classic_runtime_plan_validate(
        const ClassicRuntimePlanKey& key,
        const Action* actions,
        int action_count) const;
    bool classic_runtime_plan_store(uint32_t vehicle_distance);
    ClassicRuntimePlanReplayStatus classic_runtime_plan_try_replay(
        const ClassicRuntimePlanKey& key);
    bool classic_try_competition_plan_library(
        const ClassicRuntimePlanKey& key);

    // Classic Phase 2 succeeds only after every active box is completed.
    bool classic_solve_phase2();

    // 梯度1: Greedy assignment with replanning
    bool classic_solve_greedy();

    struct ClassicJointCost {
        bool feasible;
        int incoherent_push_cells;
        int distance;
        int vehicle_turns;
        int box_route_penalty;
        int mixed_score;
        int first_box_index;
        int first_target_index;
        int first_incoherent_push_cells;
        int first_distance;
        int first_vehicle_turns;
        int first_box_route_penalty;
        int first_mixed_score;
    };

    struct ClassicJointMemoEntry {
        uint16_t active_box_mask;
        uint16_t free_target_mask;
        point player_pos;
        ClassicJointCost cost;
    };

    struct ClassicBoundedMemoEntry {
        uint16_t active_box_mask;
        uint16_t free_target_mask;
        point player_pos;
        uint8_t remaining_depth;
        ClassicJointCost cost;
    };

    struct ClassicCompletionPredictionMemoEntry {
        uint16_t active_box_mask;
        uint16_t occupied_target_mask;
        point player_pos;
        point box_positions[MAX_BOXES];
        int remaining_vehicle_distance;
    };

    struct ClassicJointSearchResult {
        bool found;
        int box_slot;
        int target_slot;
        int immediate_distance;
        int immediate_vehicle_turns;
        int immediate_box_route_penalty;
        int immediate_mixed_score;
        int total_distance;
        int total_vehicle_turns;
        int total_box_route_penalty;
        int total_mixed_score;
    };

    ClassicJointCost classic_evaluate_joint_sequence(
        SimpleVector<ClassicJointMemoEntry>& memo);
    ClassicJointCost classic_evaluate_bounded_sequence(
        int remaining_depth,
        const int* root_box_indices = RT_NULL,
        int root_nb = 0,
        const int* root_target_indices = RT_NULL,
        int root_nt = 0,
        const int* root_cost = RT_NULL,
        int root_n = 0,
        const int* root_assignment = RT_NULL,
        SimpleVector<ClassicBoundedMemoEntry>* memo = RT_NULL);
    bool classic_select_joint_route(const int* box_indices, int nb,
                                    const int* target_indices, int nt,
                                    ClassicJointSearchResult* selected);
    bool classic_select_bounded_route(const int* box_indices, int nb,
                                      const int* target_indices, int nt,
                                      const int* root_cost, int root_n,
                                      const int* root_assignment,
                                      ClassicJointSearchResult* selected);
    bool classic_extend_straight_execution_plan(
        int first_box_idx,
        const SubtaskResult& first_result,
        SimpleVector<Action>* execution_path,
        SimpleVector<point>* task_boundary_points,
        int* batched_box_count,
        bool record_stats = true);
    bool classic_predict_full_completion_vehicle_distance(
        int* vehicle_distance,
        int exclusive_upper_bound = CLASSIC_INF_COST,
        bool* bound_pruned = RT_NULL,
        SimpleVector<ClassicCompletionPredictionMemoEntry>* memo = RT_NULL);
    bool classic_relaxed_completion_vehicle_distance_lower_bound(
        int* vehicle_distance_lower_bound);
    bool classic_prepare_relaxed_vehicle_work_cache();
    bool classic_optional_search_budget_expired() {
        if (!classic_optional_search_budget_active) return false;
        if (classic_optional_search_budget_ticks == 0 ||
            (rt_tick_t)(rt_tick_get() -
                        classic_optional_search_budget_start_tick) >=
                classic_optional_search_budget_ticks) {
            classic_optional_search_budget_exhausted = true;
            return true;
        }
        return false;
    }

    // Cost computation
    bool classic_decision_pair_allowed(int box_idx,
                                       int target_idx,
                                       const DecisionGraph* graph = RT_NULL) const;
    bool classic_decision_pair_allowed_with_delta(int box_idx,
                                                 int target_idx,
                                                 const DecisionGraph& graph,
                                                 const DecisionBombDelta& delta) const;
    int classic_compute_real_cost(int box_idx, int target_idx);
    SolverCostResult classic_compute_raw_cost(int box_idx, int target_idx);
    void classic_build_relaxed_push_cost_matrix(
        const int* box_indices,
        int nb,
        const int* target_indices,
        int nt,
        int stride,
        int* cost) const;
    int classic_try_fast_cost(int box_idx, int target_idx);
    void classic_build_cost_matrix(int* cost, int* box_indices, int nb,
                                   int* target_indices, int nt);
    bool classic_assignment_has_finite_solution(const int* box_indices, int nb,
                                                const int* target_indices, int nt,
                                                int* total_cost,
                                                bool* resource_exhausted = RT_NULL);
    bool classic_opportunistic_completion_leaves_finite_assignment(
        const point* simulated_box_pos,
        const bool* simulated_box_active,
        const bool* simulated_target_occupied,
        int completed_box,
        int completed_target,
        point player_after_push,
        int* remaining_assignment_cost,
        const point* planned_bomb_wall = RT_NULL);
    bool classic_assignment_has_finite_solution_with_delta(const int* box_indices, int nb,
                                                           const int* target_indices, int nt,
                                                           const DecisionGraph& graph,
                                                           const DecisionBombDelta& delta,
                                                           int* total_cost,
                                                           bool* resource_exhausted = RT_NULL);
    bool classic_try_path_bomb_unblock(const int* box_indices, int nb,
                                       const int* target_indices, int nt,
                                       const char* reason);
    bool classic_try_bomb_gain_unblock(const int* box_indices, int nb,
                                       const int* target_indices, int nt,
                                       const int* base_cost, int base_n,
                                       const SolverSearchTermination* base_termination,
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
    // 用于处理通用 caged-box 链式锁死。
    bool classic_try_buffer_unblock(const int* box_indices, int nb,
                                    const int* target_indices, int nt);

    // Hungarian algorithm (min-cost assignment, O(n^3))
    void classic_hungarian(const int* cost, int n, int* assignment);

    // Check if pos is an unoccupied target; returns target index or -1
    int classic_find_free_target_at(point pos) const;

    // Status Reporting
    char last_action_status[64];
};

// =============================================================================
// semantic_solver_v30_port.h
// =============================================================================
// v30 算法移植 scaffold (从 mao 同学 route_plan_solver_ahead.cpp 1857 行移植)
//
// 目的: 在不破坏现有 v23 算法 (try_chain_bomb_unlock + classic + try_buffer_unblock)
//       性能的前提下, 通过预编译宏开关接入 v30 节点图算法 (G_base + bomb_table +
//       桥接炸弹 + searchStatePlan), 方便做对比实验.
//
// 5 档预编译宏 (默认全 0 = 完全不参与编译, 零字节码增量, 零行为变化):
//   V30_ENABLED             0/1  总开关
//   V30_GBASE_ENABLED       0/1  G_base 节点图 + buildGraph
//   V30_BOMB_TABLE_ENABLED  0/1  爆炸预处理表 (新写 build_bomb_table)
//   V30_BRIDGE_BOMB_ENABLED 0/1  桥接炸弹 (pushable_walls / better_choice / choose)
//   V30_SEARCH_ENABLED      0/1  searchStatePlan DFS 状态空间搜索
//
// 调用方约定:
//   - V30_ENABLED=0 时整个模块不参与编译, 任何 sdbg/接入点 #include 本头会得到空函数
//   - V30_ENABLED=1 时 4 档细分只控制 sdbg/solve() 接入点是否真正调用
//   - 4 档细分 = 0 时对应类函数被 stub 化 (返回默认值), 接口存在但不可用
//
// 移植参考: D:\Desktop\RTT1064V8\frommao_Project\route_plan_solver_ahead.cpp
//   - 格子分类 F/H/V/T (L213 classifyCell)
//   - 节点图 G_base (L245 buildGraph, L75-106 Node/Graph struct)
//   - bomb_table 预处理 (L634-657 explosionRemovedWalls/applyExplosion, 散在 L712 chooseBombForBox)
//   - 桥接炸弹 (L659-786 pushableWallsForBomb + betterBombChoice + chooseBombForBox)
//   - searchStatePlan (L888-985 DFS 状态空间搜索)
//
// 比赛规则沿用当前 cpp BOMB_BLAST_RADIUS=0 (1x1 模式, 仅炸中心 1 格).
// 爆炸范围跟 ahead.cpp 注释 + L16 BLAST_SIZE=1 + L638 radius=0 一致.
//
// 
// 日期: 2026-06-18
// =============================================================================

#ifndef _SEMANTIC_SOLVER_V30_PORT_H_
#define _SEMANTIC_SOLVER_V30_PORT_H_

#pragma once

// v30 模块**不**放在 extern "C" 块内:
//   v30 数据结构 (V30BombChoice / V30FullPlan / V30MultiPlan / V30StepPlan)
//   含 point 字段 (point.h 是 C++ class, 不是 C 兼容 POD).
//   extern "C" 函数返回这些 struct 会触发 clang -Wreturn-type-c-linkage 错
//   (-Werror 模式下挂掉). caller (sdbg_v30_test / solve() marker) 都是 C++,
//   不需要 extern "C" 桥接.

// =============================================================================
// 预编译总开关
// =============================================================================
// 0 = 整个 v30 模块不参与编译 (头文件其余内容被 #if 包裹, 0 字节码增量)
// 1 = 完整编译 v30 模块
#define V30_ENABLED                1

// 4 档细分 (V30_ENABLED=1 时有效)
// 0 = 对应类函数 stub 化 (返回默认值, 接口存在但不可用)
// 1 = 完整实现
#define V30_GBASE_ENABLED          1
#define V30_BOMB_TABLE_ENABLED     1
#define V30_BRIDGE_BOMB_ENABLED    1
#define V30_SEARCH_ENABLED         1

#if V30_ENABLED

// =============================================================================
// 包含项目类型
// =============================================================================
#include "point.h"   // project point (int8 x/y, local, use) - v30 只用 x/y

// =============================================================================
// 常量 (比赛地图 12 行 x 16 列, 见 Project/CODE/maps.h + solver_debug.cpp L48)
// =============================================================================
#define V30_MAX_ROWS         16     // 实际地图 12 行, 留 4 行余量
#define V30_MAX_COLS         16     // 实际地图 16 列, 必须 >= 16
#define V30_MAX_GRID_CELLS   (V30_MAX_ROWS * V30_MAX_COLS)  // 256
#define V30_MAX_NODES        64
#define V30_MAX_NODE_CELLS   (V30_MAX_ROWS * V30_MAX_COLS)  // 单节点最大格子数
#define V30_MAX_BOXES        10
#define V30_MAX_BOMBS        10
#define V30_MAX_EDGES        128     // 单节点最大出/入边数
#define V30_MAX_REMOVED      25      // 爆炸影响格子上限 (5x5 退角 21, 留余量)
#define V30_MAX_STEPS        20      // 多箱推箱顺序最大步数
#define V30_MAX_WALLS        100     // bomb_table 内墙候选数
#define V30_MAX_BOMB_DELTAS  V30_MAX_WALLS
#define V30_MAX_LOG_LEN      4096    // sdbg 调试输出上限

// =============================================================================
// 格子类型 (跟 ahead.cpp CellType 严格对应)
// =============================================================================
enum V30CellType {
    V30_CELL_WALL  = 0,
    V30_CELL_FREE  = 1,
    V30_CELL_HORIZ = 2,    // 上下有墙 -> 只能左右推
    V30_CELL_VERT  = 3,    // 左右有墙 -> 只能上下推
    V30_CELL_TRAP  = 4     // 四向有墙 -> 不可推
};

// =============================================================================
// 节点 (v27 审计点名的 Node struct, ahead.cpp L75-82)
// =============================================================================
typedef struct {
    int id;
    int type;                                   // V30CellType
    point cells[V30_MAX_NODE_CELLS];
    int cell_count;
    int out[V30_MAX_EDGES];                     // 出边 (本节点可推到哪些节点)
    int out_count;
    int in[V30_MAX_EDGES];                      // 入边 (哪些节点可推到本节点)
    int in_count;
} V30Node;

// =============================================================================
// 节点图 (ahead.cpp L84-106 Graph struct)
// =============================================================================
typedef struct {
    int rows, cols;
    char grid[V30_MAX_ROWS][V30_MAX_COLS];      // 当前墙图 ('#' 墙, '-' 空, 'A'-'J' 箱, '0'-'9' 目标, '*' 炸弹)
    int cell_type[V30_MAX_ROWS][V30_MAX_COLS];  // 每格 CellType
    int cell_node[V30_MAX_ROWS][V30_MAX_COLS];  // 每格 -> 节点 ID, -1 = 墙或未分配
    V30Node nodes[V30_MAX_NODES];
    int node_count;
} V30Graph;

// =============================================================================
// Problem (ahead.cpp L115-120)
// =============================================================================
typedef struct {
    char walls[V30_MAX_ROWS][V30_MAX_COLS];
    point boxes[V30_MAX_BOXES];
    point goals[V30_MAX_BOXES];
    point bombs[V30_MAX_BOMBS];
    int box_count;
    int bomb_count;
} V30Problem;

// =============================================================================
// PathResult (ahead.cpp L108-113)
// =============================================================================
typedef struct {
    bool ok;
    int dist;
    int nodes[V30_MAX_NODES];
    int node_count;
} V30PathResult;

// =============================================================================
// StepPlan (ahead.cpp L122-127)
// =============================================================================
typedef struct {
    int box;
    int dist;
    int node_path[V30_MAX_NODES];
    int node_path_count;
} V30StepPlan;

// =============================================================================
// MultiPlan (ahead.cpp L129-136)
// =============================================================================
typedef struct {
    bool ok;
    int total_dist;
    int order[V30_MAX_BOXES];                   // 推箱顺序
    int order_count;
    V30StepPlan steps[V30_MAX_BOXES];
    int step_count;
    char reason[64];
} V30MultiPlan;

// =============================================================================
// BombChoice (ahead.cpp L138-148) - 桥接炸弹评分
// =============================================================================
typedef struct {
    bool valid;
    bool direct;                                 // true = 1 颗炸完直接桥接 S_box -> S_target
    int bomb_id;
    int box_id;
    point wall;                                  // 推到目标墙位置
    int score;                                   // 综合评分 (越大越好)
    int after_dist;                              // 炸完后 A* 距离
    point removed_walls[V30_MAX_REMOVED];
    int removed_count;
} V30BombChoice;

// =============================================================================
// BombAction (ahead.cpp L150-155)
// =============================================================================
typedef struct {
    int bomb_id;
    point wall;
    point removed_walls[V30_MAX_REMOVED];
    int removed_count;
} V30BombAction;

// =============================================================================
// BombDelta (v30 设计核心 - bomb_table 单条记录, ahead.cpp 没独立 struct)
// =============================================================================
typedef struct {
    point wall;                                  // 目标墙
    point removed_walls[V30_MAX_REMOVED];
    int removed_count;                           // 爆炸影响格子 (含去角)
    int affected_cells[V30_MAX_REMOVED][2];      // 受爆炸影响需重分类的格子
    int affected_count;
    int new_nodes[16];                           // 爆炸产生的新节点 ID
    int new_node_count;
    int new_edges[V30_MAX_EDGES][2];             // 爆炸产生的新边 (from, to)
    int new_edge_count;
} V30BombDelta;

// =============================================================================
// BombTable (v30 bomb_table 预处理, ahead.cpp 散在 chooseBombForBox)
// =============================================================================
typedef struct {
    V30BombDelta deltas[V30_MAX_BOMB_DELTAS];
    int wall_list[V30_MAX_WALLS];                // deltas[] 索引 -> 墙位置
    int wall_count;
} V30BombTable;

// =============================================================================
// FullPlan (ahead.cpp L157-169) - 完整解 (推箱 + 炸弹)
// =============================================================================
typedef struct {
    bool ok;
    V30BombAction bombs[V30_MAX_BOMBS];
    int bomb_count;
    V30StepPlan push_steps[V30_MAX_BOXES];
    int push_step_count;
    char action_log[V30_MAX_BOXES + V30_MAX_BOMBS][128];
    int action_log_count;
    char action_ids[V30_MAX_BOXES + V30_MAX_BOMBS][64];
    int action_id_count;
    char final_walls[V30_MAX_ROWS][V30_MAX_COLS];
    V30MultiPlan push_plan;
    int delivered_mask;                          // 已推到位箱子 bitmask
    int used_bomb_mask;                          // 已用炸弹 bitmask
} V30FullPlan;

// =============================================================================
// 函数声明
// =============================================================================

// ----- 基础 helper -----
// 格子分类: 紧邻四格判定 (FREE/HORIZ/VERT/TRAP/WALL)
int v30_classify_cell(const V30Graph* g, int r, int c);
// 方向性合并: F 四向, H 左右, V 上下, T 不合并
int v30_can_merge(int type, int dr, int dc);
// 建边规则: H 只能左右 (dc!=0), V 只能上下 (dr!=0), F+T 全向
int v30_push_allowed(int type, int dr, int dc);

// ----- 节点图 -----
// 完整构建 G_base (格子分类 + canMerge 合并 + pushAllowed 双向建边)
void v30_build_graph(V30Graph* g);
// 沿 out_edges 正向 BFS
int v30_shortest_path(const V30Graph* g, int start, int target, V30PathResult* out);
// 正向 (reverse=false) / 反向 (reverse=true) 可达节点集
int v30_reachable_nodes(const V30Graph* g, int start, int reverse,
                        int* out_nodes, int max_out);

// ----- 解析 -----
// splitMap: 把 "##\r\n#-#\r\n..." 拆成 char grid[ROWS][COLS]
int v30_split_map(const char* text, char grid[V30_MAX_ROWS][V30_MAX_COLS],
                  int* out_rows, int* out_cols);
// parseProblem: splitMap + 识别 A-Z 箱 / 0-9 目标 / * 炸弹
int v30_parse_problem(const char* text, V30Problem* p);

// ----- 障碍物 -----
// 局部修改 grid: 把指定 box / bomb 位置变墙 (其他不变)
int v30_with_dynamic_obstacles(const V30Problem* p,
                                const int* box_ids, int box_count,
                                const int* bomb_ids, int bomb_count,
                                char out_grid[V30_MAX_ROWS][V30_MAX_COLS]);
// bitmask -> 剩余未推箱子 ID 列表 (排除 current_box)
int v30_obstacle_ids_for_mask(int n, int delivered_mask, int current_box,
                              int* out, int max_out);

// ----- 爆炸 (跟当前 BOMB_BLAST_RADIUS=0 一致, 仅中心 1 格) -----
// 返回爆炸影响的内墙列表
int v30_explosion_removed_walls(const char grid[V30_MAX_ROWS][V30_MAX_COLS],
                                 int rows, int cols,
                                 point center, point* out_removed, int max_out);
// 复制 grid + 把爆炸影响内墙变空
void v30_apply_explosion(const char in[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                          point center, char out[V30_MAX_ROWS][V30_MAX_COLS]);

// ----- bomb_table (新写, ahead.cpp 散在 chooseBombForBox) -----
// 对每面内部可炸墙: 清墙 -> 新建节点 n0 -> 找四邻 -> 建边 -> 记录 delta
int v30_build_bomb_table(V30BombTable* table,
                          const char grid[V30_MAX_ROWS][V30_MAX_COLS],
                          int rows, int cols);

// ----- 桥接炸弹 -----
// 在 movement_grid 上从 bomb_start 出发沿 out_edges BFS,
// 找所有能推到 (car 站位合法 + 推得动) 的内墙
int v30_pushable_walls_for_bomb(
    const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
    const char movement_grid[V30_MAX_ROWS][V30_MAX_COLS],
    point bomb_start, point* out_walls, int max_out);
// 评分排序: direct > score > removed_walls 少 > bomb_id 小
int v30_better_bomb_choice(const V30BombChoice* a, const V30BombChoice* b);
// 对单个 box 找最佳桥接炸弹 (直接桥接 / 扩 S_box / 扩 S_target 3 段启发式)
V30BombChoice v30_choose_bomb_for_box(const V30Problem* p,
                                       int delivered_mask, int box_id,
                                       const int* unused_bombs, int unused_count);

// ----- 多箱 -----
// 单 box 推箱: buildGraph(others 当墙 + unused bombs 当墙) -> BFS box->goal
V30StepPlan v30_solve_step(const V30Problem* p, int delivered_mask, int box_id,
                            const int* blocking_bombs, int blocking_count);
// n! 排列 bitmask DP 找总距离最短的推箱顺序
V30MultiPlan v30_solve_multi_box(const V30Problem* p,
                                  const int* blocking_bombs, int blocking_count);

// ----- 状态空间搜索 -----
// DFS 状态空间搜索: 推 + 炸 + dead_states/rejected_actions 剪枝
V30FullPlan v30_solve_with_bombs(const V30Problem* p);

// ----- 包装 (sdbg/接入点用) -----
// 入口: 接 sdbg 地图字符串 -> 内部解析 -> 跑 v30 -> 输出 plan + 调试日志
// 返回: 0 = 成功, <0 = 错误码
// log_out: 调试日志 (sdbg 通过串口打印), V30_MAX_LOG_LEN 上限
int v30_run_on_map(const char* map_text, V30FullPlan* out_plan,
                    char log_out[V30_MAX_LOG_LEN]);

// dump V30Graph 到 log_out (sdbg_graph 调试用)
int v30_dump_graph(const V30Graph* g, char log_out[V30_MAX_LOG_LEN]);
// dump V30BombTable 到 log_out (sdbg_bomtable 调试用)
int v30_dump_bomb_table(const V30BombTable* table, char log_out[V30_MAX_LOG_LEN]);

#endif /* V30_ENABLED */

#endif /* _SEMANTIC_SOLVER_V30_PORT_H_ */

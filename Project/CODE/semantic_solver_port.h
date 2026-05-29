#pragma once

// 校准开关：设置为 1 启用 Phase 0（首点观察） 视觉校准，0 则跳过校准直接使用里程计位置
#define ENABLE_PHASE0_CALIBRATION 0

// （运行时被 SWITCH4 拨码开关覆盖）
//自动执行开关：设置为 1 启用接收地图后自动执行任务，0 则等待手动调试指令
#define ENABLE_AUTO_SOLVE 1

// 全自动连续发车次数限制：0=不限次数，>0=限制最大发车次数
#define MAX_AUTO_RUN_LIMIT 2

// 按键单步调试开关（运行时被 SWITCH4 拨码开关覆盖）：
// 1 = 启用“按键5发车拿图 / 按键4启动 Phase0 / 按键3继续下一断点”
// 0 = 关闭按键单步调试，求解器不在断点处暂停
#define ENABLE_BUTTON_STEP_DEBUG 1

// Phase 1 观察提前跳过：
// 1. 不再依赖连续 ID/最小未使用槽位；允许本局实际参与的 ID 集合是稀疏的。
// 2. 仅当“已观测箱/目的地槽位集合做闭包后”已唯一覆盖本局总配对数时，
//    才允许为最后 1 个未观测箱子/目的地合成 real_id，或同时补最后 1 对。
// 3. 若闭包仍不能唯一确定本局参与槽位集合，则继续逐点观察，不做自动补全。
// 前提：box_count == target_count 且固定槽位一一配对（A<->0, B<->1, ...）
// 0 = 原行为（逐点观察至全部 verified）
// 1 = 启用提前跳过（默认，可节省最后 1~2 个观察点）
#define ENABLE_SEMANTIC_OBSERVE_SKIP   1

// Phase 1 单目标识别失败（超时/坏 ID）后允许的最大重试次数。
// 达到上限后不再继续重试该目标；若剩余目标也无法通过闭包唯一补全收敛，
// 则明确报错退出，避免无限重试或把失败目标伪装成 verified。
#define SEMANTIC_OBSERVE_MAX_RETRIES   3

// --- 返回发车区配置 ---
#define ENABLE_RETURN_OBSTACLE_AVOID  0   // 0=不考虑障碍直接返回(默认), 1=BFS路径规划绕障返回

// 返航复检补偿开关：
// 0 = 一段式返航：视觉引导直达 dock 目标后直接进入 handoff，不再发 REMAP 做 NOMAP 复检，
//     也不再因 OpenART 返回有地图而沿 +1.0 G0 方向补偿位移（避免把已在发车区的小车
//     再推出发车区）。默认推荐 0。
// 1 = 旧两段式：到达 dock 后额外做 NOMAP 复检，如仍有地图则最多补偿
//     RETURN_RECHECK_MAX_COMPENSATIONS 次（每次目标 +1.0 G0）。
#define ENABLE_RETURN_RECHECK_COMPENSATION 0

// 返航终点策略：
// 1 = 返回原出发区（使用发车前录制的 ABS 实测坐标，默认）
// 0 = 返回最近发车区（从 LEFT/RIGHT 中选距离当前位置更近的）
#define RETURN_TO_ORIGINAL_ZONE 0

// 串口调试输出精简开关：
// 0 = 完整输出（默认，行为不变）
// 1 = 极简输出（仅保留错误/警告/关键结果，sdbg_step/sdbg_auto 逐帧地图原封保留）
#define SDBG_MINIMAL_OUTPUT 1

// 发车区返航锚点网格坐标 (row, col)，0-based
// 用户给出的中心目标为 1-based：右发车区(6.5,15.5)，左发车区(6.5,0.5)
// 这里保留对应整数锚点，最终中心点由下方 G0 浮点偏移叠加得到
#define RETURN_TARGET_RIGHT_ROW  6
#define RETURN_TARGET_RIGHT_COL  14
#define RETURN_TARGET_LEFT_ROW   5
#define RETURN_TARGET_LEFT_COL   1

// 返回发车区浮点视觉终点偏移（相对所选整数锚点，单位：G0 网格）
// 规划层仍使用上面的整数锚点；执行层最终目标 = anchor + offset。
#define RETURN_DOCK_RIGHT_ROW_OFFSET_G0  (0.5f)
#define RETURN_DOCK_RIGHT_COL_OFFSET_G0  (0.5f)
#define RETURN_DOCK_LEFT_ROW_OFFSET_G0   (0.5f)
#define RETURN_DOCK_LEFT_COL_OFFSET_G0   (-0.5f)

// --- 碰撞距离补偿：四种移动类型独立可调 ---
// Type A: 观察阶段(首点+逐点) — 小车格子中心与目标箱子格子中心距 >=25cm
#define OBSERVE_COLLISION_MARGIN_GRID              (0.25f)
// Type B: 推箱到位前(未送达) — 自然推箱，无额外补偿，保持标准 1 格(20cm)中心距
#define PUSH_NORMAL_COLLISION_MARGIN_GRID          (0.0f)
// Type C Segment 1: 绕箱离开段 — 侧向绕行段多退 5cm，确保逼近箱子时保持安全距离
#define REPOSITION_LEAVE_COLLISION_MARGIN_GRID     (0.3f)
// Type D: 推箱送达目的地 — 反向压入 5cm，中心距 <=15cm 确保箱子完全推入目标
#define PUSH_DELIVER_COLLISION_MARGIN_GRID         (-0.25f)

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
extern "C" void semantic_solve_openmv_path_wifi(const char* map_16x12);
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

    bool dry_run;    // dry-run mode: skip all hardware interaction, keep planning logic
    bool debug_stats; // sdbg 专用：打印 subtask iters/max_open 统计到串口；默认 false 不加负担

    SemanticSolver(const char* map_str);
    ~SemanticSolver();
    
    void parse_map(const char* map_str);
    void infer_mapping();
    void print_grid() const;
    void draw_grid_lcd() const; // LCD drawing
    void solve();
    void set_path_capture(SimpleVector<point>* capture);
    void set_replay_capture(SolverReplayCaptureFn capture_fn, void* user_ctx);
    void notify_id(char id); // Callback for WiFi/UART
    void prepare_dry_run_identification(); // sdbg dry-run: simulate Phase 1 ID results
    bool simulate_phase0_observation();   // Phase 0 观察模拟（仅 SDBG dry_run 时执行）

private:
    mutable bool grid_drawn;

    // Helper methods
    bool is_wall(int r, int c) const;
    bool is_bomb(point p) const;
    point get_box_pos(char id) const;
    void set_box_pos(char id, point p);
    
    // Search
    SimpleVector<point> get_neighbors(point p);
    SimpleVector<point> bfs_path(point start, point end, const SimpleVector<point>& obstacles);
    SimpleVector<point> reduce_path_turns(const SimpleVector<point>& path, const SimpleVector<point>& obstacles);
    bool validate_L_path(point from, point to, bool row_first, const SimpleVector<point>& obstacles);
    int heuristic(point a, point b);
    
    SimpleVector<point> astar_path_through_walls(point start, point end);
    
    // Task System
    enum class TaskType { TASK_BOX, TASK_BOMB };
    struct Task {
        TaskType type;
        char id;       
        point target;  
        int priority;  
        int cost;
        int benefit;
    };
    
    SimpleVector<Task> evaluate_tasks(const SimpleVector<char>& pending_tasks);
    int calculate_bomb_benefit(point wall_pos, point box_pos, point box_target);
    SimpleVector<point>* path_capture;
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
        point new_box_pos;
        SimpleVector<Action> path;
        point new_player_pos;
    };
    
    SubtaskResult solve_subtask(char box_char, point target_pos_override = point(-1, -1));
    SubtaskResult solve_subtask_by_pos(point start_pos, point target_pos);
    
    struct BufferResult {
        bool success;
        char box_char;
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
              synthetic_box_real_id(0),
              synthetic_target_real_id(0),
              path(0) {}
    };
    
    bool execute_bomb_task(point target_wall);
    bool execute_plan_step_by_step(const SimpleVector<Action>& plan, float final_offset_x = 0.0f, float final_offset_y = 0.0f);
    
    // Helpers
    bool is_occupied(point p) const;
    bool is_dead_end(point p);
    SimpleVector<point> bfs_path_ignore_boxes(point start, point end);
    SimpleVector<point> get_walls_in_path(const SimpleVector<point>& path);
    int get_path_cost(point start, point end);
    void build_identification_obstacles(SimpleVector<point>& obstacles);
    bool find_best_observation_path(point current_pos, point target_pos,
                                    const SimpleVector<point>& obstacles,
                                    point* best_neighbor,
                                    SimpleVector<point>* best_path,
                                    int* best_cost);
    bool collect_verified_semantic_slot_counts(int box_slot_count[10],
                                               int target_slot_count[10]) const;
    bool infer_closure_unique_semantic_slots(bool infer_box_slot,
                                             bool infer_target_slot,
                                             int* inferred_box_idx,
                                             int* inferred_target_idx) const;
    int semantic_observation_retry_penalty(bool is_box, int index) const;
    bool semantic_observation_retry_exhausted(bool is_box, int index) const;
    void mark_semantic_observation_success(bool is_box, int index, char real_id);
    void mark_semantic_observation_failure(bool is_box, int index);
    bool plan_next_semantic_observation(ObservationPlan* plan);
    char get_dry_run_observed_id(const ObservationPlan& plan) const;
    bool execute_observation_turn(point target_pos, const char* pause_reason);
    
    // Pure Pursuit & Smoothing
    struct PathOffset {
        int waypoint_index;
        float offset_x_cm;
        float offset_y_cm;
    };
#if PP_ENABLED
    SimpleVector<PathPoint> generate_smoothed_path(const SimpleVector<point>& grid_path,
                                                   const PathOffset* offsets = RT_NULL,
                                                   int offset_count = 0);
    bool execute_pure_pursuit_plan(const SimpleVector<Action>& raw_plan, float final_offset_x = 0.0f, float final_offset_y = 0.0f);
#endif /* PP_ENABLED */
    
    // Mobility Analysis
    void compute_reachable(point start, bool visited[32][32]);
    int count_pushable_moves_for_box(char box_id);
    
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
    void reset_pose_sync_state();
    bool handle_pose_sync_after_motion(point& player_pos, point expected_pos, const char* stage_tag,
                                          float sync_offset_x = 0.0f, float sync_offset_y = 0.0f);
    
    // Dead Loop Prevention
    char last_buffer_id = 0;
    point last_buffer_from = point(-1, -1);
    
    // =========================================================================
    // Classic Solver (game_mode == 0) — Independent solve path
    // =========================================================================
    static const int CLASSIC_INF_COST = 999999;

    // Travel penalty: multiplier on initial walk steps (player→push position)
    // before the first push in a subtask.  Compensates for the Hungarian's
    // static-position bias by making distant boxes costlier, naturally
    // favouring nearby pushes and reducing cross-map backtracking.
    // 0 = off (original behaviour), 1 = double-count initial walks (recommended).
    static const int CLASSIC_TRAVEL_PENALTY_FACTOR = 1;

    // Target occupation tracking for Classic mode
    bool classic_target_occupied[MAX_TARGETS];
    
    // Classic Phase 2 entry point (梯度3 dispatcher)
    void classic_solve_phase2();
    
    // 梯度1: Greedy assignment with replanning
    bool classic_solve_greedy();
    
    // 梯度2: Joint IDA* for N<=3 boxes
    // [DEAD CODE 2026-05] classic_solve_phase2() 已统一走 greedy，IDA* 入口不再被调用。
    // 保留函数声明在 #if 0 围栏内，以便未来需要重启梯度分派时整体恢复。
#if 0  /* Classic IDA* — fenced dead code (kept for potential rollback) */
    bool classic_joint_ida_star();
#endif
    
    // Cost computation
    int classic_compute_real_cost(int box_idx, int target_idx);
    void classic_build_cost_matrix(int* cost, int* box_indices, int nb, int* target_indices, int nt);
    
    // Hungarian algorithm (min-cost assignment, O(n^3))
    void classic_hungarian(const int* cost, int n, int* assignment);
    
    // Check if pos is an unoccupied target; returns target index or -1
    int classic_find_free_target_at(point pos) const;
    
    // Deadlock detection for Classic mode
    bool classic_is_simple_deadlock(point box_pos) const;

    // IDA* recursive depth-first search helper
    // Returns: -1 = solution found, 0 = exhausted, >0 = next threshold
    // [DEAD CODE 2026-05] 与上面 classic_joint_ida_star 一起围起来；ClassicIDAState
    // 的完整定义同步在 .cpp 的 #if 0 内。
#if 0  /* Classic IDA* — fenced dead code (kept for potential rollback) */
    struct ClassicIDAState;
    int classic_ida_dfs(ClassicIDAState& state, int g, int threshold,
                        SimpleVector<Action>& path, int max_depth, int* iterations);
#endif
    
    // BFS reachability check (no path needed, just true/false)
    bool classic_bfs_reachable(point start, point end, const point* obstacles, int n_obs) const;

    // Status Reporting
    char last_action_status[64];
};

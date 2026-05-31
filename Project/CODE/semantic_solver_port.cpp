#include "semantic_solver_port.h"
#include "buzzer.h"
#include "fault_monitor.h"
#include "serial_uart.h"

extern "C" {
    #include "zf_gpio.h"
}

#include "My_all_headfile.h" // Replaces common.h, rtthread.h etc.
#include "maps.h" // Pre-defined maps
#include "WIFI_SPI.h"

// extern "C" void set_current_position_from_grid(int row, int col); // Defined in motion_model.h with extern "C"
extern "C" void wifi_spi_send_map(const char* map_data);

extern "C" {
    extern float AngleSetpoint;     // From motion_model.c
    extern float current_angle;     // 物理IMU航向（度），来自 motion_model.c
    extern float g_target_board_offset_deg; // 标识牌安装偏移（度），来自 motion_model.c
    extern uint8 SysAnglePID_flag;  // From motion_model.c
    extern void set_position_integration(uint8_t enable); // From motion_model.c
    extern volatile float g_start_zone_recorded_heading_deg;
    extern volatile uint8_t g_start_zone_recorded_heading_valid;
    extern void calibrate_position_with_openart(int target_row, int target_col);
    extern void imu_heading_default_set_deg(float heading_deg);
    
    // OpenART Communication
    extern void openmv_request_object_identification(void);
    extern void openmv_request_digit_identification(void);
    extern void openmv_cancel_object_identification_request(void);
    extern void openmv_cancel_digit_identification_request(void);
    extern void openmv_identification_flow_reset(void);
    
    extern void openmv_send_remap(void);
    extern void openmv_request_map(void);
    extern volatile bool openmv_map_ready;
    extern char openmv_map_buf[];
    extern void trigger_leave_start_zone(void);
}

// 全局自动发车计数，供 serial_uart.c 根据发车次数选择不同的移出距离
int g_auto_run_count = 0;
int g_last_return_zone_is_right = 0;

// LCD Colors (RGB565)
const uint16_t COL_BLACK   = RGB565_BLACK;
const uint16_t COL_GRAY    = RGB565_GRAY;
const uint16_t COL_YELLOW  = RGB565_YELLOW;
const uint16_t COL_RED     = RGB565_RED;
const uint16_t COL_CYAN    = RGB565_CYAN;
const uint16_t COL_PURPLE  = RGB565_PURPLE;
const uint16_t COL_WHITE   = RGB565_WHITE;
const uint16_t COL_PINK    = RGB565_PINK;
// ----------------------------------------------------------------------------
// SDRAM Heap Initialization
// ----------------------------------------------------------------------------
extern int Image$$ER_m_ram_text$$ZI$$Limit;
#define SDRAM_HEAP_BEGIN    (&Image$$ER_m_ram_text$$ZI$$Limit)
#define SDRAM_HEAP_END      (0x81E00000u) // Start of NonCacheable section

struct rt_memheap sdram_heap;

extern "C" {
    void* solver_malloc(size_t size) {
        return rt_memheap_alloc(&sdram_heap, size);
    }

    void solver_free(void* ptr) {
        rt_memheap_free(ptr);
    }
}

typedef enum {
    SOLVER_POSE_SYNC_NO_CHANGE = 0,
    SOLVER_POSE_SYNC_SOFT_SYNC = 1,
    SOLVER_POSE_SYNC_DESYNC = 2,
    SOLVER_POSE_SYNC_WAIT_RELOCALIZE = 3
} SolverPoseSyncStatus;

static void append_global_measurement_status(char *buf, size_t buf_size);
static SolverPoseSyncStatus sync_solver_position_from_observer(point& player_pos, int max_rows, int max_cols);
static bool turn_to_face_static(point player_pos, point target_pos);

static int sdram_heap_init(void)
{
    // SDRAM_HEAP_BEGIN is derived from Image$$ER_m_ram_text$$ZI$$Limit
    // This symbol points to the end of ZI section in ER_m_ram_text region.
    // In scatter file:
    // ER_m_ram_text m_ram_text_start m_ram_text_size { ... }
    // m_ram_text_start = 0x80000400
    // m_ram_text_size  = 0x01DFDC00  => End ~ 0x81E00000
    // SDRAM_ncache starts at 0x81E00000 (m_ncache_start)
    
    // We need to ensure [SDRAM_HEAP_BEGIN, SDRAM_HEAP_END] does not overlap with 
    // m_ncache region or any other used region.
    
    rt_uint32_t begin_addr = (rt_uint32_t)SDRAM_HEAP_BEGIN;
    rt_uint32_t end_addr = (rt_uint32_t)SDRAM_HEAP_END;
    
    // Align begin_addr to 4 bytes
    begin_addr = (begin_addr + 3) & ~3;
    
    // Check for validity
    if (begin_addr >= end_addr) {
        rt_kprintf("Error: SDRAM Heap empty or invalid range: 0x%08X - 0x%08X\n", begin_addr, end_addr);
        return -1;
    }
    
    // Check if end_addr overlaps with NonCacheable section (0x81E00000)
    // Actually SDRAM_HEAP_END is defined as 0x81E00000, which is the start of NonCacheable.
    // So [begin, end) is safe as long as NonCacheable starts at or after 0x81E00000.
    
    // Safety check for alignment requirements of rt_memheap
    // rt_memheap uses struct rt_memheap_item which has 4 pointers and 1 uint32.
    // Usually aligned to 4 or 8 bytes.
    // Let's ensure begin_addr is aligned to RT_ALIGN_SIZE (usually 4 or 8)
    #define RT_ALIGN_SIZE 4
    begin_addr = (begin_addr + RT_ALIGN_SIZE - 1) & ~(RT_ALIGN_SIZE - 1);
    
    // Ensure size is also aligned, otherwise available_size calculation in rt_memheap_init might be off
    // or end up creating a tail block that is too small or misaligned.
    rt_uint32_t size = end_addr - begin_addr;
    size = size & ~(RT_ALIGN_SIZE - 1);
    
    rt_memheap_init(&sdram_heap, "sdram", (void*)begin_addr, size);
    rt_kprintf("SDRAM Heap Initialized: 0x%08X - 0x%08X (Size: %d)\n", begin_addr, begin_addr + size, size);
    return 0;
}
INIT_APP_EXPORT(sdram_heap_init);

// 将地图数据放在 SDRAM 中
// AT_SDRAM_SECTION(static char map_buffer[4096]); 
static char* map_buffer = NULL;
// 保护 openmv_path_busy 和 openmv_map_cache 等 main 线程与求解线程间共享变量，防止竞态条件
static rt_mutex_t openmv_path_mutex = RT_NULL;

static int openmv_path_mutex_init(void)
{
    openmv_path_mutex = rt_mutex_create("omv_path", RT_IPC_FLAG_PRIO);
    if (openmv_path_mutex == RT_NULL) {
        rt_kprintf("[openmv] ERROR: failed to create openmv_path_mutex\n");
    }
    return 0;
}
INIT_APP_EXPORT(openmv_path_mutex_init);

// ----------------------------------------------------------------------------
// Solver Implementation
// ----------------------------------------------------------------------------

// Redirect PRINT_MSG to solver_log to prevent screen flicker
// Note: This macro expects to be used inside SemanticSolver methods where 'this' is available.
// For static functions, we must use rt_kprintf directly.
#define PRINT_MSG(...) solver_log(__VA_ARGS__)
#if SDBG_MINIMAL_OUTPUT
#define SDBG_LOG(...)
#else
#define SDBG_LOG(...) rt_kprintf(__VA_ARGS__)
#endif


static void clear_screen() {
    // Just move cursor home, do NOT clear screen (avoid flicker/wipe)
    rt_kprintf("\033[1;1H");
}

static void my_sleep_ms(int ms) {
    rt_thread_mdelay(ms);
}
static volatile bool openmv_path_busy = false;
static char openmv_map_cache[256];
static void openmv_show_path_on_lcd(const SimpleVector<point>& path);
static volatile int g_demo_enabled = 1;
static int g_game_mode = 1; // 0=Classic, 1=Semantic, 2=Bomb(等价Semantic,炸弹数据驱动). 默认 Semantic，Phase 0 观察覆盖
extern "C" int g_classic_error_code = 0;  // Classic 模式错误码 (CLS_ERR_*)，main.c LINE14 显示


static void set_move_failure_status(char *status_buf, size_t status_buf_size, MoveResult result)
{
    rt_snprintf(status_buf, status_buf_size, "Move failed: %s", move_result_name(result));
}

typedef enum {
    PUSH_REPOSITION_PATH_NONE = 0,
    PUSH_REPOSITION_PATH_ALREADY_AT_PUSH_POS,
    PUSH_REPOSITION_PATH_NO_MOVE_PATH,
    PUSH_REPOSITION_PATH_SAME_AXIS_DIRECT,
    PUSH_REPOSITION_PATH_NO_LATERAL_REPOSITION,
    PUSH_REPOSITION_PATH_LATERAL_DETOUR
} PushRepositionPathKind;

typedef struct {
    PushRepositionPathKind kind;
    int move_begin_index;
    int move_end_index;
    int compensation_move_index;
    point player_before_move;
    point player_before_push;
    point box_pos;
    point push_pos;
    point compensation_move_target;
    point compensation_move_dir;
    int final_segment_start;
} PushRepositionPathAnalysis;

static int point_manhattan_len(point p)
{
    int ax = (p.x >= 0) ? p.x : -p.x;
    int ay = (p.y >= 0) ? p.y : -p.y;
    return ax + ay;
}

static point normalize_axis_step(point from, point to)
{
    int dx = (int)to.x - (int)from.x;
    int dy = (int)to.y - (int)from.y;
    if (dx > 0) return point(1, 0);
    if (dx < 0) return point(-1, 0);
    if (dy > 0) return point(0, 1);
    if (dy < 0) return point(0, -1);
    return point(0, 0);
}

static point player_position_before_action(const SimpleVector<Action>& plan, point initial_player, int action_index)
{
    point player_pos = initial_player;
    for (int i = 0; i < action_index && i < plan.size; ++i) {
        if (plan[i].type == ActionType::MOVE) {
            player_pos = plan[i].pos;
        } else if (plan[i].type == ActionType::PUSH || plan[i].type == ActionType::EXPLODE) {
            player_pos = plan[i].player_to;
        }
    }
    return player_pos;
}

static point move_step_dir(const SimpleVector<Action>& plan, int move_begin_index, int move_index, point player_before_move)
{
    if (move_index < move_begin_index || move_index < 0 || move_index >= plan.size) {
        return point(0, 0);
    }
    point prev_pos = (move_index == move_begin_index) ? player_before_move : plan[move_index - 1].pos;
    return normalize_axis_step(prev_pos, plan[move_index].pos);
}

static bool classify_box_side(point box_pos, point sample_pos, point* side_dir)
{
    if (side_dir == RT_NULL) {
        return false;
    }
    if (sample_pos.x == box_pos.x && sample_pos.y != box_pos.y) {
        *side_dir = point(0, (sample_pos.y > box_pos.y) ? 1 : -1);
        return true;
    }
    if (sample_pos.y == box_pos.y && sample_pos.x != box_pos.x) {
        *side_dir = point((sample_pos.x > box_pos.x) ? 1 : -1, 0);
        return true;
    }
    *side_dir = point(0, 0);
    return false;
}

static const char* push_reposition_path_kind_name(PushRepositionPathKind kind)
{
    switch (kind) {
    case PUSH_REPOSITION_PATH_ALREADY_AT_PUSH_POS: return "already_at_push_pos";
    case PUSH_REPOSITION_PATH_NO_MOVE_PATH: return "no_move_path";
    case PUSH_REPOSITION_PATH_SAME_AXIS_DIRECT: return "same_axis_direct";
    case PUSH_REPOSITION_PATH_NO_LATERAL_REPOSITION: return "no_lateral_reposition";
    case PUSH_REPOSITION_PATH_LATERAL_DETOUR: return "lateral_detour";
    case PUSH_REPOSITION_PATH_NONE:
    default:
        return "none";
    }
}

static PushRepositionPathAnalysis analyze_push_reposition_path(
    const SimpleVector<Action>& plan, point initial_player, int push_index)
{
    PushRepositionPathAnalysis analysis = {};
    analysis.kind = PUSH_REPOSITION_PATH_NONE;
    analysis.move_begin_index = -1;
    analysis.move_end_index = -1;
    analysis.compensation_move_index = -1;
    analysis.player_before_move = initial_player;
    analysis.player_before_push = initial_player;
    analysis.box_pos = point(-1, -1);
    analysis.push_pos = point(-1, -1);
    analysis.compensation_move_target = point(-1, -1);
    analysis.compensation_move_dir = point(0, 0);
    analysis.final_segment_start = -1;

    if (push_index < 0 || push_index >= plan.size) {
        return analysis;
    }

    const Action& push_action = plan[push_index];
    if (push_action.type != ActionType::PUSH) {
        return analysis;
    }

    const point box_pos = push_action.player_to;
    const point push_dir = normalize_axis_step(box_pos, push_action.pos);
    if (point_manhattan_len(push_dir) != 1) {
        analysis.kind = PUSH_REPOSITION_PATH_NO_MOVE_PATH;
        return analysis;
    }

    const point push_pos((int8_t)(box_pos.x - push_dir.x), (int8_t)(box_pos.y - push_dir.y));
    int move_begin_index = push_index;
    while (move_begin_index > 0 && plan[move_begin_index - 1].type == ActionType::MOVE) {
        --move_begin_index;
    }

    point player_before_move = player_position_before_action(plan, initial_player, move_begin_index);
    point player_before_push = player_position_before_action(plan, initial_player, push_index);

    analysis.move_begin_index = move_begin_index;
    analysis.move_end_index = push_index - 1;
    analysis.player_before_move = player_before_move;
    analysis.player_before_push = player_before_push;
    analysis.box_pos = box_pos;
    analysis.push_pos = push_pos;

    if (player_before_push != push_pos) {
        analysis.kind = PUSH_REPOSITION_PATH_NO_MOVE_PATH;
        return analysis;
    }

    if (move_begin_index == push_index) {
        analysis.kind = PUSH_REPOSITION_PATH_ALREADY_AT_PUSH_POS;
        return analysis;
    }

    int final_move_index = push_index - 1;
    point final_dir = move_step_dir(plan, move_begin_index, final_move_index, player_before_move);
    if (point_manhattan_len(final_dir) != 1) {
        analysis.kind = PUSH_REPOSITION_PATH_NO_LATERAL_REPOSITION;
        return analysis;
    }

    int final_segment_start = final_move_index;
    while (final_segment_start > move_begin_index &&
           move_step_dir(plan, move_begin_index, final_segment_start - 1, player_before_move) == final_dir) {
        --final_segment_start;
    }

    point start_side(0, 0);
    point push_side(0, 0);
    bool has_start_side = classify_box_side(box_pos, player_before_move, &start_side);
    bool has_push_side = classify_box_side(box_pos, push_pos, &push_side);
    if (!has_start_side || !has_push_side) {
        analysis.kind = PUSH_REPOSITION_PATH_NO_LATERAL_REPOSITION;
        return analysis;
    }

    if (final_segment_start <= move_begin_index) {
        analysis.kind = (start_side == push_side)
                        ? PUSH_REPOSITION_PATH_SAME_AXIS_DIRECT
                        : PUSH_REPOSITION_PATH_NO_LATERAL_REPOSITION;
        return analysis;
    }

    if (start_side == push_side) {
        analysis.kind = PUSH_REPOSITION_PATH_NO_LATERAL_REPOSITION;
        return analysis;
    }

    analysis.kind = PUSH_REPOSITION_PATH_LATERAL_DETOUR;
    analysis.compensation_move_index = final_segment_start - 1;
    analysis.compensation_move_target = plan[analysis.compensation_move_index].pos;
    analysis.compensation_move_dir = move_step_dir(plan,
                                                   move_begin_index,
                                                   analysis.compensation_move_index,
                                                   player_before_move);
    analysis.final_segment_start = final_segment_start;
    return analysis;
}

static bool push_action_reaches_target(const Action& action, const TargetEntry* targets, int target_count)
{
    if (action.type != ActionType::PUSH) {
        return false;
    }
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].pos == action.pos) {
            return true;
        }
    }
    return false;
}

static bool get_push_target_approach_margin_offset(const Action& action,
                                                   const TargetEntry* targets,
                                                   int target_count,
                                                   float* row_offset_grid,
                                                   float* col_offset_grid)
{
    if (row_offset_grid == RT_NULL || col_offset_grid == RT_NULL) {
        return false;
    }
    *row_offset_grid = 0.0f;
    *col_offset_grid = 0.0f;
    if (PUSH_DELIVER_COLLISION_MARGIN_GRID == 0.0f ||
        !push_action_reaches_target(action, targets, target_count)) {
        return false;
    }

    point push_dir = normalize_axis_step(action.player_to, action.pos);
    if (point_manhattan_len(push_dir) != 1) {
        return false;
    }

    point approach_dir((int8_t)(-push_dir.x), (int8_t)(-push_dir.y));
    *row_offset_grid = (float)approach_dir.x * PUSH_DELIVER_COLLISION_MARGIN_GRID;
    *col_offset_grid = (float)approach_dir.y * PUSH_DELIVER_COLLISION_MARGIN_GRID;
    return true;
}

static bool get_move_reposition_margin_offset(const SimpleVector<Action>& plan,
                                              point initial_player,
                                              int move_index,
                                              float* row_offset_grid,
                                              float* col_offset_grid,
                                              PushRepositionPathAnalysis* out_analysis)
{
    if (row_offset_grid == RT_NULL || col_offset_grid == RT_NULL) {
        return false;
    }
    *row_offset_grid = 0.0f;
    *col_offset_grid = 0.0f;
    if (out_analysis != RT_NULL) {
        *out_analysis = PushRepositionPathAnalysis();
    }
    if (REPOSITION_LEAVE_COLLISION_MARGIN_GRID <= 0.0f ||
        move_index < 0 || move_index >= plan.size ||
        plan[move_index].type != ActionType::MOVE) {
        return false;
    }

    int push_index = move_index + 1;
    while (push_index < plan.size && plan[push_index].type == ActionType::MOVE) {
        ++push_index;
    }
    if (push_index >= plan.size || plan[push_index].type != ActionType::PUSH) {
        return false;
    }

    PushRepositionPathAnalysis analysis = analyze_push_reposition_path(plan, initial_player, push_index);
    if (out_analysis != RT_NULL) {
        *out_analysis = analysis;
    }
    if (analysis.kind != PUSH_REPOSITION_PATH_LATERAL_DETOUR) {
        return false;
    }
    // Segment 2 (final approach): no compensation
    if (move_index >= analysis.final_segment_start) {
        return false;
    }
    point step_dir = move_step_dir(plan, analysis.move_begin_index, move_index, analysis.player_before_move);
    if (point_manhattan_len(step_dir) != 1) {
        return false;
    }

    *row_offset_grid = (float)step_dir.x * REPOSITION_LEAVE_COLLISION_MARGIN_GRID;
    *col_offset_grid = (float)step_dir.y * REPOSITION_LEAVE_COLLISION_MARGIN_GRID;
    return true;
}

typedef enum {
    SEMANTIC_MANUAL_STATE_IDLE = 0,
    SEMANTIC_MANUAL_STATE_WAIT_MAP,
    SEMANTIC_MANUAL_STATE_MAP_READY,
    SEMANTIC_MANUAL_STATE_RUNNING,
    SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
    SEMANTIC_MANUAL_STATE_PAUSED_TURN,
    SEMANTIC_MANUAL_STATE_PAUSED_STEP,
    SEMANTIC_MANUAL_STATE_FINISHED,
    SEMANTIC_MANUAL_STATE_DENIED,
    SEMANTIC_MANUAL_STATE_ERROR
} SemanticManualState;

typedef enum {
    SEMANTIC_MANUAL_PAUSE_NONE = 0,
    SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE,
    SEMANTIC_MANUAL_PAUSE_STEPWISE
} SemanticManualPauseMode;

static volatile int g_manual_debug_enabled = ENABLE_BUTTON_STEP_DEBUG;
static volatile int g_auto_solve_enabled = ENABLE_AUTO_SOLVE;
static volatile SemanticManualState g_manual_debug_state = SEMANTIC_MANUAL_STATE_IDLE;
static volatile SemanticManualPauseMode g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
static volatile int g_manual_waiting_visual_segment = 0;
static volatile int g_manual_launch_ready = 0;
static rt_sem_t g_manual_solver_sem = RT_NULL;
static char g_manual_hint[64] = {0};
static const uint32_t OPENMV_SOLVER_REENTRY_WAIT_TIMEOUT_MS = 1500u;
static const uint32_t OPENMV_SOLVER_REENTRY_WAIT_STEP_MS = 20u;
static const uint32_t RETURN_RECHECK_WAIT_STEP_MS = 20u;
static const uint32_t RETURN_RECHECK_SINGLE_TIMEOUT_MS = 1800u;
static const int RETURN_RECHECK_MAX_COMPENSATIONS = 3;
// 手动 KEY4 进入 Phase0 时，允许仅首轮跳过 solve() 开头的位置校验，避免在第一步动作前阻塞。
// 这是 one-shot 标志：solve() 消费后立即清零，不影响自动流程和后续位姿同步/校验。


static const char* semantic_manual_state_name_from_value(SemanticManualState state)
{
    switch (state) {
    case SEMANTIC_MANUAL_STATE_IDLE: return "IDLE";
    case SEMANTIC_MANUAL_STATE_WAIT_MAP: return "WAIT_MAP";
    case SEMANTIC_MANUAL_STATE_MAP_READY: return "MAP_READY";
    case SEMANTIC_MANUAL_STATE_RUNNING: return "RUNNING";
    case SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE: return "PHASE0_READY";
    case SEMANTIC_MANUAL_STATE_PAUSED_TURN: return "TURN_READY";
    case SEMANTIC_MANUAL_STATE_PAUSED_STEP: return "STEP_READY";
    case SEMANTIC_MANUAL_STATE_FINISHED: return "FINISHED";
    case SEMANTIC_MANUAL_STATE_DENIED: return "DENIED";
    case SEMANTIC_MANUAL_STATE_ERROR: return "ERROR";
    default: return "UNKNOWN";
    }
}

static void semantic_manual_set_state(SemanticManualState state, const char* reason)
{
    g_manual_debug_state = state;
    if (state != SEMANTIC_MANUAL_STATE_PAUSED_STEP &&
        state != SEMANTIC_MANUAL_STATE_PAUSED_TURN &&
        state != SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE &&
        state != SEMANTIC_MANUAL_STATE_DENIED &&
        state != SEMANTIC_MANUAL_STATE_ERROR) {
        g_manual_hint[0] = '\0';
    }
    if (state != SEMANTIC_MANUAL_STATE_PAUSED_STEP) {
        g_manual_waiting_visual_segment = 0;
    }
    if (reason && reason[0] != '\0') {
        SDBG_LOG("[MANUAL] State -> %s (%s)\n",
                   semantic_manual_state_name_from_value(state), reason);
    } else {
        SDBG_LOG("[MANUAL] State -> %s\n", semantic_manual_state_name_from_value(state));
    }
}

static void semantic_manual_format_grid_value(char *buf, size_t buf_size, float value)
{
    int scaled = (int)(fabsf(value) * 100.0f + 0.5f);

    if (buf == RT_NULL || buf_size == 0u) {
        return;
    }

    rt_snprintf(buf, buf_size, "%d.%02d", scaled / 100, scaled % 100);
}

static int semantic_manual_ensure_sem(void)
{
    if (g_manual_solver_sem != RT_NULL) {
        return 0;
    }

    g_manual_solver_sem = rt_sem_create("sem_dbg", 0, RT_IPC_FLAG_FIFO);
    if (g_manual_solver_sem == RT_NULL) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "create sem failed");
        return -1;
    }
    return 0;
}

static void semantic_manual_drain_sem(void)
{
    if (g_manual_solver_sem == RT_NULL) {
        return;
    }
    while (rt_sem_trytake(g_manual_solver_sem) == RT_EOK) {
    }
}

static bool semantic_manual_pause_here(SemanticManualState pause_state, const char* reason)
{
    if (!g_manual_debug_enabled) {
        return true;
    }
    if (semantic_manual_ensure_sem() != 0) {
        return false;
    }

    move_stop();
    semantic_manual_set_state(pause_state, reason);

    if (rt_sem_take(g_manual_solver_sem, RT_WAITING_FOREVER) != RT_EOK) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "sem wait failed");
        return false;
    }

    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_RUNNING, reason);
    return true;
}

static bool semantic_manual_pause_if_stepwise(SemanticManualState pause_state, const char* reason)
{
    if (!g_manual_debug_enabled || g_manual_pause_mode != SEMANTIC_MANUAL_PAUSE_STEPWISE) {
        return true;
    }
    g_manual_waiting_visual_segment = 0;
    return semantic_manual_pause_here(pause_state, reason);
}

static void semantic_manual_format_visual_segment_hint(char *buf,
                                                       size_t buf_size,
                                                       const VisualGuideSegmentStatus *status,
                                                       int allow_continue)
{
    if (buf == RT_NULL || buf_size == 0u) {
        return;
    }

    if (status == RT_NULL) {
        if (allow_continue) {
            rt_snprintf(buf, buf_size, "稳检完成 可续跑");
        } else {
            rt_snprintf(buf, buf_size, "稳检禁续 状态缺失");
        }
        return;
    }

    if (!status->valid) {
        if (allow_continue && status->can_continue &&
            status->review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
            rt_snprintf(buf, buf_size, "%d段无新ABS 放行续跑",
                        (int)status->completed_segments);
        } else {
            rt_snprintf(buf, buf_size, "%d段稳检 等新帧超时",
                        (int)status->completed_segments);
        }
        return;
    }

    {
        char dr_buf[12];
        char dc_buf[12];

        semantic_manual_format_grid_value(dr_buf, sizeof(dr_buf), status->remain_row_grid);
        semantic_manual_format_grid_value(dc_buf, sizeof(dc_buf), status->remain_col_grid);

        if (status->review_state == VISUAL_GUIDE_REVIEW_STALE_ABS) {
            rt_snprintf(buf, buf_size, "%d段稳检旧簇 等更新 dr%s dc%s",
                        (int)status->completed_segments,
                        dr_buf,
                        dc_buf);
        } else if (allow_continue) {
            rt_snprintf(buf, buf_size, "%d段稳检完 续%d dr%s dc%s",
                        (int)status->completed_segments,
                        (int)status->next_segment_index,
                        dr_buf,
                        dc_buf);
        } else {
            rt_snprintf(buf, buf_size, "%d段稳检禁续 dr%s dc%s",
                        (int)status->completed_segments,
                        dr_buf,
                        dc_buf);
        }
    }
}

static void semantic_manual_set_denied_state_if_needed(const char *reason)
{
    if (!g_manual_debug_enabled) {
        return;
    }

    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_DENIED, reason);
}

static int semantic_manual_is_denied_state(void)
{
    return g_manual_debug_state == SEMANTIC_MANUAL_STATE_DENIED ? 1 : 0;
}

static int semantic_move_result_allows_progress(MoveResult result)
{
    return (result == MOVE_RESULT_REACHED ||
            result == MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS) ? 1 : 0;
}

static bool semantic_axis_log_enabled(void);
static bool semantic_manual_consume_visual_segment_limits(int target_row, int target_col, MoveResult *result);
static bool semantic_manual_consume_visual_segment_limits_float(float target_row_1based,
                                                                float target_col_1based,
                                                                MoveResult *result);

static bool semantic_execute_visual_guided_float(float target_row_1based,
                                                 float target_col_1based,
                                                 uint8_t axis_lock_enable,
                                                 MoveResult *result)
{
    if (result == RT_NULL) {
        return false;
    }
    if (semantic_axis_log_enabled()) {
        SDBG_LOG("[VIS_GUIDE-AXIS] target=(%.2f,%.2f) axis_lock=%s\n",
                   (double)target_row_1based,
                   (double)target_col_1based,
                   axis_lock_enable ? "ON" : "OFF");
    }
    visual_guide_set_axis_lock_enabled(axis_lock_enable);
    *result = move_to_grid_visual_guided_float(target_row_1based, target_col_1based);
    if (!semantic_manual_consume_visual_segment_limits_float(target_row_1based,
                                                             target_col_1based,
                                                             result)) {
        if (semantic_axis_log_enabled()) {
            SDBG_LOG("[VIS_GUIDE-AXIS] interrupted target=(%.2f,%.2f) axis_lock=%s\n",
                       (double)target_row_1based,
                       (double)target_col_1based,
                       axis_lock_enable ? "ON" : "OFF");
        }
        visual_guide_set_axis_lock_enabled(0u);
        return false;
    }
    if (semantic_axis_log_enabled()) {
        SDBG_LOG("[VIS_GUIDE-AXIS] done target=(%.2f,%.2f) axis_lock=%s result=%s\n",
                   (double)target_row_1based,
                   (double)target_col_1based,
                   axis_lock_enable ? "ON" : "OFF",
                   move_result_name(*result));
    }
    visual_guide_set_axis_lock_enabled(0u);
    return true;
}

static bool semantic_manual_consume_visual_segment_limits(int target_row, int target_col, MoveResult *result)
{
    if (result == RT_NULL) {
        return false;
    }

    while (1) {
        if (*result == MOVE_RESULT_VISUAL_SEGMENT_LIMIT) {
            VisualGuideSegmentStatus status = {0};
            visual_guide_debug_get_status(&status);

            if (!g_manual_debug_enabled || g_manual_pause_mode != SEMANTIC_MANUAL_PAUSE_STEPWISE) {
                if (!status.valid &&
                    status.review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
                    SDBG_LOG("[VIS_GUIDE] auto continue without fresh ABS seg%d -> seg%d target=(%d,%d) seq=%u->%u\n",
                               (int)status.completed_segments,
                               (int)status.next_segment_index,
                               target_row, target_col,
                               (unsigned int)status.ref_seq,
                               (unsigned int)status.last_seq);
                } else {
                    SDBG_LOG("[VIS_GUIDE] auto continue seg%d -> seg%d target=(%d,%d)\n",
                               (int)status.completed_segments,
                               (int)status.next_segment_index,
                               target_row, target_col);
                }
                *result = move_to_grid_visual_guided(target_row, target_col);
                continue;
            }

            semantic_manual_format_visual_segment_hint(g_manual_hint, sizeof(g_manual_hint),
                                                       &status, 1);
            g_manual_waiting_visual_segment = 1;
            if (status.valid) {
                char abs_row_buf[12];
                char abs_col_buf[12];
                char dr_buf[12];
                char dc_buf[12];

                semantic_manual_format_grid_value(abs_row_buf, sizeof(abs_row_buf), status.sample_abs_row);
                semantic_manual_format_grid_value(abs_col_buf, sizeof(abs_col_buf), status.sample_abs_col);
                semantic_manual_format_grid_value(dr_buf, sizeof(dr_buf), status.remain_row_grid);
                semantic_manual_format_grid_value(dc_buf, sizeof(dc_buf), status.remain_col_grid);
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检后可按 KEY3/KEY4 续跑第%d段 target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
                           (int)status.completed_segments,
                           (int)status.next_segment_index,
                           status.target_row_1based,
                           status.target_col_1based,
                           abs_row_buf,
                           abs_col_buf,
                           dr_buf,
                           dc_buf,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            } else {
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，可按 KEY3/KEY4 续跑第%d段，但稳检未取到新 ABS target=(%d,%d) seq=%u->%u\n",
                           (int)status.completed_segments,
                           (int)status.next_segment_index,
                           status.target_row_1based,
                           status.target_col_1based,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            }
            if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_STEP,
                                            "vis guide wait next seg")) {
                return false;
            }
            g_manual_waiting_visual_segment = 0;
            *result = move_to_grid_visual_guided(target_row, target_col);
            continue;
        }

        if (*result == MOVE_RESULT_VISUAL_SEGMENT_DENIED) {
            VisualGuideSegmentStatus status = {0};
            visual_guide_debug_get_status(&status);
            semantic_manual_format_visual_segment_hint(g_manual_hint, sizeof(g_manual_hint),
                                                       &status, 0);
            g_manual_waiting_visual_segment = 0;
            semantic_manual_set_denied_state_if_needed("vis guide continue denied");
            if (status.valid) {
                char abs_row_buf[12];
                char abs_col_buf[12];
                char dr_buf[12];
                char dc_buf[12];

                semantic_manual_format_grid_value(abs_row_buf, sizeof(abs_row_buf), status.sample_abs_row);
                semantic_manual_format_grid_value(abs_col_buf, sizeof(abs_col_buf), status.sample_abs_col);
                semantic_manual_format_grid_value(dr_buf, sizeof(dr_buf), status.remain_row_grid);
                semantic_manual_format_grid_value(dc_buf, sizeof(dc_buf), status.remain_col_grid);
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检后偏差过大，禁止续跑第%d段 target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
                           (int)status.completed_segments,
                           (int)status.next_segment_index,
                           status.target_row_1based,
                           status.target_col_1based,
                           abs_row_buf,
                           abs_col_buf,
                           dr_buf,
                           dc_buf,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            } else {
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检未取到新 ABS，进入人工接管 target=(%d,%d) seq=%u->%u\n",
                           (int)status.completed_segments,
                           status.target_row_1based,
                           status.target_col_1based,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            }
            return true;
        }

        if (*result == MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS) {
            VisualGuideSegmentStatus status = {0};
            visual_guide_debug_get_status(&status);

            if (!g_manual_debug_enabled || g_manual_pause_mode != SEMANTIC_MANUAL_PAUSE_STEPWISE) {
                SDBG_LOG("[VIS_GUIDE] stale ABS cluster after seg%d, retry review for target=(%d,%d)\n",
                           (int)status.completed_segments,
                           target_row, target_col);
                rt_thread_mdelay(120);
                *result = move_to_grid_visual_guided(target_row, target_col);
                continue;
            }

            semantic_manual_format_visual_segment_hint(g_manual_hint, sizeof(g_manual_hint),
                                                       &status, 0);
            g_manual_waiting_visual_segment = 1;
            if (status.valid) {
                char abs_row_buf[12];
                char abs_col_buf[12];
                char dr_buf[12];
                char dc_buf[12];

                semantic_manual_format_grid_value(abs_row_buf, sizeof(abs_row_buf), status.sample_abs_row);
                semantic_manual_format_grid_value(abs_col_buf, sizeof(abs_col_buf), status.sample_abs_col);
                semantic_manual_format_grid_value(dr_buf, sizeof(dr_buf), status.remain_row_grid);
                semantic_manual_format_grid_value(dc_buf, sizeof(dc_buf), status.remain_col_grid);
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检样本滞后，按 KEY3/KEY4 重新复检/续跑 target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
                           (int)status.completed_segments,
                           status.target_row_1based,
                           status.target_col_1based,
                           abs_row_buf,
                           abs_col_buf,
                           dr_buf,
                           dc_buf,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            } else {
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检样本滞后，按 KEY3/KEY4 重新复检/续跑 target=(%d,%d) seq=%u->%u\n",
                           (int)status.completed_segments,
                           status.target_row_1based,
                           status.target_col_1based,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            }
            if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_STEP,
                                            "vis guide stale abs")) {
                return false;
            }
            g_manual_waiting_visual_segment = 0;
            *result = move_to_grid_visual_guided(target_row, target_col);
            continue;
        }

        g_manual_waiting_visual_segment = 0;
        return true;
    }
}

static int semantic_visual_target_to_display_1based(float target_grid)
{
    if (target_grid <= 0.0f) {
        return 0;
    }
    return (int)(target_grid + 0.5f);
}

static bool semantic_manual_consume_visual_segment_limits_float(float target_row_1based,
                                                                float target_col_1based,
                                                                MoveResult *result)
{
    if (result == RT_NULL) {
        return false;
    }

    const int target_row_display = semantic_visual_target_to_display_1based(target_row_1based);
    const int target_col_display = semantic_visual_target_to_display_1based(target_col_1based);

    while (1) {
        if (*result == MOVE_RESULT_VISUAL_SEGMENT_LIMIT) {
            VisualGuideSegmentStatus status = {0};
            visual_guide_debug_get_status(&status);

            if (!g_manual_debug_enabled || g_manual_pause_mode != SEMANTIC_MANUAL_PAUSE_STEPWISE) {
                if (!status.valid &&
                    status.review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
                    SDBG_LOG("[VIS_GUIDE] auto continue without fresh ABS seg%d -> seg%d target=(%d,%d) float=(%.2f,%.2f) seq=%u->%u\n",
                               (int)status.completed_segments,
                               (int)status.next_segment_index,
                               target_row_display, target_col_display,
                               (double)target_row_1based, (double)target_col_1based,
                               (unsigned int)status.ref_seq,
                               (unsigned int)status.last_seq);
                } else {
                    SDBG_LOG("[VIS_GUIDE] auto continue seg%d -> seg%d target=(%d,%d) float=(%.2f,%.2f)\n",
                               (int)status.completed_segments,
                               (int)status.next_segment_index,
                               target_row_display, target_col_display,
                               (double)target_row_1based, (double)target_col_1based);
                }
                *result = move_to_grid_visual_guided_float(target_row_1based, target_col_1based);
                continue;
            }

            semantic_manual_format_visual_segment_hint(g_manual_hint, sizeof(g_manual_hint),
                                                       &status, 1);
            g_manual_waiting_visual_segment = 1;
            if (status.valid) {
                char abs_row_buf[12];
                char abs_col_buf[12];
                char dr_buf[12];
                char dc_buf[12];

                semantic_manual_format_grid_value(abs_row_buf, sizeof(abs_row_buf), status.sample_abs_row);
                semantic_manual_format_grid_value(abs_col_buf, sizeof(abs_col_buf), status.sample_abs_col);
                semantic_manual_format_grid_value(dr_buf, sizeof(dr_buf), status.remain_row_grid);
                semantic_manual_format_grid_value(dc_buf, sizeof(dc_buf), status.remain_col_grid);
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检后可按 KEY3/KEY4 续跑第%d段 target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
                           (int)status.completed_segments,
                           (int)status.next_segment_index,
                           status.target_row_1based,
                           status.target_col_1based,
                           abs_row_buf,
                           abs_col_buf,
                           dr_buf,
                           dc_buf,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            } else {
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，可按 KEY3/KEY4 续跑第%d段，但稳检未取到新 ABS target=(%d,%d) seq=%u->%u\n",
                           (int)status.completed_segments,
                           (int)status.next_segment_index,
                           status.target_row_1based,
                           status.target_col_1based,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            }
            if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_STEP,
                                            "vis guide wait next seg")) {
                return false;
            }
            g_manual_waiting_visual_segment = 0;
            *result = move_to_grid_visual_guided_float(target_row_1based, target_col_1based);
            continue;
        }

        if (*result == MOVE_RESULT_VISUAL_SEGMENT_DENIED) {
            return semantic_manual_consume_visual_segment_limits(target_row_display,
                                                                 target_col_display,
                                                                 result);
        }

        if (*result == MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS) {
            VisualGuideSegmentStatus status = {0};
            visual_guide_debug_get_status(&status);

            if (!g_manual_debug_enabled || g_manual_pause_mode != SEMANTIC_MANUAL_PAUSE_STEPWISE) {
                SDBG_LOG("[VIS_GUIDE] stale ABS cluster after seg%d, retry review for target=(%d,%d) float=(%.2f,%.2f)\n",
                           (int)status.completed_segments,
                           target_row_display, target_col_display,
                           (double)target_row_1based, (double)target_col_1based);
                rt_thread_mdelay(120);
                *result = move_to_grid_visual_guided_float(target_row_1based, target_col_1based);
                continue;
            }

            semantic_manual_format_visual_segment_hint(g_manual_hint, sizeof(g_manual_hint),
                                                       &status, 0);
            g_manual_waiting_visual_segment = 1;
            if (status.valid) {
                char abs_row_buf[12];
                char abs_col_buf[12];
                char dr_buf[12];
                char dc_buf[12];

                semantic_manual_format_grid_value(abs_row_buf, sizeof(abs_row_buf), status.sample_abs_row);
                semantic_manual_format_grid_value(abs_col_buf, sizeof(abs_col_buf), status.sample_abs_col);
                semantic_manual_format_grid_value(dr_buf, sizeof(dr_buf), status.remain_row_grid);
                semantic_manual_format_grid_value(dc_buf, sizeof(dc_buf), status.remain_col_grid);
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检样本滞后，按 KEY3/KEY4 重新复检/续跑 target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
                           (int)status.completed_segments,
                           status.target_row_1based,
                           status.target_col_1based,
                           abs_row_buf,
                           abs_col_buf,
                           dr_buf,
                           dc_buf,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            } else {
                SDBG_LOG("[VIS_GUIDE] 第%d段完成，稳检样本滞后，按 KEY3/KEY4 重新复检/续跑 target=(%d,%d) seq=%u->%u\n",
                           (int)status.completed_segments,
                           status.target_row_1based,
                           status.target_col_1based,
                           (unsigned int)status.ref_seq,
                           (unsigned int)status.last_seq);
            }
            if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_STEP,
                                            "vis guide stale abs")) {
                return false;
            }
            g_manual_waiting_visual_segment = 0;
            *result = move_to_grid_visual_guided_float(target_row_1based, target_col_1based);
            continue;
        }

        return true;
    }
}

extern "C" int solver_next_target_row = -1;
extern "C" int solver_next_target_col = -1;
extern "C" char solver_next_dir = ' ';

// New variables for current solver position
extern "C" int solver_current_row = 0;
extern "C" int solver_current_col = 0;

static int semantic_diag_extract_map_player_g1(const char *map_data, int *row_g1, int *col_g1)
{
    int row = 1;
    int col = 1;
    const char *p = map_data;

    if (!map_data || !row_g1 || !col_g1) {
        return 0;
    }

    while (*p) {
        if (*p == '@') {
            *row_g1 = row;
            *col_g1 = col;
            return 1;
        }
        if (*p == '\n') {
            row++;
            col = 1;
        } else if (*p != '\r') {
            col++;
        }
        p++;
    }
    return 0;
}

static void semantic_diag_dump_start_context(const char *tag, const char *map_data)
{
    const ObserverPose *pose = motion_pose_get();
    uint32_t abs_rx_seq = 0u;
    uint32_t abs_applied_seq = 0u;
    uint32_t abs_age_ms = 0u;
    float abs_conf = 0.0f;
    uint8_t global_valid = 0u;
    int pose_g0_row = -1;
    int pose_g0_col = -1;
    int pose_g1_row = -1;
    int pose_g1_col = -1;
    int map_g1_row = -1;
    int map_g1_col = -1;
    int map_ok = 0;

    if (motion_pose_project_grid(&pose_g0_row, &pose_g0_col)) {
        pose_g1_row = pose_g0_row + 1;
        pose_g1_col = pose_g0_col + 1;
    }
    map_ok = semantic_diag_extract_map_player_g1(map_data, &map_g1_row, &map_g1_col);
    global_valid = visual_global_debug_get_status(&abs_rx_seq, &abs_applied_seq, &abs_age_ms, &abs_conf);

    SDBG_LOG("[SOLVER-START-DIAG] tag=%s mode=%s map@_g1=(%d,%d) solver_cur_g1=(%d,%d) "
               "cur_cm=(%.1f,%.1f) angle=%.1f pose_valid=%d pose_cm=(%.1f,%.1f,%.1f) pose_g1=(%d,%d) "
               "abs_raw=(%.2f,%.2f) abs_car_g1=(%d,%d) abs_dt=%d raw_conf=%.2f raw_seq=%u raw_age=%u "
               "global_valid=%d rx=%u ap=%u g_age=%u g_conf=%.2f\n",
               (tag && tag[0] != '\0') ? tag : "-",
               semantic_auto_solve_is_enabled() ? "auto" : "manual",
               map_ok ? map_g1_row : -1,
               map_ok ? map_g1_col : -1,
               solver_current_row, solver_current_col,
               current_position.x, current_position.y,
               current_angle,
               (pose && pose->valid) ? 1 : 0,
               pose ? pose->x_cm : 0.0f,
               pose ? pose->y_cm : 0.0f,
               pose ? pose->theta_deg : 0.0f,
               pose_g1_row, pose_g1_col,
               openmv_abs_row, openmv_abs_col,
               (openmv_abs_car_row >= 0) ? (openmv_abs_car_row + 1) : -1,
               (openmv_abs_car_col >= 0) ? (openmv_abs_car_col + 1) : -1,
               openmv_abs_dt_ms,
               openmv_abs_conf,
               (unsigned int)openmv_abs_update_seq,
               (openmv_abs_update_tick_ms > 0u && rt_tick_get() >= openmv_abs_update_tick_ms)
                   ? (unsigned int)(rt_tick_get() - openmv_abs_update_tick_ms)
                   : 0u,
               global_valid ? 1 : 0,
               (unsigned int)abs_rx_seq,
               (unsigned int)abs_applied_seq,
               (unsigned int)abs_age_ms,
               abs_conf);
}

extern "C" int semantic_manual_is_enabled(void) {
    return g_manual_debug_enabled ? 1 : 0;
}

extern "C" int semantic_auto_solve_is_enabled(void) {
    return g_auto_solve_enabled ? 1 : 0;
}

extern "C" void semantic_config_from_switch4(int switch4_level) {
    if (switch4_level == 0) {
        g_manual_debug_enabled = 1;
        g_auto_solve_enabled = 0;
    } else {
        g_manual_debug_enabled = 0;
        g_auto_solve_enabled = 1;
    }
}

extern "C" void semantic_manual_on_wait_map(void) {
    g_manual_launch_ready = 0;
    if (!g_manual_debug_enabled) {
        return;
    }
    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_WAIT_MAP, "leave start zone, wait valid map");
}

extern "C" void semantic_manual_on_map_ready(void) {
    g_manual_launch_ready = 1;
    if (!g_manual_debug_enabled) {
        SDBG_LOG("[MANUAL] Map cached. KEY4 can start normal solve.\n");
        return;
    }
    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_MAP_READY, "map cached, wait key4");
}

static int semantic_start_cached_map_from_key4(int stepwise_debug, const char* start_reason)
{
    if (strlen(openmv_map_cache) == 0) {
        if (g_manual_debug_enabled) {
            semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "no cached map");
        }
        return -2;
    }
    if (openmv_path_busy) {
        if (g_manual_debug_enabled) {
            semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "solver busy");
        }
        return -3;
    }
    if (stepwise_debug) {
        if (semantic_manual_ensure_sem() != 0) {
            return -4;
        }
        semantic_manual_drain_sem();
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE;
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_RUNNING,
                                  (start_reason && start_reason[0] != '\0') ? start_reason : "phase0 start");
        fault_monitor_mark(FAULT_BC_KEY4_PHASE0_ACCEPT, "key4_phase0_accept");
        SDBG_LOG("[KEY4 PHASE0] accepted map_len=%d pause_mode=%d\n",
                   (int)strlen(openmv_map_cache),
                   (int)g_manual_pause_mode);
    } else {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
        SDBG_LOG("[KEY4 START] accepted normal run map_len=%d\n", (int)strlen(openmv_map_cache));
    }

    semantic_diag_dump_start_context(stepwise_debug ? "key4_phase0_before_solver" : "key4_normal_before_solver",
                                     openmv_map_cache);
    g_manual_launch_ready = 0;
    current_angle_start_flag = 0;
    SysAnglePID_flag = 0;
    rt_thread_delay(100);
    current_angle_start_flag = 1;
    SysAnglePID_flag = 1;

    semantic_solve_openmv_path(openmv_map_cache);
    return 0;
}

extern "C" int semantic_manual_phase0_start(void) {
    fault_monitor_mark(FAULT_BC_KEY4_PHASE0_ENTER, "key4_phase0_enter");
    SDBG_LOG("[KEY4 PHASE0] request state=%s map_len=%d busy=%d pause_mode=%d\n",
               semantic_manual_state_name_from_value(g_manual_debug_state),
               (int)strlen(openmv_map_cache),
               openmv_path_busy ? 1 : 0,
               (int)g_manual_pause_mode);
    if (!g_manual_debug_enabled) {
        return -1;
    }
    return semantic_start_cached_map_from_key4(1, "phase0 start");
}

extern "C" int semantic_manual_request_phase0_start_from_source(const char* source_tag, uint32_t now_tick_ms) {
    const char* src = (source_tag && source_tag[0] != '\0') ? source_tag : "unknown";
    int ret = 0;
    fault_monitor_mark(FAULT_BC_KEY4_SAFE_ENTER, src);

    SDBG_LOG("[KEY4 SAFE] src=%s tick=%u state=%s busy=%d map_len=%d\n",
               src,
               (unsigned int)now_tick_ms,
               semantic_manual_state_name_from_value(g_manual_debug_state),
               openmv_path_busy ? 1 : 0,
               (int)strlen(openmv_map_cache));

    if (g_manual_debug_enabled) {
        if (g_manual_debug_state != SEMANTIC_MANUAL_STATE_MAP_READY) {
            SDBG_LOG("[KEY4 SAFE] src=%s reject=state_guard current=%s\n",
                       src, semantic_manual_state_name_from_value(g_manual_debug_state));
            return -11;
        }
        if (openmv_path_busy) {
            SDBG_LOG("[KEY4 SAFE] src=%s reject=solver_busy\n", src);
            return -12;
        }

        ret = semantic_manual_phase0_start();
        SDBG_LOG("[KEY4 SAFE] src=%s phase0_ret=%d new_state=%s busy=%d\n",
                   src,
                   ret,
                   semantic_manual_state_name_from_value(g_manual_debug_state),
                   openmv_path_busy ? 1 : 0);
        return ret;
    }

    if (semantic_auto_solve_is_enabled()) {
        SDBG_LOG("[KEY4 SAFE] src=%s reject=auto_solve_enabled\n", src);
        return -10;
    }
    if (!g_manual_launch_ready) {
        SDBG_LOG("[KEY4 SAFE] src=%s reject=normal_start_not_ready\n", src);
        return -11;
    }
    if (openmv_path_busy) {
        SDBG_LOG("[KEY4 SAFE] src=%s reject=solver_busy\n", src);
        return -12;
    }

    ret = semantic_start_cached_map_from_key4(0, "normal start");
    SDBG_LOG("[KEY4 SAFE] src=%s normal_ret=%d launch_ready=%d busy=%d\n",
               src,
               ret,
               (int)g_manual_launch_ready,
               openmv_path_busy ? 1 : 0);
    return ret;
}

extern "C" int semantic_manual_continue(void) {
    if (!g_manual_debug_enabled) {
        return -1;
    }
    if (g_manual_solver_sem == RT_NULL) {
        return -2;
    }
    if (g_manual_debug_state != SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE &&
        g_manual_debug_state != SEMANTIC_MANUAL_STATE_PAUSED_TURN &&
        g_manual_debug_state != SEMANTIC_MANUAL_STATE_PAUSED_STEP) {
        return -3;
    }

    rt_sem_release(g_manual_solver_sem);
    return 0;
}

extern "C" int semantic_manual_get_state(void) {
    return (int)g_manual_debug_state;
}

extern "C" const char* semantic_manual_get_state_name(void) {
    return semantic_manual_state_name_from_value((SemanticManualState)g_manual_debug_state);
}

extern "C" const char* semantic_manual_get_hint(void) {
    return g_manual_hint;
}

extern "C" int semantic_manual_is_waiting_visual_segment(void) {
    return g_manual_waiting_visual_segment ? 1 : 0;
}

extern "C" void semantic_set_demo_enabled(int enabled) {
    g_demo_enabled = enabled ? 1 : 0;
}

static const char* game_mode_name(int mode) {
    if (mode == GAME_MODE_CLASSIC)  return "Classic";
    if (mode == GAME_MODE_SEMANTIC) return "Semantic";
    if (mode == GAME_MODE_BOMB)     return "Bomb";
    return "Unknown";
}

extern "C" void semantic_set_mode(int argc, char** argv) {
    if (argc >= 2) {
        int mode = atoi(argv[1]);
        if (mode < 0 || mode > 2) {
            rt_kprintf("Invalid mode %d. Use 0=Classic, 1=Semantic, 2=Bomb\n", mode);
            return;
        }
        g_game_mode = mode;
        rt_kprintf("Game Mode set to: %s (%d)\n", game_mode_name(mode), mode);
    } else {
        rt_kprintf("Usage: semantic_set_mode <0|1|2>\n");
        SDBG_LOG("  0 = Classic\n  1 = Semantic\n  2 = Bomb\n");
        SDBG_LOG("Current: %s (%d)\n", game_mode_name(g_game_mode), g_game_mode);
    }
}
MSH_CMD_EXPORT(semantic_set_mode, Set Solver Mode 0=Classic 1=Semantic 2=Bomb(等价Semantic));

extern "C" void semantic_debug_cycle_game_mode(void) {
    g_game_mode = (g_game_mode + 1) % 3;
    SDBG_LOG("[DEBUG] game_mode => %s (%d)\n", game_mode_name(g_game_mode), g_game_mode);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "模式:%s", game_mode_name(g_game_mode));
    buzzer_try_send(1);
}

// Visited array for solve_subtask (4MB), placed in SDRAM via dynamic allocation
// AT_SDRAM_SECTION(static bool subtask_visited[45][45][45][45]);
static bool* subtask_visited_data_global = NULL;
typedef bool VisitedArray[45][45][45][45];

static SemanticSolver* g_solver_instance = NULL;

static bool semantic_axis_log_enabled(void)
{
    return (g_solver_instance != NULL && g_solver_instance->debug_stats) ? true : false;
}

/* ------------------------------------------------------------------
 * Classic 死格表（2026-05 Task1 P0）——已回退
 *   经 map_2 实测：即使 dead_tbl 移至 DTCM + 删除冗余循环，
 *   开关=1 仍比开关=0 慢 ~11s。根因是死格剪枝改变 DFS 分支
 *   探索顺序，导致 TT 命中分布、启发函数路径剧变。算法层问题，
 *   非实现问题。任务 Task1 全部回退，仅保留诊断埋点。 */

/* 计时暂存：build 与 IDA* 各自算完只存入这里，solve() 末尾和 TOTAL
 * 一起打印；这样才不会被 MOVE EXEC 的上百行日志冲掉。
 * 每次 solve() 入口会全部重置为 0 / "N/A"，不残留上次值。 */
static uint32_t    s_classic_build_ms    = 0;
static uint32_t    s_classic_core_ms     = 0;
static const char* s_classic_core_status = "N/A";

extern "C" void semantic_notify_identification(char id) {
    if (g_solver_instance) {
        g_solver_instance->notify_id(id);
    }
}

SemanticSolver::SemanticSolver(const char* map_str) {
    g_solver_instance = this;
    waiting_for_id = false;
    incoming_id = 0;

    // Init counts
    box_count = 0;
    target_count = 0;
    bomb_count = 0;
    mapping_count = 0;
    grid = NULL;
    rows = 0;
    cols = 0;
    path_capture = NULL;
    replay_capture_fn = NULL;
    replay_capture_ctx = NULL;
    grid_drawn = false;

    // 日志系统必须先初始化；infer_mapping() 会通过 PRINT_MSG -> solver_log() 记日志。
    for(int i=0; i<LOG_HISTORY; ++i) memset(log_buffer[i], 0, LOG_WIDTH);
    log_head = 0;

    parse_map(map_str);
    infer_mapping();

    // Init status
    memset(last_action_status, 0, sizeof(last_action_status));
    rt_snprintf(last_action_status, sizeof(last_action_status), "Ready");
    reset_pose_sync_state();
    
    game_mode = g_game_mode;
    phase0_observed_box_idx = -1;
    phase0_observe_pos = point(-1, -1);
    dry_run = false;
    debug_stats = false;
    memset(classic_target_occupied, 0, sizeof(classic_target_occupied));
    if (debug_stats) SDBG_LOG("[SOLVER] constructor done. rows=%d cols=%d boxes=%d targets=%d bombs=%d mode=%d\n",
               rows, cols, box_count, target_count, bomb_count, game_mode);
}

#define MAX_MAP_DIM 45

SemanticSolver::~SemanticSolver() {
    if (g_solver_instance == this) g_solver_instance = NULL;
    if (grid) {
        for(int i=0; i<rows; ++i) {
            if (grid[i]) solver_free(grid[i]);
        }
        solver_free(grid);
        grid = NULL; // Prevent double free
    }
}

void SemanticSolver::notify_id(char id) {

    if (dry_run) return;
    // 'N' = Classic 负样本(background)
    // 物体模型只应返回 A-J / N，数字模型只应返回 0-9 / N。
    if ((id >= 'A' && id <= 'J') || (id >= '0' && id <= '9') || id == 'N') {
        incoming_id = id;
        waiting_for_id = false;
        solver_log("Received ID: %c", id);
        rt_snprintf(last_action_status, sizeof(last_action_status), "Obs ID: %c", id);
        SDBG_LOG("[OBS-ID] received '%c' (%d), waiting cleared\n", id, (int)id);
    } else {
        solver_log("Ignored Invalid ID: %c", id);
        rt_snprintf(last_action_status, sizeof(last_action_status), "Obs invalid: %d", (int)id);
        SDBG_LOG("[OBS-ID] ignored invalid '%c' (%d), keep waiting\n",
                   (id >= 32 && id < 127) ? id : '?', (int)id);
        // Do NOT set waiting_for_id to false, let it timeout or wait for correct ID
    }
}

void SemanticSolver::set_path_capture(SimpleVector<point>* capture) {
    path_capture = capture;
    if (path_capture) {
        path_capture->clear();
        path_capture->push_back(player);
    }
}

void SemanticSolver::set_replay_capture(SolverReplayCaptureFn capture_fn, void* user_ctx) {
    replay_capture_fn = capture_fn;
    replay_capture_ctx = user_ctx;
    if (replay_capture_fn) {
        capture_replay_frame();
    }
}

void SemanticSolver::capture_replay_frame() const {
    if (!replay_capture_fn) {
        return;
    }

    SolverReplayFrame frame = {};
    frame.rows = (rows < SOLVER_REPLAY_MAX_ROWS) ? rows : SOLVER_REPLAY_MAX_ROWS;
    frame.cols = (cols < SOLVER_REPLAY_MAX_COLS) ? cols : SOLVER_REPLAY_MAX_COLS;
    frame.player = player;

    for (int r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c) {
            frame.grid[r][c] = ' ';
        }
    }

    if (grid) {
        for (int r = 0; r < frame.rows; ++r) {
            for (int c = 0; c < frame.cols; ++c) {
                frame.grid[r][c] = grid[r][c];
            }
        }
    }

    frame.box_count = (box_count < MAX_BOXES) ? box_count : MAX_BOXES;
    for (int i = 0; i < frame.box_count; ++i) {
        frame.boxes[i].id = boxes[i].id;
        frame.boxes[i].pos = boxes[i].pos;
        frame.boxes[i].active = boxes[i].active;
        frame.boxes[i].show_id = boxes[i].show_id;
        frame.boxes[i].verified = boxes[i].verified;
        frame.boxes[i].real_id = boxes[i].real_id;
    }

    frame.target_count = (target_count < MAX_TARGETS) ? target_count : MAX_TARGETS;
    for (int i = 0; i < frame.target_count; ++i) {
        frame.targets[i].id = targets[i].id;
        frame.targets[i].pos = targets[i].pos;
        frame.targets[i].show_id = targets[i].show_id;
        frame.targets[i].verified = targets[i].verified;
        frame.targets[i].real_id = targets[i].real_id;
    }

    frame.bomb_count = (bomb_count < MAX_BOXES) ? bomb_count : MAX_BOXES;
    for (int i = 0; i < frame.bomb_count; ++i) {
        frame.bombs[i] = bombs[i];
    }


    // Attach plan path metrics for sdbg_info
    frame.player_moves = last_plan_player_moves;
    frame.player_turns = last_plan_player_turns;
    frame.push_count = last_plan_push_count;
    frame.push_dir_changes = last_plan_push_dir_changes;
    replay_capture_fn(&frame, replay_capture_ctx);
}

void SemanticSolver::parse_map(const char* map_str) {
    if (!map_str) return;

    // First pass: determine dimensions
    rows = 0;
    cols = 0;
    const char* p = map_str;
    int current_line_len = 0;
    
    while (*p) {
        if (*p == '\n') {
            rows++;
            if (current_line_len > cols) cols = current_line_len;
            current_line_len = 0;
        } else if (*p != '\r') {
            current_line_len++;
        }
        p++;
    }
    if (current_line_len > 0) {
        rows++;
        if (current_line_len > cols) cols = current_line_len;
    }

    // Allocate grid
    grid = (char**)solver_malloc(sizeof(char*) * rows);
    if (!grid) {
        PRINT_MSG("Error: Failed to allocate grid (rows)\n");
        rows = 0; cols = 0;
        return;
    }
    memset(grid, 0, sizeof(char*) * rows);

    for(int i=0; i<rows; ++i) {
        grid[i] = (char*)solver_malloc(cols);
        if (!grid[i]) {
            PRINT_MSG("Error: Failed to allocate grid row %d\n", i);
            // Cleanup is handled by destructor if we leave it, 
            // but we should probably stop and mark invalid.
            // Destructor iterates 0..rows. Since we memset to 0, it's safe.
            return;
        }
        memset(grid[i], ' ', cols);
    }

    // Second pass: fill data
    p = map_str;
    int r = 0;
    int c = 0;
    
    while (*p) {
        if (*p == '\n') {
            r++;
            c = 0;
        } else if (*p == '\r') {
            // skip
        } else {
            if (r < rows && c < cols) {
                char ch = *p;
                point pos(r, c);
                
                if (ch == '#') {
                    grid[r][c] = '#'; // Wall stored in grid
                } else {
                    grid[r][c] = '-'; // Default floor
                    
                    if (ch >= 'A' && ch <= 'J') {
                        if (box_count < MAX_BOXES) {
                            boxes[box_count++] = {ch, pos, true, true, false, 0, false, 0};
                        }
                    } else if (ch >= '0' && ch <= '9') {
                        if (target_count < MAX_TARGETS) {
                            targets[target_count++] = {ch, pos, true, false, 0, false, 0};
                        }
                    } else if (ch == '@') {
                        player = pos;
                        set_current_position_from_grid(r, c);
                    } else if (ch == '.') {
                        char next_digit = '0' + target_count;
                        if (target_count < MAX_TARGETS && next_digit <= '9') {
                            targets[target_count++] = {next_digit, pos, false, false, 0, false, 0};
                        }
                    } else if (ch == '$') {
                        char next_char = 'A' + box_count;
                        if (box_count < MAX_BOXES && next_char <= 'J') {
                            boxes[box_count++] = {next_char, pos, true, false, false, 0, false, 0};
                        }
                    } else if (ch == '*') {
                        if (bomb_count < MAX_BOXES) {
                            bombs[bomb_count++] = pos;
                        }
                    }
                }
            }
            c++;
        }
        p++;
    }
}

// Simple quick sort for chars
static int compare_char(const void* a, const void* b) {
    return (*(char*)a - *(char*)b);
}

void SemanticSolver::infer_mapping() {
    char box_chars[MAX_BOXES];
    char target_chars[MAX_TARGETS];
    
    for(int i=0; i<box_count; ++i) box_chars[i] = boxes[i].id;
    for(int i=0; i<target_count; ++i) target_chars[i] = targets[i].id;
    
    qsort(box_chars, box_count, sizeof(char), compare_char);
    qsort(target_chars, target_count, sizeof(char), compare_char);

    // 项目硬不变量：box_count == target_count 且一一配对。
    // 如果解析结果不等，必然是地图生成器 / 上传数据发生数据破坏，
    // 用 rt_kprintf 高亮报警便于一眼定位（不受 debug_stats 遣蔽）。
    if (box_count != target_count) {
        rt_kprintf("[SOLVER][INVARIANT] box/target count mismatch: %d/%d\n",
                   box_count, target_count);
    }
    // min() 作为安全边界保留：不变量下等价于 box_count/target_count；
    // 即使不变量被破坏也避免越界访问 target_chars[] / box_chars[]。
    int count = (box_count < target_count) ? box_count : target_count;
    for(int i=0; i<count; ++i) {
        mapping[mapping_count].box = box_chars[i];
        mapping[mapping_count].target = target_chars[i];
        mapping_count++;
    }
    
    PRINT_MSG("Inferred Mapping: ");
    for (int i=0; i<mapping_count; ++i) {
        PRINT_MSG("%c->%c ", mapping[i].box, mapping[i].target);
    }
    PRINT_MSG("\n");
}

bool SemanticSolver::is_wall(int r, int c) const {
    if (r < 0 || r >= rows || c < 0 || c >= cols) return true;
    return grid[r][c] == '#';
}

bool SemanticSolver::is_bomb(point p) const {
    for(int i=0; i<bomb_count; ++i) {
        if (bombs[i] == p) return true;
    }
    return false;
}

bool SemanticSolver::dry_run_map_has_semantic_truth() const {
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].show_id) return true;
    }
    for (int i = 0; i < target_count; ++i) {
        if (targets[i].show_id) return true;
    }
    return false;
}

bool SemanticSolver::box_reached_completion_target(int box_idx, point pos) const {
    if (game_mode == GAME_MODE_CLASSIC) {
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].pos == pos) return true;
        }
        return false;
    }

    if (box_idx < 0 || box_idx >= box_count) {
        return false;
    }

    char expected_target_id = 0;
    if (boxes[box_idx].real_id >= 'A' && boxes[box_idx].real_id <= 'J') {
        expected_target_id = (char)('0' + (boxes[box_idx].real_id - 'A'));
    }

    for (int t = 0; t < target_count; ++t) {
        if (targets[t].pos != pos) continue;
        if (expected_target_id != 0 &&
            targets[t].verified &&
            targets[t].real_id == expected_target_id) {
            return true;
        }
    }

    // Fallback for pre-Phase2 or legacy paths where real_id may not be populated yet.
    {
        int map_idx = get_map_idx_for_box_index(box_idx);
        point mapped_target = get_target_pos_by_map_idx(map_idx);
        if (mapped_target == pos) return true;
    }

    return false;
}

point SemanticSolver::get_box_pos(char id) const {
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].active && boxes[i].id == id) return boxes[i].pos;
    }
    return point(-1, -1);
}

void SemanticSolver::set_box_pos(char id, point p) {
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].id == id) {
            boxes[i].pos = p;
            return;
        }
    }
}

// --- Mapping-index-based accessors for duplicate-ID safety ---
// Occurrence = count of prior mapping entries sharing the same .box char.
// This disambiguates e.g. 3x AAA boxes into occurrence 0,1,2.

int SemanticSolver::get_box_index_by_map_idx(int map_idx) const {
    if (map_idx < 0 || map_idx >= mapping_count) return -1;
    char id = mapping[map_idx].box;
    int occurrence = 0;
    for (int i = 0; i < map_idx; ++i) {
        if (mapping[i].box == id) ++occurrence;
    }
    // Count ALL boxes (not just active) for stable mapping-index→array-index
    // even after some boxes are deactivated. Active check is deferred to callers.
    int count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].id == id) {
            if (count == occurrence) return i;
            ++count;
        }
    }
    return -1;
}

point SemanticSolver::get_box_pos_by_map_idx(int map_idx) const {
    int bi = get_box_index_by_map_idx(map_idx);
    if (bi < 0 || bi >= box_count || !boxes[bi].active) return point(-1, -1);
    return boxes[bi].pos;
}

void SemanticSolver::set_box_pos_by_map_idx(int map_idx, point p) {
    int bi = get_box_index_by_map_idx(map_idx);
    if (bi >= 0 && bi < box_count && boxes[bi].active) boxes[bi].pos = p;
}

point SemanticSolver::get_target_pos_by_map_idx(int map_idx) const {
    if (map_idx < 0 || map_idx >= mapping_count) return point(-1, -1);
    char id = mapping[map_idx].target;
    int occurrence = 0;
    for (int i = 0; i < map_idx; ++i) {
        if (mapping[i].target == id) ++occurrence;
    }
    int count = 0;
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].id == id) {
            if (count == occurrence) return targets[t].pos;
            ++count;
        }
    }
    return point(-1, -1);
}

bool SemanticSolver::deactivate_box_by_map_idx(int map_idx) {
    int bi = get_box_index_by_map_idx(map_idx);
    if (bi < 0 || bi >= box_count) return false;
    if (!boxes[bi].active) return false;
    boxes[bi].active = false;
    return true;
}

int SemanticSolver::get_map_idx_for_box_index(int box_idx) const {
    if (box_idx < 0 || box_idx >= box_count) return -1;
    if (!boxes[box_idx].active) return -1;
    char id = boxes[box_idx].id;
    // Count ALL prior boxes with same id (not just active) for stable mapping,
    // consistent with get_box_index_by_map_idx.
    int occurrence = 0;
    for (int k = 0; k < box_idx; ++k) {
        if (boxes[k].id == id) ++occurrence;
    }
    int count = 0;
    for (int m = 0; m < mapping_count; ++m) {
        if (mapping[m].box == id) {
            if (count == occurrence) return m;
            ++count;
        }
    }
    return -1;
}

void SemanticSolver::solver_log(const char* fmt, ...) {
    // Increment head (circular buffer)
    log_head = (log_head + 1) % LOG_HISTORY;
    
    // Format message
    va_list args;
    va_start(args, fmt);
    rt_vsnprintf(log_buffer[log_head], LOG_WIDTH, fmt, args);
    va_end(args);
    
    // Ensure null termination just in case
    log_buffer[log_head][LOG_WIDTH-1] = '\0';
    
    // Strip trailing newline if present (for clean display in log column)
    int len = strlen(log_buffer[log_head]);
    if (len > 0 && log_buffer[log_head][len-1] == '\n') {
        log_buffer[log_head][len-1] = '\0';
    }
}

void SemanticSolver::draw_grid_lcd() const {
    // Screen Dimensions (IPS200 Portrait)
    const int SCR_W = 240;
    const int SCR_H = 320;

    if (rows == 0 || cols == 0 || !grid) return;

    int path_area_h = 80;
    int margin_left = 10;
    int margin_right = 4;
    int margin_top = 3;
    int margin_bottom = 8;
    int area_w = SCR_W - margin_left - margin_right;
    int area_h = (SCR_H - path_area_h) - margin_top - margin_bottom;
    int tile_w = area_w / cols;
    int tile_h = area_h / rows;
    int tile_size = (tile_w < tile_h) ? tile_w : tile_h;
    if (tile_size > 42) tile_size = 42;
    int map_w = cols * tile_size;
    int map_h = rows * tile_size;
    int off_x = margin_left + (area_w - map_w) / 2;
    int off_y = margin_top + (area_h - map_h) / 2;
    if (off_y > margin_top + 2) off_y -= 2;
    int axis_y = off_y + map_h + 2;
    if (axis_y > SCR_H - path_area_h - 8) axis_y = SCR_H - path_area_h - 8;

    // Clear Screen (or just background if needed, but simple clear is safer)
    // ips200_clear(); // Removed to prevent flickering. We overwrite the map area anyway.

    for(int r=0; r<rows; ++r) {
        for(int c=0; c<cols; ++c) {
            uint16_t color = COL_BLACK;
            char show_ch = 0;
            point p(r, c);
            
            if (grid[r][c] == '#') {
                color = COL_GRAY;
            } else if (player == p) {
                color = COL_CYAN;
                // show_ch = '@'; // Removed per user request (only letters/numbers for boxes/targets)
            } else {
                bool drawn = false;
                // Box
                for(int i=0; i<box_count; ++i) {
                    if (boxes[i].active && boxes[i].pos == p) {
                        color = COL_YELLOW;
                        if (boxes[i].verified) show_ch = boxes[i].real_id;
                        else if (boxes[i].show_id) show_ch = boxes[i].id;
                        drawn = true; break;
                    }
                }
                if (!drawn) { // Bomb
                    for(int i=0; i<bomb_count; ++i) {
                        if (bombs[i] == p) {
                            color = COL_RED;
                            show_ch = '*';
                            drawn = true; break;
                        }
                    }
                }
                if (!drawn) { // Target
                    for(int i=0; i<target_count; ++i) {
                        if (targets[i].pos == p) {
                             // Only draw target if no active box (already checked)
                             // And check for inactive box (completed) -> Floor
                             bool completed_box = false;
                             for(int k=0; k<box_count; ++k) {
                                 if (!boxes[k].active && boxes[k].pos == p) { completed_box = true; break; }
                             }
                             if (!completed_box) {
                                 color = COL_PURPLE;
                                 if (targets[i].verified) show_ch = targets[i].real_id;
                                 else if (targets[i].show_id) show_ch = targets[i].id;
                                 drawn = true;
                             }
                             break;
                        }
                    }
                }
            }
            ips200_fill_rect(off_x + c*tile_size, off_y + r*tile_size, tile_size, tile_size, color);
            
            if (show_ch != 0) {
                uint16_t pen = COL_BLACK;
                if (color == COL_RED || color == COL_PURPLE || color == COL_GRAY) pen = COL_WHITE;
                
                ips200_set_color(pen, color);
                
                // Choose font based on tile_size
                int fw, fh;
                bool can_draw = true;
                
                if (tile_size >= 16) {
                    ips200_set_font(IPS200_16X16_FONT);
                    fw = 16; fh = 16;
                } else if (tile_size >= 8) {
                    ips200_set_font(IPS200_6X8_FONT);
                    fw = 6; fh = 8;
                } else {
                    can_draw = false;
                }
                
                if (can_draw) {
                    // Center the char
                    int cx = off_x + c*tile_size + (tile_size - fw) / 2;
                    int cy = off_y + r*tile_size + (tile_size - fh) / 2;
                    
                    ips200_show_char(cx, cy, show_ch);
                }
            }
        }
    }
    if (!grid_drawn) {
        ips200_set_color(COL_WHITE, COL_BLACK);
        ips200_set_font(IPS200_6X8_FONT);
        for (int r = 0; r < rows; ++r) {
            char lab[8];
            rt_snprintf(lab, sizeof(lab), "%d", r % 10);
            int ly = off_y + r * tile_size + (tile_size >= 8 ? (tile_size - 8) / 2 : 0);
            int lx = off_x - 12;
            if (lx < 0) lx = 0;
            if (ly >= 0 && ly <= SCR_H - path_area_h - 8) {
                ips200_show_string(lx, ly, lab);
            }
        }
        for (int c = 0; c < cols; ++c) {
            char lab[8];
            rt_snprintf(lab, sizeof(lab), "%d", c % 10);
            int text_w = 6;
            int lx = off_x + c * tile_size + (tile_size >= text_w ? (tile_size - text_w) / 2 : 0);
            int ly = axis_y + 2;
            if (lx >= 0 && lx <= SCR_W - text_w && ly <= SCR_H - path_area_h - 1) {
                ips200_show_string(lx, ly, lab);
            }
        }
        grid_drawn = true;
    }
    
    // Restore default colors (White text on Black background) to prevent affecting other UI
    ips200_set_color(COL_WHITE, COL_BLACK);
}

void SemanticSolver::print_grid() const {
    // [DIAG-MUTE] 临时屏蔽网格字符输出，避免大量终端内容覆盖 DIAG 诊断日志。
    // 恢复方法：删除下方 return; 并取消 #if 0 / #endif 包裹。
    return;
#if 0
    if (debug_stats) rt_kprintf("[SOLVER] print_grid enter\n");
    // Update LCD
    // [DISABLED] draw_grid_lcd() 已禁用，原因：
    // 在求解线程中调用 draw_grid_lcd() 会与 main 线程的 ipsPhone_show 并发操作
    // 同一 SPI 总线/LCD 控制器，无互斥保护时触发 HardFault 死机（已通过诊断日志确认）。
    // main 线程的 ipsPhone_show 系列调用已承担所有屏幕显示职责。
    // [恢复条件] 若未来需恢复，必须引入全局 LCD 互斥锁或改用主线程代理刷新方案。
    // draw_grid_lcd() 已通过 #if 0 禁用（见下）

    if (!grid) return;

    clear_screen(); // Move to Home
    
    // --- Optimized Terminal Output ---
    // Header with status (Clear Line \033[K)
    rt_kprintf("Solver Status: Running | Pos: (%d,%d) | %s\033[K\n", 
               player.x + 1, player.y + 1, last_action_status);
    rt_kprintf("-----------------------+----------------------------------\033[K\n");
    
    int max_r = (rows > LOG_HISTORY) ? rows : LOG_HISTORY;
    static char line_buf[256];
    
    for (int r = 0; r < max_r; ++r) {
        int len = 0;
        
        // 1. Print Map Part
        if (r < rows) {
            for(int c = 0; c < cols; ++c) {
                point p(r, c);
                char ch = '-';
                
                if (grid[r][c] == '#') {
                    ch = '#';
                } else if (player == p) {
                    ch = '@';
                } else {
                    bool drawn = false;
                    for(int i=0; i<box_count; ++i) {
                        if (boxes[i].active && boxes[i].pos == p) {
                            ch = boxes[i].verified ? boxes[i].real_id : boxes[i].id;
                            drawn = true; break;
                        }
                    }
                    if (!drawn) {
                         for(int i=0; i<bomb_count; ++i) {
                            if (bombs[i] == p) { ch = '*'; drawn = true; break; }
                        }
                    }
                    if (!drawn) {
                        for(int i=0; i<target_count; ++i) {
                            if (targets[i].pos == p) {
                                ch = targets[i].verified ? targets[i].real_id : targets[i].id;
                                drawn = true; break;
                            }
                        }
                    }
                }
                line_buf[len++] = ch;
            }
        }
        // Pad to column 30 for logs
        while (len < 30) line_buf[len++] = ' ';
        line_buf[len++] = '|';
        line_buf[len++] = ' ';
        
        // 2. Print Log Part
        // Use circular buffer from log_head backwards
        // Let's print latest at TOP (r=0) to match scrolling log
        int log_idx = (log_head - r + LOG_HISTORY) % LOG_HISTORY;
        
        const char* msg = log_buffer[log_idx];
        int msg_len = strlen(msg);
        for(int k=0; k<msg_len && len < 250; ++k) {
            line_buf[len++] = msg[k];
        }
        
        line_buf[len] = '\0';
        // Add ANSI Clear Line
        rt_kprintf("%s\033[K\n", line_buf);
    }
    // Clear any extra lines below if needed (optional)
    rt_kprintf("\033[J"); 
#endif
}

SimpleVector<point> SemanticSolver::bfs_path_ignore_boxes(point start, point end) {
    static bool visited[32][32];
    static point parent[32][32];
    
    for(int i=0; i<rows && i<32; ++i)
        for(int j=0; j<cols && j<32; ++j) visited[i][j] = false;
        
    SimpleQueue<point> q;
    q.push(start);
    visited[start.x][start.y] = true;
    
    while (!q.empty()) {
        point curr = q.front();
        q.pop();
        
        if (curr == end) {
            SimpleVector<point> path;
            point p = end;
            while (p != start) {
                path.push_back(p);
                p = parent[p.x][p.y];
            }
            path.push_back(start);
            SimpleVector<point> reversed_path;
            for(int i=path.size-1; i>=0; --i) reversed_path.push_back(path[i]);
            return reversed_path;
        }
        
        SimpleVector<point> neighbors = get_neighbors(curr);
        for(int i=0; i<neighbors.size; ++i) {
            point next = neighbors[i];
            if (!visited[next.x][next.y]) {
                visited[next.x][next.y] = true;
                parent[next.x][next.y] = curr;
                q.push(next);
            }
        }
    }
    return SimpleVector<point>(0);
}

// A* Node wrapper for manual heap
struct AStarNode {
    point p;
    int g;
    int f;
    point parent;
};

SimpleVector<point> SemanticSolver::astar_path_through_walls(point start, point end) {
    // 寻找穿墙路径，主要目的是识别阻挡墙
    // 忽略其他箱子的阻挡（视为可移动障碍，代价较高但非无限）
    // 墙壁视为可穿越障碍，代价高
    
    SimpleVector<AStarNode> open_list;
    open_list.push_back({start, 0, heuristic(start, end), point(-1,-1)});
    
    static int g_score[32][32];
    static point parent_map[32][32];
    static bool in_open_list[32][32]; // 简单的优化，防止重复加入
    
    for(int i=0; i<32; ++i)
        for(int j=0; j<32; ++j) {
            g_score[i][j] = 999999;
            in_open_list[i][j] = false;
        }
        
    g_score[start.x][start.y] = 0;
    in_open_list[start.x][start.y] = true;
    
    while (!open_list.empty()) {
        int min_idx = 0;
        int min_f = open_list[0].f;
        for(int i=1; i<open_list.size; ++i) {
            if (open_list[i].f < min_f) {
                min_f = open_list[i].f;
                min_idx = i;
            }
        }
        
        AStarNode current = open_list[min_idx];
        // 移除最小元素
        open_list[min_idx] = open_list[open_list.size - 1];
        open_list.size--;
        in_open_list[current.p.x][current.p.y] = false; // 虽然不再 open_list 中，但 g_score 仍记录
        
        if (current.p == end) {
            SimpleVector<point> path;
            point p = end;
            while (p != start) {
                path.push_back(p);
                p = parent_map[p.x][p.y];
            }
            SimpleVector<point> reversed_path;
            for(int i=path.size-1; i>=0; --i) reversed_path.push_back(path[i]);
            return reversed_path;
        }
        
        int dr[] = {-1, 1, 0, 0};
        int dc[] = {0, 0, -1, 1};
        
        for (int i = 0; i < 4; ++i) {
            point next(current.p.x + dr[i], current.p.y + dc[i]);
            
            if (next.x < 0 || next.x >= rows || next.y < 0 || next.y >= cols) continue;
            
            // 计算代价
            int step_cost = 10;
            
            // 墙壁代价高
            if (is_wall(next.x, next.y)) step_cost += 1000;
            
            // 其他箱子代价中等（假设可以推开）
            bool is_box = false;
            for(int k=0; k<box_count; ++k) {
                if (boxes[k].active && boxes[k].pos == next && next != end) {
                    is_box = true; break;
                }
            }
            if (is_box) step_cost += 500;
            
            // 炸弹视为普通物体，如果它是目标或者是障碍
            bool is_bomb_obs = false;
            for(int k=0; k<bomb_count; ++k) {
                if (bombs[k] == next) { is_bomb_obs = true; break; }
            }
            if (is_bomb_obs) step_cost += 500;
            
            int tentative_g = current.g + step_cost;
            
            if (tentative_g < g_score[next.x][next.y]) {
                parent_map[next.x][next.y] = current.p;
                g_score[next.x][next.y] = tentative_g;
                
                // 只有当不在 open_list 中，或者虽然在但 g 更优时（这里我们简化，总是加入，依靠 g_score 过滤旧的劣质路径）
                // 为了避免 open_list 膨胀，如果已经在里面，可以不加，因为我们总是取最小 f。
                // 但是如果更新了 g，f 也会变小，可能需要重新排序。这里简化处理：总是加入。
                open_list.push_back({next, tentative_g, tentative_g + heuristic(next, end), current.p});
            }
        }
    }
    return SimpleVector<point>(0);
}

int SemanticSolver::get_path_cost(point start, point end) {
    SimpleVector<point> path = astar_path_through_walls(start, end);
    if (path.empty()) return 999999;
    
    int cost = 0;
    for(int i=0; i<path.size; ++i) {
        if (is_wall(path[i].x, path[i].y)) cost += 1000;
        else cost += 10;
        
        // 检查是否是箱子
        bool is_box = false;
        for(int k=0; k<box_count; ++k) {
            if (boxes[k].active && boxes[k].pos == path[i] && path[i] != end) {
                is_box = true; break;
            }
        }
        if (is_box) cost += 500;
    }
    return cost;
}

int SemanticSolver::calculate_bomb_benefit(point bomb_target_pos, point box_pos, point box_target) {
    // 模拟炸弹在 bomb_target_pos 爆炸后的收益
    // 1. 移除 3x3 范围内的墙
    // 2. 计算 box_pos 到 box_target 的新路径代价
    // 3. Benefit = Old_Cost - New_Cost
    
    int old_cost = get_path_cost(box_pos, box_target);
    if (old_cost >= 999999) old_cost = 20000; // 设为一个较大的有限值，表示不可达但不是无穷
    
    // 临时修改 grid
    int dr[] = {-1, -1, -1, 0, 0, 0, 1, 1, 1};
    int dc[] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
    SimpleVector<point> removed;
    
    for(int k=0; k<9; ++k) {
        point p(bomb_target_pos.x + dr[k], bomb_target_pos.y + dc[k]);
        if (p.x <= 0 || p.x >= rows-1 || p.y <= 0 || p.y >= cols-1) continue; // 边界墙不能炸
        if (grid[p.x][p.y] == '#') {
            grid[p.x][p.y] = '-';
            removed.push_back(p);
        }
    }
    
    // 如果没有炸掉任何墙，收益为 0 (除非是为了清除炸弹本身，但在本函数中只计算路径收益)
    if (removed.size == 0) return 0;
    
    int new_cost = get_path_cost(box_pos, box_target);
    
    // 恢复 grid
    for(int i=0; i<removed.size; ++i) {
        grid[removed[i].x][removed[i].y] = '#';
    }
    
    int benefit = old_cost - new_cost;
    // 加上炸掉墙本身的固定收益（鼓励炸墙）
    benefit += removed.size * 50;
    
    return benefit;
}

SimpleVector<point> SemanticSolver::get_walls_in_path(const SimpleVector<point>& path) {
    SimpleVector<point> walls_list;
    for(int i=0; i<path.size; ++i) {
        if (is_wall(path[i].x, path[i].y)) {
             bool exists = false;
             for(int k=0; k<walls_list.size; ++k) {
                 if (walls_list[k] == path[i]) { exists = true; break; }
             }
             if (!exists) walls_list.push_back(path[i]);
        }
    }
    return walls_list;
}

void SemanticSolver::compute_reachable(point start, bool visited[32][32]) {
    for(int i=0; i<32; ++i)
        for(int j=0; j<32; ++j) visited[i][j] = false;
        
    SimpleQueue<point> q;
    q.push(start);
    visited[start.x][start.y] = true;
    
    while (!q.empty()) {
        point curr = q.front();
        q.pop();
        
        SimpleVector<point> neighbors = get_neighbors(curr);
        for(int i=0; i<neighbors.size; ++i) {
            point next = neighbors[i];
            
            if (visited[next.x][next.y]) continue;
            
            bool blocked = false;
            for(int b=0; b<box_count; ++b) {
                if (boxes[b].active && boxes[b].pos == next) { blocked = true; break; }
            }
            if (blocked) continue;
            
            for(int b=0; b<bomb_count; ++b) {
                if (bombs[b] == next) { blocked = true; break; }
            }
            if (blocked) continue;
            
            visited[next.x][next.y] = true;
            q.push(next);
        }
    }
}

int SemanticSolver::count_pushable_moves_for_box(char box_id, int map_idx) {
    point box_pos = (map_idx >= 0) ? get_box_pos_by_map_idx(map_idx)
                                     : get_box_pos(box_id);
    if (box_pos.x == -1) return 0;
    
    bool reachable[32][32];
    compute_reachable(player, reachable);
    
    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};
    
    int total = 0;
    for(int k=0; k<4; ++k) {
        point dest(box_pos.x + dr[k], box_pos.y + dc[k]);
        point push_from(box_pos.x - dr[k], box_pos.y - dc[k]);
        
        if (dest.x < 0 || dest.x >= rows || dest.y < 0 || dest.y >= cols) continue;
        if (push_from.x < 0 || push_from.x >= rows || push_from.y < 0 || push_from.y >= cols) continue;
        
        if (is_wall(dest.x, dest.y)) continue;
        if (is_wall(push_from.x, push_from.y)) continue;
        
        // 检查是否被其他箱子或炸弹占据
        bool dest_occ = false;
        bool push_occ = false;
        
        for(int b=0; b<box_count; ++b) {
            if (boxes[b].active && boxes[b].pos == dest && boxes[b].id != box_id) dest_occ = true;
            if (boxes[b].active && boxes[b].pos == push_from && boxes[b].id != box_id) push_occ = true;
        }
        for(int b=0; b<bomb_count; ++b) {
            if (bombs[b] == dest) dest_occ = true;
            if (bombs[b] == push_from) push_occ = true;
        }
        
        if (dest_occ || push_occ) continue;
        
        if (push_from == player || reachable[push_from.x][push_from.y]) {
            total++;
        }
    }
    return total;
}

SimpleVector<SemanticSolver::Task> SemanticSolver::evaluate_tasks(const SimpleVector<int>& pending_tasks) {
    SimpleVector<Task> tasks;
    
    // 1. Identify Candidate Walls (Distance <= 4 from any bomb) - Logic from 0215Project
    SimpleVector<point> candidate_walls;
    if (bomb_count > 0) {
        for(int b=0; b<bomb_count; ++b) {
            point bomb = bombs[b];
            for(int r = bomb.x - 4; r <= bomb.x + 4; ++r) {
                for(int c = bomb.y - 4; c <= bomb.y + 4; ++c) {
                    if (r <= 0 || r >= rows-1 || c <= 0 || c >= cols-1) continue;
                    if (is_wall(r, c)) {
                        if (heuristic(bomb, point(r, c)) <= 4) {
                            bool exists = false;
                            for(int k=0; k<candidate_walls.size; ++k) {
                                if (candidate_walls[k] == point(r, c)) { exists = true; break; }
                            }
                            if (!exists) candidate_walls.push_back(point(r, c));
                        }
                    }
                }
            }
        }
    }
    
    // 1. 生成所有箱子任务
    for(int i=0; i<pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        char id = mapping[m].box;
        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        
        SimpleVector<point> ideal_path = bfs_path_ignore_boxes(box_pos, target_pos);
        int blocking_count = 0;
        
        if (!ideal_path.empty()) {
            for(int k=0; k<ideal_path.size; ++k) {
                for(int b=0; b<box_count; ++b) {
                    if (boxes[b].active && boxes[b].id != id && boxes[b].pos == ideal_path[k]) {
                        blocking_count++;
                    }
                }
            }
        } else {
             // 如果完全没有路径（被墙阻挡），设为高阻挡
             blocking_count = 999; 
        }

        int dist = heuristic(box_pos, target_pos);
        int prio = 10000 - (blocking_count * 1000) - dist;
        tasks.push_back({TaskType::TASK_BOX, id, m, target_pos, prio, 0, 0});
        
        // 2. 如果有炸弹，评估炸弹任务
        if (bomb_count > 0) {
            // A. Path-based Walls
            SimpleVector<point> path_with_walls = astar_path_through_walls(box_pos, target_pos);
            SimpleVector<point> walls_in_path = get_walls_in_path(path_with_walls);
            
            for(int w=0; w<walls_in_path.size; ++w) {
                point wall_pos = walls_in_path[w];
                int benefit = calculate_bomb_benefit(wall_pos, box_pos, target_pos);
                
                if (benefit > 0) {
                    int min_bomb_dist = 99999;
                    for(int b=0; b<bomb_count; ++b) {
                        int d = heuristic(bombs[b], wall_pos);
                        if (d < min_bomb_dist) min_bomb_dist = d;
                    }
                    
                    int bomb_prio = 5000 + benefit - (min_bomb_dist * 10);
                    tasks.push_back({TaskType::TASK_BOMB, '*', -1, wall_pos, bomb_prio, min_bomb_dist, benefit});
                }
            }
            
            // B. Mobility-based Candidate Walls (from 0215Project)
            if (candidate_walls.size > 0) {
                int before_mobility = count_pushable_moves_for_box(id, m);
                
                for(int w=0; w<candidate_walls.size; ++w) {
                    point wp = candidate_walls[w];
                    
                    // Skip if already added
                    bool already_added = false;
                    for(int t=0; t<tasks.size; ++t) {
                         if (tasks[t].type == TaskType::TASK_BOMB && tasks[t].target == wp) {
                             already_added = true; break;
                         }
                    }
                    if (already_added) continue;
                    
                    // Sim Explosion (3x3)
                    int r_dr[] = {-1, -1, -1, 0, 0, 0, 1, 1, 1};
                    int r_dc[] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
                    SimpleVector<point> removed;
                    
                    for(int r=0; r<9; ++r) {
                        point p(wp.x + r_dr[r], wp.y + r_dc[r]);
                        if (p.x <= 0 || p.x >= rows-1 || p.y <= 0 || p.y >= cols-1) continue;
                        if (grid[p.x][p.y] == '#') {
                            grid[p.x][p.y] = '-';
                            removed.push_back(p);
                        }
                    }
                    
                    if (removed.size > 0) {
                        int after_mobility = count_pushable_moves_for_box(id, m);
                        int gain = after_mobility - before_mobility;
                        
                        // Benefit: Mobility Gain * 800 + Walls Removed * 50
                        int benefit = gain * 800 + removed.size * 50;
                        
                        if (benefit > 0) {
                             int min_dist = 999;
                             for(int b=0; b<bomb_count; ++b) {
                                 int d = heuristic(bombs[b], wp);
                                 if (d < min_dist) min_dist = d;
                             }
                             
                             int bomb_prio = 5000 + benefit - (min_dist * 10);
                             tasks.push_back({TaskType::TASK_BOMB, '*', -1, wp, bomb_prio, min_dist, benefit});
                             
                             solver_log("[Plan] Bomb (%d,%d) Mob %d->%d G:%d Ben:%d", 
                                       wp.x, wp.y, before_mobility, after_mobility, gain, benefit);
                        }
                        
                        // Restore
                        for(int r=0; r<removed.size; ++r) {
                            grid[removed[r].x][removed[r].y] = '#';
                        }
                    }
                }
            }
        }
    }
    
    // 排序
    for(int i=0; i<tasks.size-1; ++i) {
        for(int j=i+1; j<tasks.size; ++j) {
            if (tasks[j].priority > tasks[i].priority) {
                Task temp = tasks[i];
                tasks[i] = tasks[j];
                tasks[j] = temp;
            }
        }
    }
    
    return tasks;
}

// -----------------------------------------------------------------------------
// Subtask Solver (BFS/A*)
// -----------------------------------------------------------------------------

struct StateNode {
    int f, g, h;
    point b_pos; // Box Position
    point p_pos; // Player Position
    SimpleVector<Action> path;
    int8_t last_push_dir;
    
    // Hash for set
    // For small maps, we can encode state in int?
    // 32x32 map -> 5 bits for x, 5 bits for y.
    // Box (10 bits) + Player (10 bits) = 20 bits. Fits in int.
    int hash() const {
        return (b_pos.x << 15) | (b_pos.y << 10) | (p_pos.x << 5) | p_pos.y;
    }
};

SemanticSolver::SubtaskResult SemanticSolver::solve_subtask(char box_id, int map_idx, point target_pos_override) {
    point box_pos = (map_idx >= 0) ? get_box_pos_by_map_idx(map_idx)
                                     : get_box_pos(box_id);
    point target_pos;
    bool target_found = false;
    
    if (target_pos_override.x != -1) {
        target_pos = target_pos_override;
        target_found = true;
    } else if (map_idx >= 0) {
        target_pos = get_target_pos_by_map_idx(map_idx);
        target_found = (target_pos.x != -1);
    } else {
        for(int m=0; m<mapping_count; ++m) {
            if (mapping[m].box == box_id) {
                for(int t=0; t<target_count; ++t) {
                    if (targets[t].id == mapping[m].target) {
                        target_pos = targets[t].pos;
                        target_found = true;
                        break;
                    }
                }
                break;
            }
        }
    }
    
    if (!target_found) return {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    
    PRINT_MSG("Solving Subtask: %c at (%d,%d) -> (%d,%d)\n", box_id, box_pos.x, box_pos.y, target_pos.x, target_pos.y);
    
    SubtaskResult res = solve_subtask_by_pos(box_pos, target_pos);
    res.box_char = box_id;
    res.map_idx = map_idx;
    return res;
}
// BFS 距离表缓存 — 按 target_pos 索引，纯墙（与箱子无关），
// classic_solve_greedy 在每轮迭代开始时失效之。
static point   s_cached_goal_target = {-1, -1};
static int16_t s_cached_goal_dist[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];

SemanticSolver::SubtaskResult SemanticSolver::solve_subtask_by_pos(point start_pos, point target_pos) {
    point box_pos = start_pos;
    char box_char = '?'; // Unknown or irrelevant
    
    // Identify char for logging or bomb check
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].active && boxes[i].pos == start_pos) {
            box_char = boxes[i].id;
            break;
        }
    }
    if (box_char == '?') {
        for(int i=0; i<bomb_count; ++i) {
            if (bombs[i] == start_pos) {
                box_char = '*';
                break;
            }
        }
    }
    
    // Prepare obstacles
    SimpleVector<point> other_boxes;
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].active && boxes[i].pos != start_pos) other_boxes.push_back(boxes[i].pos);
    }
    for(int i=0; i<bomb_count; ++i) {
        if (bombs[i] != start_pos) other_boxes.push_back(bombs[i]);
    }
    
    bool is_bomb_task = is_wall(target_pos.x, target_pos.y);

    /* ------------------------------------------------------------------
     * C-2: 启发函数升级——target 反向 BFS 避墙避 box 距离表
     *   原实现：heuristic() = Manhattan，对于有墙/有霁的地图偏低，扩张量大
     *   新实现：入口做 1 次 BFS——起点 target_pos，邻居避开 wall +
     *         other_boxes（subtask 内其他箱不动），得 dist 表；
     *         每次扩展 O(1) 查表，仍 admissible（下界）
     *   特殊：bomb task 下 target 本身是 wall，仔细以 target 为 dist=0 起点
     *         即可，邻居扩展时仍检查 is_wall，只有起点 wall 不检查
     *   不可达 fallback：表中为 -1 时退回 Manhattan（避免错误无穷大）
     *   优化：按 target_pos 缓存纯墙 BFS 表，Hungarian 阶段同一目标被重复
     *         BFS N 次，缓存后仅首次 BFS，后续 O(rows×cols) 拷贝。
     * ------------------------------------------------------------------ */
    static int16_t goal_dist_tbl[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];

#ifdef CLASSIC_BFS_CACHE
    if (s_cached_goal_target == target_pos) {
        for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri)
            for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci)
                goal_dist_tbl[ri][ci] = s_cached_goal_dist[ri][ci];
    } else
#endif
    {
        for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri)
            for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci)
                goal_dist_tbl[ri][ci] = -1;
        {
            SimpleQueue<point> gq;
            if (target_pos.x >= 0 && target_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                target_pos.y >= 0 && target_pos.y < SOLVER_REPLAY_MAX_COLS &&
                target_pos.x < rows && target_pos.y < cols) {
                goal_dist_tbl[target_pos.x][target_pos.y] = 0;
                gq.push(target_pos);
            }
            const int g_dr[4] = {-1, 1, 0, 0};
            const int g_dc[4] = {0, 0, -1, 1};
            while (!gq.empty()) {
                point cp = gq.front(); gq.pop();
                for (int d = 0; d < 4; ++d) {
                    point np(cp.x + g_dr[d], cp.y + g_dc[d]);
                    if (np.x < 0 || np.y < 0) continue;
                    if (np.x >= rows || np.y >= cols) continue;
                    if (np.x >= SOLVER_REPLAY_MAX_ROWS || np.y >= SOLVER_REPLAY_MAX_COLS) continue;
                    if (is_wall(np.x, np.y)) continue;
#ifdef CLASSIC_BFS_CACHE
                    // 纯墙 BFS：不回避箱子，使缓存与箱位置无关
#else
                    {
                        bool blocked = false;
                        for (int k = 0; k < other_boxes.size; ++k) {
                            if (other_boxes[k] == np) { blocked = true; break; }
                        }
                        if (blocked) continue;
                    }
#endif
                    if (goal_dist_tbl[np.x][np.y] != -1) continue;
                    goal_dist_tbl[np.x][np.y] = (int16_t)(goal_dist_tbl[cp.x][cp.y] + 1);
                    gq.push(np);
                }
            }
        }
#ifdef CLASSIC_BFS_CACHE
        for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri)
            for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci)
                s_cached_goal_dist[ri][ci] = goal_dist_tbl[ri][ci];
        s_cached_goal_target = target_pos;
#endif
    }
    #define GOAL_H(bp)  \
        (((bp).x >= 0 && (bp).x < SOLVER_REPLAY_MAX_ROWS && \
          (bp).y >= 0 && (bp).y < SOLVER_REPLAY_MAX_COLS && \
          goal_dist_tbl[(bp).x][(bp).y] >= 0) \
            ? (int)goal_dist_tbl[(bp).x][(bp).y] \
            : (abs((bp).x - target_pos.x) + abs((bp).y - target_pos.y)))

    SimpleVector<StateNode> open_list;
    SimpleVector<Action> initial_path;
    int h_val = GOAL_H(box_pos);
    open_list.push_back({h_val * PLAN_COST_PUSH_STEP, 0,
                         h_val * PLAN_COST_PUSH_STEP,
                         box_pos, player, initial_path, -1});

    int max_open_size = open_list.size;

    /* ------------------------------------------------------------------
     * A* 子任务 best-g 表 —— 2026-05 优化（A-1 + A-2）
     *   维度：12x16x12x16（与 SOLVER_REPLAY_MAX_ROWS/COLS 对齐）
     *   存储：AT_OCRAM_SECTION 放在 OCRAM（512KB 段），无需 SDRAM cache flush
     *   清零：version 戳（uint16_t）；每次 solve 仅 ++ver，版本回绕时再 memset
     *   原实现：32x32x32x32 bool 放 SDRAM，每次 memset 1MB + DCache flush，极慢
     *   占用：seen + best_g 两张 uint16 表，
     *         12*16*12*16*2*2 = 147,456 B ≈ 144 KB。
     *   原 visited 在首次到达时封死状态，会错过同一 (box,player) 的
     *   更低动作总代价路径；best-g 与 score_plan_actions 的代价语义一致。
     * ------------------------------------------------------------------ */
    #define SUBTASK_VIS_R SOLVER_REPLAY_MAX_ROWS  /* 12 */
    #define SUBTASK_VIS_C SOLVER_REPLAY_MAX_COLS  /* 16 */
    AT_OCRAM_SECTION(static uint16_t subtask_seen_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]);
    AT_OCRAM_SECTION(static uint16_t subtask_best_g_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]);
    static uint16_t subtask_visited_version = 0;

    /* 推进版本号；若回绕到 0，则做一次性全量清零，避免把历史 0 误认为已访问 */
    ++subtask_visited_version;
    if (subtask_visited_version == 0) {
        memset(subtask_seen_table, 0, sizeof(subtask_seen_table));
        subtask_visited_version = 1;
    }
    const uint16_t cur_ver = subtask_visited_version;

    /* best-g 表：同一 (box, player) 状态只在总代价更低时重新入队。 */
    #define VIS_IN_BOUND(bx, by, px, py) \
        ((bx) >= 0 && (bx) < SUBTASK_VIS_R && (by) >= 0 && (by) < SUBTASK_VIS_C && \
         (px) >= 0 && (px) < SUBTASK_VIS_R && (py) >= 0 && (py) < SUBTASK_VIS_C)
    #define VIS_GET_G(bx, by, px, py) \
        (VIS_IN_BOUND(bx, by, px, py) && \
         subtask_seen_table[bx][by][px][py] == cur_ver ? \
            (int)subtask_best_g_table[bx][by][px][py] : CLASSIC_INF_COST)
    #define VIS_SET_G(bx, by, px, py, gv) \
        do { if (VIS_IN_BOUND(bx, by, px, py)) { \
                subtask_seen_table[bx][by][px][py] = cur_ver; \
                subtask_best_g_table[bx][by][px][py] = \
                    (uint16_t)(((gv) > 65534) ? 65534 : (gv)); \
             } } while (0)

    VIS_SET_G(box_pos.x, box_pos.y, player.x, player.y, 0);

    int iterations = 0;
    
    while (!open_list.empty()) {
        iterations++;
        if (iterations > 10000) { // Increased limit
            PRINT_MSG("Subtask Timeout! Iterations > 10000\n");
             break;
        }

        // Pop Min F (Linear Scan)
        int min_idx = 0;
        int min_f = open_list[0].f;
        for(int i=1; i<open_list.size; ++i) {
            if (open_list[i].f < min_f) {
                min_f = open_list[i].f;
                min_idx = i;
            }
        }
        
        StateNode curr = open_list[min_idx];
        // Remove
        open_list[min_idx] = open_list[open_list.size - 1];
        open_list.size--;
        
        // Check Goal
        if (curr.b_pos == target_pos) {
            // Found!
            if (debug_stats) SDBG_LOG("[SDBG] Subtask OK: iters=%d, max_open=%d\n", iterations, max_open_size);
            return {true, box_char, -1, curr.b_pos, curr.path, curr.p_pos};
        }

        /* ------------------------------------------------------------------
         * 预计算玩家可达距离图 (B-2 优化)
         *   原实现：4 个推动方向每个都调 bfs_path(curr.p_pos, push_pos, obs)
         *              → 同一 curr 下 4 次独立全图 BFS，大量重复
         *   新实现：每个 curr pop 后做一次 multi-source式 BFS，填满全图
         *              dist + parent 表；4 个方向概 O(1) 查表 + O(path) 重建
         *   效果：BFS 调用减少 3/4；player_obs 仅构造一次
         *   存储：static 局部数组，维度对齐 SOLVER_REPLAY_MAX_*
         * ------------------------------------------------------------------ */
        static int16_t player_dist[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        static point   player_parent[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];

        /* 重置距离表：-1 表示不可达（仅需实际 rows×cols 范围） */
        for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri) {
            for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci) {
                player_dist[ri][ci] = -1;
            }
        }

        /* 玩家障碍物：other_boxes + 当前箱子位置（对 4 个方向均相同，提到循环外） */
        SimpleVector<point> player_obs_cached = other_boxes;
        player_obs_cached.push_back(curr.b_pos);

        {
            SimpleQueue<point> bfs_q;
            if (curr.p_pos.x >= 0 && curr.p_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                curr.p_pos.y >= 0 && curr.p_pos.y < SOLVER_REPLAY_MAX_COLS) {
                player_dist[curr.p_pos.x][curr.p_pos.y] = 0;
                player_parent[curr.p_pos.x][curr.p_pos.y] = point(-1, -1);
                bfs_q.push(curr.p_pos);
            }
            while (!bfs_q.empty()) {
                point cur_pt = bfs_q.front();
                bfs_q.pop();
                SimpleVector<point> nbs = get_neighbors(cur_pt);
                for (int ni = 0; ni < nbs.size; ++ni) {
                    point nx = nbs[ni];
                    if (nx.x < 0 || nx.x >= SOLVER_REPLAY_MAX_ROWS ||
                        nx.y < 0 || nx.y >= SOLVER_REPLAY_MAX_COLS) continue;
                    if (player_dist[nx.x][nx.y] != -1) continue;
                    bool is_obs = false;
                    for (int k = 0; k < player_obs_cached.size; ++k) {
                        if (player_obs_cached[k] == nx) { is_obs = true; break; }
                    }
                    if (is_obs) continue;
                    player_dist[nx.x][nx.y]   = player_dist[cur_pt.x][cur_pt.y] + 1;
                    player_parent[nx.x][nx.y] = cur_pt;
                    bfs_q.push(nx);
                }
            }
        }

        // Expand Pushes
        int dr[] = {-1, 1, 0, 0};
        int dc[] = {0, 0, -1, 1};

        // 统一方向评分：h_after（趋近目标）为主，mobility（二步前向自由度）为辅。
        // 连续性奖励鼓励后续推箱保持方向，减少转弯。
        int mobility[4] = {0, 0, 0, 0};
        int h_after[4] = {9999, 9999, 9999, 9999};
        for (int d = 0; d < 4; ++d) {
            point nb(curr.b_pos.x + dr[d], curr.b_pos.y + dc[d]);
            point pp(curr.b_pos.x - dr[d], curr.b_pos.y - dc[d]);
            if (nb.x < 0 || nb.x >= rows || nb.y < 0 || nb.y >= cols) continue;
            if (is_wall(nb.x, nb.y)) continue;
            if (pp.x < 0 || pp.x >= rows || pp.y < 0 || pp.y >= cols) continue;
            if (is_wall(pp.x, pp.y)) continue;

            {
                int h_val = GOAL_H(nb);
                int aligned = (abs(nb.x - target_pos.x) == 0 || abs(nb.y - target_pos.y) == 0) ? 0 : 1;
                h_after[d] = h_val * 2 + aligned;
            }

            auto mob_at = [&](point pos, int rev) -> int {
                int cnt = 0;
                for (int d2 = 0; d2 < 4; ++d2) {
                    if (d2 == rev) continue;
                    point nb2(pos.x + dr[d2], pos.y + dc[d2]);
                    point pp2(pos.x - dr[d2], pos.y - dc[d2]);
                    if (nb2.x < 0 || nb2.x >= rows || nb2.y < 0 || nb2.y >= cols) continue;
                    if (is_wall(nb2.x, nb2.y)) continue;
                    if (pp2.x < 0 || pp2.x >= rows || pp2.y < 0 || pp2.y >= cols) continue;
                    if (is_wall(pp2.x, pp2.y)) continue;
                    ++cnt;
                }
                return cnt;
            };

            int m1 = mob_at(nb, d ^ 1);
            if (m1 == 0) { mobility[d] = 0; continue; }

            point nb2(nb.x + dr[d], nb.y + dc[d]);
            if (nb2.x < 0 || nb2.x >= rows || nb2.y < 0 || nb2.y >= cols) {
                mobility[d] = m1; continue;
            }
            if (is_wall(nb2.x, nb2.y)) {
                mobility[d] = m1; continue;
            }
            int m2 = mob_at(nb2, d ^ 1);
            mobility[d] = m1 < m2 ? m1 : m2;
        }

        // 评分 = continuity_bonus − h_after×4 + mobility（越高越优）
        int sorted[4] = {0, 1, 2, 3};
        for (int a = 0; a < 3; ++a)
            for (int b = a + 1; b < 4; ++b) {
                int da = sorted[a], db = sorted[b];
                int ca = (curr.last_push_dir >= 0 && da == curr.last_push_dir) ? 8 : 0;
                int cb = (curr.last_push_dir >= 0 && db == curr.last_push_dir) ? 8 : 0;
                int sa = ca - h_after[da] * 4 + mobility[da];
                int sb = cb - h_after[db] * 4 + mobility[db];
                if (sb > sa) {
                    int t = sorted[a]; sorted[a] = sorted[b]; sorted[b] = t;
                }
            }
        int dir_order[4];
        for (int d = 0; d < 4; ++d) dir_order[d] = sorted[d];
#if SDBG_DIR_SCORE_VERBOSE
        SDBG_LOG("[SDBG] DIR_SCORE box(%d,%d) tgt(%d,%d) mob[%d,%d,%d,%d] h[%d,%d,%d,%d] ord[%d,%d,%d,%d]\n",
            (int)curr.b_pos.x, (int)curr.b_pos.y, (int)target_pos.x, (int)target_pos.y,
            mobility[0], mobility[1], mobility[2], mobility[3],
            h_after[0], h_after[1], h_after[2], h_after[3],
            dir_order[0], dir_order[1], dir_order[2], dir_order[3]);
#endif

        for(int di=0; di<4; ++di) {
            int i = dir_order[di];
            point next_box(curr.b_pos.x + dr[i], curr.b_pos.y + dc[i]);
            point push_pos(curr.b_pos.x - dr[i], curr.b_pos.y - dc[i]); // Player stands here
            
            // Check boundaries
            if (next_box.x < 0 || next_box.x >= rows || next_box.y < 0 || next_box.y >= cols) continue;
            if (push_pos.x < 0 || push_pos.x >= rows || push_pos.y < 0 || push_pos.y >= cols) continue;
            
            // Check Walls (Box cannot move into wall, UNLESS it is a bomb targeting that wall)
            bool wall_collision = is_wall(next_box.x, next_box.y);
            if (wall_collision) {
                if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                    // This is valid: Bomb moves into target wall
                } else {
                    continue; // Normal box cannot hit wall
                }
            }
            
            // Check Obstacles (Other boxes)
            bool obs_collision = false;
            for(int k=0; k<other_boxes.size; ++k) {
                if (other_boxes[k] == next_box) { obs_collision = true; break; }
            }
            if (obs_collision) continue;
            
            // Check Obstacles at PushFrom (Except Player)
            obs_collision = false;
            for(int k=0; k<other_boxes.size; ++k) {
                if (other_boxes[k] == push_pos) { obs_collision = true; break; }
            }
            if (obs_collision) continue;
            
            // Check Player Reachability（B-2：O(1) 查 dist 表 + O(path) 回溯 parent 重建）
            // 原实现：每个方向都拼装 player_obs（other_boxes + curr.b_pos）并调 bfs_path
            // 等价性：与 bfs_path 使用相同的障碍集和四连通规则，路径为 start..end 包含两端的序列
            bool player_reachable = false;
            SimpleVector<point> p_path;
            if (curr.p_pos == push_pos) {
                // 玩家已在推动位。保持与原实现一致：p_path 为空，无 MOVE action。
                player_reachable = true;
            } else if (push_pos.x >= 0 && push_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                       push_pos.y >= 0 && push_pos.y < SOLVER_REPLAY_MAX_COLS &&
                       player_dist[push_pos.x][push_pos.y] != -1) {
                // 从 push_pos 回溯至 curr.p_pos，重建 path
                SimpleVector<point> reversed;
                point p = push_pos;
                int guard = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS + 8;
                while (!(p == curr.p_pos) && guard-- > 0) {
                    reversed.push_back(p);
                    point par = player_parent[p.x][p.y];
                    if (par.x < 0) break;
                    p = par;
                }
                if (p == curr.p_pos) {
                    reversed.push_back(curr.p_pos);
                    for (int ri = reversed.size - 1; ri >= 0; --ri) {
                        p_path.push_back(reversed[ri]);
                    }
                    player_reachable = true;
                    p_path = reduce_path_turns(p_path, player_obs_cached);
                }
            }

            if (player_reachable) {
                // 有效推箱
                StateNode next_node;
                int walk_steps = (p_path.size > 1) ? (p_path.size - 1) : 0;
                int step_cost = walk_steps * PLAN_COST_MOVE_STEP + PLAN_COST_PUSH_STEP;
                if (curr.last_push_dir < 0) {
                    step_cost += walk_steps * PLAN_COST_INITIAL_WALK_FACTOR;
                }

                next_node.g = curr.g + step_cost;
                if (next_node.g >= VIS_GET_G(next_box.x, next_box.y, curr.b_pos.x, curr.b_pos.y)) {
                    continue;
                }

                next_node.h = GOAL_H(next_box) * PLAN_COST_PUSH_STEP;
                next_node.f = next_node.g + next_node.h;
                next_node.b_pos = next_box;
                next_node.p_pos = curr.b_pos; // Player moves to where box was
                next_node.last_push_dir = i;
                next_node.path = curr.path;
                
                // Add Player Moves
                for(int k=1; k<p_path.size; ++k) { // Skip start pos (index 0)
                    // MOVE actions
                     next_node.path.push_back({ActionType::MOVE, p_path[k], 0, point()});
                }
                
                // Add Push Action (bomb: push into wall, then explode as separate step)
                Action push_action;
                push_action.type = ActionType::PUSH;
                push_action.pos = next_box; // Box moves to here
                push_action.box_char = box_char;
                push_action.player_to = curr.b_pos; // Player ends up here
                next_node.path.push_back(push_action);

                bool exploded = false;
                if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                    // Bomb reached target wall — push complete, now explode at wall.
                    // Separate EXPLODE action so sdbg replay shows bomb at wall
                    // before it disappears.
                    Action boom;
                    boom.type        = ActionType::EXPLODE;
                    boom.pos         = target_pos;       // explosion centre
                    boom.box_char    = '*';
                    boom.player_to   = curr.b_pos;       // player does not move
                    next_node.path.push_back(boom);
                    exploded = true;
                }

                // Mark best known cost for this state.
                VIS_SET_G(next_box.x, next_box.y, curr.b_pos.x, curr.b_pos.y, next_node.g);

                open_list.push_back(next_node);
                if (open_list.size > max_open_size) max_open_size = open_list.size;

                if (exploded) {
                     if (debug_stats) SDBG_LOG("[SDBG] Subtask OK(bomb): iters=%d, max_open=%d\n", iterations, max_open_size);
                     return {true, box_char, -1, next_box, next_node.path, next_node.p_pos};
                }
            }
        }
    }
    
    if (debug_stats) SDBG_LOG("[SDBG] Subtask FAIL: iters=%d, max_open=%d\n", iterations, max_open_size);
    #undef SUBTASK_VIS_R
    #undef SUBTASK_VIS_C
    #undef VIS_IN_BOUND
    #undef VIS_GET_G
    #undef VIS_SET_G
    #undef GOAL_H
    return {false, 0, -1, point(), SimpleVector<Action>(0), point()};
}

SimpleVector<point> SemanticSolver::get_neighbors(point p) {
    SimpleVector<point> res;
    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};
    
    for (int i = 0; i < 4; ++i) {
        point np(p.x + dr[i], p.y + dc[i]);
        if (!is_wall(np.x, np.y)) {
            res.push_back(np);
        }
    }
    return res;
}

SimpleVector<point> SemanticSolver::bfs_path(point start, point end, const SimpleVector<point>& obstacles) {
    // Custom BFS implementation
    // Using a simple fixed-size visited array to avoid Set
    // Assuming max map size 32x32
    static bool visited[32][32];
    static point parent[32][32];
    
    for(int i=0; i<rows && i<32; ++i)
        for(int j=0; j<cols && j<32; ++j) visited[i][j] = false;
        
    SimpleQueue<point> q;
    q.push(start);
    visited[start.x][start.y] = true;
    
    while (!q.empty()) {
        point curr = q.front();
        q.pop();
        
        if (curr == end) {
            SimpleVector<point> path;
            point p = end;
            while (p != start) {
                path.push_back(p);
                p = parent[p.x][p.y];
            }
            path.push_back(start);
            // Reverse
            SimpleVector<point> reversed_path;
            for(int i=path.size-1; i>=0; --i) reversed_path.push_back(path[i]);
            return reduce_path_turns(reversed_path, obstacles);
        }
        
        SimpleVector<point> neighbors = get_neighbors(curr);
        for(int i=0; i<neighbors.size; ++i) {
            point next = neighbors[i];
            
            // Check dynamic obstacles
            bool is_obstacle = false;
            for(int k=0; k<obstacles.size; ++k) {
                if (obstacles[k] == next) { is_obstacle = true; break; }
            }
            
            if (!is_obstacle && !visited[next.x][next.y]) {
                visited[next.x][next.y] = true;
                parent[next.x][next.y] = curr;
                q.push(next);
            }
        }
    }
    return SimpleVector<point>(0);
}

void SemanticSolver::build_identification_obstacles(SimpleVector<point>& obstacles) {
    obstacles.clear();
    for (int k = 0; k < box_count; ++k) {
        if (boxes[k].active) obstacles.push_back(boxes[k].pos);
    }
    for (int k = 0; k < bomb_count; ++k) {
        obstacles.push_back(bombs[k]);
    }
}

bool SemanticSolver::find_best_observation_path(point current_pos, point target_pos,
                                                const SimpleVector<point>& obstacles,
                                                point* best_neighbor,
                                                SimpleVector<point>* best_path,
                                                int* best_cost) {
    if (!best_neighbor || !best_path || !best_cost) return false;

    *best_neighbor = point(-1, -1);
    *best_cost = 999999;
    best_path->clear();

    SimpleVector<point> neighbors = get_neighbors(target_pos);
    for (int n = 0; n < neighbors.size; ++n) {
        point nb = neighbors[n];
        bool blocked = false;
        for (int k = 0; k < obstacles.size; ++k) {
            if (obstacles[k] == nb) {
                blocked = true;
                break;
            }
        }
        if (blocked) continue;

        SimpleVector<point> candidate_path(0);
        int candidate_cost = 0;
        if (current_pos == nb) {
            candidate_path.push_back(current_pos);
        } else {
#if SEMANTIC_OBSERVE_PATH_OPT
            int dr_nb = nb.x - current_pos.x;
            int dc_nb = nb.y - current_pos.y;
            int sr = (dr_nb > 0) ? 1 : ((dr_nb < 0) ? -1 : 0);
            int sc = (dc_nb > 0) ? 1 : ((dc_nb < 0) ? -1 : 0);
            int ar = abs(dr_nb);
            int ac = abs(dc_nb);

            auto check_point = [&](point p) -> bool {
                if (p == nb) return true;
                if (is_wall(p.x, p.y)) return false;
                for (int k = 0; k < obstacles.size; ++k) {
                    if (obstacles[k] == p) return false;
                }
                return true;
            };

            auto build_l_path = [&](bool row_first) -> bool {
                candidate_path.clear();
                point p = current_pos;
                candidate_path.push_back(p);
                if (row_first) {
                    for (int s = 0; s < ar; ++s) {
                        p.x += sr;
                        if (!check_point(p)) return false;
                        candidate_path.push_back(p);
                    }
                    for (int s = 0; s < ac; ++s) {
                        p.y += sc;
                        if (!check_point(p)) return false;
                        candidate_path.push_back(p);
                    }
                } else {
                    for (int s = 0; s < ac; ++s) {
                        p.y += sc;
                        if (!check_point(p)) return false;
                        candidate_path.push_back(p);
                    }
                    for (int s = 0; s < ar; ++s) {
                        p.x += sr;
                        if (!check_point(p)) return false;
                        candidate_path.push_back(p);
                    }
                }
                return true;
            };

            bool l_ok = build_l_path(true) || build_l_path(false);
            if (!l_ok) {
                candidate_path = bfs_path(current_pos, nb, obstacles);
                if (candidate_path.empty()) continue;
            }
            candidate_cost = ar + ac;
#else
            candidate_path = bfs_path(current_pos, nb, obstacles);
            if (candidate_path.empty()) continue;
            for (int i = 1; i < candidate_path.size; ++i) {
                candidate_cost += abs(candidate_path[i].x - candidate_path[i - 1].x) +
                                  abs(candidate_path[i].y - candidate_path[i - 1].y);
            }
#endif
        }

        if (candidate_cost < *best_cost ||
            (candidate_cost == *best_cost &&
             (best_neighbor->x == -1 ||
              heuristic(nb, target_pos) < heuristic(*best_neighbor, target_pos)))) {
            *best_cost = candidate_cost;
            *best_neighbor = nb;
            *best_path = candidate_path;
        }
    }

    return best_neighbor->x != -1;
}

bool SemanticSolver::collect_verified_semantic_slot_counts(int box_slot_count[10],
                                                           int target_slot_count[10]) const {
    if (!box_slot_count || !target_slot_count) return false;
    memset(box_slot_count, 0, sizeof(int) * 10);
    memset(target_slot_count, 0, sizeof(int) * 10);

    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active || !boxes[i].verified) continue;
        if (boxes[i].real_id < 'A' || boxes[i].real_id > 'J') return false;
        ++box_slot_count[boxes[i].real_id - 'A'];
    }

    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].verified) continue;
        if (targets[i].real_id < '0' || targets[i].real_id > '9') return false;
        ++target_slot_count[targets[i].real_id - '0'];
    }

    return true;
}

int SemanticSolver::semantic_observation_retry_penalty(bool is_box, int index) const {
    if (index < 0) return 0;

    if (is_box) {
        if (index >= box_count) return 0;
        int penalty = boxes[index].obs_attempts * 100000;
        if (boxes[index].obs_failed) penalty += 50000;
        return penalty;
    }

    if (index >= target_count) return 0;
    int penalty = targets[index].obs_attempts * 100000;
    if (targets[index].obs_failed) penalty += 50000;
    return penalty;
}

bool SemanticSolver::semantic_observation_retry_exhausted(bool is_box, int index) const {
    if (index < 0) return false;
    if (is_box) {
        if (index >= box_count) return false;
        return boxes[index].obs_attempts >= SEMANTIC_OBSERVE_MAX_RETRIES;
    }
    if (index >= target_count) return false;
    return targets[index].obs_attempts >= SEMANTIC_OBSERVE_MAX_RETRIES;
}

void SemanticSolver::mark_semantic_observation_success(bool is_box, int index, char real_id) {
    if (index < 0) return;

    if (is_box) {
        if (index >= box_count) return;
        boxes[index].real_id = real_id;
        boxes[index].verified = true;
        boxes[index].show_id = true;
        boxes[index].obs_failed = false;
        boxes[index].obs_attempts = 0;
        return;
    }

    if (index >= target_count) return;
    targets[index].real_id = real_id;
    targets[index].verified = true;
    targets[index].show_id = true;
    targets[index].obs_failed = false;
    targets[index].obs_attempts = 0;
}

void SemanticSolver::mark_semantic_observation_failure(bool is_box, int index) {
    if (index < 0) return;

    if (is_box) {
        if (index >= box_count) return;
        boxes[index].verified = false;
        boxes[index].real_id = 0;
        boxes[index].show_id = false;
        boxes[index].obs_failed = true;
        if (boxes[index].obs_attempts < 255) ++boxes[index].obs_attempts;
        return;
    }

    if (index >= target_count) return;
    targets[index].verified = false;
    targets[index].real_id = 0;
    targets[index].show_id = false;
    targets[index].obs_failed = true;
    if (targets[index].obs_attempts < 255) ++targets[index].obs_attempts;
}

bool SemanticSolver::apply_semantic_closure_inference() {
    int active_box_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++active_box_count;
    }
    if (active_box_count <= 0 || active_box_count != target_count) {
        return false;
    }

    int box_slot_count[10];
    int target_slot_count[10];
    if (!collect_verified_semantic_slot_counts(box_slot_count, target_slot_count)) {
        return false;
    }

    int unverified_boxes = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && !boxes[i].verified) {
            ++unverified_boxes;
        }
    }

    int unverified_targets = 0;
    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].verified) {
            ++unverified_targets;
        }
    }

    bool observed_counts_closed = true;
    for (int k = 0; k < 10; ++k) {
        if (box_slot_count[k] != target_slot_count[k]) {
            observed_counts_closed = false;
            break;
        }
    }

    if (observed_counts_closed &&
        unverified_boxes == 1 &&
        unverified_targets == 1) {
        int residual_box = -1;
        int residual_target = -1;

        for (int i = 0; i < box_count; ++i) {
            if (boxes[i].active && !boxes[i].verified) {
                residual_box = i;
                break;
            }
        }
        for (int i = 0; i < target_count; ++i) {
            if (!targets[i].verified) {
                residual_target = i;
                break;
            }
        }
        if (residual_box < 0 || residual_target < 0) {
            return false;
        }

        bool used_slot[10] = {0};
        for (int k = 0; k < 10; ++k) {
            used_slot[k] = (box_slot_count[k] > 0 || target_slot_count[k] > 0);
        }

        int synth_slot = 0;
        while (synth_slot < 10 && used_slot[synth_slot]) {
            ++synth_slot;
        }
        if (synth_slot >= 10) {
            SDBG_LOG("[OBS-CLOSURE] cannot infer final residual pair: no unused synthetic slot\n");
            return false;
        }

        mark_semantic_observation_success(true, residual_box, (char)('A' + synth_slot));
        mark_semantic_observation_success(false, residual_target, (char)('0' + synth_slot));
        SDBG_LOG("[OBS-CLOSURE] infer final residual pair box[%d]<->target[%d] as %c/%c\n",
                 residual_box,
                 residual_target,
                 (char)('A' + synth_slot),
                 (char)('0' + synth_slot));
        return true;
    }

    int pair_count[10];
    int confirmed_total = 0;
    for (int k = 0; k < 10; ++k) {
        pair_count[k] = (box_slot_count[k] > target_slot_count[k])
                        ? box_slot_count[k] : target_slot_count[k];
        confirmed_total += pair_count[k];
    }

    // If the observed count closure has not covered all pairs yet, there may be
    // unseen pair types. Inferring now would guess from absence, which is unsafe.
    if (confirmed_total != active_box_count) {
        return false;
    }

    bool changed = false;

    if (unverified_boxes > 0) {
        int missing_slots = 0;
        int missing_slot = -1;
        int missing_total = 0;
        for (int k = 0; k < 10; ++k) {
            int missing = pair_count[k] - box_slot_count[k];
            if (missing <= 0) continue;
            missing_slots++;
            missing_slot = k;
            missing_total += missing;
        }
        if (missing_total == unverified_boxes && missing_slots == 1) {
            for (int i = 0; i < box_count; ++i) {
                if (!boxes[i].active || boxes[i].verified) continue;
                mark_semantic_observation_success(true, i, (char)('A' + missing_slot));
                SDBG_LOG("[OBS-CLOSURE] infer box[%d] as %c by pair-count closure\n",
                         i, (char)('A' + missing_slot));
                changed = true;
            }
        }
    }

    if (unverified_targets > 0) {
        int missing_slots = 0;
        int missing_slot = -1;
        int missing_total = 0;
        for (int k = 0; k < 10; ++k) {
            int missing = pair_count[k] - target_slot_count[k];
            if (missing <= 0) continue;
            missing_slots++;
            missing_slot = k;
            missing_total += missing;
        }
        if (missing_total == unverified_targets && missing_slots == 1) {
            for (int i = 0; i < target_count; ++i) {
                if (targets[i].verified) continue;
                mark_semantic_observation_success(false, i, (char)('0' + missing_slot));
                SDBG_LOG("[OBS-CLOSURE] infer target[%d] as %c by pair-count closure\n",
                         i, (char)('0' + missing_slot));
                changed = true;
            }
        }
    }

    return changed;
}

bool SemanticSolver::infer_closure_unique_semantic_slots(bool infer_box_slot,
                                                         bool infer_target_slot,
                                                         int* inferred_box_idx,
                                                         int* inferred_target_idx) const {
    if (!infer_box_slot && !infer_target_slot) return false;
    if (infer_box_slot && !inferred_box_idx) return false;
    if (infer_target_slot && !inferred_target_idx) return false;
    if (inferred_box_idx) *inferred_box_idx = -1;
    if (inferred_target_idx) *inferred_target_idx = -1;

    int active_box_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++active_box_count;
    }
    if (active_box_count <= 0 || active_box_count != target_count || active_box_count > 10) {
        return false;
    }

    int box_slot_count[10];
    int target_slot_count[10];
    if (!collect_verified_semantic_slot_counts(box_slot_count, target_slot_count)) {
        return false;
    }

    bool closure_slot[10] = {0};
    int closure_count = 0;
    for (int k = 0; k < 10; ++k) {
        if (box_slot_count[k] > 0 || target_slot_count[k] > 0) {
            closure_slot[k] = true;
            ++closure_count;
        }
    }
    // 基于相机观察的闭包判定：配对规则 letter→digit 固定，
    // 观察到一个 slot 的箱子就暗示对应目标存在（反之亦然）。
    // confirmed[k] = max(箱观察数, 目标观察数)
    // 当 sum(confirmed[k]) == active_box_count 时，所有 real_id 的
    // 数量分布已完全确定，剩余未观察物品可通过排除法推断。
    int total_confirmed = 0;
    for (int k = 0; k < 10; ++k) {
        int conf = (box_slot_count[k] > target_slot_count[k])
                   ? box_slot_count[k] : target_slot_count[k];
        total_confirmed += conf;
    }
    if (total_confirmed < active_box_count) return false;

    int box_candidate = -1;
    int target_candidate = -1;
    for (int k = 0; k < 10; ++k) {
        if (!closure_slot[k]) continue;
        int confirmed = (box_slot_count[k] > target_slot_count[k])
                        ? box_slot_count[k] : target_slot_count[k];
        if (infer_box_slot && box_slot_count[k] < confirmed) {
            if (box_candidate >= 0) return false;
            box_candidate = k;
        }
        if (infer_target_slot && target_slot_count[k] < confirmed) {
            if (target_candidate >= 0) return false;
            target_candidate = k;
        }
    }

    if (infer_box_slot && box_candidate < 0) return false;
    if (infer_target_slot && target_candidate < 0) return false;
    if (inferred_box_idx) *inferred_box_idx = box_candidate;
    if (inferred_target_idx) *inferred_target_idx = target_candidate;
    return true;
}

bool SemanticSolver::plan_next_semantic_observation(ObservationPlan* plan) {
    if (!plan) return false;

    ObservationPlan best_plan;
    ObservationPlan fallback_plan;
    bool has_reachable = false;
    bool has_fallback = false;
    bool has_pending = false;
    int unv_box = 0;
    int unv_tgt = 0;
    int last_unv_box_idx = -1;
    int last_unv_tgt_idx = -1;

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    // 预先统计当前已观察到的各 slot 数量，用于停滞惩罚计算
    int box_slot_count[10];
    int target_slot_count[10];
    collect_verified_semantic_slot_counts(box_slot_count, target_slot_count);

    int active_box_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++active_box_count;
    }
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && !boxes[i].verified) {
            ++unv_box;
            last_unv_box_idx = i;
        }
    }
    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].verified) {
            ++unv_tgt;
            last_unv_tgt_idx = i;
        }
    }

    int confirmed_total = 0;
    int box_lag_total = 0;
    int target_lag_total = 0;
    int known_slot_count = 0;
    for (int k = 0; k < 10; ++k) {
        int confirmed = (box_slot_count[k] > target_slot_count[k])
                        ? box_slot_count[k] : target_slot_count[k];
        confirmed_total += confirmed;
        if (confirmed > 0) ++known_slot_count;
        if (box_slot_count[k] < target_slot_count[k]) {
            box_lag_total += target_slot_count[k] - box_slot_count[k];
        }
        if (target_slot_count[k] < box_slot_count[k]) {
            target_lag_total += box_slot_count[k] - target_slot_count[k];
        }
    }
    bool still_discovering_pair_types = (confirmed_total < active_box_count);

    auto observation_priority_bonus = [&](bool is_box) -> int {
        int bonus = 0;
        int side_unverified = is_box ? unv_box : unv_tgt;
        int side_observed_total = is_box
                                  ? (active_box_count - unv_box)
                                  : (target_count - unv_tgt);
        int side_lag = is_box ? box_lag_total : target_lag_total;
        int max_new_pair_types = active_box_count - confirmed_total;
        int side_new_type_capacity = side_unverified - side_lag;
        if (side_new_type_capacity < 0) side_new_type_capacity = 0;
        if (side_new_type_capacity > max_new_pair_types) {
            side_new_type_capacity = max_new_pair_types;
        }

        if (still_discovering_pair_types) {
            // Prefer the side that still has observations beyond known deficits;
            // those observations can increase confirmed_total and shorten Phase1.
            if (side_new_type_capacity > 0) {
                bonus += SEMANTIC_OBSERVE_INFO_WEIGHT;
                if (side_observed_total == 0) {
                    bonus += SEMANTIC_OBSERVE_SIDE_GAP_WEIGHT;
                }
            } else if (side_lag > 0) {
                bonus += SEMANTIC_OBSERVE_SIDE_GAP_WEIGHT;
            }
        } else {
            // Pair-type distribution is known; now close whichever side is behind.
            bonus += side_lag * SEMANTIC_OBSERVE_SIDE_GAP_WEIGHT;
        }

        if (is_box) {
            bonus += SEMANTIC_OBSERVE_BOX_ANCHOR_BONUS;
        }
        if (known_slot_count == 0 && is_box) {
            bonus += SEMANTIC_OBSERVE_BOX_ANCHOR_BONUS;
        }
        return bonus;
    };

    auto plan_rank = [&](const ObservationPlan& candidate, bool reachable) -> int {
        bool is_box = (candidate.type == ObservationTargetType::BOX);
        int base_cost = reachable ? candidate.path_cost : heuristic(player, candidate.target_pos);
        int retry_penalty = semantic_observation_retry_penalty(is_box, candidate.index);
        int priority_bonus = observation_priority_bonus(is_box);
        point end_pos = (candidate.observe_pos.x >= 0) ? candidate.observe_pos : candidate.target_pos;
        int nearest_box_dist = 999999;
        for (int b = 0; b < box_count; ++b) {
            if (!boxes[b].active) continue;
            int d = heuristic(end_pos, boxes[b].pos);
            if (d < nearest_box_dist) nearest_box_dist = d;
        }
        int phase2_anchor_cost = (nearest_box_dist == 999999)
                                 ? 0
                                 : (nearest_box_dist / SEMANTIC_OBSERVE_PHASE2_ANCHOR_DIVISOR);
        return base_cost + retry_penalty + phase2_anchor_cost - priority_bonus;
    };

    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active) continue;
        if (boxes[i].verified) continue;

        has_pending = true;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::BOX;
        candidate.index = i;
        candidate.target_pos = boxes[i].pos;

        point best_neighbor(-1, -1);
        int best_cost = 999999;
        if (find_best_observation_path(player, boxes[i].pos, obstacles,
                                       &best_neighbor, &candidate.path, &best_cost)) {
            candidate.reachable = true;
            candidate.observe_pos = best_neighbor;
            candidate.path_cost = best_cost;
            int candidate_rank = plan_rank(candidate, true);
            int best_rank = has_reachable ? plan_rank(best_plan, true) : 999999999;
            int target_dist = heuristic(player, boxes[i].pos);
            int best_target_dist = (best_plan.target_pos.x == -1)
                                   ? 999999
                                   : heuristic(player, best_plan.target_pos);
            if (!has_reachable ||
                candidate_rank < best_rank ||
                (candidate_rank == best_rank && target_dist < best_target_dist)) {
                best_plan = candidate;
                has_reachable = true;
            }
        } else {
            int target_dist = heuristic(player, boxes[i].pos);
            int candidate_rank = plan_rank(candidate, false);
            int fallback_dist = (fallback_plan.target_pos.x == -1)
                                ? 999999
                                : heuristic(player, fallback_plan.target_pos);
            int fallback_rank = has_fallback ? plan_rank(fallback_plan, false) : 999999999;
            if (!has_fallback || candidate_rank < fallback_rank) {
                fallback_plan = candidate;
                has_fallback = true;
            }
        }
    }

    for (int i = 0; i < target_count; ++i) {
        if (targets[i].verified) continue;

        has_pending = true;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::TARGET;
        candidate.index = i;
        candidate.target_pos = targets[i].pos;

        point best_neighbor(-1, -1);
        int best_cost = 999999;
        if (find_best_observation_path(player, targets[i].pos, obstacles,
                                       &best_neighbor, &candidate.path, &best_cost)) {
            candidate.reachable = true;
            candidate.observe_pos = best_neighbor;
            candidate.path_cost = best_cost;
            int candidate_rank = plan_rank(candidate, true);
            int best_rank = has_reachable ? plan_rank(best_plan, true) : 999999999;
            int target_dist = heuristic(player, targets[i].pos);
            int best_target_dist = (best_plan.target_pos.x == -1)
                                   ? 999999
                                   : heuristic(player, best_plan.target_pos);
            if (!has_reachable ||
                candidate_rank < best_rank ||
                (candidate_rank == best_rank && target_dist < best_target_dist)) {
                best_plan = candidate;
                has_reachable = true;
            }
        } else {
            int target_dist = heuristic(player, targets[i].pos);
            int candidate_rank = plan_rank(candidate, false);
            int fallback_dist = (fallback_plan.target_pos.x == -1)
                                ? 999999
                                : heuristic(player, fallback_plan.target_pos);
            int fallback_rank = has_fallback ? plan_rank(fallback_plan, false) : 999999999;
            if (!has_fallback || candidate_rank < fallback_rank) {
                fallback_plan = candidate;
                has_fallback = true;
            }
        }
    }

    if (!has_pending) {
        *plan = ObservationPlan();
        return false;
    }

#if ENABLE_SEMANTIC_OBSERVE_SKIP
    bool need_box_skip = (unv_box == 1 && last_unv_box_idx >= 0);
    bool need_target_skip = (unv_tgt == 1 && last_unv_tgt_idx >= 0);
    if (need_box_skip || need_target_skip) {
        int inferred_box_idx = -1;
        int inferred_target_idx = -1;
        if (infer_closure_unique_semantic_slots(need_box_skip,
                                                need_target_skip,
                                                &inferred_box_idx,
                                                &inferred_target_idx)) {
            ObservationPlan skip_plan;
            skip_plan.exists = true;
            skip_plan.skip_inference = true;
            skip_plan.reachable = true;
            skip_plan.synth_box = need_box_skip;
            skip_plan.synth_target = need_target_skip;
            if (need_box_skip) {
                skip_plan.box_index = last_unv_box_idx;
                skip_plan.synthetic_box_real_id = (char)('A' + inferred_box_idx);
                skip_plan.target_pos = boxes[last_unv_box_idx].pos;
            }
            if (need_target_skip) {
                skip_plan.target_index = last_unv_tgt_idx;
                skip_plan.synthetic_target_real_id = (char)('0' + inferred_target_idx);
                if (!need_box_skip) {
                    skip_plan.target_pos = targets[last_unv_tgt_idx].pos;
                }
            }
            skip_plan.observe_pos = player;
            skip_plan.path_cost = 0;
            *plan = skip_plan;
            return true;
        }
    }
#endif

    if (has_reachable) {
        *plan = best_plan;
        return true;
    }
    if (has_fallback) {
        *plan = fallback_plan;
        return true;
    }

    *plan = ObservationPlan();
    return false;
}

char SemanticSolver::get_dry_run_observed_id(const ObservationPlan& plan) const {
    if (plan.type == ObservationTargetType::BOX) {
        if (plan.index >= 0 && plan.index < box_count) return boxes[plan.index].id;
    } else {
        if (plan.index >= 0 && plan.index < target_count) return targets[plan.index].id;
    }
    return 0;
}

bool SemanticSolver::try_observation_bomb_unblock(const ObservationPlan& blocked_plan) {
    if (bomb_count <= 0) return false;

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    SimpleVector<point> obs_candidates = get_neighbors(blocked_plan.target_pos);
    point best_wall(-1, -1);
    int best_score = CLASSIC_INF_COST;
    int evaluated = 0;
    point seen_walls[SEMANTIC_OBSERVE_BOMB_CAND_LIMIT];
    int seen_count = 0;

    for (int n = 0; n < obs_candidates.size; ++n) {
        point obs = obs_candidates[n];

        bool occupied = false;
        for (int k = 0; k < obstacles.size; ++k) {
            if (obstacles[k] == obs) {
                occupied = true;
                break;
            }
        }
        if (occupied) continue;

        SimpleVector<point> through_path = astar_path_through_walls(player, obs);
        SimpleVector<point> walls = get_walls_in_path(through_path);

        for (int w = 0; w < walls.size; ++w) {
            if (evaluated >= SEMANTIC_OBSERVE_BOMB_CAND_LIMIT) break;

            point wall = walls[w];
            if (wall.x <= 0 || wall.x >= rows - 1 ||
                wall.y <= 0 || wall.y >= cols - 1) {
                continue;
            }

            bool duplicate = false;
            for (int s = 0; s < seen_count; ++s) {
                if (seen_walls[s] == wall) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) continue;
            if (seen_count < SEMANTIC_OBSERVE_BOMB_CAND_LIMIT) {
                seen_walls[seen_count++] = wall;
            }

            int best_bomb_cost = CLASSIC_INF_COST;
            for (int b = 0; b < bomb_count; ++b) {
                SubtaskResult bomb_res = solve_subtask_by_pos(bombs[b], wall);
                if (!bomb_res.success) continue;
                int c = score_subtask_result(bomb_res);
                if (c < best_bomb_cost) best_bomb_cost = c;
            }
            if (best_bomb_cost >= CLASSIC_INF_COST) continue;

            ++evaluated;
            int score = w * 20 + best_bomb_cost + heuristic(wall, blocked_plan.target_pos);
            if (score < best_score) {
                best_score = score;
                best_wall = wall;
            }
        }
    }

    if (best_wall.x < 0) {
        solver_log("P1 unblock: no bomb wall candidate for %s at (%d,%d)",
                   blocked_plan.type == ObservationTargetType::BOX ? "box" : "tgt",
                   blocked_plan.target_pos.x + 1,
                   blocked_plan.target_pos.y + 1);
        return false;
    }

    solver_log("P1 unblock: bomb wall (%d,%d) for observation (%d,%d)",
               best_wall.x + 1,
               best_wall.y + 1,
               blocked_plan.target_pos.x + 1,
               blocked_plan.target_pos.y + 1);
    if (!execute_bomb_task(best_wall)) {
        solver_log("P1 unblock failed: %s", last_action_status);
        return false;
    }

    capture_replay_frame();
    print_grid();
    return true;
}

namespace {

	static bool observation_plan_is_box(bool is_box)
	{
	    return is_box;
	}

static const char* observation_plan_model_name(bool is_box)
{
    return is_box ? "Object" : "Digit";
}

static const char* observation_plan_type_name(bool is_box)
{
    return is_box ? "box" : "digit";
}

static void observation_request_model_if_needed(bool is_box,
                                                point target_pos,
                                                point observe_pos)
{
    // 双摄架构：物体和数字模型始终分别就绪，无需切换
    (void)is_box; (void)target_pos; (void)observe_pos;
}

static bool observation_wait_model_ready(bool is_box, uint32_t timeout_ms)
{
    // 双摄架构：双模型始终就绪
    (void)is_box; (void)timeout_ms;
    return true;
}

} // namespace

bool SemanticSolver::execute_observation_turn(point target_pos, const char* pause_reason) {
    if (dry_run) {
        solver_log("dry_run: skip turn to (%d,%d)", target_pos.x + 1, target_pos.y + 1);
        return true;
    }

    bool turned_to_target = turn_to_face_static(player, target_pos);
    if (turned_to_target &&
        !semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_TURN,
                                           pause_reason ? pause_reason : "turn complete")) {
        return false;
    }
    return true;
}

bool SemanticSolver::validate_L_path(point from, point to, bool row_first, const SimpleVector<point>& obstacles) {
    int dr = to.x - from.x;
    int dc = to.y - from.y;
    if (dr == 0 && dc == 0) return true;
    
    int step_r = (dr > 0) ? 1 : ((dr < 0) ? -1 : 0);
    int step_c = (dc > 0) ? 1 : ((dc < 0) ? -1 : 0);
    
    point p = from;
    if (row_first) {
        // Move rows (vertical) first, then cols (horizontal)
        for (int r = 0; r < abs(dr); ++r) {
            p.x += step_r;
            if (is_wall(p.x, p.y)) return false;
            for (int k = 0; k < obstacles.size; ++k)
                if (obstacles[k] == p) return false;
        }
        for (int c = 0; c < abs(dc); ++c) {
            p.y += step_c;
            if (is_wall(p.x, p.y)) return false;
            for (int k = 0; k < obstacles.size; ++k)
                if (obstacles[k] == p) return false;
        }
    } else {
        // Move cols (horizontal) first, then rows (vertical)
        for (int c = 0; c < abs(dc); ++c) {
            p.y += step_c;
            if (is_wall(p.x, p.y)) return false;
            for (int k = 0; k < obstacles.size; ++k)
                if (obstacles[k] == p) return false;
        }
        for (int r = 0; r < abs(dr); ++r) {
            p.x += step_r;
            if (is_wall(p.x, p.y)) return false;
            for (int k = 0; k < obstacles.size; ++k)
                if (obstacles[k] == p) return false;
        }
    }
    return true;
}

SimpleVector<point> SemanticSolver::reduce_path_turns(const SimpleVector<point>& path, const SimpleVector<point>& obstacles) {
    if (path.size <= 2) return path;
    
    SimpleVector<point> result;
    result.push_back(path[0]);
    
    int i = 0;
    while (i < path.size - 1) {
        int best_j = -1;
        bool best_row_first = true;
        
        // Determine entry direction for preference
        bool prefer_row_first = true;
        if (result.size >= 2) {
            point prev = result[result.size - 2];
            point curr = result[result.size - 1];
            // If we were moving vertically (row changing), prefer row-first to continue
            prefer_row_first = (curr.x != prev.x);
        }
        
        // Try farthest reachable point first (greedy)
        for (int j = path.size - 1; j >= i + 2; --j) {
            int dr = path[j].x - path[i].x;
            int dc = path[j].y - path[i].y;

            // Try preferred direction first
            if (validate_L_path(path[i], path[j], prefer_row_first, obstacles)) {
                best_j = j;
                best_row_first = prefer_row_first;
                break;
            }
            // Try alternate direction
            if (validate_L_path(path[i], path[j], !prefer_row_first, obstacles)) {
                best_j = j;
                best_row_first = !prefer_row_first;
                break;
            }
        }
        
        if (best_j > 0) {
            // Emit L-path intermediate points (start already in result)
            point from = path[i];
            point to = path[best_j];
            int dr = to.x - from.x;
            int dc = to.y - from.y;
            int step_r = (dr > 0) ? 1 : ((dr < 0) ? -1 : 0);
            int step_c = (dc > 0) ? 1 : ((dc < 0) ? -1 : 0);
            
            point p = from;
            if (best_row_first) {
                for (int r = 0; r < abs(dr); ++r) {
                    p.x += step_r;
                    result.push_back(p);
                }
                for (int c = 0; c < abs(dc); ++c) {
                    p.y += step_c;
                    result.push_back(p);
                }
            } else {
                for (int c = 0; c < abs(dc); ++c) {
                    p.y += step_c;
                    result.push_back(p);
                }
                for (int r = 0; r < abs(dr); ++r) {
                    p.x += step_r;
                    result.push_back(p);
                }
            }
            i = best_j;
        } else {
            // Cannot optimize from this point, advance by 1
            i++;
            result.push_back(path[i]);
        }
    }
    
    return result;
}

int SemanticSolver::heuristic(point a, point b) {
    return abs(a.x - b.x) + abs(a.y - b.y);
}

int SemanticSolver::score_plan_actions(const SimpleVector<Action>& path) const {
    int cost = 0;
    int initial_walk = 0;
    bool before_first_push = true;
    int last_push_dir = -1;

    for (int i = 0; i < path.size; ++i) {
        const Action& a = path.data[i];
        if (a.type == ActionType::MOVE) {
            cost += PLAN_COST_MOVE_STEP;
            if (before_first_push) ++initial_walk;
            continue;
        }
        if (a.type == ActionType::PUSH) {
            before_first_push = false;
            cost += PLAN_COST_PUSH_STEP;

            int push_dir = -1;
            int dr = a.pos.x - a.player_to.x;
            int dc = a.pos.y - a.player_to.y;
            if (dr < 0) push_dir = 0;
            else if (dr > 0) push_dir = 1;
            else if (dc < 0) push_dir = 2;
            else if (dc > 0) push_dir = 3;

            if (last_push_dir >= 0 && push_dir >= 0 && push_dir != last_push_dir) {
                cost += PLAN_COST_PUSH_DIR_CHANGE;
            }
            if (push_dir >= 0) last_push_dir = push_dir;
            continue;
        }
        if (a.type == ActionType::EXPLODE) {
            // Explosion itself does not move the car; the preceding bomb push paid movement cost.
            before_first_push = false;
        }
    }

    if (PLAN_COST_INITIAL_WALK_FACTOR > 0) {
        cost += initial_walk * PLAN_COST_INITIAL_WALK_FACTOR;
    }
    return cost;
}

int SemanticSolver::score_subtask_result(const SubtaskResult& res) const {
    if (!res.success) return CLASSIC_INF_COST;
    return score_plan_actions(res.path);
}

void SemanticSolver::classic_apply_enroute_target_truncate(SubtaskResult* res) const {
    if (!res || !res->success) return;

    point sim_box = point(-1, -1);
    int truncate_at = -1;

    for (int a = 0; a < res->path.size; ++a) {
        Action act = res->path[a];
        if (act.type != ActionType::PUSH) continue;
        sim_box = act.pos;
        int ft = classic_find_free_target_at(sim_box);
        if (ft >= 0) {
            truncate_at = a;
            break;
        }
    }

    if (truncate_at < 0 || truncate_at >= res->path.size - 1) return;

    SimpleVector<Action> truncated;
    for (int a = 0; a <= truncate_at; ++a) {
        truncated.push_back(res->path[a]);
    }
    res->path = truncated;
    res->new_box_pos = sim_box;
    res->new_player_pos = res->path[truncate_at].player_to;
}

int SemanticSolver::estimate_remaining_assignment_cost(const SimpleVector<int>& pending_tasks,
                                                       int skip_map_idx,
                                                       point simulated_player,
                                                       int* best_next_map_idx) {
    int remaining_count = 0;
    int best_next_cost = CLASSIC_INF_COST;
    int best_next = -1;

    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m == skip_map_idx) continue;
        point bp = get_box_pos_by_map_idx(m);
        point tp = get_target_pos_by_map_idx(m);
        if (bp.x == -1 || tp.x == -1) continue;
        ++remaining_count;

        int c = heuristic(bp, tp) * PLAN_COST_PUSH_STEP +
                heuristic(simulated_player, bp) * PLAN_COST_MOVE_STEP;
        if (c < best_next_cost) {
            best_next_cost = c;
            best_next = m;
        }
    }

    if (best_next_map_idx) *best_next_map_idx = best_next;
    if (remaining_count == 0) return 0;

    int total = 0;
    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m == skip_map_idx) continue;
        point bp = get_box_pos_by_map_idx(m);
        point tp = get_target_pos_by_map_idx(m);
        if (bp.x == -1 || tp.x == -1) continue;
        total += heuristic(bp, tp) * PLAN_COST_PUSH_STEP;
    }
    if (best_next_cost < CLASSIC_INF_COST) {
        total += best_next_cost / 2;
    }
    return total;
}

bool SemanticSolver::select_phase2_box_task(const SimpleVector<int>& pending_tasks,
                                            const SimpleVector<Task>& tasks,
                                            Task* selected,
                                            SubtaskResult* selected_result) {
    if (!selected || !selected_result) return false;

    Task best_task;
    SubtaskResult best_result = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    int best_score = CLASSIC_INF_COST;
    int best_immediate_cost = CLASSIC_INF_COST;
    int best_remain_cost = 0;
    bool has_best = false;

    int evaluated = 0;

    for (int i = 0; i < tasks.size; ++i) {
        Task t = tasks[i];
        if (t.type != TaskType::TASK_BOX) continue;
        if (evaluated >= PHASE2_BEAM_TOPK) break;
        ++evaluated;

        SubtaskResult res = solve_subtask(t.id, t.map_idx);
        if (!res.success) continue;

        int immediate = score_subtask_result(res);
        int best_next = -1;
        int remain = estimate_remaining_assignment_cost(pending_tasks,
                                                        t.map_idx,
                                                        res.new_player_pos,
                                                        &best_next);
        int score = immediate + remain * PHASE2_LOOKAHEAD_REMAIN_WEIGHT;

        if (t.map_idx == phase0_observed_box_idx && phase0_observed_box_idx >= 0) {
            score -= PLAN_COST_MOVE_STEP * 2;
            if (score < 0) score = 0;
        }

        if (debug_stats) {
            SDBG_LOG("[PHASE2-BEAM] cand map=%d box=%c imm=%d remain=%d next=%d score=%d\n",
                     t.map_idx, t.id, immediate, remain, best_next, score);
        }

        if (!has_best ||
            score < best_score ||
            (score == best_score && immediate < best_immediate_cost)) {
            best_task = t;
            best_result = res;
            best_score = score;
            best_immediate_cost = immediate;
            best_remain_cost = remain;
            has_best = true;
        }
    }

    if (!has_best) return false;
    *selected = best_task;
    *selected_result = best_result;
    if (debug_stats) {
        SDBG_LOG("[PHASE2-BEAM] select map=%d box=%c imm=%d remain=%d score=%d\n",
                 selected->map_idx,
                 selected->id,
                 best_immediate_cost,
                 best_remain_cost,
                 best_score);
    }
    return true;
}

bool SemanticSolver::is_occupied(point p) const {
    if (is_wall(p.x, p.y)) return true;
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].active && boxes[i].pos == p) return true;
    }
    for(int i=0; i<bomb_count; ++i) {
        if (bombs[i] == p) return true;
    }
    return false;
}

bool SemanticSolver::is_dead_end(point p) {
    // Check if moving here creates a dead end (corner)
    // Simple dead end: adjacent to 2 walls that form a corner
    bool dead_end = false;
    int wall_count = 0;
    if (is_wall(p.x-1, p.y)) wall_count++;
    if (is_wall(p.x+1, p.y)) wall_count++;
    if (is_wall(p.x, p.y-1)) wall_count++;
    if (is_wall(p.x, p.y+1)) wall_count++;
    
    if (wall_count >= 2) {
        // Corner check: (Up && Left) || (Up && Right) || (Down && Left) || (Down && Right)
        if ((is_wall(p.x-1, p.y) && is_wall(p.x, p.y-1)) ||
            (is_wall(p.x-1, p.y) && is_wall(p.x, p.y+1)) ||
            (is_wall(p.x+1, p.y) && is_wall(p.x, p.y-1)) ||
            (is_wall(p.x+1, p.y) && is_wall(p.x, p.y+1))) {
            dead_end = true;
        }
    }
    
    bool is_target_spot = false;
    for(int t=0; t<target_count; ++t) {
        if (targets[t].pos == p) { is_target_spot = true; break; }
    }
    
    if (dead_end && !is_target_spot) return true; // It is a dead end
    
    return false;
}

SemanticSolver::BufferResult SemanticSolver::find_buffer_move() {
    PRINT_MSG("Trying Buffer Strategy...\n");
    
    for(int i=0; i<box_count; ++i) {
        if (!boxes[i].active) continue;
        
        // Anti-Loop Check: Don't re-select the box we just buffer-moved
        if (boxes[i].id == last_buffer_id && boxes[i].pos == last_buffer_from) {
            continue;
        }

        bool on_target = false;
        // Check if on target
        for(int m=0; m<mapping_count; ++m) {
            if(mapping[m].box == boxes[i].id) {
                 for(int k=0; k<target_count; ++k) {
                     if (targets[k].id == mapping[m].target && targets[k].pos == boxes[i].pos) {
                         on_target = true;
                     }
                 }
            }
        }
        if (on_target) continue; // Don't move boxes already on target

        // Try to move this box to ANY adjacent reachable empty cell
        SimpleVector<point> neighbors = get_neighbors(boxes[i].pos);
        
        for(int n=0; n<neighbors.size; ++n) {
             point buffer_pos = neighbors[n];
             if (is_occupied(buffer_pos)) continue; 
             
             // Anti-Loop Check
             if (boxes[i].id == last_buffer_id && buffer_pos == last_buffer_from) {
                 continue;
             }
             
             // Dead End Check
             if (is_dead_end(buffer_pos)) {
                 PRINT_MSG("  Skipping dead end at (%d,%d)\n", buffer_pos.x, buffer_pos.y);
                 continue;
             }
             
             // Try to solve move to this buffer
             SubtaskResult try_move = solve_subtask_by_pos(boxes[i].pos, buffer_pos);
             if (try_move.success) {
                 PRINT_MSG("Buffer Move Found: Box %c to (%d,%d)\n", boxes[i].id, buffer_pos.x, buffer_pos.y);
                 
                 // Update Last Buffer State
                 last_buffer_id = boxes[i].id;
                 last_buffer_from = boxes[i].pos; // Where we are moving FROM
                 
                 int bm_idx = get_map_idx_for_box_index(i);
                 return {true, boxes[i].id, bm_idx, buffer_pos, try_move.path, try_move.new_player_pos};
             }
        }
    }

    // Try to move BOMBS to buffer positions
    for(int i=0; i<bomb_count; ++i) {
        SimpleVector<point> neighbors = get_neighbors(bombs[i]);
        for(int n=0; n<neighbors.size; ++n) {
             point buffer_pos = neighbors[n];
             if (is_occupied(buffer_pos)) continue; 
             
             if (last_buffer_id == '*' && buffer_pos == last_buffer_from) {
                 continue;
             }
             
             if (is_dead_end(buffer_pos)) {
                 continue;
             }
             
             SubtaskResult try_move = solve_subtask_by_pos(bombs[i], buffer_pos);
             if (try_move.success) {
                 PRINT_MSG("Buffer Move Found: Bomb to (%d,%d)\n", buffer_pos.x, buffer_pos.y);
                 
                 last_buffer_id = '*';
                 last_buffer_from = bombs[i];
                 
                 return {true, '*', -1, buffer_pos, try_move.path, try_move.new_player_pos};
             }
        }
    }
    
    return {false, 0, -1, point(), SimpleVector<Action>(0), point()};
}

bool SemanticSolver::execute_bomb_task(point target_wall_in) {
    if (bomb_count == 0) return false;
    PRINT_MSG("Trying Bomb Planning...\n");

    // Identify target wall from top priority task
    // Now we use the passed target_wall if valid
    point target_wall = target_wall_in;
    
    if (target_wall.x == -1) {
        // Fallback to old logic: find wall from top task
        SimpleVector<int> pending_tasks;
        for(int i=0; i<mapping_count; ++i) {
            bool done = false;
            point b_pos = get_box_pos_by_map_idx(i);
             for(int t=0; t<target_count; ++t) {
                if (targets[t].id == mapping[i].target && targets[t].pos == b_pos) {
                    done = true; break;
                }
            }
            if (!done && b_pos.x != -1) pending_tasks.push_back(i);
        }
        
        SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);
        if (tasks.empty()) return false;
        
        Task top_task = tasks[0];
        point box_pos = get_box_pos_by_map_idx(top_task.map_idx);
        SimpleVector<point> ideal_path = astar_path_through_walls(box_pos, top_task.target);
        
        for(int i=0; i<ideal_path.size; ++i) {
            if (is_wall(ideal_path[i].x, ideal_path[i].y)) {
                target_wall = ideal_path[i];
                break;
            }
        }
    }
    
    if (target_wall.x == -1) return false;
    PRINT_MSG("Target Wall for Bomb: (%d,%d)\n", target_wall.x, target_wall.y);
    
    // Try to move ANY bomb to destroy this wall
    
    // Prioritize bombs based on distance to target wall
    // Sort bombs by distance
    SimpleVector<int> bomb_indices;
    for(int i=0; i<bomb_count; ++i) bomb_indices.push_back(i);
    
    // Simple bubble sort
    for(int i=0; i<bomb_count-1; ++i) {
        for(int j=i+1; j<bomb_count; ++j) {
            int d1 = heuristic(bombs[bomb_indices[i]], target_wall);
            int d2 = heuristic(bombs[bomb_indices[j]], target_wall);
            if (d1 > d2) {
                int temp = bomb_indices[i];
                bomb_indices[i] = bomb_indices[j];
                bomb_indices[j] = temp;
            }
        }
    }
    
    // Direct Bomb Push Logic
    for(int idx=0; idx<bomb_count; ++idx) {
         int b = bomb_indices[idx];
         
         // Try to push bomb directly INTO the target wall
         // We pass 'target_wall' as the destination.
         // solve_subtask_by_pos handles the "is_bomb_task" check (via wall check).
         // It should generate a path ending with PUSH into wall.
         
         SubtaskResult res = solve_subtask_by_pos(bombs[b], target_wall);
         if (res.success) {
             PRINT_MSG("Bomb Push Plan Found! Moving bomb to (%d,%d)\n", target_wall.x, target_wall.y);
             
             // Execute move
            if (!execute_plan_step_by_step(res.path)) {
                return false;
            }
             
             // The last action in 'res.path' should be the EXPLODE action (handled in solve_subtask logic)
             // So execute_plan_step_by_step will see EXPLODE and handle wall removal and bomb removal.
             
             // Just update player pos
             player = res.new_player_pos;
             
             return true;
         }
    }
    
    return false;
}

bool SemanticSolver::phase2_bomb_unlocks_pending(point target_wall,
                                                 const SimpleVector<int>& pending_tasks,
                                                 int* unlock_score) {
    if (target_wall.x <= 0 || target_wall.x >= rows - 1 ||
        target_wall.y <= 0 || target_wall.y >= cols - 1) {
        return false;
    }
    if (!is_wall(target_wall.x, target_wall.y)) {
        return false;
    }

    int dr9[] = {-1, -1, -1, 0, 0, 0, 1, 1, 1};
    int dc9[] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
    SimpleVector<point> removed;

    for (int k = 0; k < 9; ++k) {
        point p(target_wall.x + dr9[k], target_wall.y + dc9[k]);
        if (p.x <= 0 || p.x >= rows - 1 || p.y <= 0 || p.y >= cols - 1) continue;

        bool occupied_by_box = false;
        for (int b = 0; b < box_count; ++b) {
            if (boxes[b].active && boxes[b].pos == p) {
                occupied_by_box = true;
                break;
            }
        }
        if (occupied_by_box) continue;

        if (grid[p.x][p.y] == '#') {
            grid[p.x][p.y] = '-';
            removed.push_back(p);
        }
    }

    if (removed.empty()) {
        return false;
    }

    bool unlocks = false;
    int best_cost = CLASSIC_INF_COST;
    int best_map = -1;

    for (int bomb_idx = 0; bomb_idx < bomb_count; ++bomb_idx) {
        SubtaskResult bomb_res = solve_subtask_by_pos(bombs[bomb_idx], target_wall);
        if (!bomb_res.success) continue;

        point saved_bombs[MAX_BOXES];
        for (int s = 0; s < bomb_count; ++s) {
            saved_bombs[s] = bombs[s];
        }
        int saved_bomb_count = bomb_count;
        if (bomb_idx < bomb_count - 1) {
            bombs[bomb_idx] = bombs[bomb_count - 1];
        }
        --bomb_count;

        for (int i = 0; i < pending_tasks.size; ++i) {
            int m = pending_tasks[i];
            if (m < 0 || m >= mapping_count) continue;

            point box_pos = get_box_pos_by_map_idx(m);
            point target_pos = get_target_pos_by_map_idx(m);
            if (box_pos.x < 0 || target_pos.x < 0) continue;

            SubtaskResult res = solve_subtask(mapping[m].box, m);
            if (!res.success) continue;

            int cost = score_subtask_result(res) + score_subtask_result(bomb_res);
            if (cost < best_cost) {
                best_cost = cost;
                best_map = m;
            }
            unlocks = true;
        }

        bomb_count = saved_bomb_count;
        for (int s = 0; s < bomb_count; ++s) {
            bombs[s] = saved_bombs[s];
        }
    }

    for (int i = 0; i < removed.size; ++i) {
        grid[removed[i].x][removed[i].y] = '#';
    }

    if (!unlocks) {
        return false;
    }

    if (unlock_score) {
        *unlock_score = best_cost + heuristic(target_wall, get_box_pos_by_map_idx(best_map));
    }
    solver_log("Phase2 bomb validates wall (%d,%d): unlock map=%d cost=%d",
               target_wall.x + 1,
               target_wall.y + 1,
               best_map,
               best_cost);
    return true;
}

// Optimized Path Node function
#if PP_ENABLED
SimpleVector<PathPoint> SemanticSolver::generate_smoothed_path(const SimpleVector<point>& grid_path,
                                                               const PathOffset* offsets,
                                                               int offset_count) {
    SimpleVector<PathPoint> smooth_path;
    if (grid_path.size == 0) return smooth_path;

    SimpleVector<PathPoint> phys_path;
    for (int i = 0; i < grid_path.size; i++) {
        PathPoint p;
        p.x = (grid_path[i].y + 1) * GRID_X_UNIT; // y is col
        p.y = (grid_path[i].x + 1) * GRID_Y_UNIT; // x is row
        phys_path.push_back(p);
    }

    if (offsets != RT_NULL && offset_count > 0) {
        for (int oi = 0; oi < offset_count; ++oi) {
            int wi = offsets[oi].waypoint_index;
            if (wi >= 0 && wi < phys_path.size) {
                phys_path[wi].x += offsets[oi].offset_x_cm;
                phys_path[wi].y += offsets[oi].offset_y_cm;
            }
        }
    }
    
    if (phys_path.size <= 2) {
        return phys_path;
    }
    
    SimpleVector<PathPoint> current = phys_path;
    for (int iter = 0; iter < 2; iter++) {
        SimpleVector<PathPoint> next_path;
        next_path.push_back(current[0]);
        for (int i = 0; i < current.size - 1; i++) {
            PathPoint p0 = current[i];
            PathPoint p1 = current[i+1];
            
            PathPoint q0;
            q0.x = 0.75f * p0.x + 0.25f * p1.x;
            q0.y = 0.75f * p0.y + 0.25f * p1.y;
            
            PathPoint q1;
            q1.x = 0.25f * p0.x + 0.75f * p1.x;
            q1.y = 0.25f * p0.y + 0.75f * p1.y;
            
            if (i > 0) next_path.push_back(q0);
            next_path.push_back(q1);
        }
        next_path.push_back(current[current.size - 1]);
        current = next_path;
    }
    
    // Costmap Inflation Check
    for (int i = 0; i < current.size; i++) {
        PathPoint pt = current[i];
        
        // Find nearest obstacle (wall or box)
        float min_dist_sq = 1000000.0f;
        float nx = 0, ny = 0;
        
        // Walls
        for(int r=0; r<rows; ++r) {
            for(int c=0; c<cols; ++c) {
                if (grid[r][c] == '#' || grid[r][c] == 'O') {
                    float ox = (c + 1) * GRID_X_UNIT;
                    float oy = (r + 1) * GRID_Y_UNIT;
                    float dx = pt.x - ox;
                    float dy = pt.y - oy;
                    float dsq = dx*dx + dy*dy;
                    if (dsq < min_dist_sq) {
                        min_dist_sq = dsq;
                        nx = ox; ny = oy;
                    }
                }
            }
        }
        
        // Boxes
        for(int b=0; b<box_count; ++b) {
            float ox = (boxes[b].pos.y + 1) * GRID_X_UNIT;
            float oy = (boxes[b].pos.x + 1) * GRID_Y_UNIT;
            float dx = pt.x - ox;
            float dy = pt.y - oy;
            float dsq = dx*dx + dy*dy;
            if (dsq < min_dist_sq) {
                min_dist_sq = dsq;
                nx = ox; ny = oy;
            }
        }
        
        // Bombs
        for(int b=0; b<bomb_count; ++b) {
            float ox = (bombs[b].y + 1) * GRID_X_UNIT;
            float oy = (bombs[b].x + 1) * GRID_Y_UNIT;
            float dx = pt.x - ox;
            float dy = pt.y - oy;
            float dsq = dx*dx + dy*dy;
            if (dsq < min_dist_sq) {
                min_dist_sq = dsq;
                nx = ox; ny = oy;
            }
        }
        
        float min_dist = sqrtf(min_dist_sq);
        if (min_dist < costmap_inflation_radius && min_dist > 0.01f) {
            // Push point away from obstacle
            float push_dist = costmap_inflation_radius - min_dist;
            float dx = pt.x - nx;
            float dy = pt.y - ny;
            pt.x += (dx / min_dist) * push_dist;
            pt.y += (dy / min_dist) * push_dist;
            current[i] = pt;
        }
    }
    
    return current;
}

bool SemanticSolver::execute_pure_pursuit_plan(const SimpleVector<Action>& raw_plan, float final_offset_x, float final_offset_y) {
    // Instead of step by step, group consecutive MOVE actions into a single smooth trajectory
    SimpleVector<Action> plan = raw_plan;
    point initial_player = player;
    
    int i = 0;
    while (i < plan.size) {
        if (plan[i].type == ActionType::MOVE) {
            // Collect all consecutive MOVEs
            SimpleVector<point> move_path;
            move_path.push_back(player); // Current position as start
            
            int j = i;
            while (j < plan.size && plan[j].type == ActionType::MOVE) {
                move_path.push_back(plan[j].pos);
                j++;
            }

            PathOffset segment_offsets[8];
            int segment_offset_count = 0;
            if (j < plan.size && plan[j].type == ActionType::PUSH) {
                PushRepositionPathAnalysis path_analysis = analyze_push_reposition_path(plan, initial_player, j);
                if (debug_stats) {
                    SDBG_LOG("[PUSH-REPOS] exec=pure kind=%s box=(%d,%d) push_pos=(%d,%d) move_idx=%d move=(%d,%d)\n",
                               push_reposition_path_kind_name(path_analysis.kind),
                               path_analysis.box_pos.x + 1, path_analysis.box_pos.y + 1,
                               path_analysis.push_pos.x + 1, path_analysis.push_pos.y + 1,
                               path_analysis.compensation_move_index,
                               path_analysis.compensation_move_target.x + 1,
                               path_analysis.compensation_move_target.y + 1);
                }
                if (path_analysis.kind == PUSH_REPOSITION_PATH_LATERAL_DETOUR &&
                    REPOSITION_LEAVE_COLLISION_MARGIN_GRID > 0.0f) {
                    for (int mi = path_analysis.move_begin_index;
                         mi < path_analysis.final_segment_start && mi < j;
                         ++mi) {
                        point sd = move_step_dir(plan, path_analysis.move_begin_index,
                                                 mi, path_analysis.player_before_move);
                        if (point_manhattan_len(sd) != 1) continue;
                        int wi = (mi - i) + 1;
                        if (wi <= 0 || wi >= move_path.size) continue;
                        if (segment_offset_count < 8) {
                            segment_offsets[segment_offset_count].waypoint_index = wi;
                            segment_offsets[segment_offset_count].offset_x_cm =
                                (float)sd.y * REPOSITION_LEAVE_COLLISION_MARGIN_GRID * GRID_X_UNIT;
                            segment_offsets[segment_offset_count].offset_y_cm =
                                (float)sd.x * REPOSITION_LEAVE_COLLISION_MARGIN_GRID * GRID_Y_UNIT;
                            ++segment_offset_count;
                        }
                        if (debug_stats) {
                            SDBG_LOG("[PUSH-REPOS] exec=pure apply=move move_idx=%d target=(%d,%d)\n",
                                       mi,
                                       plan[mi].pos.x + 1,
                                       plan[mi].pos.y + 1);
                        }
                    }
                }
            }

            // Smooth and execute
            SimpleVector<PathPoint> smooth_path = generate_smoothed_path(move_path,
                                                                         segment_offsets,
                                                                         segment_offset_count);
            
            if (smooth_path.size > 0) {
                rt_snprintf(last_action_status, sizeof(last_action_status), "PurePursuit: %d pts", smooth_path.size);
                
                point final_pos = move_path[move_path.size - 1];
                solver_next_target_row = final_pos.x + 1;
                solver_next_target_col = final_pos.y + 1;
                solver_next_dir = ' ';
                
                if (j == plan.size && (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
                    smooth_path[smooth_path.size - 1].x += final_offset_x;
                    smooth_path[smooth_path.size - 1].y += final_offset_y;
                }
                
                move_pure_pursuit(smooth_path.data, smooth_path.size);
                
                player = final_pos;
                capture_replay_frame();
                // 大于 1 格的偏差不再静默吞掉，而是立刻让求解器中止，避免后续继续按错位状态规划。
                if (!handle_pose_sync_after_motion(player, final_pos, "after move")) {
                    return false;
                }
            }
            
            i = j;
        } else {
            // It's a PUSH or EXPLODE action. Execute it directly.
            Action action = plan[i];
            float push_target_row_offset_grid = 0.0f;
            float push_target_col_offset_grid = 0.0f;
            bool push_target_margin_applied = get_push_target_approach_margin_offset(action,
                                                                                     targets,
                                                                                     target_count,
                                                                                     &push_target_row_offset_grid,
                                                                                     &push_target_col_offset_grid);
            
            point target_pos = action.player_to;
            char move_str[64];
            memset(move_str, 0, sizeof(move_str));
            
            int dx = target_pos.x - player.x;
            int dy = target_pos.y - player.y;
            float action_sync_offset_x = 0.0f;
            float action_sync_offset_y = 0.0f;
            
            if (dx != 0 || dy != 0) {
                char dir = 0;
                int dist = 0;
                
                if (dx < 0) { dir = 'U'; dist = -dx; }
                else if (dx > 0) { dir = 'D'; dist = dx; }
                else if (dy < 0) { dir = 'L'; dist = -dy; }
                else if (dy > 0) { dir = 'R'; dist = dy; }
                
                if (dist >= sizeof(move_str)) dist = sizeof(move_str) - 1;
                for(int k=0; k<dist; ++k) move_str[k] = dir;
                move_str[dist] = '\0';

                rt_snprintf(last_action_status, sizeof(last_action_status), "Move: %s", move_str);
                
                solver_current_row = player.x + 1;
                solver_current_col = player.y + 1;
                solver_next_target_row = target_pos.x + 1;
                solver_next_target_col = target_pos.y + 1;
                solver_next_dir = move_str[0];
                
                extern int g_is_long_push;
                if (action.type == ActionType::PUSH && dist > 1) {
                    g_is_long_push = 1;
                } else {
                    g_is_long_push = 0;
                }
                
                MoveResult move_result;
                if (is_move_target_visual_ab_enabled()) {
                    float vis_target_row = (float)(target_pos.x + 1);
                    float vis_target_col = (float)(target_pos.y + 1);
                    if (push_target_margin_applied) {
                        vis_target_row += push_target_row_offset_grid;
                        vis_target_col += push_target_col_offset_grid;
                        action_sync_offset_x = push_target_col_offset_grid * GRID_X_UNIT;
                        action_sync_offset_y = push_target_row_offset_grid * GRID_Y_UNIT;
                        if (debug_stats) {
                            SDBG_LOG("[PUSH-REPOS] exec=pure apply=push_target box=(%d,%d) to=(%d,%d)\n",
                                       action.player_to.x + 1, action.player_to.y + 1,
                                       action.pos.x + 1, action.pos.y + 1);
                        }
                    } else if (action.type == ActionType::PUSH) {
                        if (debug_stats && push_action_reaches_target(action, targets, target_count)) {
                            SDBG_LOG("[PUSH-REPOS] exec=pure apply=none target_push=(%d,%d)\n",
                                       action.pos.x + 1, action.pos.y + 1);
                        }
                    }
                    solver_next_target_row = (int)(vis_target_row + 0.5f);
                    solver_next_target_col = (int)(vis_target_col + 0.5f);
                    if (!semantic_execute_visual_guided_float(vis_target_row,
                                                              vis_target_col,
                                                              action.type == ActionType::PUSH ? 1u : 0u,
                                                              &move_result)) {
                        return false;
                    }
                } else {
                    move_result = move_by_string(move_str);
                }
                if (!semantic_move_result_allows_progress(move_result)) {
                    solver_log("Move failed before action: %s target=(%d,%d)",
                               move_result_name(move_result), target_pos.x + 1, target_pos.y + 1);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    return false;
                }
            }

            player = target_pos;
            if (!handle_pose_sync_after_motion(player, target_pos, "before action",
                                               action_sync_offset_x,
                                               action_sync_offset_y)) {
                return false;
            }
            
            if (action.type == ActionType::PUSH) {
                 rt_snprintf(last_action_status, sizeof(last_action_status), "PUSH %c to (%d,%d)", action.box_char, action.pos.x+1, action.pos.y+1);
                 
                 if (action.box_char == '*') {
                     for(int b=0; b<bomb_count; ++b) {
                         if (bombs[b] == target_pos) {
                             bombs[b] = action.pos;
                             break;
                         }
                     }
                 } else {
                     // Prefer position-based matching (safe with duplicate IDs).
                     // Falls back to char-based for edge cases where player_to
                     // might not exactly match boxes[].pos.
                     bool box_updated = false;
                     for (int kb = 0; kb < box_count; ++kb) {
                         if (boxes[kb].active && boxes[kb].pos == action.player_to) {
                             boxes[kb].pos = action.pos;
                             box_updated = true;
                             break;
                         }
                     }
                     if (!box_updated) {
                         for (int kb = 0; kb < box_count; ++kb) {
                             if (boxes[kb].active && boxes[kb].id == action.box_char) {
                                 boxes[kb].pos = action.pos;
                                 break;
                             }
                         }
                     }

                     // Deactivate box if this push delivers it to a target
                     // (position-based check, safe with duplicate box IDs)
                     bool is_last_push = true;
                     for (int j = i + 1; j < plan.size; ++j) {
                         if (plan[j].type == ActionType::PUSH
                             && plan[j].player_to == action.pos) {
                             is_last_push = false;
                             break;
                         }
                     }
                     if (is_last_push) {
                         bool on_target = false;
                         for (int t = 0; t < target_count; ++t) {
                             if (targets[t].pos == action.pos) {
                                 on_target = true;
                                 break;
                             }
                         }
                         if (on_target) {
                             for (int k = 0; k < box_count; ++k) {
                                 if (boxes[k].active && boxes[k].pos == action.pos) {
                                     boxes[k].active = false;
                                     break;
                                 }
                             }
                         }
                     }
                 }
            } else if (action.type == ActionType::EXPLODE) {
                rt_snprintf(last_action_status, sizeof(last_action_status), "EXPLODE at (%d,%d)", action.pos.x+1, action.pos.y+1);
                
                int dr[] = {-1, -1, -1, 0, 0, 0, 1, 1, 1};
                int dc[] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
                
                for(int k=0; k<9; ++k) {
                    int nx = action.pos.x + dr[k];
                    int ny = action.pos.y + dc[k];
                    
                    if (nx < 0 || nx >= rows || ny < 0 || ny >= cols) continue;
                    if (nx == 0 || nx == rows - 1 || ny == 0 || ny == cols - 1) continue;
                    if (player.x == nx && player.y == ny) continue;
                    
                    bool box_here = false;
                    for(int b=0; b<box_count; ++b) {
                        if (boxes[b].active && boxes[b].pos.x == nx && boxes[b].pos.y == ny) {
                            box_here = true;
                            break;
                        }
                    }
                    if (box_here) continue;
                    
                    if (grid[nx][ny] == '#') {
                        grid[nx][ny] = '-';
                    }
                }
                
                // Remove Bomb — the preceding PUSH already moved the bomb
                // to action.pos (the wall), so search there, not target_pos.
                int bomb_idx = -1;
                for(int b=0; b<bomb_count; ++b) {
                    if (bombs[b] == action.pos) {
                        bomb_idx = b;
                        break;
                    }
                }
                if (bomb_idx != -1) {
                    if (bomb_idx < bomb_count - 1) bombs[bomb_idx] = bombs[bomb_count - 1];
                    bomb_count--;
                } else {
                    // Fallback: bomb within Manhattan distance 1
                    for(int k=0; k<bomb_count; ++k) {
                        if (heuristic(bombs[k], action.pos) <= 1) {
                            if (k < bomb_count - 1) bombs[k] = bombs[bomb_count - 1];
                            bomb_count--;
                            break;
                        }
                    }
                }
            }

            capture_replay_frame();

            if (!semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_STEP, last_action_status)) {
                return false;
            }

            i++;
        }
    }
    return true;
}
#endif /* execute_pure_pursuit_plan */

SimpleVector<Action> optimizePathNodes(const SimpleVector<Action>& rawPath, point start_player) {
    SimpleVector<Action> optimized;
    if (rawPath.empty()) return optimized;
    
    point curr = start_player;
    int i = 0;
    while (i < rawPath.size) {
        Action act = rawPath[i];
        
        if (act.type != ActionType::MOVE && act.type != ActionType::PUSH) {
            optimized.push_back(act);
            if (act.type == ActionType::EXPLODE) {
                curr = act.player_to;
            }
            i++;
            continue;
        }
        
        // Start of a MOVE or PUSH sequence
        // Determine direction
        int dx = 0, dy = 0;
        if (act.type == ActionType::MOVE) {
            dx = act.pos.x - curr.x;
            dy = act.pos.y - curr.y;
        } else { // PUSH
            dx = act.player_to.x - curr.x;
            dy = act.player_to.y - curr.y;
        }
        
        // Look ahead
        int j = i + 1;
        Action merged = act;
        
        while (j < rawPath.size) {
            Action next_act = rawPath[j];
            if (next_act.type != act.type) break;
            
            // If PUSH, box_char must match
            if (act.type == ActionType::PUSH && next_act.box_char != act.box_char) break;
            
            int ndx = 0, ndy = 0;
            if (next_act.type == ActionType::MOVE) {
                ndx = next_act.pos.x - merged.pos.x;
                ndy = next_act.pos.y - merged.pos.y;
            } else { // PUSH
                ndx = next_act.player_to.x - merged.player_to.x;
                ndy = next_act.player_to.y - merged.player_to.y;
            }
            
            // Check if same direction
            bool same_dir = false;
            // Only strictly vertical or horizontal moves are generated by solver
            if (dx != 0 && ndx != 0 && ((dx > 0) == (ndx > 0)) && dy == 0 && ndy == 0) same_dir = true;
            else if (dy != 0 && ndy != 0 && ((dy > 0) == (ndy > 0)) && dx == 0 && ndx == 0) same_dir = true;
            
            if (!same_dir) break;
            
            // Extend
            if (merged.type == ActionType::MOVE) {
                merged.pos = next_act.pos;
            } else { // PUSH
                merged.pos = next_act.pos; // box final destination
                merged.player_to = next_act.player_to; // player final destination
            }
            j++;
        }
        
        // Create merged action
        optimized.push_back(merged);
        
        if (merged.type == ActionType::MOVE) {
            curr = merged.pos;
        } else {
            curr = merged.player_to;
        }
        i = j;
    }
    
    return optimized;
}

bool SemanticSolver::execute_plan_step_by_step(const SimpleVector<Action>& raw_plan, float final_offset_x, float final_offset_y) {
#if PP_ENABLED
    if (!dry_run && current_motion_mode == MOTION_MODE_PURE_PURSUIT) {
        return execute_pure_pursuit_plan(raw_plan, final_offset_x, final_offset_y);
    }
#endif /* PP_ENABLED */

    // Optimize the path to reduce motor commands

    // Compute path metrics from raw_plan for SDBG diagnostics
    {
        int pmoves = 0, pturns = 0, ppushes = 0, ppush_changes = 0;
        int prev_mdx = 0, prev_mdy = 0;
        int prev_pdx = 0, prev_pdy = 0;
        bool first_push = true;
        point cm = player;
        for (int mi = 0; mi < raw_plan.size; mi++) {
            const Action& ma = raw_plan[mi];
            if (ma.type == ActionType::MOVE) {
                int mdx = ma.pos.x - cm.x;
                int mdy = ma.pos.y - cm.y;
                if (mdx != 0 || mdy != 0) {
                    pmoves++;
                    if (prev_mdx != mdx || prev_mdy != mdy) {
                        pturns++;
                        prev_mdx = mdx; prev_mdy = mdy;
                    }
                }
                cm = ma.pos;
            } else if (ma.type == ActionType::PUSH) {
                int mdx = ma.player_to.x - cm.x;
                int mdy = ma.player_to.y - cm.y;
                if (mdx != 0 || mdy != 0) {
                    pmoves++;
                    if (prev_mdx != mdx || prev_mdy != mdy) {
                        pturns++;
                        prev_mdx = mdx; prev_mdy = mdy;
                    }
                }
                cm = ma.player_to;
                ppushes++;
                int pdx = ma.pos.x - ma.player_to.x;
                int pdy = ma.pos.y - ma.player_to.y;
                if (first_push) {
                    first_push = false;
                } else if (pdx != prev_pdx || pdy != prev_pdy) {
                    ppush_changes++;
                }
                prev_pdx = pdx; prev_pdy = pdy;
            }
        }
        last_plan_player_moves = (int16_t)pmoves;
        last_plan_player_turns = (int16_t)pturns;
        last_plan_push_count = (int16_t)ppushes;
        last_plan_push_dir_changes = (int16_t)ppush_changes;
    }
    SimpleVector<Action> plan = optimizePathNodes(raw_plan, player);
    point initial_player = player;

    for(int i=0; i<plan.size; ++i) {
        Action action = plan[i];
        float move_reposition_row_offset_grid = 0.0f;
        float move_reposition_col_offset_grid = 0.0f;
        float push_target_row_offset_grid = 0.0f;
        float push_target_col_offset_grid = 0.0f;
        PushRepositionPathAnalysis move_reposition_analysis = {};
        bool move_reposition_applied = get_move_reposition_margin_offset(plan,
                                                                         initial_player,
                                                                         i,
                                                                         &move_reposition_row_offset_grid,
                                                                         &move_reposition_col_offset_grid,
                                                                         &move_reposition_analysis);
        bool push_target_margin_applied = get_push_target_approach_margin_offset(action,
                                                                                 targets,
                                                                                 target_count,
                                                                                 &push_target_row_offset_grid,
                                                                                 &push_target_col_offset_grid);
        if (action.type == ActionType::PUSH) {
            PushRepositionPathAnalysis path_analysis = analyze_push_reposition_path(plan, initial_player, i);
            if (debug_stats && path_analysis.kind != PUSH_REPOSITION_PATH_NO_MOVE_PATH
                && path_analysis.kind != PUSH_REPOSITION_PATH_NONE) {
                SDBG_LOG("[PUSH-REPOS] exec=step kind=%s box=(%d,%d) push_pos=(%d,%d) move_idx=%d move=(%d,%d)\n",
                           push_reposition_path_kind_name(path_analysis.kind),
                           path_analysis.box_pos.x + 1, path_analysis.box_pos.y + 1,
                           path_analysis.push_pos.x + 1, path_analysis.push_pos.y + 1,
                           path_analysis.compensation_move_index,
                           path_analysis.compensation_move_target.x + 1,
                           path_analysis.compensation_move_target.y + 1);
            }
        } else if (move_reposition_applied && debug_stats) {
            SDBG_LOG("[PUSH-REPOS] exec=step apply=move move_idx=%d target=(%d,%d)\n",
                       i,
                       move_reposition_analysis.compensation_move_target.x + 1,
                       move_reposition_analysis.compensation_move_target.y + 1);
        }
        
        // --- New: Move String & Physical Move ---
        point target_pos = player;
        
        bool merged_with_push = false;
        if (action.type == ActionType::MOVE) {
            target_pos = action.pos;
            // Merge rule: C-seg2 + B/D same direction
            if (move_reposition_analysis.kind == PUSH_REPOSITION_PATH_LATERAL_DETOUR
                && i >= move_reposition_analysis.final_segment_start
                && (i + 1) < plan.size
                && plan[i + 1].type == ActionType::PUSH) {
                point merge_dir = normalize_axis_step(action.pos, plan[i + 1].player_to);
                point seg_dir = move_step_dir(plan, move_reposition_analysis.move_begin_index,
                                               i, move_reposition_analysis.player_before_move);
                if (point_manhattan_len(merge_dir) == 1 && point_manhattan_len(seg_dir) == 1
                    && merge_dir.x == seg_dir.x && merge_dir.y == seg_dir.y) {
                    target_pos = plan[i + 1].player_to;
                    merged_with_push = true;
                    if (debug_stats) {
                        SDBG_LOG("[PUSH-REPOS] exec=step merge=Cseg2+push merge_to=(%d,%d)\n",
                                   target_pos.x + 1, target_pos.y + 1);
                    }
                }
            }
        } else if (action.type == ActionType::PUSH || action.type == ActionType::EXPLODE) {
            target_pos = action.player_to;
        }
        
        // Construct move string
        char move_str[64];
        memset(move_str, 0, sizeof(move_str));
        
        int dx = target_pos.x - player.x;
        int dy = target_pos.y - player.y;
        float action_sync_offset_x = 0.0f;
        float action_sync_offset_y = 0.0f;
        
        if (dx != 0 || dy != 0) {
            char dir = 0;
            int dist = 0;
            
            if (dx < 0) { dir = 'U'; dist = -dx; }
            else if (dx > 0) { dir = 'D'; dist = dx; }
            else if (dy < 0) { dir = 'L'; dist = -dy; }
            else if (dy > 0) { dir = 'R'; dist = dy; }
            
            if (dist >= sizeof(move_str)) dist = sizeof(move_str) - 1;
            
            for(int k=0; k<dist; ++k) move_str[k] = dir;
            move_str[dist] = '\0';

            // Optimized Status Update: Do NOT print "Move" to log, only to status header
            rt_snprintf(last_action_status, sizeof(last_action_status), "Move: %s", move_str);
            // PRINT_MSG("Move: %s -> (%d,%d)\n", move_str, target_pos.x + 1, target_pos.y + 1); // Disabled log flood
            if (debug_stats) SDBG_LOG("[MOVE EXEC] path=%s from=(%d,%d) to=(%d,%d) action=%d idx=%d/%d\n",
                       move_str,
                       player.x + 1, player.y + 1,
                       target_pos.x + 1, target_pos.y + 1,
                       (int)action.type, i + 1, plan.size);
            
            // Update global target variables for display (1-based)
            solver_current_row = player.x + 1;
            solver_current_col = player.y + 1;
            solver_next_target_row = target_pos.x + 1;
            solver_next_target_col = target_pos.y + 1;
            solver_next_dir = move_str[0];

            MoveSegmentPreview preview = {'\0', 0u};
            if ((i + 1) < plan.size) {
                point preview_target = target_pos;
                Action next_action = plan[i + 1];
                int next_dx = 0;
                int next_dy = 0;

                if (next_action.type == ActionType::MOVE) {
                    preview_target = next_action.pos;
                } else if (next_action.type == ActionType::PUSH || next_action.type == ActionType::EXPLODE) {
                    preview_target = next_action.player_to;
                }

                next_dx = preview_target.x - target_pos.x;
                next_dy = preview_target.y - target_pos.y;
                if (next_dx < 0) preview.next_dir = 'U';
                else if (next_dx > 0) preview.next_dir = 'D';
                else if (next_dy < 0) preview.next_dir = 'L';
                else if (next_dy > 0) preview.next_dir = 'R';

                if (preview.next_dir != '\0' && preview.next_dir != dir) {
                    preview.allow_corner_keep_speed = 1u;
                }
            }
            move_set_segment_preview(&preview);
            
            extern int g_is_long_push;
            if (action.type == ActionType::PUSH && dist > 1) {
                g_is_long_push = 1;
            } else {
                g_is_long_push = 0;
            }
            
            // Call Physical Move
            if (!dry_run) {
            if (action.type == ActionType::MOVE &&
                !is_move_target_visual_ab_enabled() &&
                (move_reposition_applied ||
                 (i == plan.size - 1 && (final_offset_x != 0.0f || final_offset_y != 0.0f)))) {
                float target_physical_x = (float)(target_pos.y + 1) * GRID_X_UNIT +
                                          move_reposition_col_offset_grid * GRID_X_UNIT;
                float target_physical_y = (float)(target_pos.x + 1) * GRID_Y_UNIT +
                                          move_reposition_row_offset_grid * GRID_Y_UNIT;
                if (i == plan.size - 1) {
                    target_physical_x += final_offset_x;
                    target_physical_y += final_offset_y;
                }
                action_sync_offset_x = move_reposition_col_offset_grid * GRID_X_UNIT;
                action_sync_offset_y = move_reposition_row_offset_grid * GRID_Y_UNIT;
                if (i == plan.size - 1) {
                    action_sync_offset_x += final_offset_x;
                    action_sync_offset_y += final_offset_y;
                }
                SDBG_LOG("[MOVE-OFFSET] last step tgt=(%d,%d)\n", (int)target_physical_x, (int)target_physical_y);
                MoveResult move_result = move_to_position(target_physical_x, target_physical_y);
                SDBG_LOG("[MOVE-OFFSET] move ret=%d\n", (int)move_result);
                extern void move_stop(void);
                move_stop();
                if (move_result != MOVE_RESULT_REACHED) {
                    solver_log("Move failed: %s target=(%.1f,%.1f)",
                               move_result_name(move_result), target_physical_x, target_physical_y);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    g_is_long_push = 0;
                    move_clear_segment_preview();
                    return false;
                }
            } else {
                MoveResult move_result;
                if (is_move_target_visual_ab_enabled()) {
                    float vis_target_row = (float)(target_pos.x + 1);
                    float vis_target_col = (float)(target_pos.y + 1);
                    if (push_target_margin_applied) {
                        vis_target_row += push_target_row_offset_grid;
                        vis_target_col += push_target_col_offset_grid;
                        action_sync_offset_x += push_target_col_offset_grid * GRID_X_UNIT;
                        action_sync_offset_y += push_target_row_offset_grid * GRID_Y_UNIT;
                        if (debug_stats) {
                            SDBG_LOG("[PUSH-REPOS] exec=step apply=push_target box=(%d,%d) to=(%d,%d)\n",
                                       action.player_to.x + 1, action.player_to.y + 1,
                                       action.pos.x + 1, action.pos.y + 1);
                        }
                    }
                    if (action.type == ActionType::MOVE && move_reposition_applied) {
                        vis_target_row += move_reposition_row_offset_grid;
                        vis_target_col += move_reposition_col_offset_grid;
                        action_sync_offset_x += move_reposition_col_offset_grid * GRID_X_UNIT;
                        action_sync_offset_y += move_reposition_row_offset_grid * GRID_Y_UNIT;
                    }
                    if (action.type == ActionType::MOVE && i == plan.size - 1 && (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
                        vis_target_row += final_offset_y / GRID_Y_UNIT;
                        vis_target_col += final_offset_x / GRID_X_UNIT;
                        action_sync_offset_x += final_offset_x;
                        action_sync_offset_y += final_offset_y;
                    }
                    solver_next_target_row = (int)(vis_target_row + 0.5f);
                    solver_next_target_col = (int)(vis_target_col + 0.5f);
                    if (!semantic_execute_visual_guided_float(vis_target_row,
                                                              vis_target_col,
                                                              (action.type == ActionType::PUSH || merged_with_push) ? 1u : 0u,
                                                              &move_result)) {
                        g_is_long_push = 0;
                        move_clear_segment_preview();
                        return false;
                    }
                } else {
                    move_result = move_by_string(move_str);
                }
                if (debug_stats) SDBG_LOG("[MOVE EXEC] result=%s path=%s target=(%d,%d)\n",
                           move_result_name(move_result), move_str,
                           target_pos.x + 1, target_pos.y + 1);
                if (!semantic_move_result_allows_progress(move_result)) {
                    solver_log("Move failed: %s target=(%d,%d) path=%s",
                               move_result_name(move_result), target_pos.x + 1, target_pos.y + 1, move_str);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    g_is_long_push = 0;
                    move_clear_segment_preview();
                    return false;
                }
            }
            } // end if (!dry_run)
            
            g_is_long_push = 0;
            move_clear_segment_preview();
        }
        
        point player_before_action = player;

        // Update Internal State (Player)
        player = target_pos;
        {
            if (!handle_pose_sync_after_motion(player, target_pos, "after push/boom",
                                               action_sync_offset_x, action_sync_offset_y)) {
                return false;
            }
        }
        
        // Update Box/Bomb State
        if (action.type == ActionType::PUSH) {
             rt_snprintf(last_action_status, sizeof(last_action_status), "PUSH %c to (%d,%d)", action.box_char, action.pos.x+1, action.pos.y+1);
             point push_dir = normalize_axis_step(action.player_to, action.pos);
             point pushed_object_from((int8_t)(player_before_action.x + push_dir.x),
                                      (int8_t)(player_before_action.y + push_dir.y));
             
             if (action.box_char == '*') {
                 // Find the bomb at its pre-push position. For merged long pushes,
                 // action.player_to is the final player position, not the original object cell.
                 bool bomb_found = false;
                 for(int b=0; b<bomb_count; ++b) {
                     if (bombs[b] == pushed_object_from) {
                         bombs[b] = action.pos;
                         bomb_found = true;
                         break;
                     }
                 }
                 // Fallback: if exact match failed, try Manhattan distance <= 1
                 if (!bomb_found) {
                     int best_b = -1;
                     int best_dist = 2; // threshold: only accept dist <= 1
                     for(int b=0; b<bomb_count; ++b) {
                         int dist = abs(bombs[b].x - pushed_object_from.x) + abs(bombs[b].y - pushed_object_from.y);
                         if (dist > 0 && dist < best_dist) {
                             best_dist = dist;
                             best_b = b;
                         }
                     }
                     if (best_b >= 0) {
                         if (debug_stats) SDBG_LOG("[SOLVER] WARNING: bomb not found at (%d,%d) for push, using nearby bomb at (%d,%d) dist=%d\n",
                                    pushed_object_from.x+1, pushed_object_from.y+1, bombs[best_b].x+1, bombs[best_b].y+1, best_dist);
                         bombs[best_b] = action.pos;
                         bomb_found = true;
                     } else {
                         if (debug_stats) SDBG_LOG("[SOLVER] WARNING: bomb not found at (%d,%d) for push\n",
                                    pushed_object_from.x+1, pushed_object_from.y+1);
                     }
                 }
             } else {
                 // Position-first with char fallback (safe with duplicate IDs)
                 bool box_updated = false;
                 int updated_box_index = -1;
                 for (int kb = 0; kb < box_count; ++kb) {
                     if (boxes[kb].active && boxes[kb].pos == pushed_object_from) {
                         boxes[kb].pos = action.pos;
                         box_updated = true;
                         updated_box_index = kb;
                         break;
                     }
                 }
                 if (!box_updated) {
                     for (int kb = 0; kb < box_count; ++kb) {
                         if (boxes[kb].active && boxes[kb].pos == action.player_to) {
                             boxes[kb].pos = action.pos;
                             updated_box_index = kb;
                             box_updated = true;
                             break;
                         }
                     }
                 }
                 if (!box_updated) {
                     for (int kb = 0; kb < box_count; ++kb) {
                         if (boxes[kb].active && boxes[kb].id == action.box_char) {
                             boxes[kb].pos = action.pos;
                             updated_box_index = kb;
                             box_updated = true;
                             break;
                         }
                     }
                 }

                 // Position-based "last push" check: a later PUSH from the
                 // same position means the same box is pushed again.
                 // Safe with duplicate box IDs unlike char-based matching.
                 bool is_last_push = true;
                 for (int j = i + 1; j < plan.size; ++j) {
                     if (plan[j].type != ActionType::PUSH) {
                         continue;
                     }
                     point next_player_before = player_position_before_action(plan, initial_player, j);
                     point next_push_dir = normalize_axis_step(plan[j].player_to, plan[j].pos);
                     point next_object_from((int8_t)(next_player_before.x + next_push_dir.x),
                                            (int8_t)(next_player_before.y + next_push_dir.y));
                     if (next_object_from == action.pos) {
                         is_last_push = false;
                         break;
                     }
                 }
                 if (is_last_push) {
                     if (box_reached_completion_target(updated_box_index, action.pos) &&
                         updated_box_index >= 0 &&
                         boxes[updated_box_index].active &&
                         boxes[updated_box_index].pos == action.pos) {
                         boxes[updated_box_index].active = false;
                     }
                 }
             }
        } else if (action.type == ActionType::EXPLODE) {
            PRINT_MSG("BOOM at (%d,%d)\n", action.pos.x, action.pos.y);
            rt_snprintf(last_action_status, sizeof(last_action_status), "EXPLODE at (%d,%d)", action.pos.x+1, action.pos.y+1);
            
            // 3x3 Explosion Logic
            int dr[] = {-1, -1, -1, 0, 0, 0, 1, 1, 1};
            int dc[] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
            
            for(int k=0; k<9; ++k) {
                int nx = action.pos.x + dr[k];
                int ny = action.pos.y + dc[k];
                
                if (nx < 0 || nx >= rows || ny < 0 || ny >= cols) continue;
                if (nx == 0 || nx == rows - 1 || ny == 0 || ny == cols - 1) continue;
                
                if (player.x == nx && player.y == ny) continue;
                
                bool box_here = false;
                for(int b=0; b<box_count; ++b) {
                    if (boxes[b].active && boxes[b].pos.x == nx && boxes[b].pos.y == ny) {
                        box_here = true; break;
                    }
                }
                if (box_here) continue;
                
                if (grid[nx][ny] == '#') {
                    grid[nx][ny] = '-';
                }
            }
            
            // Remove Bomb — the preceding PUSH already moved the bomb to
            // action.pos (the wall), so search there, not target_pos.
            int bomb_idx = -1;
            for(int b=0; b<bomb_count; ++b) {
                if (bombs[b] == action.pos) {
                    bomb_idx = b;
                    break;
                }
            }
            if (bomb_idx != -1) {
                // Remove from array
                if (bomb_idx < bomb_count - 1) bombs[bomb_idx] = bombs[bomb_count - 1];
                bomb_count--;
            } else {
                 // Fallback: bomb within Manhattan distance 1 of explosion centre
                 for(int k=0; k<bomb_count; ++k) {
                     if (heuristic(bombs[k], action.pos) <= 1) {
                         if (k < bomb_count - 1) bombs[k] = bombs[bomb_count - 1];
                         bomb_count--;
                         break;
                     }
                 }
            }

            // Player already at action.player_to from the preceding PUSH
            player = action.player_to;
        }

        // Visualize
        if (path_capture) {
            if (path_capture->empty() || (*path_capture)[path_capture->size - 1] != player) {
                path_capture->push_back(player);
            }
        }
        capture_replay_frame();

        if (g_demo_enabled) {
            print_grid();
            // my_sleep_ms(100); // Reduce delay
        }

        if (!dry_run && !semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_STEP, last_action_status)) {
            return false;
        }
    }
    
    // Update path_capture final position (frame is NOT captured here;
    // the caller is responsible for capturing after any post-step state changes,
    // e.g. setting boxes[k].active = false for "Task Done").
    if (path_capture) {
        if (path_capture->empty() || (*path_capture)[path_capture->size - 1] != player) {
            path_capture->push_back(player);
        }
    }
    print_grid();
    if (g_demo_enabled) {
        my_sleep_ms(100);
    }
    return true;
}

extern "C" {
    extern void move_omnidirectional(float angle_deg, float speed, float omega, uint32_t duration_ms);
    extern void move_stop(void);
    extern int verify_position_with_openmv(int target_row, int target_col);
    extern const ObserverPose* motion_pose_get(void);
    extern int motion_pose_project_grid(int *row, int *col);
}

static const ObserverPose* get_solver_pose()
{
    return motion_pose_get();
}

static void append_global_measurement_status(char *buf, size_t buf_size)
{
    uint32_t rx_seq = 0u;
    uint32_t applied_seq = 0u;
    uint32_t age_ms = 0u;
    float conf = 0.0f;
    uint8_t valid = visual_global_debug_get_status(&rx_seq, &applied_seq, &age_ms, &conf);

    if (!buf || buf_size == 0u) {
        return;
    }

    rt_snprintf(buf, buf_size, "abs=%s age=%u conf=%.2f rx=%u ap=%u",
                valid ? "valid" : "stale",
                (unsigned int)age_ms,
                conf,
                (unsigned int)rx_seq,
                (unsigned int)applied_seq);
}

static uint8_t solver_has_fresh_global_measurement(void)
{
    uint32_t rx_seq = 0u;
    uint32_t applied_seq = 0u;
    uint32_t age_ms = 0u;
    float conf = 0.0f;
    return visual_global_debug_get_status(&rx_seq, &applied_seq, &age_ms, &conf);
}

static int project_solver_pose_to_grid(point *projected, int max_rows, int max_cols)
{
    int obs_row = -1;
    int obs_col = -1;

    if (!projected || !motion_pose_project_grid(&obs_row, &obs_col)) {
        return 0;
    }

    if (obs_row < 0 || obs_row >= max_rows || obs_col < 0 || obs_col >= max_cols) {
        return 0;
    }

    projected->x = obs_row;
    projected->y = obs_col;
    return 1;
}

void SemanticSolver::reset_pose_sync_state()
{
    pose_sync_state = PoseSyncState::ALIGNED;
    pose_sync_last_expected = point(-1, -1);
    pose_sync_last_observed = point(-1, -1);
}

static SolverPoseSyncStatus sync_solver_position_from_observer(point& player_pos, int max_rows, int max_cols)
{
    point observed_pos(-1, -1);
    int grid_distance = 0;
    if (!project_solver_pose_to_grid(&observed_pos, max_rows, max_cols)) {
        return SOLVER_POSE_SYNC_NO_CHANGE;
    }

    grid_distance = abs(observed_pos.x - player_pos.x) + abs(observed_pos.y - player_pos.y);
    if (grid_distance == 0) {
        solver_current_row = player_pos.x + 1;
        solver_current_col = player_pos.y + 1;
        return SOLVER_POSE_SYNC_NO_CHANGE;
    }

    if (grid_distance > 1) {
        if (!solver_has_fresh_global_measurement()) {
            return SOLVER_POSE_SYNC_WAIT_RELOCALIZE;
        }
        // 这里仍把 player 对齐到观测到的位置，方便日志/界面显示真实落点，
        // 但返回 DESYNC 让上层立即停下并重新接管，而不是继续执行旧计划。
        player_pos = observed_pos;
        solver_current_row = player_pos.x + 1;
        solver_current_col = player_pos.y + 1;
        return SOLVER_POSE_SYNC_DESYNC;
    }

    player_pos = observed_pos;
    solver_current_row = player_pos.x + 1;
    solver_current_col = player_pos.y + 1;
    return SOLVER_POSE_SYNC_SOFT_SYNC;
}

bool SemanticSolver::handle_pose_sync_after_motion(point& player_pos, point expected_pos, const char* stage_tag,
                                                    float sync_offset_x, float sync_offset_y)
{
    if (dry_run) return true;
#if VIS_GUIDE_DEBUG_DISABLE_POSE_DESYNC
    pose_sync_state = PoseSyncState::ALIGNED;
    return true;
#endif
    if (sync_offset_x != 0.0f || sync_offset_y != 0.0f) {
        pose_sync_state = PoseSyncState::ALIGNED;
        SDBG_LOG("[POSE-SYNC] skip sync for offset step (%s) offset=(%d,%d)\n",
                   stage_tag, (int)sync_offset_x, (int)sync_offset_y);
        return true;
    }
    SolverPoseSyncStatus sync_status = sync_solver_position_from_observer(player_pos, rows, cols);
    pose_sync_last_expected = expected_pos;
    if (!project_solver_pose_to_grid(&pose_sync_last_observed, rows, cols)) {
        pose_sync_last_observed = player_pos;
    }

    if (sync_status == SOLVER_POSE_SYNC_NO_CHANGE) {
        pose_sync_state = PoseSyncState::ALIGNED;
        return true;
    }

    char global_status[96];
    append_global_measurement_status(global_status, sizeof(global_status));

    if (sync_status == SOLVER_POSE_SYNC_SOFT_SYNC) {
        pose_sync_state = PoseSyncState::SOFT_SYNCED;
        solver_log("Pose soft-sync %s: now (%d,%d) %s",
                   stage_tag,
                   player_pos.x + 1, player_pos.y + 1,
                   global_status);
        return true;
    }

    if (sync_status == SOLVER_POSE_SYNC_WAIT_RELOCALIZE) {
        pose_sync_state = PoseSyncState::WAIT_RELOCALIZE;
        solver_log("Pose wait-relocalize %s: expected (%d,%d), observed (%d,%d) %s",
                   stage_tag,
                   expected_pos.x + 1, expected_pos.y + 1,
                   pose_sync_last_observed.x + 1, pose_sync_last_observed.y + 1,
                   global_status);

        int verify_result = verify_position_with_openmv(expected_pos.x, expected_pos.y);
        point relocalized_player = expected_pos;
        point relocalized_observed(-1, -1);
        SolverPoseSyncStatus relocalized_status = sync_solver_position_from_observer(relocalized_player, rows, cols);
        if (project_solver_pose_to_grid(&relocalized_observed, rows, cols)) {
            pose_sync_last_observed = relocalized_observed;
        }

        if (relocalized_status == SOLVER_POSE_SYNC_NO_CHANGE) {
            pose_sync_state = PoseSyncState::ALIGNED;
            player_pos = relocalized_player;
            solver_log("Pose relocalized %s: aligned after verify=%d", stage_tag, verify_result);
            return true;
        }

        if (relocalized_status == SOLVER_POSE_SYNC_SOFT_SYNC) {
            pose_sync_state = PoseSyncState::SOFT_SYNCED;
            player_pos = relocalized_player;
            solver_log("Pose relocalized %s: soft-sync to (%d,%d) after verify=%d",
                       stage_tag,
                       player_pos.x + 1, player_pos.y + 1,
                       verify_result);
            return true;
        }

        if (relocalized_status == SOLVER_POSE_SYNC_DESYNC) {
            pose_sync_state = PoseSyncState::DESYNC_LATCHED;
            player_pos = relocalized_player;
            append_global_measurement_status(global_status, sizeof(global_status));
            solver_log("Pose desync %s after relocalize: expected (%d,%d), actual (%d,%d) verify=%d %s",
                       stage_tag,
                       expected_pos.x + 1, expected_pos.y + 1,
                       player_pos.x + 1, player_pos.y + 1,
                       verify_result,
                       global_status);
            rt_snprintf(last_action_status, sizeof(last_action_status), "Pose desync -> abort");
            return false;
        }

        solver_log("Pose wait-relocalize %s unresolved: expected (%d,%d), observed (%d,%d) verify=%d %s",
                   stage_tag,
                   expected_pos.x + 1, expected_pos.y + 1,
                   pose_sync_last_observed.x + 1, pose_sync_last_observed.y + 1,
                   verify_result,
                   global_status);
        rt_snprintf(last_action_status, sizeof(last_action_status), "Pose wait relocalize -> abort");
        return false;
    }

    pose_sync_state = PoseSyncState::DESYNC_LATCHED;
    solver_log("Pose desync %s: expected (%d,%d), actual (%d,%d) %s",
               stage_tag,
               expected_pos.x + 1, expected_pos.y + 1,
               player_pos.x + 1, player_pos.y + 1,
               global_status);
    rt_snprintf(last_action_status, sizeof(last_action_status), "Pose desync -> abort");
    SDBG_LOG("[POSE-SYNC] direct DESYNC at %s: expected (%d,%d) actual (%d,%d)\n",
               stage_tag, expected_pos.x + 1, expected_pos.y + 1,
               player_pos.x + 1, player_pos.y + 1);
    return false;
}

// target_angle 是虚拟坐标系角度（solver/标识牌视角）。
// current_angle 是物理IMU航向。物理→虚拟转换：virtual = current_angle + g_target_board_offset_deg。
// AngleSetpoint 必须用物理角度设置。
static float normalize_heading_deg_local(float angle_deg) {
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static bool turn_to_physical_angle(float target_physical_angle) {
    float physical_target = normalize_heading_deg_local(target_physical_angle);
    float initial_err = normalize_heading_deg_local(physical_target - current_angle);
    bool rotated = fabsf(initial_err) >= 2.0f;

    set_position_integration(0);
    SysAPID_MaxO = 10;
    AngleSetpoint = physical_target;

    for (int i = 0; i < 200; ++i) {
        float err = normalize_heading_deg_local(physical_target - current_angle);
        if (fabsf(err) < 2.0f) break;
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }

    move_stop();
    SysAPID_MaxO = 15;
    set_position_integration(1);
    return rotated;
}

static bool turn_to_angle(float target_angle) {
    float initial_err = target_angle - (current_angle + g_target_board_offset_deg);
    while (initial_err > 180.0f) initial_err -= 360.0f;
    while (initial_err < -180.0f) initial_err += 360.0f;
    bool rotated = fabsf(initial_err) >= 2.0f;

    // Use System PID to Turn
    set_position_integration(0); // Pause position integration during rotation
    SysAPID_MaxO = 10; // Reduce max output for smooth rotation
    float physical_target = target_angle - g_target_board_offset_deg;
    while (physical_target > 180.0f) physical_target -= 360.0f;
    while (physical_target < -180.0f) physical_target += 360.0f;
    AngleSetpoint = physical_target;

    // Wait for completion (Timeout 4s)
    for(int i=0; i<200; ++i) {
        float err = target_angle - (current_angle + g_target_board_offset_deg);
        while(err > 180) err -= 360;
        while(err < -180) err += 360;

        if (abs(err) < 2.0f) break;

        // Ensure no manual velocity interferes
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }
    move_stop();
    SysAPID_MaxO = 15; // Restore default max output
    set_position_integration(1); // Resume position integration
    return rotated;
}

static bool turn_to_face_static(point player_pos, point target_pos) {
    int dx = target_pos.x - player_pos.x; // row diff (Down+)
    int dy = target_pos.y - player_pos.y; // col diff (Right+)
    
    // Mapping Grid (Row, Col) to Angle (0=Right, 90=Down)
    // dx=1 (Down) -> 90
    // dx=-1 (Up) -> -90
    // dy=1 (Right) -> 0
    // dy=-1 (Left) -> 180
    // CORRECTION based on motion_model.c:
    // Angle 0: Robot Fwd aligns with Global Down (Y+)
    // Angle 90: Robot Fwd aligns with Global Right (X+)
    
    float target_angle = 0;
    if (dx > 0) target_angle = 0.0f;      // Down
    else if (dx < 0) target_angle = 180.0f; // Up
    else if (dy > 0) target_angle = 90.0f;  // Right
    else if (dy < 0) target_angle = -90.0f; // Left
    
    return turn_to_angle(target_angle);
}

// ----------------------------------------------------------------------------
// select_nearest_return_target
// 从左右两个发车区中心目标中选择距离当前位置最近的一个
// cur_x, cur_y    输入：当前物理坐标（cm）
// target_row/col  输出：最近目标点网格坐标（G0）
// ----------------------------------------------------------------------------
struct ReturnTargetSelection {
    int anchor_row_g0;
    int anchor_col_g0;
    float dock_row_g0;
    float dock_col_g0;
    float row_offset_g0;
    float col_offset_g0;
    const char* zone_tag;
};

static void format_return_grid_x100(char* buf, size_t size, float value)
{
    int scaled = (int)(fabsf(value) * 100.0f + 0.5f);
    rt_snprintf(buf, size, "%s%d.%02d",
                (value < 0.0f) ? "-" : "",
                scaled / 100, scaled % 100);
}

static void select_nearest_return_target(
    float cur_x, float cur_y,
    ReturnTargetSelection* target)
{
#if RETURN_TO_ORIGINAL_ZONE
    // 优先使用出发前录制的实测 ABS 绝对坐标作为返航终点
    if (g_start_zone_recorded_valid) {
        float rec_row = g_start_zone_recorded_abs_row_g0;
        float rec_col = g_start_zone_recorded_abs_col_g0;
        int anchor_row = (int)floorf(rec_row);
        int anchor_col = (int)floorf(rec_col);
        target->anchor_row_g0 = anchor_row;
        target->anchor_col_g0 = anchor_col;
        target->dock_row_g0    = rec_row;
        target->dock_col_g0    = rec_col;
        target->row_offset_g0  = rec_row - (float)anchor_row;
        target->col_offset_g0  = rec_col - (float)anchor_col;
        target->zone_tag       = "RECORDED";

        char dock_row_buf[12];
        char dock_col_buf[12];
        char row_offset_buf[12];
        char col_offset_buf[12];
        format_return_grid_x100(dock_row_buf, sizeof(dock_row_buf), target->dock_row_g0);
        format_return_grid_x100(dock_col_buf, sizeof(dock_col_buf), target->dock_col_g0);
        format_return_grid_x100(row_offset_buf, sizeof(row_offset_buf), target->row_offset_g0);
        format_return_grid_x100(col_offset_buf, sizeof(col_offset_buf), target->col_offset_g0);
        SDBG_LOG("[P3-RETURN] target=RECORDED cur_cm=(%d,%d) dock_g0=(%s,%s) offset_g0=(%s,%s)\n",
                   (int)cur_x, (int)cur_y,
                   dock_row_buf, dock_col_buf,
                   row_offset_buf, col_offset_buf);
        return;
    }
#endif

    // 2个固定目标点（物理坐标 = (col+1)*20, (row+1)*20）
    struct ReturnTarget {
        float x;
        float y;
        int   row;
        int   col;
        float row_offset;
        float col_offset;
        const char* zone_tag;
    };
    const ReturnTarget candidates[2] = {
        { (float)(RETURN_TARGET_RIGHT_COL + 1) * GRID_X_UNIT,
          (float)(RETURN_TARGET_RIGHT_ROW + 1) * GRID_Y_UNIT,
          RETURN_TARGET_RIGHT_ROW, RETURN_TARGET_RIGHT_COL,
          RETURN_DOCK_RIGHT_ROW_OFFSET_G0, RETURN_DOCK_RIGHT_COL_OFFSET_G0, "RIGHT" },
        { (float)(RETURN_TARGET_LEFT_COL + 1) * GRID_X_UNIT,
          (float)(RETURN_TARGET_LEFT_ROW + 1) * GRID_Y_UNIT,
          RETURN_TARGET_LEFT_ROW, RETURN_TARGET_LEFT_COL,
          RETURN_DOCK_LEFT_ROW_OFFSET_G0, RETURN_DOCK_LEFT_COL_OFFSET_G0, "LEFT" },
    };

    int best_idx = 0;
    float best_dist2 = -1.0f;
    for (int i = 0; i < 2; ++i) {
        float dx = candidates[i].x - cur_x;
        float dy = candidates[i].y - cur_y;
        float dist2 = dx * dx + dy * dy;
        if (best_dist2 < 0.0f || dist2 < best_dist2) {
            best_dist2 = dist2;
            best_idx   = i;
        }
    }

    target->anchor_row_g0 = candidates[best_idx].row;
    target->anchor_col_g0 = candidates[best_idx].col;
    target->row_offset_g0 = candidates[best_idx].row_offset;
    target->col_offset_g0 = candidates[best_idx].col_offset;
    target->dock_row_g0 = (float)candidates[best_idx].row + candidates[best_idx].row_offset;
    target->dock_col_g0 = (float)candidates[best_idx].col + candidates[best_idx].col_offset;
    target->zone_tag = candidates[best_idx].zone_tag;
    g_last_return_zone_is_right = (candidates[best_idx].zone_tag[0] == 'R') ? 1 : 0;

    {
        char dock_row_buf[12];
        char dock_col_buf[12];
        char row_offset_buf[12];
        char col_offset_buf[12];
        format_return_grid_x100(dock_row_buf, sizeof(dock_row_buf), target->dock_row_g0);
        format_return_grid_x100(dock_col_buf, sizeof(dock_col_buf), target->dock_col_g0);
        format_return_grid_x100(row_offset_buf, sizeof(row_offset_buf), target->row_offset_g0);
        format_return_grid_x100(col_offset_buf, sizeof(col_offset_buf), target->col_offset_g0);
        SDBG_LOG("[P3-RETURN] target selected zone=%s cur_cm=(%d,%d) anchor_g0=(%d,%d) anchor_g1=(%d,%d) offset_g0=(%s,%s) dock_g0=(%s,%s)\n",
               target->zone_tag,
               (int)cur_x, (int)cur_y,
               target->anchor_row_g0, target->anchor_col_g0,
               target->anchor_row_g0 + 1, target->anchor_col_g0 + 1,
               row_offset_buf, col_offset_buf,
               dock_row_buf, dock_col_buf);
    }
}

static MoveResult execute_return_target_visual_guided_float(float target_row_1based, float target_col_1based)
{
    int target_row_display = (int)(target_row_1based + 0.5f);
    int target_col_display = (int)(target_col_1based + 0.5f);
    MoveResult move_ret = MOVE_RESULT_ABORTED;
    if (!semantic_execute_visual_guided_float(target_row_1based,
                                              target_col_1based,
                                              0u,
                                              &move_ret)) {
        char target_row_buf[12];
        char target_col_buf[12];
        format_return_grid_x100(target_row_buf, sizeof(target_row_buf), target_row_1based);
        format_return_grid_x100(target_col_buf, sizeof(target_col_buf), target_col_1based);
        SDBG_LOG("[P3-RETURN] visual guide interrupted target_g1=(%s,%s)\n",
                   target_row_buf, target_col_buf);
        return MOVE_RESULT_ABORTED;
    }
    return move_ret;
}

#if ENABLE_RETURN_RECHECK_COMPENSATION
static ReturnRecheckState wait_for_return_recheck_result(uint32_t timeout_ms)
{
    uint32_t waited_ms = 0u;

    while (waited_ms < timeout_ms) {
        ReturnRecheckState state = return_recheck_get_state();
        if (state != RETURN_RECHECK_WAIT_RESULT) {
            return state;
        }
        rt_thread_mdelay(RETURN_RECHECK_WAIT_STEP_MS);
        waited_ms += RETURN_RECHECK_WAIT_STEP_MS;
    }

    return return_recheck_get_state();
}

static bool wait_return_recheck_settle(void)
{
    extern float gyro_z_dps;

    const uint32_t settle_sample_ms = 20u;
    const uint32_t settle_stable_required_ms = 400u;
    const uint32_t settle_timeout_ms = 1500u;
    const float settle_speed_threshold_cmps = 2.0f;
    const float settle_gyro_threshold_dps = 5.0f;

    uint32_t stable_ms = 0u;
    uint32_t waited_ms = 0u;

    move_stop();

    while (waited_ms < settle_timeout_ms) {
        const ObserverPose* pose = motion_pose_get();
        float body_speed_cmps = 9999.0f;
        float yaw_rate_dps = fabsf(gyro_z_dps);
        int pose_valid = 0;

        if (pose && pose->valid) {
            body_speed_cmps = sqrtf(pose->vx_body_cmps * pose->vx_body_cmps +
                                    pose->vy_body_cmps * pose->vy_body_cmps);
            pose_valid = 1;
        }

        if (pose_valid &&
            body_speed_cmps <= settle_speed_threshold_cmps &&
            yaw_rate_dps <= settle_gyro_threshold_dps) {
            stable_ms += settle_sample_ms;
            if (stable_ms >= settle_stable_required_ms) {
                rt_kprintf("[P3-RETURN-RECHECK] settle ok waited=%ums stable=%ums speed_x100=%d gyro_x100=%d\n",
                           (unsigned int)waited_ms,
                           (unsigned int)stable_ms,
                           (int)(body_speed_cmps * 100.0f + 0.5f),
                           (int)(yaw_rate_dps * 100.0f + 0.5f));
                return true;
            }
        } else {
            if ((waited_ms % 100u) == 0u) {
                rt_kprintf("[P3-RETURN-RECHECK] settle waiting pose_valid=%d speed_x100=%d gyro_x100=%d stable=%u/%u\n",
                           pose_valid,
                           (int)(body_speed_cmps * 100.0f + 0.5f),
                           (int)(yaw_rate_dps * 100.0f + 0.5f),
                           (unsigned int)stable_ms,
                           (unsigned int)settle_stable_required_ms);
            }
            stable_ms = 0u;
        }

        rt_thread_mdelay(settle_sample_ms);
        waited_ms += settle_sample_ms;
    }

    rt_kprintf("[P3-RETURN-RECHECK] settle timeout after %ums, continue conservatively\n",
               (unsigned int)settle_timeout_ms);
    return false;
}

static void begin_return_recheck_map_request(void)
{
    extern char openmv_last_map[256];
    extern volatile bool openmv_last_valid;

    wait_return_recheck_settle();
    return_recheck_reset();
    openmv_last_map[0] = '\0';
    openmv_last_valid = false;
    return_recheck_begin_wait_result();
    openmv_send_remap();
    rt_thread_mdelay(200);
    openmv_request_map();
}

static bool run_return_recheck_loop(const ReturnTargetSelection& return_target)
{
    int compensation_count = 0;

    for (;;) {
        begin_return_recheck_map_request();
        ReturnRecheckState state = wait_for_return_recheck_result(RETURN_RECHECK_SINGLE_TIMEOUT_MS);

        if (state == RETURN_RECHECK_GOT_NOMAP) {
            rt_kprintf("[P3-RETURN-RECHECK] confirmed NOMAP zone=%s compensate=%d\n",
                       return_target.zone_tag, compensation_count);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RGB565_GREEN, "返航复检成功 已回发车区");
            return_recheck_reset();
            return true;
        }

        if (state == RETURN_RECHECK_GOT_VALID_MAP) {
            MoveResult move_ret;
            if (compensation_count >= RETURN_RECHECK_MAX_COMPENSATIONS) {
                rt_kprintf("[P3-RETURN-RECHECK] compensation limit reached=%d\n",
                           RETURN_RECHECK_MAX_COMPENSATIONS);
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "返航复检补偿超限");
                return_recheck_reset();
                return false;
            }
            compensation_count++;
            rt_kprintf("[P3-RETURN-RECHECK] valid map detected zone=%s, compensation #%d\n",
                       return_target.zone_tag, compensation_count);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "返航复检:有地图 补偿中");
            {
                float comp_g0_row = return_target.dock_row_g0 + (float)compensation_count;
                float comp_g0_col = return_target.dock_col_g0 + (float)compensation_count;
                move_ret = execute_return_target_visual_guided_float(comp_g0_row + 1.0f,
                                                                     comp_g0_col + 1.0f);
            }
            SDBG_LOG("[P3-RETURN-RECHECK] compensation #%d result=%s\n",
                       compensation_count, move_result_name(move_ret));
            return_recheck_reset();
            if (move_ret == MOVE_RESULT_ABORTED ||
                move_ret == MOVE_RESULT_CANCELED ||
                move_ret == MOVE_RESULT_TIMEOUT ||
                move_ret == MOVE_RESULT_STUCK ||
                move_ret == MOVE_RESULT_VISUAL_GUIDE_TIMEOUT ||
                move_ret == MOVE_RESULT_VISUAL_SEGMENT_LIMIT ||
                move_ret == MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS ||
                move_ret == MOVE_RESULT_VISUAL_SEGMENT_DENIED) {
                rt_kprintf("[P3-RETURN-RECHECK] compensation failed result=%s\n",
                           move_result_name(move_ret));
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "返航补偿失败:%s", move_result_name(move_ret));
                return false;
            }
            continue;
        }

        rt_kprintf("[P3-RETURN-RECHECK] wait result timeout/idle state=%d zone=%s\n",
                   (int)state, return_target.zone_tag);
        rt_kprintf("[P3-RETURN-RECHECK] wait result timeout\n");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "返航复检超时");
        return_recheck_reset();
        return false;
    }
}
#endif // ENABLE_RETURN_RECHECK_COMPENSATION

// =============================================================================
// Phase 0 Observation Simulation (SDBG dry_run only)
// Greedy nearest-neighbor + BFS to visit observation points adjacent to all
// boxes and targets. Used to visualize the observation path in replay.
// =============================================================================
bool SemanticSolver::simulate_phase0_observation() {
    if (game_mode != 1) return true;  // 仅 Semantic 模式

    // --- 1. 收集所有需要观察的目标 ---
    struct ObsTarget {
        point target_pos;   // 被观察对象的位置
        int type;           // 0=box, 1=target
        int index;          // 在 boxes[] 或 targets[] 中的索引
    };

    ObsTarget obs_list[32];
    int obs_count = 0;

    for (int i = 0; i < box_count; i++) {
        if (boxes[i].active) {
            obs_list[obs_count].target_pos = boxes[i].pos;
            obs_list[obs_count].type = 0;
            obs_list[obs_count].index = i;
            obs_count++;
        }
    }
    for (int i = 0; i < target_count; i++) {
        obs_list[obs_count].target_pos = targets[i].pos;
        obs_list[obs_count].type = 1;
        obs_list[obs_count].index = i;
        obs_count++;
    }

    if (obs_count == 0) return true;

    SDBG_LOG("[Phase0-Sim] Observation targets: %d (boxes: %d, targets: %d)\n",
               obs_count, box_count, target_count);

    // --- 2. BFS 距离和路径工具 ---
    // 障碍物判定：墙('#') + 箱子位置
    // 目标格可穿过，Phase 0 不推箱子

    // 内部 lambda：检查某点是否可走
    auto is_walkable = [&](int r, int c) -> bool {
        if (r < 0 || r >= rows || c < 0 || c >= cols) return false;
        if (grid[r][c] == '#') return false;
        for (int b = 0; b < box_count; b++) {
            if (boxes[b].active && boxes[b].pos.x == r && boxes[b].pos.y == c)
                return false;
        }
        return true;
    };

    // BFS 计算距离（不回溯路径）
    auto bfs_distance_fn = [&](point start, point goal) -> int {
        if (start == goal) return 0;
        bool visited[12][16];
        memset(visited, 0, sizeof(visited));
        point queue[192];
        int dist_arr[12][16];
        memset(dist_arr, -1, sizeof(dist_arr));
        int head = 0, tail = 0;
        queue[tail++] = start;
        visited[start.x][start.y] = true;
        dist_arr[start.x][start.y] = 0;
        const int dx[] = {-1, 1, 0, 0};
        const int dy[] = {0, 0, -1, 1};
        while (head < tail) {
            point cur = queue[head++];
            for (int d = 0; d < 4; d++) {
                int nr = cur.x + dx[d];
                int nc = cur.y + dy[d];
                if (!is_walkable(nr, nc)) continue;
                if (visited[nr][nc]) continue;
                visited[nr][nc] = true;
                dist_arr[nr][nc] = dist_arr[cur.x][cur.y] + 1;
                if (nr == goal.x && nc == goal.y)
                    return dist_arr[nr][nc];
                queue[tail++] = point(nr, nc);
            }
        }
        return -1; // 不可达
    };

    // BFS 获取路径并构造 Action 序列
    auto bfs_build_path = [&](point start, point goal, SimpleVector<Action>& actions) {
        if (start == goal) return;
        bool visited[12][16];
        memset(visited, 0, sizeof(visited));
        point parent[12][16];
        memset(parent, -1, sizeof(parent));
        point queue[192];
        int head = 0, tail = 0;
        queue[tail++] = start;
        visited[start.x][start.y] = true;
        const int dx[] = {-1, 1, 0, 0};
        const int dy[] = {0, 0, -1, 1};
        bool found = false;
        while (head < tail && !found) {
            point cur = queue[head++];
            for (int d = 0; d < 4; d++) {
                int nr = cur.x + dx[d];
                int nc = cur.y + dy[d];
                if (!is_walkable(nr, nc)) continue;
                if (visited[nr][nc]) continue;
                visited[nr][nc] = true;
                parent[nr][nc] = cur;
                if (nr == goal.x && nc == goal.y) { found = true; break; }
                queue[tail++] = point(nr, nc);
            }
        }
        if (!found) return;
        // 回溯路径
        point path_buf[192];
        int path_len = 0;
        point p = goal;
        while (!(p == start)) {
            path_buf[path_len++] = p;
            p = parent[p.x][p.y];
        }
        // 反转并构造 Action
        for (int i = path_len - 1; i >= 0; i--) {
            Action act;
            act.type = ActionType::MOVE;
            act.pos = path_buf[i];
            act.box_char = 0;
            act.player_to = path_buf[i];
            actions.push_back(act);
        }
    };

    // --- 3. 贪心最近邻遍历 ---
    bool visited[32] = {false};
    point current = player;
    int total_dist = 0;
    int visit_order = 0;

    for (int round = 0; round < obs_count; round++) {
        int best_idx = -1;
        int best_dist = 9999;
        point best_obs_point(-1, -1);

        for (int i = 0; i < obs_count; i++) {
            if (visited[i]) continue;

            point target_p = obs_list[i].target_pos;
            const int dx[] = {-1, 1, 0, 0};
            const int dy[] = {0, 0, -1, 1};

            for (int d = 0; d < 4; d++) {
                int nr = target_p.x + dx[d];
                int nc = target_p.y + dy[d];

                if (!is_walkable(nr, nc)) continue;

                point obs_pt(nr, nc);
                int dist = bfs_distance_fn(current, obs_pt);
                if (dist >= 0 && dist < best_dist) {
                    best_dist = dist;
                    best_idx = i;
                    best_obs_point = obs_pt;
                }
            }
        }

        if (best_idx < 0) {
            SDBG_LOG("[Phase0-Sim] Warning: %d targets unreachable, skipping\n",
                       obs_count - round);
            break;
        }

        visited[best_idx] = true;
        visit_order++;

        const char* type_str = (obs_list[best_idx].type == 0) ? "Box" : "Target";
        SDBG_LOG("[Phase0-Sim] Visit #%d: %s[%d] at (%d,%d), obs_point (%d,%d), dist=%d\n",
                   visit_order, type_str, obs_list[best_idx].index,
                   obs_list[best_idx].target_pos.x, obs_list[best_idx].target_pos.y,
                   best_obs_point.x, best_obs_point.y, best_dist);

        // --- 4. 构造路径并执行 ---
        if (best_dist > 0) {
            SimpleVector<Action> path_actions;
            bfs_build_path(current, best_obs_point, path_actions);
            execute_plan_step_by_step(path_actions);
        }

        total_dist += best_dist;
        current = best_obs_point;
    }

    SDBG_LOG("[Phase0-Sim] Complete: visited %d/%d, total distance=%d\n",
               visit_order, obs_count, total_dist);
    return true;
}

void SemanticSolver::prepare_dry_run_identification() {
    if (game_mode != 0) {  // Semantic 模式（Classic 走 infer_mapping）
        // 从 id 字段推导 real_id（模拟 Phase 1 识别结果）
        for (int i = 0; i < box_count; i++) {
            if (boxes[i].active) {
                mark_semantic_observation_success(true, i, boxes[i].id);  // id 存储的是 A-J
            }
        }
        for (int i = 0; i < target_count; i++) {
            mark_semantic_observation_success(false, i, targets[i].id);  // id 存储的是 0-9
        }
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: simulated Phase 1 identification from map chars\n");
    } else {
        // Classic 模式：标记 verified 即可，Phase 2 使用 infer_mapping() 结果
        for (int i = 0; i < box_count; i++) {
            if (boxes[i].active) {
                boxes[i].verified = true;
                boxes[i].obs_failed = false;
                boxes[i].obs_attempts = 0;
            }
        }
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: marked all boxes verified for Classic mode\n");
    }
}

void SemanticSolver::solve() {
    if (!grid) {
        PRINT_MSG("Error: Grid not allocated, cannot solve.\n");
        return;
    }
    /* 端到端计时埋点（仅 debug_stats 下生效）：
     * 盖住 solve() 全程——含 print_grid、iter 日志、MOVE EXEC 打印、
     * execute_plan_step_by_step 等所有 UART 和计算开销，对应你手掘表
     * 看到的 96s/110s 那个区间。下次不用手掘，直接读 TOTAL elapsed_ms 即可。*/
    uint32_t t_solve_start = debug_stats ? rt_tick_get() : 0;
    auto print_dry_run_timing = [&](const char* reason) {
        if (!dry_run || !debug_stats) return;
        uint32_t total_ms = (uint32_t)(rt_tick_get() - t_solve_start);
        rt_kprintf("[SDBG] TOTAL elapsed_ms=%u (%s)\n",
                   (unsigned)total_ms,
                   reason ? reason : "dry_run");
        rt_kprintf("[SDBG]   build_ms=%u core_ms=%u (%s)\n",
                   (unsigned)s_classic_build_ms,
                   (unsigned)s_classic_core_ms,
                   s_classic_core_status);
    };

    /* 重置子项计时/计数的暂存值，避免上次残留干扰本次末尾汇总报告。*/
    s_classic_build_ms    = 0;
    s_classic_core_ms     = 0;
    s_classic_core_status = "N/A";

    reset_pose_sync_state();
    if (debug_stats) SDBG_LOG("[SOLVER] solve entered before print_grid. rows=%d cols=%d boxes=%d targets=%d bombs=%d pos=(%d,%d)\n",
               rows, cols, box_count, target_count, bomb_count,
               player.x + 1, player.y + 1);
    print_grid();
    SDBG_LOG("[DIAG-01] print_grid done, entering phase0 logic\n");

    // 炸弹由 bomb_count>0 数据驱动，不设独立模式。Classic / Semantic 由 Phase 0 首点 ID 观察结果决定。

    // --- Initial Position Check ---
    if (dry_run) {
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: skip initial verify\n");
    } else {
        PRINT_MSG("Checking Initial Position...\n");
        verify_position_with_openmv(player.x, player.y);
    }
    
    // Update player position if correction happened
    int new_row = player.x;
    int new_col = player.y;
    int pose_project_ok = motion_pose_project_grid(&new_row, &new_col);
    SDBG_LOG("[PHASE0 STARTPOSE] solver_before=(%d,%d) proj_ok=%d obs_proj=(%d,%d)\n",
               player.x + 1, player.y + 1,
               pose_project_ok ? 1 : 0,
               new_row + 1, new_col + 1);
    
    if (new_col != player.y || new_row != player.x) {
        PRINT_MSG("Correction: (%d,%d)->(%d,%d)\n", player.x, player.y, new_row, new_col);
        player.x = new_row;
        player.y = new_col;
        solver_current_row = player.x + 1;
        solver_current_col = player.y + 1;
    }
    // ------------------------------
    
    // --- Phase 0: Game Mode Detection ---
    // Classic / Semantic 由首点 ID 观察结果决定（A-J → Semantic，N → Classic），炸弹由 bomb_count>0 数据驱动。
    SDBG_LOG("[DIAG-02] entering game mode detection\n");
    PRINT_MSG("Phase 0: Game Mode Detection...\n");
    SDBG_LOG("[PHASE0] enter: demo=%d box_count=%d player=(%d,%d)\n",
               g_demo_enabled ? 1 : 0,
               box_count,
               player.x + 1, player.y + 1);
    if (box_count > 0) {
        // Find the nearest reachable box by evaluating the shortest path
        // to any free adjacent observation cell around each active box.
        point nearest_box(-1, -1);
        point best_neighbor(-1, -1);
        SimpleVector<point> best_path;
        int best_path_len = 9999;
        int best_box_dist = 9999;
        int best_alignment = 0;
        int target_idx = -1;

        SimpleVector<point> obstacles;
        for(int k=0; k<box_count; ++k) {
            if (boxes[k].active) obstacles.push_back(boxes[k].pos);
        }
        for(int k=0; k<bomb_count; ++k) {
            obstacles.push_back(bombs[k]);
        }

        for(int i=0; i<box_count; ++i) {
            if (!boxes[i].active) continue;

            point box_pos = boxes[i].pos;
            SimpleVector<point> neighbors = get_neighbors(box_pos);
            SimpleVector<point> candidate_path;
            point candidate_neighbor(-1, -1);
            int candidate_path_len = 9999;
            int candidate_alignment = 0;  // 0=不能推, 1=可推但远离目标, 3=可推且靠近目标

            for(int n=0; n<neighbors.size; ++n) {
                point nb = neighbors[n];
                bool blocked = false;
                for(int k=0; k<obstacles.size; ++k) {
                    if (obstacles[k] == nb) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;

                SimpleVector<point> path = bfs_path(player, nb, obstacles);
                if (!path.empty() || player == nb) {
                    // 推箱方向预判：从 nb 推 box，箱子会向 box_pos-nb 方向移动
                    int align = 0;
                    point push_dir(box_pos.x - nb.x, box_pos.y - nb.y);
                    point pushed_to(box_pos.x + push_dir.x, box_pos.y + push_dir.y);
                    bool push_free = !is_wall(pushed_to.x, pushed_to.y);
                    if (push_free) {
                        bool occ = false;
                        for(int k=0; k<obstacles.size; ++k) {
                            if (obstacles[k] == pushed_to) { occ = true; break; }
                        }
                        if (!occ) {
                            align = 1;  // 可推，有效推箱方向
                            for(int t=0; t<target_count; ++t) {
                                int before = abs(box_pos.x - targets[t].pos.x)
                                            + abs(box_pos.y - targets[t].pos.y);
                                int after  = abs(pushed_to.x - targets[t].pos.x)
                                            + abs(pushed_to.y - targets[t].pos.y);
                                if (after < before) { align = 3; break; }  // 推近目标
                            }
                        }
                    }
                    // 有效路径长 = 实际路径 - 对齐奖励（至多偏置3步，避免绕远路）
                    int effective_len = path.size - align;
                    int prev_effective = candidate_path_len - candidate_alignment;
                    if (effective_len < prev_effective ||
                        (effective_len == prev_effective && align > candidate_alignment)) {
                        candidate_path_len = path.size;
                        candidate_path = path;
                        candidate_neighbor = nb;
                        candidate_alignment = align;
                    }
                }
            }

            // If this box has no reachable observation cell, automatically try the next one.
            if (candidate_neighbor.x == -1) continue;

            int box_dist = heuristic(player, box_pos);
            int candidate_eff = candidate_path_len - candidate_alignment;
            int best_eff = best_path_len - best_alignment;
            if (candidate_eff < best_eff ||
                (candidate_eff == best_eff && box_dist < best_box_dist)) {
                best_path_len = candidate_path_len;
                best_box_dist = box_dist;
                best_path = candidate_path;
                best_neighbor = candidate_neighbor;
                nearest_box = box_pos;
                target_idx = i;
                best_alignment = candidate_alignment;
            }
        }

        if (nearest_box.x != -1) {
            solver_log("Detect Mode at Box (%d,%d)", nearest_box.x+1, nearest_box.y+1);
            SDBG_LOG("[PHASE0] selected box=(%d,%d) observe=(%d,%d) best_path.size=%d alignment=%d\n",
                       nearest_box.x + 1, nearest_box.y + 1,
                       best_neighbor.x + 1, best_neighbor.y + 1,
                       best_path.size, best_alignment);
            if (best_neighbor.x != -1) {
                // Move there
                SimpleVector<Action> move_actions;
                for(int k=1; k<best_path.size; ++k) {
                     Action act; act.type = ActionType::MOVE; act.pos = best_path[k];
                     move_actions.push_back(act);
                }
                SDBG_LOG("[PHASE0 PLAN] player=(%d,%d) box=(%d,%d) observe=(%d,%d) best_path=%d move_actions=%d\n",
                           player.x + 1, player.y + 1,
                           nearest_box.x + 1, nearest_box.y + 1,
                           best_neighbor.x + 1, best_neighbor.y + 1,
                           best_path.size, move_actions.size);
                if (best_path.size <= 1 || move_actions.size == 0) {
                    SDBG_LOG("[PHASE0] already at phase0 observation point, waiting KEY3. player=(%d,%d) observe=(%d,%d)\n",
                               player.x + 1, player.y + 1,
                               best_neighbor.x + 1, best_neighbor.y + 1);
                } else {
                    SDBG_LOG("[PHASE0] execute first move sequence: move_actions=%d\n", move_actions.size);
                }
                float final_offset_x = 0.0f, final_offset_y = 0.0f;
                if (OBSERVE_COLLISION_MARGIN_GRID > 0.0f) {
                    float dir_row = (float)(best_neighbor.x - nearest_box.x);
                    float dir_col = (float)(best_neighbor.y - nearest_box.y);
                    final_offset_x = dir_col * OBSERVE_COLLISION_MARGIN_GRID * GRID_X_UNIT;
                    final_offset_y = dir_row * OBSERVE_COLLISION_MARGIN_GRID * GRID_Y_UNIT;
                }
                if (!execute_plan_step_by_step(move_actions, final_offset_x, final_offset_y)) {
                    solver_log("Phase 0 aborted: %s", last_action_status);
                    if (g_manual_debug_enabled) {
                        semantic_manual_set_state(semantic_manual_is_denied_state()
                                                      ? SEMANTIC_MANUAL_STATE_DENIED
                                                      : SEMANTIC_MANUAL_STATE_ERROR,
                                                  last_action_status);
                        SDBG_LOG("[MANUAL] Phase0 first move aborted: %s\n", last_action_status);
                    }
                    return;
                }
                
                if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
                    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
                    SDBG_LOG("[PHASE0] pause after first observation point. reason=phase0 first point reached\n");
                    SDBG_LOG("[DIAG-07] before manual pause (phase0 first point reached)\n");
                    if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                                    "phase0 first point reached")) {
                        return;
                    }
                }

                // --- Phase 0 Position Calibration via OpenART ---
#if ENABLE_PHASE0_CALIBRATION
                SDBG_LOG("[DIAG-03] before calibrate_position_with_openart at observe=(%d,%d)\n", best_neighbor.x+1, best_neighbor.y+1);
                const ObserverPose* pose_before_cal = get_solver_pose();
                solver_log("Pre-Calibration Pos: %.1f, %.1f", pose_before_cal->x_cm, pose_before_cal->y_cm);
                
                // Call calibration function
                calibrate_position_with_openart(best_neighbor.x, best_neighbor.y);
                SDBG_LOG("[DIAG-04] calibrate_position_with_openart returned\n");
                
                const ObserverPose* pose_after_cal = get_solver_pose();
                solver_log("Post-Calibration Pos: %.1f, %.1f", pose_after_cal->x_cm, pose_after_cal->y_cm);
                
#else
                const ObserverPose* pose_skip_cal = get_solver_pose();
                solver_log("Phase 0 Calibration SKIPPED. Pos: %.1f, %.1f", pose_skip_cal->x_cm, pose_skip_cal->y_cm);
#endif
                
                // Turn to Face
                SDBG_LOG("[DIAG-05] before observation turn player=(%d,%d) box=(%d,%d)\n", player.x+1, player.y+1, nearest_box.x+1, nearest_box.y+1);
                if (!execute_observation_turn(nearest_box, "phase0 rotate complete")) {
                    return;
                }
                SDBG_LOG("[DIAG-06] observation turn done\n");

                // --- 首点观察：直接用 REQ:ID，模型结果区分 Classic/Semantic ---
                if (!dry_run) {
                    SDBG_LOG("[DIAG-10] before switch+req for first observation\n");
                    openmv_identification_flow_reset();

                    rt_snprintf(last_action_status, sizeof(last_action_status), "Phase0 req obj");
                    solver_log("Requesting object identification for first observation...");
                    waiting_for_id = true;
                    incoming_id = 0;
                    rt_snprintf(last_action_status, sizeof(last_action_status), "Phase0 wait ID");
                    openmv_request_object_identification();

                    uint32_t req_start = rt_tick_get();
                    bool timeout = false;
                    while(waiting_for_id) {
                         rt_thread_mdelay(100);
                         if (rt_tick_get() - req_start > 10000) {
                             timeout = true;
                             openmv_cancel_object_identification_request();
                             rt_snprintf(last_action_status, sizeof(last_action_status), "Phase0 ID timeout");
                             break;
                         }
                    }
                    SDBG_LOG("[DIAG-11] REQ:ID done, timeout=%d incoming_id=%c(%d) elapsed_ms=%d\n",
                               timeout ? 1 : 0,
                               (incoming_id >= 32 && incoming_id < 127) ? incoming_id : '?',
                               (int)incoming_id, (int)(rt_tick_get() - req_start));

                    auto apply_phase0_classic = [&]() {
                        game_mode = 0;
                        if (target_idx >= 0 && target_idx < box_count) {
                            boxes[target_idx].verified = true;
                            boxes[target_idx].show_id = false;
                            boxes[target_idx].obs_failed = false;
                            boxes[target_idx].obs_attempts = 0;
                            phase0_observed_box_idx = target_idx;
                            phase0_observe_pos = best_neighbor;
                        }
                    };

                    if (timeout) {
                        solver_log("REQ:ID Timeout! Defaulting to Semantic.");
                        game_mode = 1;
                        rt_kprintf("[PHASE0] REQ:ID timeout, default Semantic\n");
                    } else if (incoming_id >= 'A' && incoming_id <= 'J') {
                        solver_log("REQ:ID -> '%c'. Mode = Semantic", incoming_id);
                        game_mode = 1;
                        mark_semantic_observation_success(true, target_idx, incoming_id);
                        rt_kprintf("[PHASE0] REQ:ID='%c' => Semantic with concrete box id\n", incoming_id);
                    } else if (incoming_id == 'N') {
                        solver_log("REQ:ID -> 'N' (background). Mode = Classic");
                        apply_phase0_classic();
                        rt_kprintf("[PHASE0] REQ:ID='N' => Classic\n");
                    } else {
                        solver_log("Unknown REQ:ID '%c'. Defaulting to Semantic.", incoming_id);
                        game_mode = 1;
                        rt_kprintf("[PHASE0] unexpected REQ:ID='%c'(%d), default Semantic\n",
                                   (incoming_id >= 32 && incoming_id < 127) ? incoming_id : '?',
                                   (int)incoming_id);
                    }
                    rt_snprintf(last_action_status, sizeof(last_action_status), "Phase0 mode: %s",
                                game_mode == 0 ? "Classic" : "Semantic");
                    if (game_mode != 0) buzzer_try_send(1);
                    SDBG_LOG("[DIAG-12] before 2nd print_grid, game_mode=%d\n", game_mode);
                    print_grid();
                    SDBG_LOG("[DIAG-13] after 2nd print_grid, phase0 complete\n");
                } else {
                    // dry_run: simulate first observation using map IDs, no camera.
                    // Detect game_mode from map content (A-J boxes = Semantic, otherwise Classic).
                    {
                        // parse_map assigns synthetic A/B IDs to Classic $ boxes too,
                        // so distinguish by show_id: Semantic boxes have show_id=true.
                        bool has_semantic_id = dry_run_map_has_semantic_truth();
                        game_mode = has_semantic_id ? 1 : 0;
                        if (target_idx >= 0 && target_idx < box_count) {
                            if (has_semantic_id) {
                                char sim_id = boxes[target_idx].id;
                                mark_semantic_observation_success(true, target_idx, sim_id);
                                solver_log("dry_run Phase0: simulated box %c at (%d,%d)", sim_id,
                                           boxes[target_idx].pos.x + 1, boxes[target_idx].pos.y + 1);
                            } else {
                                // Classic mode: mark box as observed (no semantic ID needed)
                                boxes[target_idx].verified = true;
                                boxes[target_idx].show_id = false;
                                boxes[target_idx].obs_failed = false;
                                boxes[target_idx].obs_attempts = 0;
                                phase0_observed_box_idx = target_idx;
                                phase0_observe_pos = best_neighbor;
                            }
                        }
                        SDBG_LOG("[PHASE0] dry_run: mode=%s\n", has_semantic_id ? "Semantic" : "Classic");
                        rt_snprintf(last_action_status, sizeof(last_action_status),
                                    "Phase0 mode: %s (dry_run)", has_semantic_id ? "Semantic" : "Classic");
                        print_grid();
                    }
                }
            }

        } else {
            solver_log("No reachable box for Mode Detect!");
            rt_kprintf("[PHASE0] skipped: no reachable box. demo=%d box_count=%d\n",
                       g_demo_enabled ? 1 : 0, box_count);
        }
    } else {
        rt_kprintf("[PHASE0] skipped: box_count=0 demo=%d\n", g_demo_enabled ? 1 : 0);
    }

    if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
        rt_kprintf("[PHASE0] skipped or no extra move, hand over to KEY3 step mode\n");
        if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                        "phase0 skipped, hand over to step mode")) {
            return;
        }
    }
    // --- Phase 1: Identification ---
    if (game_mode != 0) {  // Semantic 模式需要 Phase 1 逐点 ID 识别，Classic 跳过
        PRINT_MSG("Phase 1: Identification...\n");
        
        while(true) {
            if (!dry_run && !g_demo_enabled) { SDBG_LOG("[OBS-P1] demo disabled, abort Phase 1\n"); return; }

            ObservationPlan plan;
            if (!plan_next_semantic_observation(&plan) || !plan.exists) {
                PRINT_MSG("All verified!\n");
                SDBG_LOG("[OBS-P1] all verified, exiting Phase 1 loop\n");
                break;
            }

            if (plan.skip_inference) {
                if (plan.synth_box && plan.box_index >= 0 && plan.box_index < box_count) {
                    mark_semantic_observation_success(true, plan.box_index, plan.synthetic_box_real_id);
                }
                if (plan.synth_target && plan.target_index >= 0 && plan.target_index < target_count) {
                    mark_semantic_observation_success(false, plan.target_index, plan.synthetic_target_real_id);
                }

                if (plan.synth_box && plan.synth_target) {
                    PRINT_MSG("Skip-Pair Box %c <-> Tgt %c (syn %c/%c)\n",
                              boxes[plan.box_index].id,
                              targets[plan.target_index].id,
                              boxes[plan.box_index].real_id,
                              targets[plan.target_index].real_id);
                } else if (plan.synth_target) {
                    PRINT_MSG("Skip-Target Tgt %c (syn %c)\n",
                              targets[plan.target_index].id,
                              targets[plan.target_index].real_id);
                } else if (plan.synth_box) {
                    PRINT_MSG("Skip-Box Box %c (syn %c)\n",
                              boxes[plan.box_index].id,
                              boxes[plan.box_index].real_id);
                }
                capture_replay_frame();
                print_grid();
                apply_semantic_closure_inference();
                continue;
            }

            bool is_box = (plan.type == ObservationTargetType::BOX);
            int target_idx = plan.index;
            point target_pos = plan.target_pos;
            if (semantic_observation_retry_exhausted(is_box, target_idx)) {
                solver_log("Phase 1 exhausted retries for %s at (%d,%d)",
                           is_box ? "box" : "target",
                           target_pos.x + 1, target_pos.y + 1);
                rt_snprintf(last_action_status, sizeof(last_action_status),
                            "P1 retry exhausted: %s(%d,%d)",
                            is_box ? "box" : "tgt",
                            target_pos.x + 1, target_pos.y + 1);
                rt_kprintf("[OBS-P1] retry exhausted for %s at (%d,%d), abort phase1\n",
                           is_box ? "box" : "target",
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) buzzer_try_send(3);
                return;
            }
            solver_log("Verify %s (%d,%d) via (%d,%d) cost=%d",
                       is_box ? "Box" : "Tgt",
                       target_pos.x + 1, target_pos.y + 1,
                       plan.observe_pos.x + 1, plan.observe_pos.y + 1,
                       plan.path_cost);

            if (!plan.reachable) {
                if (try_observation_bomb_unblock(plan)) {
                    SDBG_LOG("[OBS-P1] bomb unblock applied, replanning observation\n");
                    continue;
                }
                solver_log("Phase 1 fatal: no reachable observation target");
                rt_snprintf(last_action_status, sizeof(last_action_status),
                            "P1 unreachable: %s(%d,%d)",
                            is_box ? "box" : "tgt",
                            target_pos.x + 1, target_pos.y + 1);
                rt_kprintf("[OBS-P1] no reachable observation path for %s at (%d,%d), abort phase1\n",
                           is_box ? "box" : "target",
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) buzzer_try_send(3);
                return;
            }

            if (!dry_run) {
                solver_log("Pre-switch to %s Model before move...", observation_plan_model_name(is_box));
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 pre-switch %s",
                            is_box ? "obj" : "digit");
                observation_request_model_if_needed(is_box, target_pos, plan.observe_pos);
            }

            // 3. Move there
            SimpleVector<Action> move_actions;
            for(int k=1; k<plan.path.size; ++k) {
                 Action act; act.type = ActionType::MOVE; act.pos = plan.path[k];
                 move_actions.push_back(act);
            }
            float final_offset_x = 0.0f, final_offset_y = 0.0f;
            if (OBSERVE_COLLISION_MARGIN_GRID > 0.0f) {
                float dir_row = (float)(plan.observe_pos.x - plan.target_pos.x);
                float dir_col = (float)(plan.observe_pos.y - plan.target_pos.y);
                final_offset_x = dir_col * OBSERVE_COLLISION_MARGIN_GRID * GRID_X_UNIT;
                final_offset_y = dir_row * OBSERVE_COLLISION_MARGIN_GRID * GRID_Y_UNIT;
            }
            if (!execute_plan_step_by_step(move_actions, final_offset_x, final_offset_y)) {
                solver_log("Phase 1 aborted: %s", last_action_status);
                return;
            }
            
            // 4. Turn to Face
            if (!execute_observation_turn(target_pos, "turn to target complete")) {
                return;
            }
            
            bool timeout = false;
            bool switch_timeout = false;
            if (dry_run) {
                incoming_id = get_dry_run_observed_id(plan);
                solver_log("dry_run ID: %c", incoming_id ? incoming_id : '?');
            } else {
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 wait model");
                if (!observation_wait_model_ready(is_box, 3000u)) {
                    solver_log("Model Switch Timeout!");
                    rt_snprintf(last_action_status, sizeof(last_action_status), "P1 switch timeout");
                    switch_timeout = true;
                }

                if (!switch_timeout) {
                    rt_snprintf(last_action_status, sizeof(last_action_status), "P1 switch ok");
                    // 5. Request ID
                    waiting_for_id = true;
                    incoming_id = 0;
                    rt_snprintf(last_action_status, sizeof(last_action_status), "P1 wait ID");
                    if (is_box) { openmv_request_object_identification(); } else { openmv_request_digit_identification(); }

                    solver_log("Waiting for ID...");
                    uint32_t req_start = rt_tick_get();
                    while(waiting_for_id) {
                         rt_thread_mdelay(100);
                         if (!g_demo_enabled) {
                             if (is_box) { openmv_cancel_object_identification_request(); } else { openmv_cancel_digit_identification_request(); }
                             SDBG_LOG("[OBS-P1] demo disabled while waiting for ID, abort Phase 1\n");
                             return;
                         }
                         if (rt_tick_get() - req_start > 10000) { // 10s timeout
                             timeout = true;
                             if (is_box) { openmv_cancel_object_identification_request(); } else { openmv_cancel_digit_identification_request(); }
                             rt_snprintf(last_action_status, sizeof(last_action_status), "P1 ID timeout");
                             break;
                         }
                    }
                    SDBG_LOG("[OBS-P1] REQ:ID done type=%s timeout=%d id=%c(%d) elapsed=%d ms\n",
                               observation_plan_type_name(is_box),
                               timeout ? 1 : 0,
                               (incoming_id >= 32 && incoming_id < 127) ? incoming_id : '?',
                               (int)incoming_id,
                               (int)(rt_tick_get() - req_start));
                }
            }
            
            // 6. Update ID
            if (switch_timeout) {
                solver_log("Model switch timeout! Mark retry.");
                SDBG_LOG("[OBS-P1] switch timeout, mark retry for %s at (%d,%d)\n",
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                buzzer_try_send(2);
                mark_semantic_observation_failure(is_box, target_idx);
            } else if (timeout) {
                solver_log("ID Timeout! Mark retry.");
                SDBG_LOG("[OBS-P1] ID timeout, mark retry for %s at (%d,%d)\n",
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                buzzer_try_send(2); // Double beep for warning
                mark_semantic_observation_failure(is_box, target_idx);
            } else if ((is_box && !(incoming_id >= 'A' && incoming_id <= 'J')) ||
                       (!is_box && !(incoming_id >= '0' && incoming_id <= '9'))) {
                solver_log("Unexpected ID '%c' for %s observation, mark retry.",
                           incoming_id, observation_plan_type_name(is_box));
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 bad ID: %c",
                            incoming_id ? incoming_id : '?');
                SDBG_LOG("[OBS-P1] unexpected id='%c'(%d) for %s at (%d,%d), mark retry\n",
                           (incoming_id >= 32 && incoming_id < 127) ? incoming_id : '?',
                           (int)incoming_id,
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                buzzer_try_send(2);
                mark_semantic_observation_failure(is_box, target_idx);
            } else {
                mark_semantic_observation_success(is_box, target_idx, incoming_id);
                solver_log("ID: %c", incoming_id);
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 ID: %c", incoming_id);
                rt_kprintf("[OBS-P1] accepted id='%c' for %s at (%d,%d)\n",
                           incoming_id,
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) {
                    buzzer_try_send(1); // Success beep
                }
                if (apply_semantic_closure_inference()) {
                    rt_kprintf("[OBS-P1] closure inference applied after %s observation\n",
                               observation_plan_type_name(is_box));
                }
            }
            capture_replay_frame();
            print_grid(); 
        }
    } else {
        PRINT_MSG("Phase 1: Skipped (Classic Mode)\n");
    }
    
    // --- Phase 2: Pushing ---
    if (game_mode == 0) {
        // Classic mode: independent solve path
        classic_solve_phase2();
    } else {
    SDBG_LOG("[PHASE2] enter: game_mode=%d box_count=%d\n", game_mode, box_count);
    PRINT_MSG("Phase 2: Pushing...\n");
    
    // Re-infer mapping dynamically for Semantic mode (Classic uses infer_mapping() from ctor)
    if (game_mode != 0) {
        mapping_count = 0;
        bool target_used[MAX_TARGETS] = {0}; // Ensure 1-to-1 mapping
        
        for(int b=0; b<box_count; ++b) {
            if (!boxes[b].active) continue;
            
            if (!boxes[b].verified || boxes[b].real_id == 0) {
                solver_log("Box %c not identified!", boxes[b].id);
                continue;
            }

            char target_real_id = boxes[b].real_id - 'A' + '0';
            bool found_target = false;
            
            for(int t=0; t<target_count; ++t) {
                if (targets[t].real_id == target_real_id && !target_used[t]) {
                     mapping[mapping_count].box = boxes[b].id;     
                     mapping[mapping_count].target = targets[t].id; 
                     mapping_count++;
                     target_used[t] = true;
                     found_target = true;
                     break;
                }
            }
            if (!found_target) {
                solver_log("Box %c (%c) NO target!", boxes[b].id, boxes[b].real_id);
                if (!dry_run) buzzer_try_send(2);
            }
        }
        
        // 硬前置条件：所有活跃箱子必须完成识别并建 mapping，否则拒绝进入 Phase 2。
        // 之前这里是 warn-and-continue，会导致未配对箱子留在场上、回放正常结束但任务未完成。
        SDBG_LOG("[PHASE2] mapping_count=%d box_count=%d\n", mapping_count, box_count);
        if (mapping_count < box_count) {
            solver_log("FATAL: %d/%d boxes lack identification, Phase 2 blocked", box_count - mapping_count, box_count);
            SDBG_LOG("[PHASE2] FATAL: %d/%d boxes lack identification, Phase 2 blocked\n", box_count - mapping_count, box_count);
            PRINT_MSG("#FATAL# Identification incomplete: %d boxes not identified. Phase 2 aborted.\n",
                      box_count - mapping_count);
            if (!dry_run) {
                char err[64];
                rt_snprintf(err, sizeof(err), "#FATAL#%d boxes not identified", box_count - mapping_count);
                wifi_spi_send_string(err);
                wifi_spi_udp_send_now();
                buzzer_try_send(3);
            }
            return;
        }
    }
    // In Classic Mode, mapping_count is already set by infer_mapping() in constructor based on map file IDs.
    
    SimpleVector<int> pending_tasks;
    for(int i=0; i<mapping_count; ++i) {
        pending_tasks.push_back(i);
    }
    
    bool phase2_stuck = false;
    while (!pending_tasks.empty()) {
        if (!dry_run && !g_demo_enabled) { SDBG_LOG("[PHASE2] demo disabled, abort Phase 2\n"); return; }
        solver_log("Planning...");
        SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);
        bool action_taken = false;

        Task selected_box_task;
        SubtaskResult selected_box_res = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        bool selector_ready = false;
        bool has_selected_box = false;

        has_selected_box = select_phase2_box_task(pending_tasks,
                                                  tasks,
                                                  &selected_box_task,
                                                  &selected_box_res);
        selector_ready = true;

        for(int i=0; i<tasks.size; ++i) {
            Task t = tasks[i];
            
            if (t.type == TaskType::TASK_BOMB) {
                if (has_selected_box) {
                    continue;
                }
                {
                    int unlock_score = CLASSIC_INF_COST;
                    if (!phase2_bomb_unlocks_pending(t.target, pending_tasks, &unlock_score)) {
                        solver_log("Skip BOMB (%d,%d): does not unlock pending boxes",
                                   t.target.x + 1,
                                   t.target.y + 1);
                        continue;
                    }
                    solver_log("Sel: BOMB unlock (%d,%d) P:%d score=%d",
                               t.target.x + 1,
                               t.target.y + 1,
                               t.priority,
                               unlock_score);
                }
                solver_log("Sel: BOMB (%d,%d) P:%d", t.target.x, t.target.y, t.priority);
                if (execute_bomb_task(t.target)) {
                    capture_replay_frame();  // capture post-bomb state
                    action_taken = true;
                    break;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Phase 2 bomb task aborted: %s", last_action_status);
                    return;
                }
            } else {
                if (!selector_ready) {
                    has_selected_box = select_phase2_box_task(pending_tasks,
                                                              tasks,
                                                              &selected_box_task,
                                                              &selected_box_res);
                    selector_ready = true;
                }
                if (has_selected_box) {
                    t = selected_box_task;
                }
                solver_log("Sel: BOX %c P:%d", t.id, t.priority);
                SubtaskResult res = has_selected_box ? selected_box_res
                                                     : solve_subtask(t.id, t.map_idx);
                if (res.success) {
                    if (!execute_plan_step_by_step(res.path)) {
                        solver_log("Phase 2 aborted: %s", last_action_status);
                        return;
                    }

                    // Verify against actual box position (not just planned result)
                    bool reached_target = false;
                    int bi = get_box_index_by_map_idx(t.map_idx);
                    if (bi >= 0 && bi < box_count && !boxes[bi].active) {
                        reached_target = true;
                    } else if (bi >= 0 && bi < box_count && boxes[bi].active) {
                        reached_target = box_reached_completion_target(bi, boxes[bi].pos);
                    }
                    if (reached_target || res.new_box_pos == t.target) {
                        PRINT_MSG("Task %c Done!\n", t.id);
                        bool any_changed = deactivate_box_by_map_idx(t.map_idx);
                        SimpleVector<int> new_pending;
                        for(int k=0; k<pending_tasks.size; ++k) {
                            if (pending_tasks[k] != t.map_idx) new_pending.push_back(pending_tasks[k]);
                        }
                        pending_tasks = new_pending;
                        if (any_changed) {
                            capture_replay_frame();
                        }
                        print_grid();
                    } else {
                        set_box_pos_by_map_idx(t.map_idx, res.new_box_pos);
                    }
                    player = res.new_player_pos;
                    action_taken = true;
                    capture_replay_frame();
                    break;
                }
                if (has_selected_box) {
                    break;
                }
            }
        }

        if (!action_taken) {
            BufferResult buf_res = find_buffer_move();
            if (buf_res.success) {
                solver_log("Buffer: %c -> (%d,%d)", buf_res.box_char, buf_res.target_pos.x, buf_res.target_pos.y);
                if (!execute_plan_step_by_step(buf_res.path)) {
                    solver_log("Buffer strategy aborted: %s", last_action_status);
                    return;
                }
                set_box_pos_by_map_idx(buf_res.map_idx, buf_res.target_pos);
                player = buf_res.new_player_pos;

                // Check if buffer push delivered the box to a target
                bool buf_on_target = false;
                {
                    int buf_bi = get_box_index_by_map_idx(buf_res.map_idx);
                    buf_on_target = box_reached_completion_target(buf_bi, buf_res.target_pos);
                }
                if (buf_on_target) {
                    deactivate_box_by_map_idx(buf_res.map_idx);
                    SimpleVector<int> new_pending2;
                    for(int k=0; k<pending_tasks.size; ++k) {
                        if (pending_tasks[k] != buf_res.map_idx) new_pending2.push_back(pending_tasks[k]);
                    }
                    pending_tasks = new_pending2;
                }

                capture_replay_frame();
                action_taken = true;
            } else {
                bool bomb_used = false;
                for (int bi = 0; bi < tasks.size; ++bi) {
                    Task bt = tasks[bi];
                    if (bt.type != TaskType::TASK_BOMB) continue;

                    int unlock_score = CLASSIC_INF_COST;
                    if (!phase2_bomb_unlocks_pending(bt.target, pending_tasks, &unlock_score)) {
                        solver_log("Skip fallback BOMB (%d,%d): does not unlock pending boxes",
                                   bt.target.x + 1,
                                   bt.target.y + 1);
                        continue;
                    }
                    solver_log("Fallback BOMB unlock (%d,%d) score=%d",
                               bt.target.x + 1,
                               bt.target.y + 1,
                               unlock_score);
                    if (execute_bomb_task(bt.target)) {
                        bomb_used = true;
                        break;
                    }
                    if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                        strncmp(last_action_status, "Move failed", 11) == 0) {
                        break;
                    }
                }
                if (bomb_used) {
                    action_taken = true;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Fallback bomb task aborted: %s", last_action_status);
                    return;
                } else {
                    SDBG_LOG("[PHASE2] Stuck! %d pending tasks remain, boxes may be in wrong positions\n",
                             pending_tasks.size);
                    solver_log("Phase 2 stuck: %d pending tasks remain", pending_tasks.size);
                    rt_snprintf(last_action_status, sizeof(last_action_status),
                                "P2 stuck: %d pending", pending_tasks.size);
                    PRINT_MSG("Stuck! Check obstacles.\n");
                    if (!dry_run) {
                    wifi_spi_send_string("#STUCK#Path blocked by obstacles");
                    wifi_spi_udp_send_now();
                    buzzer_try_send(3);
                    }
                    phase2_stuck = true;
                    break;
                }
            }

        }
    }
    if (phase2_stuck || !pending_tasks.empty()) {
        rt_kprintf("[PHASE2] abort: %d pending tasks remain, status=%s\n",
                   pending_tasks.size,
                   last_action_status);
        print_dry_run_timing("dry_run abort");
        return;
    }
    SDBG_LOG("[PHASE2] while loop exited, entering Phase 3\n");
    } // end of else (Semantic Phase 2)
    // --- Phase 3: Return to Start (Optional) ---
    if (dry_run) {
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: skip Phase 3 return\n");
        print_dry_run_timing("dry_run end");
        PRINT_MSG("Solver Finished (dry_run).\n");
        return;
    }
    SDBG_LOG("[P3-DIAG-01] Phase3 enter\n");
    PRINT_MSG("Phase 3: Returning to Start...\n");

    // 1. 获取当前位姿
    {
        const ObserverPose* pose = motion_pose_get();
        float cur_x = pose ? pose->x_cm : 0.0f;
        float cur_y = pose ? pose->y_cm : 0.0f;

        // 2. 选择最近目标点
        ReturnTargetSelection return_target = {0};
        bool return_reached = false;
        select_nearest_return_target(cur_x, cur_y, &return_target);

        // 3. 根据开关决定返回方式
#if ENABLE_RETURN_OBSTACLE_AVOID
        // BFS 路径规划方式（选择性）
        SDBG_LOG("[P3-RETURN] exec BFS visual mode anchor_g0=(%d,%d) anchor_g1=(%d,%d)\n",
                   return_target.anchor_row_g0, return_target.anchor_col_g0,
                   return_target.anchor_row_g0 + 1, return_target.anchor_col_g0 + 1);
        {
            point bfs_target(return_target.anchor_row_g0, return_target.anchor_col_g0);
            SimpleVector<point> obstacles;
            for(int k = 0; k < box_count; ++k)
                if (boxes[k].active) obstacles.push_back(boxes[k].pos);
            for(int k = 0; k < bomb_count; ++k)
                obstacles.push_back(bombs[k]);

            SimpleVector<point> return_path = bfs_path(player, bfs_target, obstacles);
            SDBG_LOG("[P3-RETURN] BFS path len=%d\n", return_path.size);
            if (player == bfs_target) {
                SDBG_LOG("[P3-RETURN] anchor already reached zone=%s, close directly on dock target\n",
                           return_target.zone_tag);
            } else if (!return_path.empty()) {
                SimpleVector<Action> move_actions;
                for(int k = 1; k < return_path.size; ++k) {
                    Action act; act.type = ActionType::MOVE; act.pos = return_path[k];
                    move_actions.push_back(act);
                }
                bool exec_ret = execute_plan_step_by_step(move_actions);
                if (!exec_ret) {
                    rt_kprintf("[P3-RETURN] WARN: BFS exec failed status=%s\n", last_action_status);
                } else {
                    char dock_row_buf[12];
                    char dock_col_buf[12];
                    format_return_grid_x100(dock_row_buf, sizeof(dock_row_buf), return_target.dock_row_g0 + 1.0f);
                    format_return_grid_x100(dock_col_buf, sizeof(dock_col_buf), return_target.dock_col_g0 + 1.0f);
                    SDBG_LOG("[P3-RETURN] BFS anchor path done zone=%s, close on dock target_g1=(%s,%s)\n",
                               return_target.zone_tag, dock_row_buf, dock_col_buf);
                }
            } else {
                rt_kprintf("[P3-RETURN] WARN: BFS path empty, keep handoff blocked\n");
            }
        }
#else
        // 直达模式（默认）
        SDBG_LOG("[P3-RETURN] exec direct visual mode anchor_g0=(%d,%d) anchor_g1=(%d,%d)\n",
                   return_target.anchor_row_g0, return_target.anchor_col_g0,
                   return_target.anchor_row_g0 + 1, return_target.anchor_col_g0 + 1);
        {
            solver_current_row = player.x + 1;
            solver_current_col = player.y + 1;
            solver_next_target_row = (int)(return_target.dock_row_g0 + 1.0f + 0.5f);
            solver_next_target_col = (int)(return_target.dock_col_g0 + 1.0f + 0.5f);
            solver_next_dir = ' ';

            MoveResult move_ret = execute_return_target_visual_guided_float(return_target.dock_row_g0 + 1.0f,
                                                                            return_target.dock_col_g0 + 1.0f);
            SDBG_LOG("[P3-RETURN] direct visual result=%s\n", move_result_name(move_ret));
            return_reached = (move_ret == MOVE_RESULT_REACHED);
            if (return_reached) {
                SDBG_LOG("[P3-RETURN] dock target reached via direct visual zone=%s\n", return_target.zone_tag);
            }
        }
#endif
        if (!return_reached) {
#if ENABLE_RETURN_OBSTACLE_AVOID
            char dock_row_buf[12];
            char dock_col_buf[12];
            format_return_grid_x100(dock_row_buf, sizeof(dock_row_buf), return_target.dock_row_g0 + 1.0f);
            format_return_grid_x100(dock_col_buf, sizeof(dock_col_buf), return_target.dock_col_g0 + 1.0f);
            solver_current_row = player.x + 1;
            solver_current_col = player.y + 1;
            solver_next_target_row = (int)(return_target.dock_row_g0 + 1.0f + 0.5f);
            solver_next_target_col = (int)(return_target.dock_col_g0 + 1.0f + 0.5f);
            solver_next_dir = ' ';
            SDBG_LOG("[P3-RETURN] final close after BFS zone=%s dock_g1=(%s,%s)\n",
                       return_target.zone_tag, dock_row_buf, dock_col_buf);
            {
                MoveResult move_ret = execute_return_target_visual_guided_float(return_target.dock_row_g0 + 1.0f,
                                                                                return_target.dock_col_g0 + 1.0f);
                SDBG_LOG("[P3-RETURN] final dock visual result=%s\n", move_result_name(move_ret));
                return_reached = (move_ret == MOVE_RESULT_REACHED);
            }
#endif
        }

        if (!return_reached) {
            rt_kprintf("[P3-HANDOFF] dock visual target not reached, switch to return recheck loop\n");
            PRINT_MSG("Return dock target not reached. Switch to return recheck loop.\n");
        } else {
            rt_kprintf("[P3-HANDOFF] dock visual target reached, still require NOMAP recheck\n");
        }

#if ENABLE_RETURN_RECHECK_COMPENSATION
        if (!run_return_recheck_loop(return_target)) {
            rt_kprintf("[P3-HANDOFF] return recheck failed, stop post process\n");
            return;
        }

        rt_kprintf("[P3-HANDOFF] return recheck confirmed NOMAP, enter handoff stage\n");
#else
        // 一段式返航：视觉引导完成后直接进入 handoff，不做 NOMAP 复检与补偿位移。
        // 避免因 OpenART 的地图判定滞后/误判导致将已在发车区的小车沿 +1.0 G0 再推一格，
        // 涵盖原 "return_recheck_reset + 结束" 分支，使后续 handoff 状态机走正常流程。
        rt_kprintf("[P3-HANDOFF] one-shot return (recheck compensation disabled), enter handoff stage\n");
        return_recheck_reset();
#endif
    }
    
    PRINT_MSG("Solver Finished.\n");

    // --- 关卡结束逻辑 ---
    g_auto_run_count++;

    if (MAX_AUTO_RUN_LIMIT > 0 && g_auto_run_count >= MAX_AUTO_RUN_LIMIT) {
        PRINT_MSG("Reached maximum auto run limit (%d). Halting.\n", MAX_AUTO_RUN_LIMIT);
        second_departure_set_error(SD_ERR_MAX_RUN_REACHED, "auto run limit reached");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "已达最大发车次数 停止运行");
        return; // 达到次数限制，不再下发 $REMAP$ 和请求地图，直接挂起线程
    }

    // 任务完成后回到发车区，清理状态，等待视觉端重扫并由串口线程接管发车
    SDBG_LOG("[P3-DIAG-07] post-proc enter\n");
    PRINT_MSG("Level completed. Return dock target reached. Triggering REMAP and yielding to UART thread...\n");
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "关卡完成 准备重扫");
    
    if (g_start_zone_recorded_heading_valid) {
        float recorded_heading = normalize_heading_deg_local(g_start_zone_recorded_heading_deg);
        float heading_err = normalize_heading_deg_local(recorded_heading - current_angle);
        SDBG_LOG("[P3-RETURN] restore physical heading target=%d current=%d err=%d\n",
                   (int)recorded_heading, (int)current_angle, (int)heading_err);
        if (fabsf(heading_err) > 2.0f) {
            PRINT_MSG("Restoring recorded physical heading...\n");
            ipsPhone_show(IPS_X_LEFT, IPS_LINE1, COL_YELLOW, "恢复原物理朝向...");
            turn_to_physical_angle(recorded_heading);
            rt_thread_mdelay(1000);
        } else {
            rt_thread_mdelay(1000);
        }
    } else {
        SDBG_LOG("[P3-RETURN] no recorded physical heading, keep current heading=%d\n",
                   (int)current_angle);
        rt_thread_mdelay(1000);
    }
    imu_heading_default_set_deg(current_angle);
    SDBG_LOG("[P3-DIAG-08] head aligned\n");
    
    // 通过串口模块的显式 handoff 接口重新布防下一轮发车，
    // 避免求解器直接操作串口内部标志位，造成状态职责混叠。
    start_zone_handoff_prepare_for_restart();
    SDBG_LOG("[P3-DIAG-09] handoff re-armed\n");
    
    // 【修复】：必须同时清空串口的 last_map 缓存。
    // 否则第三次发车时，如果视觉端发来的 NOMAP 和第二次发车前的 NOMAP 一模一样，
    // 防抖逻辑 (strcmp(local_buf, openmv_last_map) == 0) 会一直成立，或者一直不成立，导致无法触发
    extern char openmv_last_map[256];
    extern volatile bool openmv_last_valid;
    openmv_last_map[0] = '\0';
    openmv_last_valid = false;
    
    // 发送重扫指令，这会导致视觉端进入寻找边框状态并大概率发送 NOMAP
    openmv_send_remap();
    SDBG_LOG("[P3-DIAG-10] REMAP sent\n");
    rt_thread_mdelay(200); // 等待视觉端处理重置指令
    
    // 【关键修复】：开启重新请求地图标志位。
    // 如果不调用此函数，小车不会发送 REQ:MAP，OpenART 端也不会回复 NOMAP
    openmv_request_map();
    
    // 当前求解器线程光荣退休，让出 CPU 给 serial_uart.c 的串口接收线程。
    // 当串口线程收到稳定的 NOMAP 时，它会负责拉起 trigger_leave_start_zone()。
    SDBG_LOG("[P3-DIAG-11] Phase3 done\n");
}

// 定义默认地图（硬编码），存放在 SDRAM
// Select map from maps.h: map_box, map_2, map_3, map_4, map_5, map_6, map_7
static const char* default_map_str = map_4;

static void semantic_solve_entry(void* parameter) {
    // 复制到 SDRAM buffer 中
    if (map_buffer == NULL) {
        map_buffer = (char*)rt_memheap_alloc(&sdram_heap, 4096);
        if (map_buffer == NULL) {
            rt_kprintf("Error: Failed to allocate map_buffer in SDRAM!\n");
            return;
        }
    }
    strncpy(map_buffer, default_map_str, 4096 - 1);
    
    SemanticSolver solver(map_buffer);
    solver.solve();
}

extern "C" void semantic_solve(void) {
    rt_thread_t existing_tid = rt_thread_find((char*)"solver");
    if (existing_tid != RT_NULL) {
        rt_kprintf("Warning: Old solver thread found, trying to delete...\n");
        // 【修复】：对于通过 rt_thread_create 动态创建的线程，应该使用 rt_thread_delete
        // 而不是 rt_thread_detach (会导致 assertion failed 报错死机)
        rt_thread_delete(existing_tid);
        rt_thread_mdelay(50); // Small delay to let system breathe
    }
    
    // Create a thread with large stack (64KB) to prevent stack overflow
    // and run the solver in it.
    rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry, RT_NULL, 
                                       64 * 1024, 
                                       20, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_kprintf("Error: Failed to create solver thread! (OOM?)\n");
    }
}
MSH_CMD_EXPORT(semantic_solve, Run Semantic Sokoban Solver);

static void openmv_fill_map_buffer(const char* map_12x16) {
    if (!map_12x16) return;
    if (map_buffer == NULL) {
        map_buffer = (char*)rt_memheap_alloc(&sdram_heap, 4096);
        if (map_buffer == NULL) {
            rt_kprintf("Error: Failed to allocate map_buffer in SDRAM!\n");
            return;
        }
    }

    // 逻辑优化：
    // UART 层已将数据格式化为 12行 * 16列（带换行符）
    // 此处直接拷贝解析，不再进行任何旋转
    
    int idx = 0;
    const char* p = map_12x16;
    
    for (int r = 0; r < 12; ++r) {
        for (int c = 0; c < 16; ++c) {
            char ch = '-';
            // 寻找下一个有效字符
            while (*p) {
                char temp = *p++;
                if (temp != '\r' && temp != '\n') {
                    ch = temp;
                    break;
                }
            }
            if (idx < 4094) map_buffer[idx++] = ch;
        }
        if (idx < 4094) map_buffer[idx++] = '\n';
    }
    map_buffer[idx] = '\0';
}

static void openmv_send_path(const SimpleVector<point>& path, int solver_rows) {
    char buf[64];
    int count = path.size;
    rt_snprintf(buf, sizeof(buf), "PATH:N=%d;", count);
    uart_putstr(USART_8, (const int8*)buf);
    for (int i = 0; i < path.size; ++i) {
        int r = path[i].y;
        int c = solver_rows - 1 - path[i].x;
        if (r < 0 || c < 0) continue;
        rt_snprintf(buf, sizeof(buf), "%d,%d;", r, c);
        uart_putstr(USART_8, (const int8*)buf);
    }
    uart_putstr(USART_8, (const int8*)"END\n");
}

static void wifi_send_path(const SimpleVector<point>& path) {
    int capacity = 32 + path.size * 12;
    char* buf = (char*)solver_malloc(capacity);
    if (!buf) return;
    int len = rt_snprintf(buf, capacity, "#PATH#PATH:N=%d;", path.size);
    for (int i = 0; i < path.size; ++i) {
        if (len >= capacity - 8) break;
        len += rt_snprintf(buf + len, capacity - len, "%d,%d;", path[i].x, path[i].y);
    }
    if (len < capacity - 4) {
        rt_snprintf(buf + len, capacity - len, "END");
    }
    wifi_spi_send_string(buf);
    wifi_spi_udp_send_now();
    solver_free(buf);
}

static void openmv_show_path_on_lcd(const SimpleVector<point>& path) {
    ips200_set_color(COL_WHITE, COL_BLACK);
    ips200_fill_rect(0, 240, 240, 80, COL_BLACK);
    char line[32];
    rt_snprintf(line, sizeof(line), "Path N=%d", path.size);
    ips200_show_string(0, 240, line);
    int capacity = 8;
    int start = path.size - capacity;
    if (start < 0) start = 0;
    for (int col = 0; col < 2; ++col) {
        for (int row = 0; row < 4; ++row) {
            int idx = start + col * 4 + row;
            if (idx >= path.size) continue;
            rt_snprintf(line, sizeof(line), "%d:(%d,%d)", idx, path[idx].x, path[idx].y);
            ips200_show_string(col * 120, 256 + row * 16, line);
        }
    }
}

static void openmv_path_wifi_thread_entry(void* parameter) {
    openmv_fill_map_buffer(openmv_map_cache);
    if (!map_buffer) {
        rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
        openmv_path_busy = false;
        rt_mutex_release(openmv_path_mutex);
        return;
    }
    wifi_spi_send_map(openmv_map_cache);
    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (mem) {
        SemanticSolver* solver = new (mem) SemanticSolver(map_buffer);
        SimpleVector<point> path(256);
        solver->set_path_capture(&path);
        solver->solve();
        wifi_send_path(path);
        solver->~SemanticSolver();
        solver_free(solver);
    }
    rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
    openmv_path_busy = false;
    rt_mutex_release(openmv_path_mutex);
}

static void openmv_path_thread_entry(void* parameter) {
    fault_monitor_mark(FAULT_BC_OMVPATH_ENTRY, "omvpath_entry");
    openmv_fill_map_buffer(openmv_map_cache);
    semantic_diag_dump_start_context("omvpath_thread_entry", openmv_map_cache);
    if (!map_buffer) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "map buffer null");
        rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
        openmv_path_busy = false;
        rt_mutex_release(openmv_path_mutex);
        return;
    }
    fault_monitor_mark(FAULT_BC_OMVPATH_MAP_READY, "omvpath_map_ready");
    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (mem) {
        fault_monitor_mark(FAULT_BC_OMVPATH_ALLOC_OK, "omvpath_alloc_ok");
        fault_monitor_mark(FAULT_BC_OMVPATH_CTOR_BEGIN, "omvpath_ctor_begin");
        SemanticSolver* solver = new (mem) SemanticSolver(map_buffer);
        fault_monitor_mark(FAULT_BC_OMVPATH_CTOR_OK, "omvpath_ctor_ok");
        SimpleVector<point> path(256);
        solver->set_path_capture(&path);
        fault_monitor_mark(FAULT_BC_OMVPATH_SOLVE_BEGIN, "omvpath_solve_begin");
        solver->solve();
        fault_monitor_mark(FAULT_BC_OMVPATH_SOLVE_RETURN, "omvpath_solve_return");
#if 0
        // [DISABLED] openmv_show_path_on_lcd() 在 OpenMV 地图求解路径（omvpath）执行上下文中
        // 直接调用 ips200_fill_rect / ips200_show_string 等底层 SPI LCD 操作，
        // 与 main 线程持续执行的 ipsPhone_show 系列调用并发访问同一 SPI 总线。
        // 由于两侧均无互斥保护，SPI 时序被破坏，触发 HardFault 导致系统死机。
        // 这与此前 draw_grid_lcd() 被禁用的根因完全一致（SPI 总线竞争）。
        //
        // [诊断定位] 通过 DIAG 诊断日志确认：死机稳定发生在
        //   [MOVE EXEC] result=REACHED 之后、本函数调用处（FAULT_BC_OMVPATH_SEND_PATH
        //   标记之前），与 draw_grid_lcd 死机现象吻合，根因判断一致。
        //
        // [恢复条件] 若后续需在该路径中显示路径，必须满足以下之一：
        //   1. 引入全局 LCD 互斥锁，求解线程与 main 线程均持锁后再操作 SPI；
        //   2. 改用主线程代理刷新方案：本线程只写标志位/缓冲区，
        //      main 循环轮询后统一调用 LCD 刷新，彻底避免跨线程 SPI 并发。
        openmv_show_path_on_lcd(path);
#endif
        fault_monitor_mark(FAULT_BC_OMVPATH_SEND_PATH, "omvpath_send_path");
        openmv_send_path(path, solver->rows);
        solver->~SemanticSolver();
        solver_free(solver);
        if (g_manual_debug_enabled &&
            g_manual_debug_state == SEMANTIC_MANUAL_STATE_RUNNING) {
            semantic_manual_set_state(SEMANTIC_MANUAL_STATE_FINISHED, "solver returned");
            g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
        }
    } else if (g_manual_debug_enabled) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "solver alloc failed");
    }
    rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
    openmv_path_busy = false;
    rt_mutex_release(openmv_path_mutex);
}

static int wait_for_openmv_solver_idle(uint32_t timeout_ms)
{
    uint32_t waited_ms = 0u;

    for (;;) {
        int thread_exists = 0;
        int solver_busy = 0;

        rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
        solver_busy = openmv_path_busy ? 1 : 0;
        rt_mutex_release(openmv_path_mutex);

        thread_exists = (rt_thread_find((char*)"omvpath") != RT_NULL) ? 1 : 0;
        if (!thread_exists && !solver_busy) {
            return 1;
        }

        if (waited_ms >= timeout_ms) {
            SDBG_LOG("[OMVPATH] wait idle timeout thread_exists=%d busy=%d waited=%u ms\n",
                       thread_exists, solver_busy, (unsigned int)waited_ms);
            return 0;
        }

        rt_thread_mdelay(OPENMV_SOLVER_REENTRY_WAIT_STEP_MS);
        waited_ms += OPENMV_SOLVER_REENTRY_WAIT_STEP_MS;
    }
}

extern "C" void semantic_solve_openmv_path(const char* map_16x12) {
    if (!map_16x12) return;
    semantic_diag_dump_start_context("semantic_solve_openmv_path", map_16x12);

    // The next run may arrive while the previous omvpath worker is still
    // finishing teardown. Wait briefly for a clean handoff instead of rejecting
    // the next solve request outright.
    if (!wait_for_openmv_solver_idle(OPENMV_SOLVER_REENTRY_WAIT_TIMEOUT_MS)) {
        rt_kprintf("Warning: omvpath worker did not become idle, skip re-entry.\n");
        return;
    }

    rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
    openmv_path_busy = true;
    rt_mutex_release(openmv_path_mutex);
    if (g_manual_debug_enabled) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_RUNNING, "solver thread start");
    }
    strncpy(openmv_map_cache, map_16x12, sizeof(openmv_map_cache) - 1);
    openmv_map_cache[sizeof(openmv_map_cache) - 1] = '\0';
    // 线程栈 64KB：原 32KB，因 solve_subtask_by_pos->bfs_path 多层调用叠加 SimpleVector
    // 局部对象，大地图(12x16)下有栈溢出风险，扩大到 64KB。
    rt_thread_t tid = rt_thread_create("omvpath", openmv_path_thread_entry, RT_NULL, 64 * 1024, 18, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
        openmv_path_busy = false;
        rt_mutex_release(openmv_path_mutex);
    }
}

extern "C" void semantic_solve_openmv_path_wifi(const char* map_16x12) {
    if (!map_16x12) return;
    rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
    if (openmv_path_busy) {
        rt_mutex_release(openmv_path_mutex);
        return;
    }
    openmv_path_busy = true;
    rt_mutex_release(openmv_path_mutex);
    strncpy(openmv_map_cache, map_16x12, sizeof(openmv_map_cache) - 1);
    openmv_map_cache[sizeof(openmv_map_cache) - 1] = '\0';
    // 线程栈 64KB：原 32KB，同 omvpath，大地图下多层调用存在栈溢出风险，扩大到 64KB。
    rt_thread_t tid = rt_thread_create("omvpathw", openmv_path_wifi_thread_entry, RT_NULL, 64 * 1024, 18, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_mutex_take(openmv_path_mutex, RT_WAITING_FOREVER);
        openmv_path_busy = false;
        rt_mutex_release(openmv_path_mutex);
    }
}

extern "C" void semantic_preview_map_openmv(const char* map_16x12) {
    if (!map_16x12) return;
    openmv_fill_map_buffer(map_16x12);
    if (!map_buffer) return;
    ips200_clear();
    ips200_set_color(COL_WHITE, COL_BLACK);
    ips200_show_string(10, 10, "OpenMV Map");
    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (mem) {
        SemanticSolver* preview = new (mem) SemanticSolver(map_buffer);
        preview->draw_grid_lcd();
        preview->~SemanticSolver();
        solver_free(preview);
    } else {
        ips200_show_string(10, 30, "Error: OOM");
    }
}

extern "C" void semantic_preview_map_openmv_wifi(const char* map_16x12) {
    if (!map_16x12) return;
    wifi_spi_send_map(map_16x12);
}

// Added cache update function
extern "C" void semantic_update_map_cache(const char* map_data) {
    if (!map_data) return;
    strncpy(openmv_map_cache, map_data, sizeof(openmv_map_cache) - 1);
    openmv_map_cache[sizeof(openmv_map_cache) - 1] = '\0';
    SDBG_LOG("Map cached (%d bytes)\n", strlen(openmv_map_cache));
}

extern "C" void semantic_init_pos_from_map(const char* map_data) {
    if (!map_data) return;
    
    int r = 0;
    int c = 0;
    const char* p = map_data;
    
    while (*p) {
        if (*p == '\n') {
            r++;
            c = 0;
        } else if (*p == '\r') {
            // skip
        } else {
            if (*p == '@') {
                set_current_position_from_grid(r, c);
                // rt_kprintf("Found player at (%d, %d)\n", r, c);
                
                // Initialize solver current position globals (1-based)
                solver_current_row = r + 1;
                solver_current_col = c + 1;
                return;
            }
            c++;
        }
        p++;
    }
}

extern "C" int semantic_send_check_now(void) {
    int check_row = -1;
    int check_col = -1;

    if (solver_current_row > 0 && solver_current_col > 0) {
        check_row = solver_current_row - 1;
        check_col = solver_current_col - 1;
    } else {
        motion_pose_project_grid(&check_row, &check_col);
    }

    if (check_row < 0 || check_col < 0) {
        SDBG_LOG("Manual CHECK skipped: invalid grid (%d,%d)\n", check_row, check_col);
        return -2;
    }

    SDBG_LOG("Manual CHECK request: (%d,%d)\n", check_row, check_col);
    return verify_position_with_openmv(check_row, check_col);
}
MSH_CMD_EXPORT(semantic_send_check_now, Send one manual $CHECK$ request to OpenMV);

extern "C" void solve_now(void) {
    if (strlen(openmv_map_cache) > 0) {
        rt_kprintf("Starting solver with cached map...\n");
        semantic_solve_openmv_path(openmv_map_cache);
    } else {
        rt_kprintf("No map cached! Send map via UART8 first.\n");
        // Optional: Use default map for testing
        // semantic_solve_openmv_path(default_map_str);
    }
}
MSH_CMD_EXPORT(solve_now, Solve map received from OpenMV);

// =========================================================================
// Classic Solver Implementation (game_mode == 0)
// =========================================================================

int SemanticSolver::classic_find_free_target_at(point pos) const {
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].pos == pos && !classic_target_occupied[t]) {
            return t;
        }
    }
    return -1;
}

/* ------------------------------------------------------------------
 * Task1 死格表相关实现已回退删除：
 *   - classic_build_dead_square_table()
 *   - classic_is_dead_square()
 * 对应头文件 semantic_solver_port.h 的声明也已同步删除。
 * ------------------------------------------------------------------ */

// 开放地图快检：箱→目标 L 型直线上无障碍（墙 + 其他箱），直接返回估算代价，
// 跳过完整 A*。返回 -1 表示快检不可用，调用方应回退到 A*。
// 代价与 classic_compute_real_cost 语义一致：推箱步 + 玩家步行 + 空走惩罚 + 转向惩罚。
int SemanticSolver::classic_try_fast_cost(int box_idx, int target_idx) {
    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    int dr = tgt_pos.x - box_pos.x;
    int dc = tgt_pos.y - box_pos.y;
    int sr = (dr > 0) ? 1 : (dr < 0) ? -1 : 0;
    int sc = (dc > 0) ? 1 : (dc < 0) ? -1 : 0;

    // 辅助：扫描直线 (r1,c1)→(r2,c2) 是否无墙且无其他活跃箱
    auto line_clear = [&](int r1, int c1, int r2, int c2) -> bool {
        int ls = (r2 > r1) ? 1 : (r2 < r1) ? -1 : 0;
        int lc = (c2 > c1) ? 1 : (c2 < c1) ? -1 : 0;
        for (int r = r1, c = c1; ; r += ls, c += lc) {
            if (r != box_pos.x || c != box_pos.y) {
                if (is_wall(r, c)) return false;
                for (int i = 0; i < box_count; ++i) {
                    if (i == box_idx || !boxes[i].active) continue;
                    if (boxes[i].pos.x == r && boxes[i].pos.y == c) return false;
                }
                for (int i = 0; i < bomb_count; ++i) {
                    if (bombs[i].x == r && bombs[i].y == c) return false;
                }
            }
            if (r == r2 && c == c2) break;
        }
        return true;
    };

    // L 型两条候选路径：先行后列 / 先列后行
    bool row_first = line_clear(box_pos.x, box_pos.y, tgt_pos.x, box_pos.y)
                  && line_clear(tgt_pos.x, box_pos.y, tgt_pos.x, tgt_pos.y);
    bool col_first = line_clear(box_pos.x, box_pos.y, box_pos.x, tgt_pos.y)
                  && line_clear(box_pos.x, tgt_pos.y, tgt_pos.x, tgt_pos.y);

    if (!row_first && !col_first) return -1;

    int pushes = abs(dr) + abs(dc);

    // 玩家到推箱起始位的步行距离。不能用 Manhattan：迷宫图里隔墙很常见，
    // 估小该值会让 Hungarian/lookahead 选择实际很远的箱子。
    static int16_t fast_player_dist[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri) {
        for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci) {
            fast_player_dist[ri][ci] = -1;
        }
    }
    {
        SimpleQueue<point> q;
        if (player.x >= 0 && player.x < rows && player.y >= 0 && player.y < cols &&
            player.x < SOLVER_REPLAY_MAX_ROWS && player.y < SOLVER_REPLAY_MAX_COLS) {
            fast_player_dist[player.x][player.y] = 0;
            q.push(player);
        }
        const int pdr[4] = {-1, 1, 0, 0};
        const int pdc[4] = {0, 0, -1, 1};
        while (!q.empty()) {
            point cur = q.front();
            q.pop();
            for (int d = 0; d < 4; ++d) {
                point np(cur.x + pdr[d], cur.y + pdc[d]);
                if (np.x < 0 || np.x >= rows || np.y < 0 || np.y >= cols) continue;
                if (np.x >= SOLVER_REPLAY_MAX_ROWS || np.y >= SOLVER_REPLAY_MAX_COLS) continue;
                if (fast_player_dist[np.x][np.y] != -1) continue;
                if (is_wall(np.x, np.y)) continue;
                bool blocked = false;
                for (int i = 0; i < box_count; ++i) {
                    if (!boxes[i].active) continue;
                    if (boxes[i].pos == np) { blocked = true; break; }
                }
                for (int i = 0; !blocked && i < bomb_count; ++i) {
                    if (bombs[i] == np) { blocked = true; break; }
                }
                if (blocked) continue;
                fast_player_dist[np.x][np.y] = fast_player_dist[cur.x][cur.y] + 1;
                q.push(np);
            }
        }
    }

    int init_walk = 9999;
    auto try_push_pos = [&](point pp) {
        if (pp.x < 0 || pp.x >= rows || pp.y < 0 || pp.y >= cols) return;
        if (pp.x >= SOLVER_REPLAY_MAX_ROWS || pp.y >= SOLVER_REPLAY_MAX_COLS) return;
        if (is_wall(pp.x, pp.y)) return;
        for (int i = 0; i < box_count; ++i) {
            if (i == box_idx || !boxes[i].active) continue;
            if (boxes[i].pos == pp) return;
        }
        for (int i = 0; i < bomb_count; ++i) {
            if (bombs[i] == pp) return;
        }
        int d = fast_player_dist[pp.x][pp.y];
        if (d < 0) return;
        if (d < init_walk) init_walk = d;
    };
    if (sr != 0) try_push_pos(point(box_pos.x - sr, box_pos.y));
    if (sc != 0) try_push_pos(point(box_pos.x, box_pos.y - sc));
    if (init_walk >= 9999) return -1;

    // 方向切换时的玩家重定位步行
    int reposition = 0;
    if (dr != 0 && dc != 0) {
        int rep_rf = abs(tgt_pos.x - sr - tgt_pos.x) + abs(box_pos.y - (tgt_pos.y - sc));
        int rep_cf = abs(box_pos.x - (tgt_pos.x - sr)) + abs(tgt_pos.y - sc - tgt_pos.y);
        reposition = rep_rf < rep_cf ? rep_rf : rep_cf;
    }

    int cost = pushes * PLAN_COST_PUSH_STEP +
               (init_walk + reposition) * PLAN_COST_MOVE_STEP;
    cost += init_walk * PLAN_COST_INITIAL_WALK_FACTOR;
    if (dr != 0 && dc != 0) {
        cost += PLAN_COST_PUSH_DIR_CHANGE;
    }

    return cost;
}

int SemanticSolver::classic_compute_real_cost(int box_idx, int target_idx) {
    if (!boxes[box_idx].active) return CLASSIC_INF_COST;

    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    // 开放地图快检：L 型无障碍则跳过 A*
#ifdef CLASSIC_FAST_PATH
    {
        int fast = classic_try_fast_cost(box_idx, target_idx);
        if (fast >= 0) return fast;
    }
#endif

    // 回退到完整 A*（读状态，不修改）
    SubtaskResult res = solve_subtask_by_pos(box_pos, tgt_pos);

    if (!res.success) return CLASSIC_INF_COST;

    int cost = score_subtask_result(res);
    return cost;
}

int SemanticSolver::classic_compute_raw_cost(int box_idx, int target_idx) {
    if (!boxes[box_idx].active) return CLASSIC_INF_COST;

    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    SubtaskResult res = solve_subtask_by_pos(box_pos, tgt_pos);

    if (!res.success) return CLASSIC_INF_COST;

    return score_subtask_result(res);
}

void SemanticSolver::classic_build_cost_matrix(int* cost, int* box_indices, int nb, int* target_indices, int nt) {
    // cost is nb x nt matrix, row-major: cost[b * nt + t]
    for (int b = 0; b < nb; ++b) {
        for (int t = 0; t < nt; ++t) {
            cost[b * nt + t] = classic_compute_real_cost(box_indices[b], target_indices[t]);
        }
    }
}

bool SemanticSolver::classic_assignment_has_finite_solution(const int* box_indices, int nb,
                                                            const int* target_indices, int nt,
                                                            int* total_cost) {
    if (total_cost) *total_cost = CLASSIC_INF_COST;
    if (nb <= 0) {
        if (total_cost) *total_cost = 0;
        return true;
    }
    if (nt < nb) return false;

    int n = nb > nt ? nb : nt;
    int cost[MAX_BOXES * MAX_TARGETS];
    for (int i = 0; i < n * n; ++i) cost[i] = CLASSIC_INF_COST;

    for (int b = 0; b < nb; ++b) {
        for (int t = 0; t < nt; ++t) {
            cost[b * n + t] = classic_compute_raw_cost(box_indices[b], target_indices[t]);
        }
    }

    int assignment[MAX_BOXES];
    for (int i = 0; i < n; ++i) assignment[i] = -1;
    classic_hungarian(cost, n, assignment);

    int sum = 0;
    for (int b = 0; b < nb; ++b) {
        int t = assignment[b];
        if (t < 0 || t >= nt) return false;
        int c = cost[b * n + t];
        if (c >= CLASSIC_INF_COST) return false;
        sum += c;
    }

    if (total_cost) *total_cost = sum;
    return true;
}

bool SemanticSolver::classic_try_path_bomb_unblock(const int* box_indices, int nb,
                                                   const int* target_indices, int nt,
                                                   const char* reason) {
    if (bomb_count <= 0 || nb <= 0 || nt <= 0) return false;

    for (int b = 0; b < nb; ++b) {
        point box_pos = boxes[box_indices[b]].pos;

        for (int t = 0; t < nt; ++t) {
            point tgt_pos = targets[target_indices[t]].pos;
            SimpleVector<point> through_path = astar_path_through_walls(box_pos, tgt_pos);
            SimpleVector<point> walls = get_walls_in_path(through_path);

            for (int w = 0; w < walls.size; ++w) {
                if (debug_stats) {
                    SDBG_LOG("[CLASSIC-BOMB] path-unblock reason=%s wall=(%d,%d)\n",
                             reason ? reason : "unknown",
                             walls[w].x + 1, walls[w].y + 1);
                }
                if (execute_bomb_task(walls[w])) {
                    capture_replay_frame();
                    print_grid();
                    return true;
                }
            }
        }
    }

    return false;
}

bool SemanticSolver::classic_try_bomb_gain_unblock(const int* box_indices, int nb,
                                                   const int* target_indices, int nt,
                                                   const int* base_cost, int base_n,
                                                   const char* reason) {
    if (bomb_count <= 0 || nb <= 0 || nt <= 0 || base_cost == RT_NULL) return false;
    if (base_n <= 0) return false;

    int assignment[MAX_BOXES];
    for (int i = 0; i < base_n; ++i) assignment[i] = -1;
    classic_hungarian(base_cost, base_n, assignment);

    bool base_feasible = true;
    int base_total = 0;
    for (int b = 0; b < nb; ++b) {
        int t = assignment[b];
        if (t < 0 || t >= nt) {
            base_feasible = false;
            break;
        }
        int c = base_cost[b * base_n + t];
        if (c >= CLASSIC_INF_COST) {
            base_feasible = false;
            break;
        }
        base_total += c;
    }

    struct BombWallCandidate {
        point wall;
        int priority;
    };
    BombWallCandidate cand[CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT];
    int cand_count = 0;

    auto add_candidate = [&](point w, int priority) {
        if (w.x <= 0 || w.x >= rows - 1 || w.y <= 0 || w.y >= cols - 1) return;
        if (!is_wall(w.x, w.y)) return;
        for (int i = 0; i < cand_count; ++i) {
            if (cand[i].wall == w) {
                if (priority > cand[i].priority) cand[i].priority = priority;
                return;
            }
        }

        if (cand_count < CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT) {
            cand[cand_count].wall = w;
            cand[cand_count].priority = priority;
            ++cand_count;
            return;
        }

        int worst = 0;
        for (int i = 1; i < cand_count; ++i) {
            if (cand[i].priority < cand[worst].priority) worst = i;
        }
        if (priority > cand[worst].priority) {
            cand[worst].wall = w;
            cand[worst].priority = priority;
        }
    };

    for (int b = 0; b < nb; ++b) {
        int row_min = CLASSIC_INF_COST;
        for (int t = 0; t < nt; ++t) {
            int c = base_cost[b * base_n + t];
            if (c < row_min) row_min = c;
        }

        for (int t = 0; t < nt; ++t) {
            int c = base_cost[b * base_n + t];
            bool assigned_pair = (assignment[b] == t);
            bool hard_pair = (c >= CLASSIC_INF_COST);
            bool high_pair = (row_min < CLASSIC_INF_COST && c > row_min + CLASSIC_BOMB_GAIN_MIN_SCORE * 2);
            if (!assigned_pair && !hard_pair && !high_pair) continue;

            point box_pos = boxes[box_indices[b]].pos;
            point tgt_pos = targets[target_indices[t]].pos;
            SimpleVector<point> through_path = astar_path_through_walls(box_pos, tgt_pos);
            SimpleVector<point> walls = get_walls_in_path(through_path);
            int priority = hard_pair ? 3000 : (assigned_pair ? 2000 : 1000);
            if (c < CLASSIC_INF_COST && row_min < CLASSIC_INF_COST) {
                priority += c - row_min;
            }
            for (int w = 0; w < walls.size; ++w) {
                add_candidate(walls[w], priority - w);
            }
        }
    }

    for (int bi = 0; bi < bomb_count; ++bi) {
        point bp = bombs[bi];
        for (int r = bp.x - 4; r <= bp.x + 4; ++r) {
            for (int c = bp.y - 4; c <= bp.y + 4; ++c) {
                point w(r, c);
                int d = heuristic(bp, w);
                if (d <= 4) add_candidate(w, 500 - d * 20);
            }
        }
    }

    for (int a = 0; a < cand_count - 1; ++a) {
        for (int b = a + 1; b < cand_count; ++b) {
            if (cand[b].priority > cand[a].priority) {
                BombWallCandidate tmp = cand[a];
                cand[a] = cand[b];
                cand[b] = tmp;
            }
        }
    }

    const int dr9[] = {-1,-1,-1, 0,0,0, 1,1,1};
    const int dc9[] = {-1, 0, 1,-1,0,1,-1,0,1};

    int eval_limit = cand_count < CLASSIC_BOMB_GAIN_EVAL_LIMIT
                   ? cand_count : CLASSIC_BOMB_GAIN_EVAL_LIMIT;
    int best_score = 0;
    point best_wall(-1, -1);
    int best_after_total = CLASSIC_INF_COST;
    int best_bomb_cost = CLASSIC_INF_COST;
    int best_removed_count = 0;
    point saved_bombs[MAX_BOXES];
    bool best_after_feasible = false;

    for (int ci = 0; ci < eval_limit; ++ci) {
        point wall = cand[ci].wall;

        int bomb_cost = CLASSIC_INF_COST;
        int best_bomb_idx = -1;
        point best_bomb_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult br = solve_subtask_by_pos(bombs[bi], wall);
            if (!br.success) continue;
            int c = score_subtask_result(br);
            if (c < bomb_cost) {
                bomb_cost = c;
                best_bomb_idx = bi;
                best_bomb_player = br.new_player_pos;
            }
        }
        if (bomb_cost >= CLASSIC_INF_COST) continue;

        SimpleVector<point> removed;
        for (int k = 0; k < 9; ++k) {
            point p(wall.x + dr9[k], wall.y + dc9[k]);
            if (p.x <= 0 || p.x >= rows - 1 || p.y <= 0 || p.y >= cols - 1) continue;
            if (grid[p.x][p.y] == '#') {
                grid[p.x][p.y] = '-';
                removed.push_back(p);
            }
        }
        if (removed.size == 0) continue;

        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }
        if (best_bomb_idx >= 0 && best_bomb_idx < bomb_count) {
            bombs[best_bomb_idx] = bombs[bomb_count - 1];
            bomb_count--;
        }
        if (best_bomb_player.x >= 0) {
            player = best_bomb_player;
        }

#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
        int after_total = CLASSIC_INF_COST;
        bool after_feasible = classic_assignment_has_finite_solution(box_indices, nb,
                                                                     target_indices, nt,
                                                                     &after_total);

        player = saved_player;
        bomb_count = saved_bomb_count;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            bombs[bi] = saved_bombs[bi];
        }

        for (int k = 0; k < removed.size; ++k) {
            grid[removed[k].x][removed[k].y] = '#';
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        if (!after_feasible) continue;

        int score = 0;
        if (!base_feasible) {
            score = CLASSIC_BOMB_FEASIBILITY_BONUS - after_total;
        } else {
            score = base_total - after_total;
        }
        score -= (bomb_cost * CLASSIC_BOMB_PUSH_COST_NUM) / CLASSIC_BOMB_PUSH_COST_DEN;
        score += removed.size * 3;

        if (score > best_score) {
            best_score = score;
            best_wall = wall;
            best_after_total = after_total;
            best_bomb_cost = bomb_cost;
            best_removed_count = removed.size;
            best_after_feasible = after_feasible;
        }
    }

    bool should_execute = best_wall.x >= 0 &&
                          (best_score >= CLASSIC_BOMB_GAIN_MIN_SCORE ||
                           (!base_feasible && best_after_feasible));
    if (!should_execute) {
        if (debug_stats) {
            SDBG_LOG("[CLASSIC-BOMB] gain-skip reason=%s cand=%d eval=%d base=%d feasible=%d best_score=%d\n",
                     reason ? reason : "unknown",
                     cand_count, eval_limit, base_total, base_feasible ? 1 : 0,
                     best_score);
        }
        return false;
    }

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BOMB] gain-use reason=%s wall=(%d,%d) score=%d base=%d after=%d bomb=%d removed=%d\n",
                 reason ? reason : "unknown",
                 best_wall.x + 1, best_wall.y + 1,
                 best_score,
                 base_feasible ? base_total : CLASSIC_INF_COST,
                 best_after_total,
                 best_bomb_cost,
                 best_removed_count);
    }
    solver_log("Classic: bomb gain -> wall (%d,%d) score=%d after=%d",
               best_wall.x + 1, best_wall.y + 1,
               best_score, best_after_total);

    if (!execute_bomb_task(best_wall)) return false;
    capture_replay_frame();
    print_grid();
    return true;
}

bool SemanticSolver::classic_estimate_bomb_unblock_cost(const int* box_indices, int nb,
                                                        const int* target_indices, int nt,
                                                        int* estimated_cost) {
    if (estimated_cost) *estimated_cost = CLASSIC_INF_COST;
    if (bomb_count <= 0 || nb <= 0 || nt <= 0) return false;

    SimpleVector<point> cand_walls;
    auto add_wall = [&](point w) {
        if (w.x <= 0 || w.x >= rows - 1 || w.y <= 0 || w.y >= cols - 1) return;
        if (!is_wall(w.x, w.y)) return;
        for (int i = 0; i < cand_walls.size; ++i) {
            if (cand_walls[i] == w) return;
        }
        if (cand_walls.size < CLASSIC_BOMB_GAIN_EVAL_LIMIT) {
            cand_walls.push_back(w);
        }
    };

    for (int b = 0; b < nb; ++b) {
        point box_pos = boxes[box_indices[b]].pos;
        for (int t = 0; t < nt; ++t) {
            point tgt_pos = targets[target_indices[t]].pos;
            SimpleVector<point> through_path = astar_path_through_walls(box_pos, tgt_pos);
            SimpleVector<point> walls = get_walls_in_path(through_path);
            for (int w = 0; w < walls.size; ++w) {
                add_wall(walls[w]);
            }
        }
    }

    for (int bi = 0; bi < bomb_count; ++bi) {
        point bp = bombs[bi];
        for (int r = bp.x - 4; r <= bp.x + 4; ++r) {
            for (int c = bp.y - 4; c <= bp.y + 4; ++c) {
                if (heuristic(bp, point(r, c)) <= 4) {
                    add_wall(point(r, c));
                }
            }
        }
    }

    const int dr9[] = {-1,-1,-1, 0,0,0, 1,1,1};
    const int dc9[] = {-1, 0, 1,-1,0,1,-1,0,1};

    int best = CLASSIC_INF_COST;
    point saved_bombs[MAX_BOXES];

    for (int w = 0; w < cand_walls.size; ++w) {
        point wall = cand_walls[w];

        int best_bomb_cost = CLASSIC_INF_COST;
        int best_bomb_idx = -1;
        point best_bomb_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult br = solve_subtask_by_pos(bombs[bi], wall);
            if (!br.success) continue;
            int c = score_subtask_result(br);
            if (c < best_bomb_cost) {
                best_bomb_cost = c;
                best_bomb_idx = bi;
                best_bomb_player = br.new_player_pos;
            }
        }
        if (best_bomb_cost >= CLASSIC_INF_COST) continue;

        SimpleVector<point> removed;
        for (int k = 0; k < 9; ++k) {
            point p(wall.x + dr9[k], wall.y + dc9[k]);
            if (p.x <= 0 || p.x >= rows - 1 || p.y <= 0 || p.y >= cols - 1) continue;
            if (grid[p.x][p.y] == '#') {
                grid[p.x][p.y] = '-';
                removed.push_back(p);
            }
        }
        if (removed.size == 0) continue;

        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }
        if (best_bomb_idx >= 0 && best_bomb_idx < bomb_count) {
            bombs[best_bomb_idx] = bombs[bomb_count - 1];
            bomb_count--;
        }
        if (best_bomb_player.x >= 0) {
            player = best_bomb_player;
        }

#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
        int after_total = CLASSIC_INF_COST;
        bool feasible = classic_assignment_has_finite_solution(box_indices, nb,
                                                               target_indices, nt,
                                                               &after_total);

        player = saved_player;
        bomb_count = saved_bomb_count;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            bombs[bi] = saved_bombs[bi];
        }

        for (int k = 0; k < removed.size; ++k) {
            grid[removed[k].x][removed[k].y] = '#';
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        if (!feasible) continue;

        int estimate = best_bomb_cost + after_total - removed.size * 3;
        if (estimate < best) best = estimate;
    }

    if (best >= CLASSIC_INF_COST) return false;
    if (estimated_cost) *estimated_cost = best;
    return true;
}

bool SemanticSolver::classic_try_bomb_unblock_assignment(const int* box_indices, int nb,
                                                         const int* target_indices, int nt,
                                                         const char* reason) {
    if (bomb_count <= 0 || nb <= 0 || nt <= 0) return false;

    SimpleVector<point> cand_walls;
    auto add_wall = [&](point w) {
        if (w.x <= 0 || w.x >= rows - 1 || w.y <= 0 || w.y >= cols - 1) return;
        if (!is_wall(w.x, w.y)) return;
        for (int i = 0; i < cand_walls.size; ++i) {
            if (cand_walls[i] == w) return;
        }
        cand_walls.push_back(w);
    };

    for (int b = 0; b < nb; ++b) {
        point box_pos = boxes[box_indices[b]].pos;
        for (int t = 0; t < nt; ++t) {
            point tgt_pos = targets[target_indices[t]].pos;
            SimpleVector<point> through_path = astar_path_through_walls(box_pos, tgt_pos);
            SimpleVector<point> walls = get_walls_in_path(through_path);
            for (int w = 0; w < walls.size; ++w) {
                add_wall(walls[w]);
            }
        }
    }

    for (int bi = 0; bi < bomb_count; ++bi) {
        point bp = bombs[bi];
        for (int r = bp.x - 4; r <= bp.x + 4; ++r) {
            for (int c = bp.y - 4; c <= bp.y + 4; ++c) {
                if (heuristic(bp, point(r, c)) <= 4) {
                    add_wall(point(r, c));
                }
            }
        }
    }

    int best_score = CLASSIC_INF_COST;
    point best_wall(-1, -1);
    int best_total = CLASSIC_INF_COST;
    int best_removed_count = 0;

    const int dr9[] = {-1,-1,-1, 0,0,0, 1,1,1};
    const int dc9[] = {-1, 0, 1,-1,0,1,-1,0,1};

    for (int w = 0; w < cand_walls.size; ++w) {
        point wall = cand_walls[w];

        bool bomb_can_reach = false;
        int best_bomb_cost = CLASSIC_INF_COST;
        int best_bomb_idx = -1;
        point best_bomb_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult br = solve_subtask_by_pos(bombs[bi], wall);
            if (!br.success) continue;
            int c = score_subtask_result(br);
            if (c < best_bomb_cost) {
                best_bomb_cost = c;
                best_bomb_idx = bi;
                best_bomb_player = br.new_player_pos;
            }
            bomb_can_reach = true;
        }
        if (!bomb_can_reach) continue;

        SimpleVector<point> removed;
        for (int k = 0; k < 9; ++k) {
            point p(wall.x + dr9[k], wall.y + dc9[k]);
            if (p.x <= 0 || p.x >= rows - 1 || p.y <= 0 || p.y >= cols - 1) continue;
            if (grid[p.x][p.y] == '#') {
                grid[p.x][p.y] = '-';
                removed.push_back(p);
            }
        }
        if (removed.size == 0) {
            for (int k = 0; k < removed.size; ++k) {
                grid[removed[k].x][removed[k].y] = '#';
            }
            continue;
        }

        int total = CLASSIC_INF_COST;
        point saved_bombs[MAX_BOXES];
        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }
        if (best_bomb_idx >= 0 && best_bomb_idx < bomb_count) {
            bombs[best_bomb_idx] = bombs[bomb_count - 1];
            bomb_count--;
        }
        if (best_bomb_player.x >= 0) {
            player = best_bomb_player;
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
        bool feasible = classic_assignment_has_finite_solution(box_indices, nb, target_indices, nt, &total);

        player = saved_player;
        bomb_count = saved_bomb_count;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            bombs[bi] = saved_bombs[bi];
        }

        for (int k = 0; k < removed.size; ++k) {
            grid[removed[k].x][removed[k].y] = '#';
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        if (!feasible) continue;

        int score = total + best_bomb_cost - removed.size * 4;
        if (score < best_score) {
            best_score = score;
            best_wall = wall;
            best_total = total;
            best_removed_count = removed.size;
        }
    }

    if (best_wall.x < 0) {
        if (debug_stats) {
            SDBG_LOG("[CLASSIC-BOMB] no unblock wall found reason=%s cand=%d\n",
                     reason ? reason : "unknown", cand_walls.size);
        }
        return false;
    }

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BOMB] unblock reason=%s wall=(%d,%d) sim_total=%d removed=%d\n",
                 reason ? reason : "unknown",
                 best_wall.x + 1, best_wall.y + 1,
                 best_total, best_removed_count);
    }

    if (!execute_bomb_task(best_wall)) {
        return false;
    }

    capture_replay_frame();
    print_grid();
    return true;
}

void SemanticSolver::classic_hungarian(const int* cost, int n, int* assignment) {
    // Hungarian algorithm (Kuhn-Munkres) for minimum cost assignment
    // cost: n x n matrix, row-major
    // assignment: output, assignment[i] = j means row i assigned to col j

    if (n == 0) return;
    if (n == 1) { assignment[0] = 0; return; }

    // We use 1-indexed internally for convenience (standard Hungarian formulation)
    // u[i], v[j]: potentials for rows and columns
    // p[j]: row assigned to column j (0 = unassigned)
    // way[j]: used for augmenting path reconstruction
    
    const int MAXN = MAX_BOXES + 1; // 17, enough for n <= 16
    int u[MAXN], v[MAXN], p[MAXN], way[MAXN];
    int minv[MAXN];
    bool used[MAXN];
    
    for (int j = 0; j <= n; ++j) {
        u[j] = 0;
        v[j] = 0;
        p[j] = 0;
    }
    
    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        
        for (int j = 0; j <= n; ++j) {
            minv[j] = CLASSIC_INF_COST + 1;
            used[j] = false;
        }
        
        do {
            used[j0] = true;
            int i0 = p[j0], delta = CLASSIC_INF_COST + 1, j1 = -1;
            
            for (int j = 1; j <= n; ++j) {
                if (!used[j]) {
                    // cost is 0-indexed: row (i0-1), col (j-1)
                    int cur = cost[(i0 - 1) * n + (j - 1)] - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            
            for (int j = 0; j <= n; ++j) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            
            j0 = j1;
        } while (p[j0] != 0);
        
        // Augmenting path
        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }
    
    // Extract assignment (convert from 1-indexed to 0-indexed)
    for (int j = 1; j <= n; ++j) {
        if (p[j] != 0) {
            assignment[p[j] - 1] = j - 1;
        }
    }
}

// =========================================================================
// Gradient 1: Greedy Assignment Solver
// =========================================================================

bool SemanticSolver::classic_solve_greedy() {
    // Initialize target occupation state
    memset(classic_target_occupied, 0, sizeof(classic_target_occupied));
    
    solver_log("Classic Greedy: start");
    g_classic_error_code = CLS_ERR_NONE;

    while (true) {
        // 失效 BFS 距离表缓存 — 本轮可能有炸弹炸墙导致 grid 变化
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        if (!dry_run && !g_demo_enabled) {
            g_classic_error_code = CLS_ERR_DEMO_DISABLED;
            return false;
        }
        
        // 1. Collect active box indices and free target indices
        int box_indices[MAX_BOXES];
        int nb = 0;
        int tgt_indices[MAX_TARGETS];
        int nt = 0;
        
        for (int i = 0; i < box_count; ++i) {
            if (boxes[i].active) box_indices[nb++] = i;
        }
        for (int t = 0; t < target_count; ++t) {
            if (!classic_target_occupied[t]) tgt_indices[nt++] = t;
        }
        
        if (nb == 0) {
            solver_log("Classic Greedy: all boxes done");
            g_classic_error_code = CLS_ERR_NONE;
            return true;
        }
        if (nt == 0) {
            solver_log("Classic Greedy: no free targets left");
            g_classic_error_code = CLS_ERR_NO_FREE_TARGETS;
            return false;
        }
        
        // 2. Build cost matrix (square: n x n, padded with INF)
        int n = nb > nt ? nb : nt;
        int cost[MAX_BOXES * MAX_TARGETS];
        for (int i = 0; i < n * n; ++i) cost[i] = CLASSIC_INF_COST;
        
        solver_log("Classic: cost matrix %dx%d (nb=%d nt=%d)", n, n, nb, nt);
        for (int b = 0; b < nb; ++b) {
            for (int t = 0; t < nt; ++t) {
                cost[b * n + t] = classic_compute_real_cost(box_indices[b], tgt_indices[t]);
            }
        }

        // Bomb-assisted unblocking: if walls make any box unreachable,
        // use bombs to clear walls before Hungarian assignment.
        // This MUST run before step 3 to prevent the greedy solver from
        // making bad intermediate choices that exhaust free targets while
        // a stuck box remains blocked.
        if (bomb_count > 0) {
            bool any_stuck = false;
            for (int b = 0; b < nb; ++b) {
                bool all_inf = true;
                for (int t = 0; t < nt; ++t) {
                    if (cost[b * n + t] < CLASSIC_INF_COST) {
                        all_inf = false;
                        break;
                    }
                }
                if (all_inf) { any_stuck = true; break; }
            }

            if (any_stuck) {
                solver_log("Classic: stuck box detected, trying bomb unblock");
                if (classic_try_path_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                  "stuck")) {
                    continue;
                }
                if (classic_try_bomb_unblock_assignment(box_indices, nb, tgt_indices, nt,
                                                        "stuck-assignment-fallback")) {
                    continue; // Grid changed, restart loop to rebuild cost matrix
                }
                // No bomb could help; fall through to Hungarian (may fail below)
            } else {
                if (classic_try_bomb_gain_unblock(box_indices, nb, tgt_indices, nt,
                                                  cost, n, "gain")) {
                    continue;
                }
            }
        }

        // 3. Hungarian assignment
        int assignment[MAX_BOXES];
        for (int i = 0; i < n; ++i) assignment[i] = -1;
        classic_hungarian(cost, n, assignment);
        
        int best_b = -1;
        int best_cost = CLASSIC_INF_COST;
        int best_t = -1;
        int best_total = CLASSIC_INF_COST;
        bool best_uses_bomb_after = false;

#ifndef CLASSIC_USE_FULL_LOOKAHEAD
        // 4. Pure greedy: sort Hungarian-assigned boxes by cost_now
        //    (path + travel penalty), pick the cheapest.  No deadlock
        //    safety check required — boxes disappear on targets, and
        //    each target is assigned only once, so an occupied target
        //    never blocks another box's destination.
        struct {
            int b, bi, ti, cost_now;
        } cands[MAX_BOXES];
        int nc = 0;

        for (int b = 0; b < nb; ++b) {
            int t_assigned = assignment[b];
            if (t_assigned < 0 || t_assigned >= nt) continue;

            int bi = box_indices[b];
            int ti = tgt_indices[t_assigned];
            point box_pos = boxes[bi].pos;
            point tgt_pos = targets[ti].pos;

            SubtaskResult res = solve_subtask_by_pos(box_pos, tgt_pos);
            if (!res.success) continue;
            classic_apply_enroute_target_truncate(&res);

            int cost_now = score_subtask_result(res);

            // Phase 0 观察箱偏置：优先推首点观察到的箱子，
            // 使观察站位直接转化为推箱站位，避免"下方观察→绕到上方推"。
            if (bi == phase0_observed_box_idx && phase0_observed_box_idx >= 0) {
                cost_now -= 3;
                if (cost_now < 0) cost_now = 0;
            }

            // Insert sorted by cost_now (ascending)
            int pos = nc;
            while (pos > 0 && cands[pos - 1].cost_now > cost_now) {
                cands[pos] = cands[pos - 1];
                pos--;
            }
            cands[pos].b = b;
            cands[pos].bi = bi;
            cands[pos].ti = ti;
            cands[pos].cost_now = cost_now;
            nc++;
        }

        bool use_fallback = (nc == 0);

        if (nc > 0) {
            // Pick the cheapest candidate directly — no deadlock safety
            // check needed.  When a box reaches its target it disappears
            // (frees space); the occupied target is unique per Hungarian
            // assignment so it never blocks another box's destination.
            // The rare case where a target coincidentally blocks a corridor
            // for a remaining box is caught by the next iteration's
            // infeasibility check (best_b stays -1 → safety-net).
            best_b     = cands[0].b;
            best_cost  = cands[0].cost_now;
            best_t     = assignment[cands[0].b];
            best_total = cands[0].cost_now;
        }
#else
        // 4. Full 1-step lookahead (CLASSIC_USE_FULL_LOOKAHEAD enabled).
        //    Skip the greedy fast path; use the complete lookahead with
        //    raw-cost reduced matrix for every iteration.
        bool use_fallback = true;
#endif

        // 4b. Legacy full 1-step lookahead — used as fallback when
        //     nc == 0 (greedy mode), or as primary path when the
        //     CLASSIC_USE_FULL_LOOKAHEAD macro is defined.
        bool need_bomb_before_push = false;
        if (use_fallback) {
            solver_log("Classic: entering fallback lookahead (nb=%d nt=%d)", nb, nt);
            for (int b = 0; b < nb; ++b) {
                int t_assigned = assignment[b];
                if (t_assigned < 0 || t_assigned >= nt) continue;

                int bi = box_indices[b];
                int ti = tgt_indices[t_assigned];
                point box_pos = boxes[bi].pos;
                point tgt_pos = targets[ti].pos;

                SubtaskResult res = solve_subtask_by_pos(box_pos, tgt_pos);
                if (!res.success) continue;
                classic_apply_enroute_target_truncate(&res);
                int cost_now = score_subtask_result(res);
                int t_consumed = t_assigned;
                {
                    int actual_target = classic_find_free_target_at(res.new_box_pos);
                    if (actual_target >= 0) {
                        for (int tt = 0; tt < nt; ++tt) {
                            if (tgt_indices[tt] == actual_target) {
                                t_consumed = tt;
                                break;
                            }
                        }
                    }
                }
                // Phase 0 观察箱偏置：与贪心路径一致
                if (bi == phase0_observed_box_idx && phase0_observed_box_idx >= 0) {
                    cost_now -= 3;
                    if (cost_now < 0) cost_now = 0;
                }
                int total = cost_now;
                bool cand_uses_bomb_after = false;
                int cand_bomb_after_cost = CLASSIC_INF_COST;

                if (nb > 1) {
#ifdef CLASSIC_LOOKAHEAD_PRUNE
                    // 下界剪枝：用 Manhattan 估算剩余代价。若下界已 ≥ best_total，
                    // 则跳过昂贵的 Hungarian+A* 重算（true_total ≥ lb ≥ best_total）。
                    int lb_remaining = 0;
                    for (int b2 = 0; b2 < nb; ++b2) {
                        if (b2 == b) continue;
                        point bp = boxes[box_indices[b2]].pos;
                        int min_mh = CLASSIC_INF_COST;
                        for (int t2 = 0; t2 < nt; ++t2) {
                            if (t2 == t_consumed) continue;
                            int mh = abs(bp.x - targets[tgt_indices[t2]].pos.x)
                                   + abs(bp.y - targets[tgt_indices[t2]].pos.y);
                            if (mh < min_mh) min_mh = mh;
                        }
                        if (min_mh < CLASSIC_INF_COST) lb_remaining += min_mh;
                    }

                    if (cost_now + lb_remaining >= best_total) {
                        total = cost_now + lb_remaining;  // 跳过高开销重算
                    } else
#endif
                    {
                        point saved_player = player;
                        player = res.new_player_pos;

                        bool saved_active = boxes[bi].active;
                        boxes[bi].active = false;

                        int n2 = (nb - 1) > (nt - 1) ? (nb - 1) : (nt - 1);
                        int cost2[MAX_BOXES * MAX_TARGETS];
                        for (int k = 0; k < n2 * n2; ++k) cost2[k] = CLASSIC_INF_COST;

                        int rem_box_indices[MAX_BOXES];
                        int rem_nb = 0;
                        for (int b2 = 0; b2 < nb; ++b2) {
                            if (b2 == b) continue;
                            rem_box_indices[rem_nb++] = box_indices[b2];
                        }
                        int rem_tgt_indices[MAX_TARGETS];
                        int rem_nt = 0;
                        for (int t2 = 0; t2 < nt; ++t2) {
                            if (t2 == t_consumed) continue;
                            rem_tgt_indices[rem_nt++] = tgt_indices[t2];
                        }

                        for (int rb = 0; rb < rem_nb; ++rb) {
                            for (int rt = 0; rt < rem_nt; ++rt) {
                                cost2[rb * n2 + rt] = classic_compute_raw_cost(rem_box_indices[rb],
                                                                               rem_tgt_indices[rt]);
                            }
                        }

                        int assignment2[MAX_BOXES];
                        for (int k = 0; k < n2; ++k) assignment2[k] = -1;
                        classic_hungarian(cost2, n2, assignment2);

                        int remaining = 0;
                        bool remaining_feasible = true;
                        for (int b2 = 0; b2 < (nb - 1); ++b2) {
                            int t2 = assignment2[b2];
                            if (t2 >= 0 && t2 < (nt - 1)) {
                                int c2 = cost2[b2 * n2 + t2];
                                if (c2 < CLASSIC_INF_COST) {
                                    remaining += c2;
                                } else {
                                    remaining_feasible = false;
                                }
                            } else {
                                remaining_feasible = false;
                            }
                        }
                        if (!remaining_feasible) {
                            need_bomb_before_push = true;
                            int bomb_after_cost = CLASSIC_INF_COST;
                            if (classic_estimate_bomb_unblock_cost(rem_box_indices, rem_nb,
                                                                   rem_tgt_indices, rem_nt,
                                                                   &bomb_after_cost)) {
                                total = cost_now + bomb_after_cost;
                                cand_uses_bomb_after = true;
                                cand_bomb_after_cost = bomb_after_cost;
                            } else {
                                total = CLASSIC_INF_COST;
                            }
                        } else {
                            total = cost_now + remaining;
                        }

                        boxes[bi].active = saved_active;
                        player = saved_player;
                    }
                }

                if (debug_stats) {
                    SDBG_LOG("[CLASSIC-LA] cand box=(%d,%d) tgt=(%d,%d) now=%d total=%d best=%d\n",
                             box_pos.x + 1, box_pos.y + 1,
                             tgt_pos.x + 1, tgt_pos.y + 1,
                             cost_now, total, best_total);
                }

                if (total >= CLASSIC_INF_COST) {
                    continue;
                }

                if (total < best_total ||
                    (total == best_total && cost_now < best_cost)) {
                    best_total = total;
                    best_cost = cost_now;
                    best_b = b;
                    best_t = t_assigned;
                    best_uses_bomb_after = cand_uses_bomb_after;
                    if (best_uses_bomb_after) {
                        solver_log("Classic: choose push then bomb box=(%d,%d) bomb_after=%d total=%d",
                                   box_pos.x + 1, box_pos.y + 1,
                                   cand_bomb_after_cost, total);
                    }
                }
            }
        }

        if (need_bomb_before_push && best_b == -1 && bomb_count > 0) {
            solver_log("Classic: lookahead found infeasible remainder, trying bomb unblock");
            if (classic_try_path_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                              "lookahead")) {
                continue;
            }
            if (classic_try_bomb_unblock_assignment(box_indices, nb, tgt_indices, nt,
                                                    "lookahead-assignment-fallback")) {
                continue;
            }
        }
        
        if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
            // Safety net: try bomb unblocking as last resort.
            // The proactive check above catches single-box all-INF cases;
            // this catches cross-box deadlocks where no single box is
            // fully stuck but the combined assignment is infeasible.
            if (bomb_count > 0) {
                solver_log("Classic: assignment infeasible, trying bomb unblock (safety net)");
                if (classic_try_path_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                  "safety")) {
                    continue; // Restart loop with updated grid and cost matrix
                }
                if (classic_try_bomb_unblock_assignment(box_indices, nb, tgt_indices, nt,
                                                        "safety-assignment-fallback")) {
                    continue;
                }
            }

            solver_log("Classic Greedy: no feasible assignment");
            g_classic_error_code = CLS_ERR_NO_ASSIGNMENT;
            return false;
        }
        
        // 5. Execute the chosen subtask
        int bi = box_indices[best_b];
        int ti = tgt_indices[best_t];
        point box_pos = boxes[bi].pos;
        point tgt_pos = targets[ti].pos;
        
        solver_log("Classic: push Box %c (%d,%d)->(%d,%d) cost=%d",
                   boxes[bi].id, box_pos.x + 1, box_pos.y + 1,
                   tgt_pos.x + 1, tgt_pos.y + 1, best_cost);
        
        SubtaskResult res = solve_subtask_by_pos(box_pos, tgt_pos);
        if (!res.success) {
            solver_log("Classic: subtask failed Box %c", boxes[bi].id);
            g_classic_error_code = CLS_ERR_SUBTASK_FAIL;
            return false;
        }
        
        // 6. En-route target intercept: truncate path if box passes through a free target
        classic_apply_enroute_target_truncate(&res);
        
        // 7. Execute path
        if (!execute_plan_step_by_step(res.path)) {
            solver_log("Classic: exec failed: %s", last_action_status);
            g_classic_error_code = CLS_ERR_EXEC_FAIL;
            return false;
        }
        
        // 8. Check if box reached a free target
        point final_box_pos = res.new_box_pos;
        int matched_target = classic_find_free_target_at(final_box_pos);
        
        if (matched_target >= 0) {
            PRINT_MSG("Classic: Box %c done (%d,%d)->T%d\n",
                      boxes[bi].id, final_box_pos.x + 1, final_box_pos.y + 1, matched_target);
            // [B方案] execute_plan_step_by_step 内部通常已完成失活+capture，
            // 此处幂等兜底；仅在状态确实变化时才补 capture，避免冗余重复帧。
            bool any_changed = false;
            if (boxes[bi].active) {
                boxes[bi].active = false;
                any_changed = true;
            }
            classic_target_occupied[matched_target] = true;
            if (any_changed) {
                capture_replay_frame();
            }
            print_grid();
        } else {
            set_box_pos(boxes[bi].id, final_box_pos);
        }
        
        player = res.new_player_pos;
        
        // Loop back to rebuild cost matrix and re-plan
    }
}


// =========================================================================
// Classic Phase 2 Dispatcher (梯度3 hybrid strategy)
// =========================================================================
void SemanticSolver::classic_solve_phase2() {
    PRINT_MSG("Phase 2: Classic Pushing...\n");
    solver_log("Classic Phase 2 enter");
    
    // Count active boxes
    int active_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) active_count++;
    }
    
    solver_log("Classic: %d active boxes, %d targets", active_count, target_count);

    /* ------------------------------------------------------------------
     * 地图复杂度诊断（Part A）—— 仅在 debug_stats 下打印，不影响分派
     *   目的：给用户一个数字化地图画像，后续才能定阀值
     *   计算：O(rows*cols)，高层特征仅 4 个（free / wall / corridor / deadend）
     *   注：h0 不在此算，IDA* 入口处有完整的避墙 BFS 预计算，它那里打印
     * ------------------------------------------------------------------ */
    if (debug_stats) {
        int cells_total   = rows * cols;
        int cells_free    = 0;
        int cells_wall    = 0;
        int cells_corr    = 0;  /* free cell 且恰有 2 个 free 邻居 → 通道 */
        int cells_dead    = 0;  /* free cell 且只有 1 个 free 邻居 → 死胡同 */
        const int cdr[4] = {-1, 1, 0, 0};
        const int cdc[4] = {0, 0, -1, 1};
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                if (is_wall(r, c)) { cells_wall++; continue; }
                cells_free++;
                int nb = 0;
                for (int d = 0; d < 4; ++d) {
                    int nr = r + cdr[d], nc = c + cdc[d];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    if (!is_wall(nr, nc)) nb++;
                }
                if (nb == 1) cells_dead++;
                else if (nb == 2) cells_corr++;
            }
        }
        int corr_pct = (cells_free > 0) ? (cells_corr * 100 / cells_free) : 0;
        int dead_pct = (cells_free > 0) ? (cells_dead * 100 / cells_free) : 0;
        int wall_pct = (cells_total > 0) ? (cells_wall * 100 / cells_total) : 0;
        SDBG_LOG("[SDBG] MAP N=%d T=%d  cells=%d free=%d wall=%d(%d%%)\n",
                   active_count, target_count, cells_total,
                   cells_free, cells_wall, wall_pct);
        SDBG_LOG("[SDBG] MAP corridor=%d(%d%%) deadend=%d(%d%%)\n",
                   cells_corr, corr_pct, cells_dead, dead_pct);
        /* 粗略分类（只提示，不动分派） */
        const char* hint = "open";
        if (corr_pct >= 40 || wall_pct >= 40) hint = "maze";
        else if (dead_pct >= 20) hint = "deadend-heavy";
        SDBG_LOG("[SDBG] MAP hint=%s (dispatch unchanged for now)\n", hint);
    }
    
    if (active_count == 0) {
        solver_log("Classic: no boxes to push");
        return;
    }
    
    bool solved = false;
    
    // 统一使用贪心分派 + 重规划
    solver_log("Classic: using greedy assignment (N=%d)", active_count);
    uint32_t t_core_start = debug_stats ? rt_tick_get() : 0;
    solved = classic_solve_greedy();
    if (debug_stats) {
        s_classic_core_ms     = (uint32_t)(rt_tick_get() - t_core_start);
        s_classic_core_status = solved ? "GREEDY_OK" : "GREEDY_STUCK";
    }
    
    if (solved) {
        solver_log("Classic: greedy solver succeeded");
    } else {
        PRINT_MSG("Classic: STUCK! Check obstacles.\n");
        solver_log("Classic: solver STUCK");
        if (!dry_run) {
            wifi_spi_send_string("#STUCK#Classic solver stuck");
            wifi_spi_udp_send_now();
            buzzer_try_send(3);
        }
    }
}

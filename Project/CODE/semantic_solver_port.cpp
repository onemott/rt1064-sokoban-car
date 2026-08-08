#include "semantic_solver_port.h"
#include "buzzer.h"
#include "fault_monitor.h"
#include "serial_uart.h"
#include "semantic_manual_bridge.h"

#define TURN_ARRIVAL_THRESHOLD_DEG  (0.1f)


//------------------------------------------------
#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (0.0f)

#define TURN_FACE_BIAS_90_CW_DEG     (0.0f)
#define TURN_FACE_BIAS_90_CCW_DEG    (0.0f)
#define TURN_FACE_BIAS_180_CW_DEG    (0.0f)
#define TURN_FACE_BIAS_180_CCW_DEG   (0.0f)
//------------------------------------------------

extern "C" {
    #include "zf_gpio.h"
}

#include "My_all_headfile.h" // Replaces common.h, rtthread.h etc.
#include "maps.h" // Pre-defined maps
#include "WIFI_SPI.h"

extern "C" void wifi_spi_send_map(const char* map_data);

extern "C" {
    extern float AngleSetpoint;     // From motion_model.c
    extern float current_angle;     // 
    extern float g_target_board_offset_deg; // 闁哄秴娲╅惁鎴︽偋鐏炵晫鏆旈悷浣告噹娴滃摜绮旀导娆戠閹艰揪璁ｇ槐姘舵晬鐏炵偓闄???motion_model.c
    extern uint8 SysAnglePID_flag;  // From motion_model.c
    extern void set_position_integration(uint8_t enable); // From motion_model.c
    extern volatile float g_start_zone_recorded_heading_deg;
	extern volatile uint8_t g_start_zone_recorded_heading_valid;
	extern volatile int   start_zone_offset_direction;  // [fix-2026-06-05] SWITCH3 濞插墽鏁? 闁绻戦懜顏勫隘
	extern volatile int   g_depart_start_zone_is_right;
	
    extern volatile uint8_t g_start_zone_recorded_heading_valid;
    // 2026-06-01: 娑撳鍘???+ 娣団€叉崲鎼达箒鐨???(adaptive-trust-profile)
    extern int g_motion_profile_bucket;
    #ifndef MOTION_BUCKET_NORMAL
    #define MOTION_BUCKET_NORMAL (0)
    #define MOTION_BUCKET_LONG   (1)
    #define MOTION_BUCKET_SHORT  (2)
    #endif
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

// 闁稿繈鍔岄惇顒勬嚊椤忓嫬袟闁告瑦鍨煎┃鍛媼閳╁啯娈堕柨娑樺???serial_uart.c 闁哄秷顫夊畵渚€宕ｉ幋锝嗙盃婵炲棌鍓濋弳鐔兼焻婢跺顏ュ☉鎾崇Т閹捇鎯冮崟顓夆晠宕欐ウ璺ㄧ崺???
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
static bool turn_to_angle(float target_angle);
static bool turn_to_face_static(point player_pos, point target_pos);
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
static bool prepare_observation_move_turn(point observe_pos,
                                          point target_pos,
                                          float *physical_target_deg,
                                          float *heading_bias_adjust_deg);
#endif

// Cache hashes are only bucket selectors. Stable layout IDs are assigned by
// exact byte comparison so A -> B -> A simulations recover A's cache entries
// without allowing a 32-bit hash collision to become a hit.
#define SOLVER_CACHE_LAYOUT_CAPACITY 128
struct SolverCacheLayoutEntry {
    bool valid;
    uint32_t id;
    int rows;
    int cols;
    uint8_t grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
};

AT_SDRAM_SECTION(static SolverCacheLayoutEntry
    s_solver_cache_layouts[SOLVER_CACHE_LAYOUT_CAPACITY]);
static uint32_t s_solver_cache_layout_next_id = 1;
static int s_solver_cache_layout_next = 0;

static uint32_t solver_cache_allocate_layout_id() {
    if (s_solver_cache_layout_next_id == 0) {
        memset(s_solver_cache_layouts, 0, sizeof(s_solver_cache_layouts));
        s_solver_cache_layout_next_id = 1;
        s_solver_cache_layout_next = 0;
    }
    return s_solver_cache_layout_next_id++;
}

static uint32_t solver_cache_sync_layout(int rows, int cols,
                                         char* const* grid) {
    if (!grid || rows < 0 || cols < 0 ||
        rows > SOLVER_REPLAY_MAX_ROWS || cols > SOLVER_REPLAY_MAX_COLS) {
        return solver_cache_allocate_layout_id();
    }

    for (int i = 0; i < SOLVER_CACHE_LAYOUT_CAPACITY; ++i) {
        const SolverCacheLayoutEntry& entry = s_solver_cache_layouts[i];
        if (!entry.valid || entry.rows != rows || entry.cols != cols) continue;
        bool same = true;
        for (int r = 0; r < rows && same; ++r) {
            for (int c = 0; c < cols; ++c) {
                if (entry.grid[r][c] != (uint8_t)grid[r][c]) {
                    same = false;
                    break;
                }
            }
        }
        if (same) return entry.id;
    }

    SolverCacheLayoutEntry& entry =
        s_solver_cache_layouts[s_solver_cache_layout_next];
    s_solver_cache_layout_next =
        (s_solver_cache_layout_next + 1) % SOLVER_CACHE_LAYOUT_CAPACITY;
    memset(&entry, 0, sizeof(entry));
    entry.valid = true;
    entry.id = solver_cache_allocate_layout_id();
    entry.rows = rows;
    entry.cols = cols;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            entry.grid[r][c] = (uint8_t)grid[r][c];
        }
    }
    return entry.id;
}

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

// 閻忓繐妫楀﹢鎾炊閻愵剚娈堕柟璇″枟閺備線宕?SDRAM ???
// AT_SDRAM_SECTION(static char map_buffer[4096]); 
static char* map_buffer = NULL;
// 濞ｅ洦绻???openmv_path_busy ???openmv_map_cache ???main 缂佹崘娉曢埢鍏肩▔鎼淬垻婀撮悷娆欑悼閸ゅ海绮欑€ｎ喗锛熼柛蹇撳綁闂娾晠宕ｅ鈧崳娲晬瀹€鍕╂慨婵勫灮閻濈敻骞€娴ｈ钂???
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
#if SDBG_VERBOSE
#define SDBG_LOG(...) LOG_I(__VA_ARGS__)
#else
#define SDBG_LOG(...) ((void)0)
#endif
#if SDBG_PERF_ALWAYS
#define PERF_LOG(...) rt_kprintf(__VA_ARGS__)
#else
#define PERF_LOG(...) LOG_I(__VA_ARGS__)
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
static int g_game_mode = 1; // 0=Classic, 1=Semantic, 2=Bomb. Default Semantic.
extern "C" int g_classic_error_code = 0;  // Classic error code (CLS_ERR_*), shown by main.c.

#if CLASSIC_EXEC_IPS_DIAG_ENABLED
static ClassicExecDiagSnapshot s_classic_exec_diag = {0};

static void classic_exec_diag_write(int stage, MoveResult move_result,
                                    int target_row, int target_col,
                                    int observed_row, int observed_col) {
    rt_base_t level = rt_hw_interrupt_disable();
    s_classic_exec_diag.valid = 1;
    s_classic_exec_diag.stage = stage;
    s_classic_exec_diag.move_result = (int)move_result;
    s_classic_exec_diag.target_row = target_row;
    s_classic_exec_diag.target_col = target_col;
    s_classic_exec_diag.observed_row = observed_row;
    s_classic_exec_diag.observed_col = observed_col;
    rt_hw_interrupt_enable(level);
}

static void classic_exec_diag_clear(void) {
    rt_base_t level = rt_hw_interrupt_disable();
    memset(&s_classic_exec_diag, 0, sizeof(s_classic_exec_diag));
    rt_hw_interrupt_enable(level);
}

extern "C" int classic_exec_diag_snapshot_read(ClassicExecDiagSnapshot* out) {
    if (!out) return 0;
    rt_base_t level = rt_hw_interrupt_disable();
    *out = s_classic_exec_diag;
    rt_hw_interrupt_enable(level);
    return out->valid;
}

extern "C" const char* classic_exec_diag_stage_label(int stage) {
    switch ((ClassicExecDiagStage)stage) {
    case CLASSIC_EXEC_DIAG_RECENTER:       return "CENTER";
    case CLASSIC_EXEC_DIAG_MOVE_CALL:      return "MOVE";
    case CLASSIC_EXEC_DIAG_MOVE_RESULT:    return "RESULT";
    case CLASSIC_EXEC_DIAG_RECENTER_QUEUE: return "QUEUE";
    case CLASSIC_EXEC_DIAG_POSE_SYNC:      return "POSE";
    case CLASSIC_EXEC_DIAG_MANUAL_PAUSE:   return "PAUSE";
    case CLASSIC_EXEC_DIAG_PLAN_FALLBACK:  return "FALLBACK";
    default:                               return "NONE";
    }
}

extern "C" const char* classic_exec_diag_result_label(int move_result) {
    return move_result_name((MoveResult)move_result);
}
#endif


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

static bool point_row_major_less(point lhs, point rhs)
{
    if (lhs.x != rhs.x) return lhs.x < rhs.x;
    return lhs.y < rhs.y;
}

static __attribute__((always_inline)) inline int solver_fast_abs(int value)
{
    return value < 0 ? -value : value;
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

static int axis_step_dir_index(point step)
{
    if (step.x < 0 && step.y == 0) return 0;
    if (step.x > 0 && step.y == 0) return 1;
    if (step.y < 0 && step.x == 0) return 2;
    if (step.y > 0 && step.x == 0) return 3;
    return -1;
}

static int movement_dir_index(point from, point to)
{
    return axis_step_dir_index(normalize_axis_step(from, to));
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

static point pushed_object_from_before_action(const SimpleVector<Action>& plan,
                                              point initial_player,
                                              int action_index)
{
    if (action_index < 0 || action_index >= plan.size ||
        plan[action_index].type != ActionType::PUSH) {
        return point(-1, -1);
    }
    point player_before = player_position_before_action(plan, initial_player, action_index);
    point push_dir = normalize_axis_step(plan[action_index].player_to,
                                         plan[action_index].pos);
    if (point_manhattan_len(push_dir) != 1) {
        return point(-1, -1);
    }
    return point((int8_t)(player_before.x + push_dir.x),
                 (int8_t)(player_before.y + push_dir.y));
}

static bool push_action_is_last_for_object(const SimpleVector<Action>& plan,
                                           point initial_player,
                                           int action_index)
{
    if (action_index < 0 || action_index >= plan.size ||
        plan[action_index].type != ActionType::PUSH) {
        return false;
    }
    point object_to = plan[action_index].pos;
    for (int j = action_index + 1; j < plan.size; ++j) {
        if (plan[j].type == ActionType::PUSH &&
            pushed_object_from_before_action(plan, initial_player, j) == object_to) {
            return false;
        }
    }
    return true;
}

static bool axis_steps_are_orthogonal(point a, point b)
{
    if (point_manhattan_len(a) != 1 || point_manhattan_len(b) != 1) {
        return false;
    }
    return (a.x * b.x + a.y * b.y) == 0;
}

static point action_player_target(const Action& action)
{
    if (action.type == ActionType::MOVE) {
        return action.pos;
    }
    if (action.type == ActionType::PUSH || action.type == ActionType::EXPLODE) {
        return action.player_to;
    }
    return point(0, 0);
}

static point next_action_step_dir(const SimpleVector<Action>& plan,
                                  int action_index,
                                  point current_target)
{
    if (action_index + 1 >= plan.size) {
        return point(0, 0);
    }
    return normalize_axis_step(current_target, action_player_target(plan[action_index + 1]));
}

static point margin_offset_dir_from_grid(float row_offset_grid, float col_offset_grid)
{
    if (row_offset_grid > 0.0f) return point(1, 0);
    if (row_offset_grid < 0.0f) return point(-1, 0);
    if (col_offset_grid > 0.0f) return point(0, 1);
    if (col_offset_grid < 0.0f) return point(0, -1);
    return point(0, 0);
}

static point first_plan_motion_dir_for_pending_recenter(const SimpleVector<Action>& plan,
                                                        int start_index,
                                                        point player_pos,
                                                        float final_offset_x,
                                                        float final_offset_y)
{
    if (start_index >= 0 && start_index < plan.size) {
        point first_target = action_player_target(plan[start_index]);
        point dir = normalize_axis_step(player_pos, first_target);
        if (point_manhattan_len(dir) == 1) {
            return dir;
        }
    }

    if (start_index >= 0 &&
        start_index == plan.size - 1 &&
        plan[start_index].type == ActionType::MOVE &&
        (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
        return margin_offset_dir_from_grid(final_offset_y / GRID_Y_UNIT,
                                           final_offset_x / GRID_X_UNIT);
    }

    return point(0, 0);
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

bool SemanticSolver::collision_margin_cell_blocked(point cell, point allowed_occupied) const
{
    if (cell.x < 0 || cell.x >= rows || cell.y < 0 || cell.y >= cols) {
        return true;
    }
    if (is_wall(cell.x, cell.y)) {
        return true;
    }
    if (cell == allowed_occupied) {
        return false;
    }
    for (int k = 0; k < box_count; ++k) {
        if (boxes[k].active && boxes[k].pos == cell) {
            return true;
        }
    }
    for (int k = 0; k < bomb_count; ++k) {
        if (bombs[k] == cell) {
            return true;
        }
    }
    return false;
}

bool SemanticSolver::collision_margin_offset_is_safe(point base_pos,
                                                     point offset_dir,
                                                     float offset_distance_grid,
                                                     point next_dir,
                                                     point allowed_occupied,
                                                     const char* tag) const
{
#if COLLISION_MARGIN_PATH_GUARD_ENABLED
    float distance_grid = fabsf(offset_distance_grid);
    if (point_manhattan_len(offset_dir) != 1 || distance_grid <= 0.0f) {
        return true;
    }

    int crossed_cells = (int)distance_grid;
    if ((float)crossed_cells < distance_grid) {
        ++crossed_cells;
    }
    for (int step = 1; step <= crossed_cells; ++step) {
        point past((int8_t)(base_pos.x + offset_dir.x * step),
                   (int8_t)(base_pos.y + offset_dir.y * step));
        if (collision_margin_cell_blocked(past, allowed_occupied)) {
            SDBG_LOG("[MARGIN-GUARD] %s clamp base=(%d,%d) dir=(%d,%d) step=%d past=(%d,%d) blocked\n",
                     tag ? tag : "?",
                     base_pos.x + 1, base_pos.y + 1,
                     offset_dir.x, offset_dir.y,
                     step,
                     past.x + 1, past.y + 1);
            return false;
        }
    }

    if (axis_steps_are_orthogonal(offset_dir, next_dir)) {
        point corner((int8_t)(base_pos.x + offset_dir.x * crossed_cells + next_dir.x),
                     (int8_t)(base_pos.y + offset_dir.y * crossed_cells + next_dir.y));
        if (collision_margin_cell_blocked(corner, allowed_occupied)) {
            SDBG_LOG("[MARGIN-GUARD] %s clamp base=(%d,%d) dir=(%d,%d) next=(%d,%d) corner=(%d,%d) blocked\n",
                     tag ? tag : "?",
                     base_pos.x + 1, base_pos.y + 1,
                     offset_dir.x, offset_dir.y,
                     next_dir.x, next_dir.y,
                     corner.x + 1, corner.y + 1);
            return false;
        }
    }
#else
    (void)base_pos;
    (void)offset_dir;
    (void)offset_distance_grid;
    (void)next_dir;
    (void)allowed_occupied;
    (void)tag;
#endif
    return true;
}

bool SemanticSolver::collision_margin_entry_is_safe(point base_pos,
                                                    point offset_dir,
                                                    float offset_distance_grid,
                                                    point approach_dir,
                                                    point allowed_occupied,
                                                    const char* tag) const
{
#if COLLISION_MARGIN_PATH_GUARD_ENABLED
    float distance_grid = fabsf(offset_distance_grid);
    if (point_manhattan_len(offset_dir) != 1 ||
        point_manhattan_len(approach_dir) != 1 ||
        !axis_steps_are_orthogonal(offset_dir, approach_dir) ||
        distance_grid <= 0.0f) {
        return true;
    }

    int crossed_cells = (int)distance_grid;
    if ((float)crossed_cells < distance_grid) {
        ++crossed_cells;
    }
    for (int step = 1; step <= crossed_cells; ++step) {
        point entry_corner((int8_t)(base_pos.x + offset_dir.x * step - approach_dir.x),
                           (int8_t)(base_pos.y + offset_dir.y * step - approach_dir.y));
        if (collision_margin_cell_blocked(entry_corner, allowed_occupied)) {
            SDBG_LOG("[MARGIN-GUARD] %s clamp entry base=(%d,%d) dir=(%d,%d) approach=(%d,%d) step=%d corner=(%d,%d) blocked\n",
                     tag ? tag : "?",
                     base_pos.x + 1, base_pos.y + 1,
                     offset_dir.x, offset_dir.y,
                     approach_dir.x, approach_dir.y,
                     step,
                     entry_corner.x + 1, entry_corner.y + 1);
            return false;
        }
    }
#else
    (void)base_pos;
    (void)offset_dir;
    (void)offset_distance_grid;
    (void)approach_dir;
    (void)allowed_occupied;
    (void)tag;
#endif
    return true;
}

float SemanticSolver::clamp_observe_margin_for_obstacles(point observe_pos,
                                                         point target_pos,
                                                         float proposed_margin_grid) const
{
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
    // (observe - target) 韫囧懘銆忛拃钘夋躬 1 ???axis step ??? 閸氾箑鍨稉宥嗘Ц鐟欏倸鐧傞崷鐑樻珯閻╁瓨甯撮弨鎹愵攽
    int dr = observe_pos.x - target_pos.x;
    int dc = observe_pos.y - target_pos.y;
    if ((dr == 0 && (dc == 1 || dc == -1)) ||
        (dc == 0 && (dr == 1 || dr == -1))) {
        point past(observe_pos.x + dr, observe_pos.y + dc);

        // 鐡掑﹦鏅?= 瑜版挸顣炬径鍕倞
        if (past.x < 0 || past.x >= rows || past.y < 0 || past.y >= cols) {
            return 0.0f;
        }
        if (is_wall(past.x, past.y)) {
            return 0.0f;
        }
        for (int k = 0; k < box_count; ++k) {
            if (boxes[k].active && boxes[k].pos == past) {
                return 0.0f;
            }
        }
        for (int k = 0; k < bomb_count; ++k) {
            if (bombs[k] == past) {
                return 0.0f;
            }
        }
        // 濞夈劍鍓?(2026-06-04 娣囶喛顓?: target(閻╊喚娈??? 娑撳秶鐣婚梾婊咁暡 ???target 閸︺劎澧块悶鍡楃潣閹傜瑐
        //   閻╃缍嬫禍搴ｂ敄??? 閸欘垯浜掔紒蹇氱箖; 閸欘亝婀?鐟欏倸鐧?target"閺冨爼娓舵穱婵囧瘮
        //   1+the selected observe margin is an observation constraint, not an obstacle rule.
        //   娑撳秵妲?margin 閺傜懓鎮滈惃鍕绾板秶瀹???閵嗗倹顒濋崜宥囨畱 target 瀵邦亞骞嗗鎻掑灩闂???
    }
#endif
    return proposed_margin_grid;
}

// target 鐟欏倸鐧傞崥搴ㄢ偓鈧柌宥嗙墡: 閻椻晝鎮婃担宥囩枂娴犲簼绗傛稉鈧???margin 濞堝鏆€闁偓閸掔増婀???閼奉亞鍔х憴鍌氱檪???
// ???execute_plan_step_by_step 1-element path + 濮濓絽鎮?2鑴砿argin offset,
// ???odom 鐎圭偤妾粔璇插З, 鐠佲晞婧???(observe + margin 鑴?dir) 閻椻晝鎮?= 鐠烘繄顬囨稉瀣╅嚋 target 1+margin grid
// 閸氬酣鈧偓???= 2 鑴?applied_margin (worst case: 娑撳﹣绔存潪顔兼嫲閺堫剝鐤嗙憴鍌氱檪???cell 娴ｅ棙鏌熼崥鎴犳祲???
//
// ??? box(5,5) from (4,5) margin -X ???鏉烇箑鍩?(3.75, 5) 閻椻晝鎮?
//     target(3,5) from (4,5) margin +X ???閼奉亞鍔???(4.25, 5) 閻椻晝鎮?
//     閸氬酣鈧偓 = (4.25, 5) - (3.75, 5) = 0.5 grid = 2 鑴?margin
//
// 娑撹桨绮堟稊鍫滅瑝閸欘亝妲?1鑴砿argin: 娑撳﹣绔???margin 閹跺﹨婧???0.25,閺堫剝鐤?margin ???0.25 娴ｅ棙鏌熼崥鎴犳祲???
//                     閹缍???= 0.5 (2鑴砿argin), 娑撳秵妲?0.25
// GUARD 閹凤妇娈戦弮???safe_margin=0, 閸氬酣鈧偓???0, 鏉烇缚绗夐惂钘夊З
// 閸欘亜顕?target 閻㈢喐鏅????caller ???is_box flag 閸愬啿鐣鹃弰顖氭儊鐠嬪啰鏁?
//
// member function (???static): 鐠嬪啰鏁?execute_plan_step_by_step (private)
bool SemanticSolver::execute_observe_back_up(point observe_pos,
                                             point target_pos,
                                             float applied_margin_grid)
{
    (void)observe_pos;
    (void)target_pos;
    (void)applied_margin_grid;
    return true;
}

bool SemanticSolver::get_push_collision_margin_offset(const SimpleVector<Action>& plan,
                                                       point initial_player,
                                                       int action_index,
                                                       float* row_offset_grid,
                                                       float* col_offset_grid,
                                                       const char** margin_tag) const
{
    if (row_offset_grid == RT_NULL || col_offset_grid == RT_NULL ||
        action_index < 0 || action_index >= plan.size) {
        return false;
    }
    *row_offset_grid = 0.0f;
    *col_offset_grid = 0.0f;
    if (margin_tag != RT_NULL) {
        *margin_tag = "push_normal";
    }

    const Action& action = plan[action_index];
    if (action.type != ActionType::PUSH) {
        return false;
    }

    point push_dir = normalize_axis_step(action.player_to, action.pos);
    if (point_manhattan_len(push_dir) != 1) {
        return false;
    }

    point object_from = pushed_object_from_before_action(plan, initial_player, action_index);
    int box_idx = -1;
    if (action.box_char != '*') {
        for (int k = 0; k < box_count; ++k) {
            if (boxes[k].active && boxes[k].pos == object_from) {
                box_idx = k;
                break;
            }
        }
    }

    bool reaches_completion_target = false;
    if (box_idx >= 0 && push_action_is_last_for_object(plan, initial_player, action_index)) {
        if (game_mode == GAME_MODE_CLASSIC) {
            for (int t = 0; t < target_count; ++t) {
                if (targets[t].pos == action.pos && !classic_target_occupied[t]) {
                    reaches_completion_target = true;
                    break;
                }
            }
        } else {
            reaches_completion_target = box_reached_completion_target(box_idx, action.pos);
        }
    }

    float margin_grid = PUSH_NORMAL_COLLISION_MARGIN_GRID;
    if (reaches_completion_target) {
        margin_grid = PUSH_DELIVER_COLLISION_MARGIN_GRID;
        if (margin_tag != RT_NULL) {
            *margin_tag = "push_deliver";
        }
    }
    if (margin_grid == 0.0f) {
        return false;
    }

    point approach_dir((int8_t)(-push_dir.x), (int8_t)(-push_dir.y));
    *row_offset_grid = (float)approach_dir.x * margin_grid;
    *col_offset_grid = (float)approach_dir.y * margin_grid;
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
    if (analysis.kind != PUSH_REPOSITION_PATH_LATERAL_DETOUR ||
        analysis.compensation_move_index != move_index) {
        return false;
    }
    point step_dir = move_step_dir(plan, analysis.move_begin_index, move_index, analysis.player_before_move);
    point final_dir = move_step_dir(plan, analysis.move_begin_index,
                                    analysis.final_segment_start,
                                    analysis.player_before_move);
    if (point_manhattan_len(step_dir) != 1 ||
        !axis_steps_are_orthogonal(step_dir, final_dir)) {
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
// 闁归潧顑???KEY4 閺夆晜绋???Phase0 闁哄啳顔愮槐婵嬪礂娴ｇ瓔鍟呭ù鐘叉嚇椤╃粯娼璺ㄥ劜???solve() 鐎殿喒鍋撳璺侯嚟濞堟垶鎷呭鍥╂瀭闁哄稄绻濋悰娆撴晬瀹€鍕級闁稿繐绉村﹢顏嗙箔椤戣法顏辨慨婵勫劚婵晜鎷呭鍐枀闂傚啳顕ч、锝夊Υ?
// 閺夆晜鐟???one-shot 闁哄秴娲ょ换鏃堟晬濮濈lve() 婵炴垵鐗愰崹鍌炲触鎼达絿褰岄柛妤勬珪缁斿姊跨拋鍦濞戞挸绉存總鏍传瀹ュ牆娈伴柛鏂诲妽缁侊妇绮欑€ｎ亝瀚查柛姘捣閻㈢粯鎷呭鍛咁參宕ョ仦缁㈠妱/闁哄稄绻濋悰娆撳Υ?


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
            rt_snprintf(buf, buf_size, "缁嬭櫕顥呯€瑰本鍨氶敍灞藉讲缂佈呯敾");
        } else {
            rt_snprintf(buf, buf_size, "visual guard blocked: missing status");
        }
        return;
    }

    if (!status->valid) {
        if (allow_continue && status->can_continue &&
            status->review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
            rt_snprintf(buf, buf_size, "%d segments no new ABS, continue",
                        (int)status->completed_segments);
        } else {
            rt_snprintf(buf, buf_size, "%d visual status invalid, wait",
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
            rt_snprintf(buf, buf_size, "%d濞堢數菙濡偓閺冾渿BS閿涘瞼鐡戦弴瀛樻煀 dr%s dc%s",
                        (int)status->completed_segments,
                        dr_buf,
                        dc_buf);
        } else if (allow_continue) {
            rt_snprintf(buf, buf_size, "%d濞堢數菙濡偓閸欘垳鐢婚崚?d dr%s dc%s",
                        (int)status->completed_segments,
                        (int)status->next_segment_index,
                        dr_buf,
                        dc_buf);
        } else {
            rt_snprintf(buf, buf_size, "%d濞堢數菙濡偓缁備焦顒?dr%s dc%s",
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
            result == MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS ||
            result == MOVE_RESULT_VISUAL_DEGRADED_PASS) ? 1 : 0;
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

/* 前向声明（定义在 semantic_solver_port.cpp 后部）。 */
SimpleVector<Action> optimizePathNodes(const SimpleVector<Action>& rawPath, point start_player);

#if DIAGONAL_MOVE_ENABLED
static const char SAFE_ANY_ANGLE_STOP_AFTER = '\1';

bool SemanticSolver::safe_any_angle_rebuild_move_runs(SimpleVector<Action>& plan,
                                                       point initial_player,
                                                       float final_offset_x,
                                                       float final_offset_y)
{
    struct AnyAngleRouteScore {
        int physical_segments;
        float length_cm;
        int waypoint_count;
        bool valid;
    };
    struct AnyAngleStateLabel {
        AnyAngleRouteScore score;
        int parent_state;
        int origin_frontier;
        int heap_pos;
        uint8_t closed;
    };
    struct AnyAnglePathLink {
        point waypoint;
        int previous_link;
        uint8_t stop_after;
    };
    struct AnyAngleFrontier {
        AnyAngleRouteScore score;
        point incoming_dir;
        int path_tail;
        uint8_t force_new_segment;
    };
    struct AnyAngleGoal {
        AnyAngleRouteScore route_score;
        AnyAngleRouteScore selection_score;
        point outgoing_dir;
        point terminal;
        int state;
        int origin_frontier;
    };

    if (rows <= 0 || rows > SOLVER_REPLAY_MAX_ROWS ||
        cols <= 0 || cols > SOLVER_REPLAY_MAX_COLS) {
        rt_snprintf(last_action_status, sizeof(last_action_status),
                    "Any-angle map size invalid: %dx%d", rows, cols);
        return false;
    }

    const int max_nodes = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS;
    uint8_t* sim_walls = (uint8_t*)solver_malloc((size_t)max_nodes * 2u);
    if (sim_walls == RT_NULL) {
        rt_snprintf(last_action_status, sizeof(last_action_status),
                    "Any-angle wall workspace alloc failed");
        return false;
    }
    uint8_t* sim_objects = sim_walls + max_nodes;

    point sim_boxes[MAX_BOXES];
    bool sim_box_active[MAX_BOXES];
    point sim_bombs[MAX_BOXES];
    int sim_bomb_count = bomb_count;
    point sim_player = initial_player;
    point sim_incoming_dir(0, 0);

    memset(sim_walls, 0, (size_t)max_nodes * 2u);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            sim_walls[r * cols + c] = (grid && grid[r][c] == '#') ? 1u : 0u;
        }
    }
    for (int b = 0; b < MAX_BOXES; ++b) {
        sim_boxes[b] = (b < box_count) ? boxes[b].pos : point(-1, -1);
        sim_box_active[b] = (b < box_count) ? boxes[b].active : false;
        sim_bombs[b] = (b < bomb_count) ? bombs[b] : point(-1, -1);
    }
    auto adjust_object_occupancy = [&](point cell, int delta) {
        if (cell.x < 0 || cell.x >= rows || cell.y < 0 || cell.y >= cols) return;
        uint8_t& count = sim_objects[(int)cell.x * cols + (int)cell.y];
        if (delta > 0) {
            if (count < 255u) ++count;
        } else if (delta < 0 && count > 0u) {
            --count;
        }
    };
    for (int b = 0; b < box_count; ++b) {
        if (sim_box_active[b]) adjust_object_occupancy(sim_boxes[b], 1);
    }
    for (int b = 0; b < sim_bomb_count; ++b) {
        adjust_object_occupancy(sim_bombs[b], 1);
    }

    auto travel_direction = [&](point from, point to) -> point {
        int dr = (int)to.x - (int)from.x;
        int dc = (int)to.y - (int)from.y;
        if (dr == 0 && dc == 0) return point(0, 0);
        int ar = dr < 0 ? -dr : dr;
        int ac = dc < 0 ? -dc : dc;
        int a = ar;
        int b = ac;
        while (b != 0) {
            int rem = a % b;
            a = b;
            b = rem;
        }
        int divisor = a > 0 ? a : 1;
        return point((int8_t)(dr / divisor), (int8_t)(dc / divisor));
    };
    auto same_travel_direction = [&](point lhs, point rhs) -> bool {
        return lhs.x != 0 || lhs.y != 0
             ? (lhs.x == rhs.x && lhs.y == rhs.y)
             : (rhs.x == 0 && rhs.y == 0);
    };
    auto segment_length_cm = [&](point from, point to) -> float {
        float dr = (float)((int)to.x - (int)from.x) * GRID_Y_UNIT;
        float dc = (float)((int)to.y - (int)from.y) * GRID_X_UNIT;
        return sqrtf(dr * dr + dc * dc);
    };
    auto stable_length_key = [&](float length_cm) -> int {
        /* A thousandth of a centimetre is far below the car's control
         * resolution and collapses sqrtf accumulation noise from
         * mathematically identical collinear routes. */
        return (int)(length_cm * 1000.0f + 0.5f);
    };
    auto any_angle_score_better = [&](const AnyAngleRouteScore& lhs,
                                      const AnyAngleRouteScore& rhs) -> bool {
        if (!lhs.valid) return false;
        if (!rhs.valid) return true;
        if (lhs.physical_segments != rhs.physical_segments) {
            return lhs.physical_segments < rhs.physical_segments;
        }
        int lhs_length_key = stable_length_key(lhs.length_cm);
        int rhs_length_key = stable_length_key(rhs.length_cm);
        if (lhs_length_key != rhs_length_key) return lhs_length_key < rhs_length_key;
        if (lhs.waypoint_count != rhs.waypoint_count) {
            return lhs.waypoint_count < rhs.waypoint_count;
        }
        return false;
    };
    auto scores_equal = [&](const AnyAngleRouteScore& lhs,
                            const AnyAngleRouteScore& rhs) -> bool {
        return lhs.valid == rhs.valid &&
               lhs.physical_segments == rhs.physical_segments &&
               stable_length_key(lhs.length_cm) == stable_length_key(rhs.length_cm) &&
               lhs.waypoint_count == rhs.waypoint_count;
    };
    auto extend_physical_score = [&](AnyAngleRouteScore& score,
                                     point incoming_dir,
                                     point outgoing_dir,
                                     bool force_new_segment,
                                     bool count_waypoint) {
        if (outgoing_dir.x == 0 && outgoing_dir.y == 0) return;
        if (force_new_segment ||
            (incoming_dir.x == 0 && incoming_dir.y == 0) ||
            !same_travel_direction(incoming_dir, outgoing_dir)) {
            ++score.physical_segments;
        }
        if (count_waypoint) ++score.waypoint_count;
    };
    auto blocked_cell = [&](point cell) -> bool {
        if (cell.x < 0 || cell.x >= rows || cell.y < 0 || cell.y >= cols) return true;
        if (sim_walls[(int)cell.x * cols + (int)cell.y]) return true;
        return sim_objects[(int)cell.x * cols + (int)cell.y] != 0u;
    };
    auto pending_observation = [&](point cell) -> bool {
        if (game_mode == GAME_MODE_CLASSIC) return false;
        for (int b = 0; b < box_count; ++b) {
            if (sim_box_active[b] && !boxes[b].verified &&
                heuristic(cell, sim_boxes[b]) == 1) {
                return true;
            }
        }
        for (int t = 0; t < target_count; ++t) {
            if (!targets[t].verified && heuristic(cell, targets[t].pos) == 1) {
                return true;
            }
        }
        return false;
    };

    /* Obstacles and the non-rotating car are each one grid wide. Their
     * Minkowski sum is the open square (center-1, center+1) on both axes.
     * Axial travel along a shared boundary remains legal, while a diagonal
     * segment may neither enter the open square nor touch one of its corners
     * at an interior point of the movement. */
    auto segment_intersects_open_expanded_cell = [&](point from, point to,
                                                      point obstacle) -> bool {
        float t_enter = 0.0f;
        float t_exit = 1.0f;
        auto clip_open_axis = [&](float origin, float delta,
                                  float lower, float upper) -> bool {
            if (delta == 0.0f) {
                return origin > lower && origin < upper;
            }
            float a = (lower - origin) / delta;
            float b = (upper - origin) / delta;
            if (a > b) {
                float tmp = a;
                a = b;
                b = tmp;
            }
            if (a > t_enter) t_enter = a;
            if (b < t_exit) t_exit = b;
            return t_enter < t_exit;
        };

        float row0 = (float)from.x;
        float col0 = (float)from.y;
        float drow = (float)((int)to.x - (int)from.x);
        float dcol = (float)((int)to.y - (int)from.y);
        if (!clip_open_axis(row0, drow,
                            (float)obstacle.x - 1.0f,
                            (float)obstacle.x + 1.0f)) return false;
        if (!clip_open_axis(col0, dcol,
                            (float)obstacle.y - 1.0f,
                            (float)obstacle.y + 1.0f)) return false;
        float lo = t_enter > 0.0f ? t_enter : 0.0f;
        float hi = t_exit < 1.0f ? t_exit : 1.0f;
        return lo < hi;
    };
    auto segment_touches_expanded_corner_interior = [&](point from, point to,
                                                         point obstacle) -> bool {
        float drow = (float)((int)to.x - (int)from.x);
        float dcol = (float)((int)to.y - (int)from.y);
        if (drow == 0.0f || dcol == 0.0f) return false;

        float t_enter = 0.0f;
        float t_exit = 1.0f;
        auto clip_closed_axis = [&](float origin, float delta,
                                    float lower, float upper) -> bool {
            float a = (lower - origin) / delta;
            float b = (upper - origin) / delta;
            if (a > b) {
                float tmp = a;
                a = b;
                b = tmp;
            }
            if (a > t_enter) t_enter = a;
            if (b < t_exit) t_exit = b;
            return t_enter <= t_exit;
        };

        if (!clip_closed_axis((float)from.x, drow,
                              (float)obstacle.x - 1.0f,
                              (float)obstacle.x + 1.0f)) return false;
        if (!clip_closed_axis((float)from.y, dcol,
                              (float)obstacle.y - 1.0f,
                              (float)obstacle.y + 1.0f)) return false;
        float lo = t_enter > 0.0f ? t_enter : 0.0f;
        float hi = t_exit < 1.0f ? t_exit : 1.0f;
        if (lo > hi) return false;
        return (lo > 0.0f && lo < 1.0f) ||
               (hi > 0.0f && hi < 1.0f);
    };
    auto segment_intersects_closed_cell = [&](point from, point to,
                                               point cell) -> bool {
        float t_enter = 0.0f;
        float t_exit = 1.0f;
        auto clip_closed_axis = [&](float origin, float delta,
                                    float lower, float upper) -> bool {
            if (delta == 0.0f) return origin >= lower && origin <= upper;
            float a = (lower - origin) / delta;
            float b = (upper - origin) / delta;
            if (a > b) {
                float tmp = a;
                a = b;
                b = tmp;
            }
            if (a > t_enter) t_enter = a;
            if (b < t_exit) t_exit = b;
            return t_enter <= t_exit;
        };
        if (!clip_closed_axis((float)from.x,
                              (float)((int)to.x - (int)from.x),
                              (float)cell.x - 0.5f,
                              (float)cell.x + 0.5f)) return false;
        if (!clip_closed_axis((float)from.y,
                              (float)((int)to.y - (int)from.y),
                              (float)cell.y - 0.5f,
                              (float)cell.y + 0.5f)) return false;
        return t_enter <= 1.0f && t_exit >= 0.0f;
    };
    auto swept_move_segment_clear = [&](point from, point to) -> bool {
        if (blocked_cell(from) || blocked_cell(to)) return false;
        if (from == to) return true;
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                point obstacle((int8_t)r, (int8_t)c);
                if (!blocked_cell(obstacle)) continue;
                if (segment_intersects_open_expanded_cell(from, to, obstacle) ||
                    segment_touches_expanded_corner_interior(from, to, obstacle)) {
                    return false;
                }
            }
        }
        return true;
    };
    auto segment_crosses_pending_observation = [&](point from, point to) -> bool {
        if (game_mode == GAME_MODE_CLASSIC) return false;
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                point cell((int8_t)r, (int8_t)c);
                if (cell == from || cell == to || !pending_observation(cell)) continue;
                if (segment_intersects_closed_cell(from, to, cell)) return true;
            }
        }
        return false;
    };
    auto target_touches_obstacle = [&](point target) -> bool {
        const point dirs[4] = {point(-1, 0), point(0, -1), point(0, 1), point(1, 0)};
        for (int d = 0; d < 4; ++d) {
            point neighbor((int8_t)(target.x + dirs[d].x),
                           (int8_t)(target.y + dirs[d].y));
            if (blocked_cell(neighbor)) return true;
        }
        return false;
    };
    auto build_axial_terminal_candidates = [&](point target,
                                                SimpleVector<point>& candidates) -> bool {
        candidates.clear();
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                point candidate((int8_t)r, (int8_t)c);
                point terminal_dir = travel_direction(candidate, target);
                if (point_manhattan_len(terminal_dir) != 1) continue;
                if (heuristic(candidate, target) != 1 || blocked_cell(candidate)) continue;
                if (!swept_move_segment_clear(candidate, target)) continue;
                int old_size = candidates.size;
                candidates.push_back(candidate);
                if (candidates.size != old_size + 1) return false;
            }
        }
        return !candidates.empty();
    };

    /* A mandatory observation stop fixes position and forces the next motion
     * to start a new physical segment. Keep every arrival direction in the
     * frontier so the complete MOVE run is still optimized globally. */
    auto advance_any_angle_frontier = [&](point from, point target,
                                          const SimpleVector<AnyAngleFrontier>& incoming_frontier,
                                          bool mandatory_boundary,
                                          point continuation_dir,
                                          SimpleVector<AnyAnglePathLink>& path_links,
                                          SimpleVector<AnyAngleFrontier>& outgoing_frontier) -> bool {
        outgoing_frontier.clear();
        if (incoming_frontier.empty()) return false;
        if (from == target) {
            outgoing_frontier = incoming_frontier;
            return outgoing_frontier.size == incoming_frontier.size;
        }

        point* nodes = (point*)solver_malloc(sizeof(point) * (size_t)max_nodes);
        int* node_index = (int*)solver_malloc(sizeof(int) * (size_t)max_nodes);
        if (nodes == RT_NULL || node_index == RT_NULL) {
            if (nodes) solver_free(nodes);
            if (node_index) solver_free(node_index);
            return false;
        }
        for (int n = 0; n < max_nodes; ++n) node_index[n] = -1;
        int node_count = 0;
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                point cell((int8_t)r, (int8_t)c);
                if (blocked_cell(cell)) continue;
                nodes[node_count] = cell;
                node_index[r * cols + c] = node_count++;
            }
        }
        int start_node = (from.x >= 0 && from.x < rows && from.y >= 0 && from.y < cols)
                       ? node_index[(int)from.x * cols + (int)from.y] : -1;
        int target_node = (target.x >= 0 && target.x < rows && target.y >= 0 && target.y < cols)
                        ? node_index[(int)target.x * cols + (int)target.y] : -1;
        if (start_node < 0 || target_node < 0 || node_count <= 0) {
            solver_free(node_index);
            solver_free(nodes);
            return false;
        }

        bool force_axial_terminal = target_touches_obstacle(target);
        SimpleVector<point> terminal_candidates(4);
        if (terminal_candidates.data == RT_NULL ||
            (force_axial_terminal &&
             !build_axial_terminal_candidates(target, terminal_candidates))) {
            solver_free(node_index);
            solver_free(nodes);
            return false;
        }
        auto is_terminal_candidate = [&](point cell) -> bool {
            if (!force_axial_terminal) return cell == target;
            for (int i = 0; i < terminal_candidates.size; ++i) {
                if (terminal_candidates[i] == cell) return true;
            }
            return false;
        };
        auto destination_allowed = [&](point cell) -> bool {
            return !pending_observation(cell) || is_terminal_candidate(cell);
        };

        int state_count = node_count * node_count;
        uint8_t* visible = (uint8_t*)solver_malloc((size_t)state_count);
        AnyAngleStateLabel* labels = (AnyAngleStateLabel*)solver_malloc(
            sizeof(AnyAngleStateLabel) * (size_t)state_count);
        int* heap = (int*)solver_malloc(sizeof(int) * (size_t)state_count);
        if (visible == RT_NULL || labels == RT_NULL || heap == RT_NULL) {
            if (visible) solver_free(visible);
            if (labels) solver_free(labels);
            if (heap) solver_free(heap);
            solver_free(node_index);
            solver_free(nodes);
            return false;
        }

        memset(visible, 0, (size_t)state_count);
        for (int i = 0; i < node_count; ++i) {
            for (int j = i + 1; j < node_count; ++j) {
                bool clear = swept_move_segment_clear(nodes[i], nodes[j]) &&
                             !segment_crosses_pending_observation(nodes[i], nodes[j]);
                if (clear) {
                    visible[i * node_count + j] = 1u;
                    visible[j * node_count + i] = 1u;
                }
            }
        }
        for (int s = 0; s < state_count; ++s) {
            labels[s].score.physical_segments = 0;
            labels[s].score.length_cm = 0.0f;
            labels[s].score.waypoint_count = 0;
            labels[s].score.valid = false;
            labels[s].parent_state = -1;
            labels[s].origin_frontier = -1;
            labels[s].heap_pos = -1;
            labels[s].closed = 0u;
        }

        int heap_size = 0;
        auto heap_state_less = [&](int lhs_state, int rhs_state) -> bool {
            if (any_angle_score_better(labels[lhs_state].score, labels[rhs_state].score)) return true;
            if (any_angle_score_better(labels[rhs_state].score, labels[lhs_state].score)) return false;
            return lhs_state < rhs_state;
        };
        auto heap_swap = [&](int lhs_pos, int rhs_pos) {
            int tmp = heap[lhs_pos];
            heap[lhs_pos] = heap[rhs_pos];
            heap[rhs_pos] = tmp;
            labels[heap[lhs_pos]].heap_pos = lhs_pos;
            labels[heap[rhs_pos]].heap_pos = rhs_pos;
        };
        auto heap_sift_up = [&](int pos) {
            while (pos > 0) {
                int parent = (pos - 1) / 2;
                if (!heap_state_less(heap[pos], heap[parent])) break;
                heap_swap(pos, parent);
                pos = parent;
            }
        };
        auto heap_sift_down = [&](int pos) {
            while (true) {
                int left = pos * 2 + 1;
                int right = left + 1;
                int smallest = pos;
                if (left < heap_size && heap_state_less(heap[left], heap[smallest])) smallest = left;
                if (right < heap_size && heap_state_less(heap[right], heap[smallest])) smallest = right;
                if (smallest == pos) break;
                heap_swap(pos, smallest);
                pos = smallest;
            }
        };
        auto heap_update = [&](int state) -> bool {
            int pos = labels[state].heap_pos;
            if (pos < 0) {
                if (heap_size >= state_count) return false;
                pos = heap_size++;
                heap[pos] = state;
                labels[state].heap_pos = pos;
            }
            heap_sift_up(pos);
            return true;
        };
        auto heap_pop = [&]() -> int {
            if (heap_size <= 0) return -1;
            int result = heap[0];
            labels[result].heap_pos = -1;
            --heap_size;
            if (heap_size > 0) {
                heap[0] = heap[heap_size];
                labels[heap[0]].heap_pos = 0;
                heap_sift_down(0);
            }
            return result;
        };

        bool workspace_ok = true;
        for (int v = 0; v < node_count; ++v) {
            if (v == start_node || !visible[start_node * node_count + v] ||
                !destination_allowed(nodes[v])) continue;
            int state = start_node * node_count + v;
            point edge_dir = travel_direction(from, nodes[v]);
            for (int f = 0; f < incoming_frontier.size; ++f) {
                AnyAngleRouteScore score = incoming_frontier[f].score;
                extend_physical_score(score,
                                      incoming_frontier[f].incoming_dir,
                                      edge_dir,
                                      incoming_frontier[f].force_new_segment != 0u,
                                      true);
                score.length_cm += segment_length_cm(from, nodes[v]);
                score.valid = true;
                bool choose = any_angle_score_better(score, labels[state].score);
                if (!choose && scores_equal(score, labels[state].score)) {
                    choose = labels[state].origin_frontier < 0 ||
                             f < labels[state].origin_frontier;
                }
                if (!choose) continue;
                labels[state].score = score;
                labels[state].parent_state = -1;
                labels[state].origin_frontier = f;
                if (!heap_update(state)) {
                    workspace_ok = false;
                    break;
                }
            }
            if (!workspace_ok) break;
        }

        AnyAngleGoal* goals = (AnyAngleGoal*)solver_malloc(
            sizeof(AnyAngleGoal) * (size_t)max_nodes);
        int goal_count = 0;
        if (goals == RT_NULL) workspace_ok = false;
        auto consider_goal = [&](int state, point terminal, int direct_origin) {
            if (!workspace_ok) return;
            AnyAngleRouteScore score;
            point last_dir(0, 0);
            int origin_frontier = direct_origin;
            if (state >= 0) {
                score = labels[state].score;
                int u = state / node_count;
                int v = state % node_count;
                last_dir = travel_direction(nodes[u], nodes[v]);
                origin_frontier = labels[state].origin_frontier;
            } else {
                if (origin_frontier < 0 || origin_frontier >= incoming_frontier.size) return;
                score = incoming_frontier[origin_frontier].score;
                last_dir = incoming_frontier[origin_frontier].incoming_dir;
            }
            if (force_axial_terminal) {
                point terminal_dir = travel_direction(terminal, target);
                if (point_manhattan_len(terminal_dir) != 1) return;
                bool terminal_starts_new_segment = terminal != from;
                if (state < 0 && terminal == from) {
                    terminal_starts_new_segment =
                        incoming_frontier[origin_frontier].force_new_segment != 0u;
                }
                extend_physical_score(score,
                                      last_dir,
                                      terminal_dir,
                                      terminal_starts_new_segment,
                                      true);
                score.length_cm += segment_length_cm(terminal, target);
                last_dir = terminal_dir;
            }
            if (origin_frontier < 0 || (last_dir.x == 0 && last_dir.y == 0)) return;

            AnyAngleRouteScore selection_score = score;
            if (!mandatory_boundary &&
                (continuation_dir.x != 0 || continuation_dir.y != 0)) {
                extend_physical_score(selection_score, last_dir, continuation_dir, false, false);
            }

            int goal_index = -1;
            for (int g = 0; g < goal_count; ++g) {
                if (same_travel_direction(goals[g].outgoing_dir, last_dir)) {
                    goal_index = g;
                    break;
                }
            }
            if (goal_index < 0) {
                if (goal_count >= max_nodes) {
                    workspace_ok = false;
                    return;
                }
                goal_index = goal_count++;
                goals[goal_index].selection_score.valid = false;
            }
            bool choose = any_angle_score_better(selection_score,
                                                 goals[goal_index].selection_score);
            if (!choose && scores_equal(selection_score,
                                        goals[goal_index].selection_score)) {
                choose = point_row_major_less(terminal, goals[goal_index].terminal) ||
                         (terminal == goals[goal_index].terminal &&
                          (state < goals[goal_index].state ||
                           (state == goals[goal_index].state &&
                            origin_frontier < goals[goal_index].origin_frontier)));
            }
            if (choose) {
                goals[goal_index].route_score = score;
                goals[goal_index].selection_score = selection_score;
                goals[goal_index].outgoing_dir = last_dir;
                goals[goal_index].terminal = terminal;
                goals[goal_index].state = state;
                goals[goal_index].origin_frontier = origin_frontier;
            }
        };

        if (workspace_ok && force_axial_terminal) {
            for (int t = 0; t < terminal_candidates.size; ++t) {
                if (terminal_candidates[t] != from) continue;
                for (int f = 0; f < incoming_frontier.size; ++f) {
                    consider_goal(-1, from, f);
                }
            }
        }

        while (workspace_ok && heap_size > 0) {
            int state = heap_pop();
            if (state < 0 || labels[state].closed) continue;
            labels[state].closed = 1u;
            int u = state / node_count;
            int v = state % node_count;
            if (is_terminal_candidate(nodes[v])) consider_goal(state, nodes[v], -1);

            point incoming_edge_dir = travel_direction(nodes[u], nodes[v]);
            for (int w = 0; w < node_count; ++w) {
                if (w == u || w == v || !visible[v * node_count + w] ||
                    !destination_allowed(nodes[w])) continue;
                int next_state = v * node_count + w;
                if (labels[next_state].closed) continue;
                point outgoing_edge_dir = travel_direction(nodes[v], nodes[w]);
                AnyAngleRouteScore candidate = labels[state].score;
                bool same_direction =
                    same_travel_direction(incoming_edge_dir, outgoing_edge_dir);
                bool same_direction_restart =
                    same_direction && !visible[u * node_count + w];
                extend_physical_score(candidate,
                                      incoming_edge_dir,
                                      outgoing_edge_dir,
                                      same_direction_restart,
                                      true);
                candidate.length_cm += segment_length_cm(nodes[v], nodes[w]);
                candidate.valid = true;
                if (any_angle_score_better(candidate, labels[next_state].score)) {
                    labels[next_state].score = candidate;
                    labels[next_state].parent_state = state;
                    labels[next_state].origin_frontier = labels[state].origin_frontier;
                    if (!heap_update(next_state)) {
                        workspace_ok = false;
                        break;
                    }
                }
            }
        }

        bool route_ok = workspace_ok && goal_count > 0;
        int selected_goal = -1;
        if (route_ok && !mandatory_boundary) {
            for (int g = 0; g < goal_count; ++g) {
                if (selected_goal < 0 ||
                    any_angle_score_better(goals[g].selection_score,
                                           goals[selected_goal].selection_score) ||
                    (scores_equal(goals[g].selection_score,
                                  goals[selected_goal].selection_score) &&
                     (point_row_major_less(goals[g].terminal, goals[selected_goal].terminal) ||
                      (goals[g].terminal == goals[selected_goal].terminal &&
                       goals[g].state < goals[selected_goal].state)))) {
                    selected_goal = g;
                }
            }
        }

        for (int g = 0; route_ok && g < goal_count; ++g) {
            if (selected_goal >= 0 && g != selected_goal) continue;
            const AnyAngleGoal& goal = goals[g];
            SimpleVector<int> reverse_states;
            SimpleVector<point> interval_waypoints;
            SimpleVector<uint8_t> interval_stop_after;
            if (reverse_states.data == RT_NULL ||
                interval_waypoints.data == RT_NULL ||
                interval_stop_after.data == RT_NULL) {
                route_ok = false;
                break;
            }
            int state = goal.state;
            while (state >= 0) {
                int old_size = reverse_states.size;
                reverse_states.push_back(state);
                if (reverse_states.size != old_size + 1) {
                    route_ok = false;
                    break;
                }
                state = labels[state].parent_state;
            }
            for (int k = reverse_states.size - 1; route_ok && k >= 0; --k) {
                int current_state = reverse_states[k];
                int old_size = interval_waypoints.size;
                interval_waypoints.push_back(nodes[current_state % node_count]);
                interval_stop_after.push_back(0u);
                if (interval_waypoints.size != old_size + 1 ||
                    interval_stop_after.size != old_size + 1) {
                    route_ok = false;
                    break;
                }
                if (k > 0) {
                    int next_state = reverse_states[k - 1];
                    int u = current_state / node_count;
                    int v = current_state % node_count;
                    int next_u = next_state / node_count;
                    int w = next_state % node_count;
                    point incoming_dir = travel_direction(nodes[u], nodes[v]);
                    point outgoing_dir = travel_direction(nodes[next_u], nodes[w]);
                    if (next_u == v &&
                        same_travel_direction(incoming_dir, outgoing_dir) &&
                        !visible[u * node_count + w]) {
                        interval_stop_after[old_size] = 1u;
                    }
                }
            }
            if (!route_ok) break;
            if (force_axial_terminal) {
                if ((interval_waypoints.empty() ||
                     interval_waypoints[interval_waypoints.size - 1] != goal.terminal) &&
                    goal.terminal != from) {
                    route_ok = false;
                    break;
                }
                int old_size = interval_waypoints.size;
                interval_waypoints.push_back(target);
                interval_stop_after.push_back(0u);
                if (interval_waypoints.size != old_size + 1 ||
                    interval_stop_after.size != old_size + 1) {
                    route_ok = false;
                    break;
                }
            }

            int path_tail = incoming_frontier[goal.origin_frontier].path_tail;
            for (int w = 0; w < interval_waypoints.size; ++w) {
                AnyAnglePathLink link;
                link.waypoint = interval_waypoints[w];
                link.previous_link = path_tail;
                link.stop_after = interval_stop_after[w];
                if (force_axial_terminal && goal.terminal != from &&
                    link.waypoint == goal.terminal) {
                    link.stop_after = 1u;
                }
                if (mandatory_boundary && link.waypoint == target) {
                    link.stop_after = 1u;
                }
                int old_size = path_links.size;
                path_links.push_back(link);
                if (path_links.size != old_size + 1) {
                    route_ok = false;
                    break;
                }
                path_tail = old_size;
            }
            if (!route_ok) break;

            AnyAngleFrontier candidate;
            candidate.score = goal.route_score;
            candidate.incoming_dir = goal.outgoing_dir;
            candidate.path_tail = path_tail;
            candidate.force_new_segment = mandatory_boundary ? 1u : 0u;
            int old_size = outgoing_frontier.size;
            outgoing_frontier.push_back(candidate);
            if (outgoing_frontier.size != old_size + 1) route_ok = false;
        }

        if (goals) solver_free(goals);
        solver_free(heap);
        solver_free(labels);
        solver_free(visible);
        solver_free(node_index);
        solver_free(nodes);
        return route_ok && !outgoing_frontier.empty();
    };

    SimpleVector<Action> rebuilt(plan.size > 0 ? plan.size : 16);
    if (rebuilt.data == RT_NULL) {
        solver_free(sim_walls);
        return false;
    }
    auto append_move_to = [&](point target, bool stop_after) -> bool {
        Action move;
        move.type = ActionType::MOVE;
        move.pos = target;
        move.box_char = stop_after ? SAFE_ANY_ANGLE_STOP_AFTER : 0;
        move.player_to = target;
        int old_size = rebuilt.size;
        rebuilt.push_back(move);
        return rebuilt.size == old_size + 1;
    };
    auto append_action = [&](const Action& action) -> bool {
        int old_size = rebuilt.size;
        rebuilt.push_back(action);
        return rebuilt.size == old_size + 1;
    };
    auto append_compressed_path = [&](const SimpleVector<int>& reverse_links,
                                      const SimpleVector<AnyAnglePathLink>& path_links,
                                      point from) -> bool {
        point emitted_from = from;
        int reverse_pos = reverse_links.size - 1;
        while (reverse_pos >= 0) {
            int selected_pos = reverse_pos;
            while (selected_pos > 0) {
                int current_link = reverse_links[selected_pos];
                int next_link = reverse_links[selected_pos - 1];
                if (path_links[current_link].stop_after != 0u) break;

                point current_waypoint = path_links[current_link].waypoint;
                point next_waypoint = path_links[next_link].waypoint;
                point prefix_dir = travel_direction(emitted_from, current_waypoint);
                point suffix_dir = travel_direction(current_waypoint, next_waypoint);
                bool merged_segment_safe =
                    swept_move_segment_clear(emitted_from, next_waypoint) &&
                    !segment_crosses_pending_observation(emitted_from, next_waypoint);
                if (!same_travel_direction(prefix_dir, suffix_dir) ||
                    !merged_segment_safe) {
                    break;
                }
                --selected_pos;
            }

            const AnyAnglePathLink& selected =
                path_links[reverse_links[selected_pos]];
            if (!append_move_to(selected.waypoint, selected.stop_after != 0u)) {
                return false;
            }
            emitted_from = selected.waypoint;
            reverse_pos = selected_pos - 1;
        }
        return true;
    };
    auto original_run_is_swept_safe = [&](int begin, int end, point from) -> bool {
        point cursor = from;
        for (int k = begin; k < end; ++k) {
            if (!swept_move_segment_clear(cursor, plan[k].pos)) return false;
            cursor = plan[k].pos;
        }
        return true;
    };
    auto append_original_run = [&](int begin, int end, point from) -> bool {
        point cursor = from;
        for (int k = begin; k < end; ++k) {
            if (!append_action(plan[k])) return false;
            point dir = travel_direction(cursor, plan[k].pos);
            if (dir.x != 0 || dir.y != 0) sim_incoming_dir = dir;
            cursor = plan[k].pos;
        }
        return true;
    };
    auto update_pushed_box = [&](const Action& action, point object_from) -> int {
        for (int b = 0; b < box_count; ++b) {
            if (sim_box_active[b] && sim_boxes[b] == object_from) {
                adjust_object_occupancy(sim_boxes[b], -1);
                sim_boxes[b] = action.pos;
                adjust_object_occupancy(sim_boxes[b], 1);
                return b;
            }
        }
        for (int b = 0; b < box_count; ++b) {
            if (sim_box_active[b] && sim_boxes[b] == action.player_to) {
                adjust_object_occupancy(sim_boxes[b], -1);
                sim_boxes[b] = action.pos;
                adjust_object_occupancy(sim_boxes[b], 1);
                return b;
            }
        }
        return -1;
    };
    auto update_pushed_bomb = [&](const Action& action, point object_from) {
        for (int b = 0; b < sim_bomb_count; ++b) {
            if (sim_bombs[b] == object_from) {
                adjust_object_occupancy(sim_bombs[b], -1);
                sim_bombs[b] = action.pos;
                adjust_object_occupancy(sim_bombs[b], 1);
                return;
            }
        }
        int nearest_bomb = -1;
        int nearest_distance = 2;
        for (int b = 0; b < sim_bomb_count; ++b) {
            int distance = heuristic(sim_bombs[b], object_from);
            if (distance > 0 && distance < nearest_distance) {
                nearest_distance = distance;
                nearest_bomb = b;
            }
        }
        if (nearest_bomb >= 0) {
            adjust_object_occupancy(sim_bombs[nearest_bomb], -1);
            sim_bombs[nearest_bomb] = action.pos;
            adjust_object_occupancy(sim_bombs[nearest_bomb], 1);
        }
    };
    auto remove_exploded_bomb = [&](point center) {
        for (int b = 0; b < sim_bomb_count; ++b) {
            if (sim_bombs[b] == center || heuristic(sim_bombs[b], center) <= 1) {
                adjust_object_occupancy(sim_bombs[b], -1);
                if (b < sim_bomb_count - 1) sim_bombs[b] = sim_bombs[sim_bomb_count - 1];
                --sim_bomb_count;
                return;
            }
        }
    };
    auto apply_simulated_blast = [&](point center) {
        for (int dr = -BOMB_BLAST_RADIUS; dr <= BOMB_BLAST_RADIUS; ++dr) {
            for (int dc = -BOMB_BLAST_RADIUS; dc <= BOMB_BLAST_RADIUS; ++dc) {
                int r = (int)center.x + dr;
                int c = (int)center.y + dc;
                if (r <= 0 || r >= rows - 1 || c <= 0 || c >= cols - 1) continue;
                if (!sim_walls[r * cols + c]) continue;
                if (sim_player.x == r && sim_player.y == c) continue;
                bool occupied = false;
                for (int b = 0; b < box_count; ++b) {
                    if (sim_box_active[b] && sim_boxes[b].x == r && sim_boxes[b].y == c) {
                        occupied = true;
                        break;
                    }
                }
                if (!occupied) sim_walls[r * cols + c] = 0u;
            }
        }
    };

    bool ok = true;
    int i = 0;
    while (ok && i < plan.size) {
        if (plan[i].type == ActionType::MOVE) {
            int run_begin = i;
            int run_end = i;
            point run_target = sim_player;
            while (run_end < plan.size && plan[run_end].type == ActionType::MOVE) {
                run_target = plan[run_end].pos;
                ++run_end;
            }

            bool protected_run = ((final_offset_x != 0.0f || final_offset_y != 0.0f) &&
                                  run_end == plan.size);
            for (int k = run_begin; !protected_run && k < run_end; ++k) {
                float row_offset = 0.0f;
                float col_offset = 0.0f;
                PushRepositionPathAnalysis analysis = {};
                if (get_move_reposition_margin_offset(plan, initial_player, k,
                                                      &row_offset, &col_offset,
                                                      &analysis)) {
                    protected_run = true;
                }
            }

            if (protected_run) {
                ok = original_run_is_swept_safe(run_begin, run_end, sim_player) &&
                     append_original_run(run_begin, run_end, sim_player);
            } else {
                SimpleVector<point> required_stops;
                if (required_stops.data == RT_NULL) {
                    ok = false;
                } else {
                    point cursor = sim_player;
                    for (int k = run_begin; ok && k < run_end; ++k) {
                        point endpoint = plan[k].pos;
                        int dr = (int)endpoint.x - (int)cursor.x;
                        int dc = (int)endpoint.y - (int)cursor.y;
                        if (dr == 0 || dc == 0) {
                            int steps = solver_fast_abs(dr) + solver_fast_abs(dc);
                            point step((int8_t)(dr > 0 ? 1 : (dr < 0 ? -1 : 0)),
                                       (int8_t)(dc > 0 ? 1 : (dc < 0 ? -1 : 0)));
                            point p = cursor;
                            for (int s = 0; s < steps; ++s) {
                                p.x = (int8_t)(p.x + step.x);
                                p.y = (int8_t)(p.y + step.y);
                                if (p != run_target && pending_observation(p) &&
                                    (required_stops.empty() || required_stops[required_stops.size - 1] != p)) {
                                    int old_size = required_stops.size;
                                    required_stops.push_back(p);
                                    if (required_stops.size != old_size + 1) {
                                        ok = false;
                                        break;
                                    }
                                }
                            }
                        } else if (endpoint != run_target && pending_observation(endpoint)) {
                            int old_size = required_stops.size;
                            required_stops.push_back(endpoint);
                            if (required_stops.size != old_size + 1) ok = false;
                        }
                        cursor = endpoint;
                    }
                    if (ok && (required_stops.empty() ||
                               required_stops[required_stops.size - 1] != run_target)) {
                        int old_size = required_stops.size;
                        required_stops.push_back(run_target);
                        if (required_stops.size != old_size + 1) ok = false;
                    }

                    SimpleVector<AnyAnglePathLink> path_links(
                        plan.size > 0 ? plan.size * 2 : 16);
                    SimpleVector<AnyAngleFrontier> frontier(max_nodes);
                    if (path_links.data == RT_NULL || frontier.data == RT_NULL) {
                        ok = false;
                    }
                    AnyAngleFrontier initial_frontier;
                    initial_frontier.score.physical_segments = 0;
                    initial_frontier.score.length_cm = 0.0f;
                    initial_frontier.score.waypoint_count = 0;
                    initial_frontier.score.valid = true;
                    initial_frontier.incoming_dir = sim_incoming_dir;
                    initial_frontier.path_tail = -1;
                    initial_frontier.force_new_segment =
                        pending_observation(sim_player) ? 1u : 0u;
                    if (ok) {
                        int old_size = frontier.size;
                        frontier.push_back(initial_frontier);
                        if (frontier.size != old_size + 1) ok = false;
                    }
                    point interval_start = sim_player;
                    point continuation_dir(0, 0);
                    if (run_end < plan.size &&
                        plan[run_end].type == ActionType::PUSH &&
                        !pending_observation(run_target)) {
                        continuation_dir = travel_direction(run_target,
                                                            plan[run_end].player_to);
                        if (point_manhattan_len(continuation_dir) != 1) {
                            continuation_dir = point(0, 0);
                        }
                    }
                    for (int s = 0; ok && s < required_stops.size; ++s) {
                        SimpleVector<AnyAngleFrontier> next_frontier(max_nodes);
                        bool mandatory_boundary = s + 1 < required_stops.size;
                        point interval_continuation = mandatory_boundary
                                                    ? point(0, 0)
                                                    : continuation_dir;
                        if (next_frontier.data == RT_NULL ||
                            !advance_any_angle_frontier(interval_start,
                                                        required_stops[s],
                                                        frontier,
                                                        mandatory_boundary,
                                                        interval_continuation,
                                                        path_links,
                                                        next_frontier)) {
                            ok = false;
                            break;
                        }
                        frontier = next_frontier;
                        if (frontier.size != next_frontier.size) ok = false;
                        interval_start = required_stops[s];
                    }
                    if (ok && frontier.size != 1) ok = false;
                    if (ok) {
                        SimpleVector<int> reverse_links;
                        if (reverse_links.data == RT_NULL) {
                            ok = false;
                        } else {
                            int link_index = frontier[0].path_tail;
                            while (ok && link_index >= 0) {
                                int old_size = reverse_links.size;
                                reverse_links.push_back(link_index);
                                if (reverse_links.size != old_size + 1) {
                                    ok = false;
                                    break;
                                }
                                link_index = path_links[link_index].previous_link;
                            }
                            if (ok) {
                                ok = append_compressed_path(reverse_links,
                                                            path_links,
                                                            sim_player);
                            }
                        }
                        if (ok) sim_incoming_dir = frontier[0].incoming_dir;
                    } else if (required_stops.size == 1 &&
                               !target_touches_obstacle(run_target) &&
                               original_run_is_swept_safe(run_begin, run_end, sim_player)) {
                        /* A plain run with no mandatory boundary may fall back
                         * after the same sweep check. Observation stops and
                         * obstacle-adjacent terminals must fail closed. */
                        ok = append_original_run(run_begin, run_end, sim_player);
                    }
                }
            }
            sim_player = run_target;
            i = run_end;
            continue;
        }

        Action action = plan[i];
        ok = append_action(action);
        if (!ok) break;
        if (action.type == ActionType::PUSH) {
            point before_push = sim_player;
            point push_dir = normalize_axis_step(sim_player, action.player_to);
            point object_from((int8_t)(sim_player.x + push_dir.x),
                              (int8_t)(sim_player.y + push_dir.y));
            point motion_dir = travel_direction(before_push, action.player_to);
            if (motion_dir.x != 0 || motion_dir.y != 0) sim_incoming_dir = motion_dir;
            int box_idx = -1;
            if (action.box_char == '*') {
                update_pushed_bomb(action, object_from);
            } else {
                box_idx = update_pushed_box(action, object_from);
                if (box_idx < 0) {
                    rt_snprintf(last_action_status, sizeof(last_action_status),
                                "Push object missing at (%d,%d)",
                                object_from.x + 1, object_from.y + 1);
                    ok = false;
                    break;
                }
                if (box_reached_completion_target(box_idx, action.pos)) {
                    bool pushed_again = false;
                    for (int j = i + 1; j < plan.size; ++j) {
                        if (plan[j].type != ActionType::PUSH) continue;
                        point next_player_before =
                            player_position_before_action(plan, initial_player, j);
                        point next_push_dir =
                            normalize_axis_step(plan[j].player_to, plan[j].pos);
                        point next_object_from(
                            (int8_t)(next_player_before.x + next_push_dir.x),
                            (int8_t)(next_player_before.y + next_push_dir.y));
                        if (next_object_from == action.pos) {
                            pushed_again = true;
                            break;
                        }
                    }
                    if (!pushed_again) {
                        adjust_object_occupancy(sim_boxes[box_idx], -1);
                        sim_box_active[box_idx] = false;
                    }
                }
            }
            sim_player = action.player_to;
        } else if (action.type == ActionType::EXPLODE) {
            point motion_dir = travel_direction(sim_player, action.player_to);
            if (motion_dir.x != 0 || motion_dir.y != 0) sim_incoming_dir = motion_dir;
            sim_player = action.player_to;
            apply_simulated_blast(action.pos);
            remove_exploded_bomb(action.pos);
        }
        ++i;
    }

    if (ok) plan = rebuilt;
    solver_free(sim_walls);
    return ok;
}
#endif

bool SemanticSolver::execute_collision_margin_recenter(point center_pos,
                                                       point recenter_dir,
                                                       const char* tag)
{
    if (dry_run) {
        return true;
    }

    MoveResult move_result = MOVE_RESULT_ABORTED;
    float target_row = (float)(center_pos.x + 1);
    float target_col = (float)(center_pos.y + 1);

    SDBG_LOG("[MARGIN-RECENTER] %s center=(%d,%d)\n",
             tag ? tag : "?",
             center_pos.x + 1, center_pos.y + 1);

    if (point_manhattan_len(recenter_dir) == 1) {
        motion_set_segment_profile(recenter_dir.x, recenter_dir.y,
                                   VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE);
    }

    if (!semantic_execute_visual_guided_float(target_row,
                                              target_col,
                                              0u,
                                              &move_result)) {
        motion_clear_segment_profile();
        move_clear_segment_preview();
        return false;
    }
    if (!semantic_move_result_allows_progress(move_result)) {
        solver_log("Margin recenter failed: %s center=(%d,%d)",
                   move_result_name(move_result),
                   center_pos.x + 1,
                   center_pos.y + 1);
        set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
        motion_clear_segment_profile();
        move_clear_segment_preview();
        return false;
    }

    motion_clear_segment_profile();
    move_clear_segment_preview();
    return true;
}

void SemanticSolver::clear_pending_collision_margin_recenter()
{
    pending_margin_recenter_valid = false;
    pending_margin_recenter_merge_armed = false;
    pending_margin_recenter_flush_failed = false;
    pending_margin_recenter_center = point(-1, -1);
    pending_margin_recenter_dir = point(0, 0);
    pending_margin_recenter_tag = 0;
}

bool SemanticSolver::defer_collision_margin_recenter(point center_pos,
                                                     point recenter_dir,
                                                     const char* tag)
{
    if (dry_run || point_manhattan_len(recenter_dir) != 1) {
        return true;
    }
    if (pending_margin_recenter_valid) {
        if (pending_margin_recenter_center == center_pos &&
            pending_margin_recenter_dir == recenter_dir) {
            SDBG_LOG("[MARGIN-RECENTER] keep pending old=%s new=%s center=(%d,%d) dir=(%d,%d)\n",
                     pending_margin_recenter_tag ? pending_margin_recenter_tag : "?",
                     tag ? tag : "?",
                     center_pos.x + 1,
                     center_pos.y + 1,
                     recenter_dir.x,
                     recenter_dir.y);
            return true;
        }
        SDBG_LOG("[MARGIN-RECENTER] flush-before-replace old=%s center=(%d,%d) new=%s center=(%d,%d)\n",
                 pending_margin_recenter_tag ? pending_margin_recenter_tag : "?",
                 pending_margin_recenter_center.x + 1,
                 pending_margin_recenter_center.y + 1,
                 tag ? tag : "?",
                 center_pos.x + 1,
                 center_pos.y + 1);
        if (!flush_pending_collision_margin_recenter("replace_pending")) {
            return false;
        }
    }

    pending_margin_recenter_valid = true;
    pending_margin_recenter_merge_armed = false;
    pending_margin_recenter_flush_failed = false;
    pending_margin_recenter_center = center_pos;
    pending_margin_recenter_dir = recenter_dir;
    pending_margin_recenter_tag = tag;
    SDBG_LOG("[MARGIN-RECENTER] defer %s center=(%d,%d) dir=(%d,%d)\n",
             tag ? tag : "?",
             center_pos.x + 1,
             center_pos.y + 1,
             recenter_dir.x,
             recenter_dir.y);
    return true;
}

bool SemanticSolver::flush_pending_collision_margin_recenter(const char* reason)
{
    if (!pending_margin_recenter_valid) {
        pending_margin_recenter_merge_armed = false;
        return true;
    }

    pending_margin_recenter_merge_armed = false;
    point center = pending_margin_recenter_center;
    point dir = pending_margin_recenter_dir;
    const char* tag = pending_margin_recenter_tag;

    SDBG_LOG("[MARGIN-RECENTER] flush %s reason=%s center=(%d,%d) dir=(%d,%d)\n",
             tag ? tag : "?",
             reason ? reason : "?",
             center.x + 1,
             center.y + 1,
             dir.x,
             dir.y);
    if (!execute_collision_margin_recenter(center, dir, tag)) {
        pending_margin_recenter_flush_failed = true;
        SDBG_LOG("[MARGIN-RECENTER] retain pending after failed flush %s center=(%d,%d)\n",
                 tag ? tag : "?",
                 center.x + 1,
                 center.y + 1);
        return false;
    }

    clear_pending_collision_margin_recenter();
    return true;
}

bool SemanticSolver::consume_pending_collision_margin_recenter_for_absolute_return(const char* reason)
{
    if (!pending_margin_recenter_valid) {
        pending_margin_recenter_merge_armed = false;
        return true;
    }
    if (pending_margin_recenter_flush_failed) {
        SDBG_LOG("[MARGIN-RECENTER] refuse absorb after failed flush %s reason=%s center=(%d,%d)\n",
                 pending_margin_recenter_tag ? pending_margin_recenter_tag : "?",
                 reason ? reason : "?",
                 pending_margin_recenter_center.x + 1,
                 pending_margin_recenter_center.y + 1);
        return false;
    }

    SDBG_LOG("[MARGIN-RECENTER] absorb into absolute return %s reason=%s center=(%d,%d) dir=(%d,%d)\n",
             pending_margin_recenter_tag ? pending_margin_recenter_tag : "?",
             reason ? reason : "?",
             pending_margin_recenter_center.x + 1,
             pending_margin_recenter_center.y + 1,
             pending_margin_recenter_dir.x,
             pending_margin_recenter_dir.y);
    clear_pending_collision_margin_recenter();
    return true;
}

bool SemanticSolver::prepare_pending_collision_margin_recenter_for_plan(const SimpleVector<Action>& plan,
                                                                        int start_index,
                                                                        float final_offset_x,
                                                                        float final_offset_y,
                                                                        const char* reason)
{
    if (!pending_margin_recenter_valid) {
        pending_margin_recenter_merge_armed = false;
        return true;
    }

    point next_dir = first_plan_motion_dir_for_pending_recenter(plan,
                                                                start_index,
                                                                player,
                                                                final_offset_x,
                                                                final_offset_y);
    if (pending_margin_recenter_center == player &&
        point_manhattan_len(next_dir) == 1 &&
        next_dir == pending_margin_recenter_dir) {
        pending_margin_recenter_merge_armed = true;
        SDBG_LOG("[MARGIN-RECENTER] arm-merge %s reason=%s center=(%d,%d) dir=(%d,%d)\n",
                 pending_margin_recenter_tag ? pending_margin_recenter_tag : "?",
                 reason ? reason : "?",
                 pending_margin_recenter_center.x + 1,
                 pending_margin_recenter_center.y + 1,
                 pending_margin_recenter_dir.x,
                 pending_margin_recenter_dir.y);
        return true;
    }

    pending_margin_recenter_merge_armed = false;
    return flush_pending_collision_margin_recenter(reason);
}

void SemanticSolver::commit_pending_collision_margin_recenter_merge(const char* reason)
{
    if (!pending_margin_recenter_valid || !pending_margin_recenter_merge_armed) {
        return;
    }

    SDBG_LOG("[MARGIN-RECENTER] commit-merge %s reason=%s center=(%d,%d) dir=(%d,%d)\n",
             pending_margin_recenter_tag ? pending_margin_recenter_tag : "?",
             reason ? reason : "?",
             pending_margin_recenter_center.x + 1,
             pending_margin_recenter_center.y + 1,
             pending_margin_recenter_dir.x,
             pending_margin_recenter_dir.y);
    clear_pending_collision_margin_recenter();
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stable continue to seg%d target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, may continue to seg%d, no fresh ABS target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stable offset too large, deny seg%d target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, no fresh ABS, manual takeover target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stale ABS, press KEY3/KEY4 recheck/continue target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stale ABS, press KEY3/KEY4 recheck/continue target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stable continue to seg%d target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, may continue to seg%d, no fresh ABS target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stale ABS, press KEY3/KEY4 recheck/continue target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] %d segment done, stale ABS, press KEY3/KEY4 recheck/continue target=(%d,%d) seq=%u->%u\n",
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
    global_valid = visual_global_debug_get_status(&abs_rx_seq, &abs_applied_seq, &abs_age_ms);

    SDBG_LOG("[SOLVER-START-DIAG] tag=%s mode=%s map@_g1=(%d,%d) solver_cur_g1=(%d,%d) "
               "cur_cm=(%.1f,%.1f) angle=%.1f pose_valid=%d pose_cm=(%.1f,%.1f,%.1f) pose_g1=(%d,%d) "
               "abs_raw=(%.2f,%.2f) derived_grid_g1=(%d,%d) raw_seq=%u raw_age=%u "
               "global_valid=%d rx=%u ap=%u g_age=%u\n",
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
               (unsigned int)openmv_abs_update_seq,
               (openmv_abs_update_tick_ms > 0u && rt_tick_get() >= openmv_abs_update_tick_ms)
                   ? (unsigned int)(rt_tick_get() - openmv_abs_update_tick_ms)
                   : 0u,
               global_valid ? 1 : 0,
               (unsigned int)abs_rx_seq,
               (unsigned int)abs_applied_seq,
               (unsigned int)abs_age_ms);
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
    StartZoneSolverPoseStatus pose_status;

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

    pose_status = start_zone_prepare_solver_pose_from_live_abs(
        stepwise_debug ? "manual_phase0_before_solver" : "manual_normal_before_solver");
    if (pose_status != START_ZONE_SOLVER_POSE_READY) {
        SDBG_LOG("[KEY4 START] pose gate rejected status=%d; keep map ready for retry\n",
                   (int)pose_status);
        return -20 + (int)pose_status;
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
MSH_CMD_EXPORT(semantic_set_mode, Set Solver Mode 0=Classic 1=Semantic 2=Bomb);

extern "C" void semantic_debug_cycle_game_mode(void) {
    g_game_mode = (g_game_mode + 1) % 3;
    SDBG_LOG("[DEBUG] game_mode => %s (%d)\n", game_mode_name(g_game_mode), g_game_mode);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "婵☆垪鈧磭纭€:%s", game_mode_name(g_game_mode));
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
 * Classic 婵繄绮悧鍝ユ偘椤帞绀?026-05 Task1 P0闁挎稑顦埀顒佹煛閳ь剚鏌ㄩ崙锟犲炊閻愯　鍋???
 *   Deadlock tables and hot search storage live in the configured fast-memory regions.
 *   鐎殿喒鍋???1 濞寸姴绉甸惁顔碱嚕閳ь剟宕?0 ???~11s闁靛棗鍊归悧鎾炊閻樿櫕笑婵繄绮悧鎼佸礈椤忓懐浜伴柡鈧悷鏉跨秮 DFS 闁告帒妫???
 *   闁规亽鍨婚崒銊︺亜閸濆嫮纰嶉柨娑樿嫰椤曢亶鎳?TT 闁告稒鍨濋懙鎴﹀礆閸℃顏撮柕鍡曠閹酣宕ｉ幋婵嗘瘣闁轰焦濯介惌鎯ь嚗閸曨偄鈷旈柛娆惽滈埀顒€鍊婚悾璇测枖閺囩偟婀撮梻鍌ゅ櫍椤ｄ粙鏁?
 *   闂傚牏鍋涢悿鍕偝娴煎瓨锛栧Λ鐗埱滈埀顒€鍊烽幑銏ゅ礉?Task1 闁稿繈鍔戦崕鎾炊閻愯　鍋撻埀顒勬晬鐏炶偐鐭屽ǎ鍥ㄧ箘閺嗏偓閻犲洤锕ラ弻鍥春鐎ｎ剙浠???*/

/* 閻犱讲鍓濆鍌炲汲閸屾氨鎽犻柨娑欑摤uild ???IDA* 闁告艾瀚崵婊呯不濡も偓閻ｎ剟宕ｉ鍕憼闁稿繈鍎寸换鏍煂瀹€瀣solve() 闁哄牜鍋勯悢顒勫椽?TOTAL
 * 濞戞挴鍋撻悹褔鏀辨晶锕傚础鐢喚骞㈤弶鈺傜懄閻楅亶骞嶅鍕憹濞村吋淇???MOVE EXEC 闁汇劌瀚粭鍌炴儌閹规劦鏀介柡鍐﹀劚缁绘棃宕橀崣澶婄???
 * 婵絽绻???solve() 闁稿繈鍎辫ぐ娑欏濮橆剙寮块梺顔哄姂閸ｅ摜绱旈鏄忕 0 / "N/A"闁挎稑濂旂粭澶娾枔鐎ｎ剚娈屽☉鎾筹攻椤愬ジ宕愮粭琛″亾?*/
static uint32_t    s_classic_build_ms    = 0;
static uint32_t    s_classic_core_ms     = 0;
static const char* s_classic_core_status = "N/A";
extern "C" void semantic_notify_identification(char id) {
    if (g_solver_instance) {
        g_solver_instance->notify_id(id);
    }
}

SemanticSolver::SemanticSolver(const char* map_str) {
    total_start_tick = rt_tick_get();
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
    last_plan_player_moves = 0;
    last_plan_player_turns = 0;
    last_plan_push_count = 0;
    last_plan_push_dir_changes = 0;
    committed_grid_distance_total = 0;
    decision_graph_cache = NULL;
    decision_bomb_table_cache = NULL;
    decision_cache_hash = 0;
    decision_cache_layout_epoch = 0;
    decision_cache_valid = false;
    grid_drawn = false;

    // 闁哄啨鍎辩换鏃傚寲閼姐倗鍩犻煫鍥ф嚇閵嗗繘宕楅崼婵嗙仴濠殿喖顑呯€垫煡鏁嶅▽鐞籪er_mapping() 濞村吋宀搁埀顒佷亢???PRINT_MSG -> solver_log() 閻犱胶澧楀Λ鈺勭疀濡炲皷鍋?
    for(int i=0; i<LOG_HISTORY; ++i) memset(log_buffer[i], 0, LOG_WIDTH);
    log_head = 0;

    parse_map(map_str);
    game_mode = g_game_mode;

    // Init status
    memset(last_action_status, 0, sizeof(last_action_status));
    rt_snprintf(last_action_status, sizeof(last_action_status), "Ready");
    reset_pose_sync_state();
    clear_pending_collision_margin_recenter();
    
    // game_mode already captured before mapping setup.
    dry_run = false;
    dry_run_mode_override = -1;
    debug_stats = false;
    last_subtask_deadlock_prunes = 0;
    last_subtask_deadlock_box = point(-1, -1);
    last_subtask_deadlock_target = point(-1, -1);
    memset(classic_target_occupied, 0, sizeof(classic_target_occupied));
    if (debug_stats) SDBG_LOG("[SOLVER] constructor done. rows=%d cols=%d boxes=%d targets=%d bombs=%d mode=%d\n",
               rows, cols, box_count, target_count, bomb_count, game_mode);
}

#define MAX_MAP_DIM 45

SemanticSolver::~SemanticSolver() {
    if (g_solver_instance == this) g_solver_instance = NULL;
    if (decision_graph_cache) {
        solver_free(decision_graph_cache);
        decision_graph_cache = NULL;
    }
    if (decision_bomb_table_cache) {
        solver_free(decision_bomb_table_cache);
        decision_bomb_table_cache = NULL;
    }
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
    // 'N' = Classic 閻犳劗鍠愰悧閬嶅嫉?background)
    // 闁绘せ鏅欑紞瀣熼垾宕団偓鐑藉矗椤忓嫮瀹夐弶鈺傛煥???A-J / N闁挎稑鏈弳鐔衡偓娑欘殕鑶╅柛銊ヮ儏瑜把勬償閺冨洨绠???0-9 / N???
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
        frame.boxes[i].verified = boxes[i].verified && !boxes[i].inferred;
        frame.boxes[i].real_id = boxes[i].real_id;
    }

    frame.target_count = (target_count < MAX_TARGETS) ? target_count : MAX_TARGETS;
    for (int i = 0; i < frame.target_count; ++i) {
        frame.targets[i].id = targets[i].id;
        frame.targets[i].pos = targets[i].pos;
        frame.targets[i].show_id = targets[i].show_id;
        frame.targets[i].verified = targets[i].verified && !targets[i].inferred;
        frame.targets[i].real_id = targets[i].real_id;
        frame.targets[i].consumed = targets[i].consumed;
    }

    frame.bomb_count = (bomb_count < MAX_BOXES) ? bomb_count : MAX_BOXES;
    for (int i = 0; i < frame.bomb_count; ++i) {
        frame.bombs[i] = bombs[i];
    }


    frame.planned_grid_distance = committed_grid_distance_total;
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
                            boxes[box_count++] = {ch, pos, true, true, false, false, 0, false, 0};
                        }
                    } else if (ch >= '0' && ch <= '9') {
                        if (target_count < MAX_TARGETS) {
                            targets[target_count++] = {ch, pos, true, false, false, 0, false, false, 0};
                        }
                    } else if (ch == '@') {
                        player = pos;
                    } else if (ch == '.') {
                        char next_digit = '0' + target_count;
                        if (target_count < MAX_TARGETS && next_digit <= '9') {
                            targets[target_count++] = {next_digit, pos, false, false, false, 0, false, false, 0};
                        }
                    } else if (ch == '$') {
                        char next_char = 'A' + box_count;
                        if (box_count < MAX_BOXES && next_char <= 'J') {
                            boxes[box_count++] = {next_char, pos, true, false, false, false, 0, false, 0};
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

    // 濡炪倕婀卞ú鎵兜椤戣法鐟濋柛娆愶耿閸ｆ椽鏁嶅娓檟_count == target_count 濞戞挻鏌х粩瀛樼▔閳ь剟鏌婂鍜佸殸???
    // 濠碘€冲€归悘澶屾喆閿濆棛鈧晫绱掗幘瀵镐函濞戞挸绉堕悺鎴︽晬鐏炵晫绠戦柣鎺曞煐濡叉悂宕烽弶鎸庣闁汇垻鍠愰崹姘跺闯?/ 濞戞挸锕ｇ槐鍫曞极閻楀牆绁﹂柛娆愬灩閺佹捇寮悧鍫濈ウ闁活喗娼欏鏍晬?
    // ???rt_kprintf 濡ゅ倹眉鐎垫帡骞庨妷顭戝妳濞撴艾銇樼花顒佺▔閳ь剟鎯囬悡搴ｆ毎濞达絽绋勭槐娆愮▔瀹ュ懎缍€ debug_stats 闂侇剨缍€閺傗偓闁挎稑顦???
    // min() 濞达絾绮堢拹鐔衡偓鐟邦槸閸欏繑娼忛崷顓熸珪濞ｅ洦绻勯弳鈧柨娑欑煯缁楀宕ｅ鈧崳鐑樼▔鐎ｎ剛鎼煎ù鐘烘腹???box_count/target_count???
    // 闁告鍘栨繛鍥ㄧ▔瀹ュ懎缍侀梺鎻掔箺椤箓鎯嶉弶鎴炵稁濞戞梻鍠栨导鈺呭礂瀹ュ牏楔闁伙絽鐭侀鏍⒒?target_chars[] / box_chars[]???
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

// 2026-06-14 [bomb-radius] 閻愮鑴婇悥鍡欏仮缂佺喍绔撮崗銉ュ經???
// 5 ???3x3 dr/dc 閺佹壆绮嶉敍鍫ｇ槑???3 ???+ 閹笛嗩攽 2 婢跺嫸绱氶崗銊╁劥鐠ф媽绻栭柌???
// BOMB_BLAST_RADIUS ???1 娑擃亝鏆??????5 婢跺嫬鎮撳銉ュ瀼閹???
void SemanticSolver::collect_blast_tiles(point centre,
                                         SimpleVector<point>* tiles,
                                         bool skip_player,
                                         bool skip_boxes) const {
    if (!tiles) return;
    for (int dr = -BOMB_BLAST_RADIUS; dr <= BOMB_BLAST_RADIUS; ++dr) {
        for (int dc = -BOMB_BLAST_RADIUS; dc <= BOMB_BLAST_RADIUS; ++dc) {
            int r = centre.x + dr;
            int c = centre.y + dc;
            // 鐡掑﹦鏅?
            if (r < 0 || r >= rows || c < 0 || c >= cols) continue;
            // 婢舵牕婀€鏉堝湱鏅晶娆庣瑝閼崇晫鍋?
            if (r == 0 || r == rows - 1 || c == 0 || c == cols - 1) continue;
            if (!grid || grid[r][c] != '#') continue;
            // 閻溾晛顔嶇粩娆戠彌娴ｅ秶鐤嗘稉宥堝厴???
            if (skip_player && player.x == r && player.y == c) continue;
            // 濞茶濮?box 閸楃姷娈戦弽闂寸瑝閼崇晫鍋㈤敍鍫ｇ槑???閹笛嗩攽闁氨鏁ょ痪锕€鐣???
            if (skip_boxes) {
                bool occ = false;
                for (int b = 0; b < box_count; ++b) {
                    if (boxes[b].active && boxes[b].pos.x == r && boxes[b].pos.y == c) {
                        occ = true; break;
                    }
                }
                if (occ) continue;
            }
            // 閸樺鍣搁敍鍫濇倱娑撯偓閻愰€涚瑝娴兼岸鍣告径宥呭閿涘苯娲???(r,c) 閸烆垯绔寸涵顔肩暰???
            tiles->push_back(point(r, c));
        }
    }
}

void SemanticSolver::apply_blast_to_grid(char** grid,
                                         int rows, int cols,
                                         const SimpleVector<point>& tiles) {
    if (!grid) return;
    for (int i = 0; i < tiles.size; ++i) {
        int r = tiles[i].x;
        int c = tiles[i].y;
        if (r < 0 || r >= rows || c < 0 || c >= cols) continue;
        if (grid[r][c] == '#') {
            grid[r][c] = '-';
        }
    }
}

bool SemanticSolver::dry_run_map_has_semantic_truth() const {
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].show_id) return true;
    }
    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].consumed && targets[i].show_id) return true;
    }
    return false;
}

bool SemanticSolver::box_reached_completion_target(int box_idx, point pos) const {
    return find_completion_target_index(box_idx, pos) >= 0;
}

int SemanticSolver::find_completion_target_index(int box_idx, point pos) const {
    if (game_mode == GAME_MODE_CLASSIC) {
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].pos == pos) return t;
        }
        return -1;
    }

    if (box_idx < 0 || box_idx >= box_count) {
        return -1;
    }

    char expected_target_id = 0;
    if (boxes[box_idx].real_id >= 'A' && boxes[box_idx].real_id <= 'J') {
        expected_target_id = (char)('0' + (boxes[box_idx].real_id - 'A'));
    }

    for (int t = 0; t < target_count; ++t) {
        if (targets[t].consumed) continue;
        if (targets[t].pos != pos) continue;
        if (expected_target_id != 0 &&
            targets[t].verified &&
            targets[t].real_id == expected_target_id) {
            return t;
        }
    }

    // In semantic mode the box-target relation is unknown until visual IDs are complete.
    return -1;
}

bool SemanticSolver::complete_box_at_target(int box_idx, point pos) {
    if (box_idx < 0 || box_idx >= box_count) return false;

    int target_idx = find_completion_target_index(box_idx, pos);
    if (target_idx < 0) return false;

    bool changed = false;
    if (boxes[box_idx].active) {
        boxes[box_idx].active = false;
        changed = true;
    }
    if (game_mode != GAME_MODE_CLASSIC && !targets[target_idx].consumed) {
        targets[target_idx].consumed = true;
        changed = true;
        SDBG_LOG("[SEM-COMPLETE] box=%c real=%c target=%c real=%c pos1=(%d,%d) consumed=1\n",
                 boxes[box_idx].id,
                 boxes[box_idx].real_id,
                 targets[target_idx].id,
                 targets[target_idx].real_id,
                 pos.x + 1,
                 pos.y + 1);
    }
    return changed;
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
    int box_index = mapping[map_idx].box_index;
    return (box_index >= 0 && box_index < box_count) ? box_index : -1;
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

int SemanticSolver::get_target_index_by_map_idx(int map_idx) const {
    if (map_idx < 0 || map_idx >= mapping_count) return -1;
    int target_index = mapping[map_idx].target_index;
    return (target_index >= 0 && target_index < target_count) ? target_index : -1;
}

point SemanticSolver::get_target_pos_by_map_idx(int map_idx) const {
    int target_idx = get_target_index_by_map_idx(map_idx);
    if (target_idx < 0 || target_idx >= target_count) return point(-1, -1);
    return targets[target_idx].pos;
}

bool SemanticSolver::deactivate_box_by_map_idx(int map_idx) {
    int bi = get_box_index_by_map_idx(map_idx);
    if (bi < 0 || bi >= box_count) return false;
    return complete_box_at_target(bi, boxes[bi].pos);
}

int SemanticSolver::get_map_idx_for_box_index(int box_idx) const {
    if (box_idx < 0 || box_idx >= box_count) return -1;
    if (!boxes[box_idx].active) return -1;
    for (int m = 0; m < mapping_count; ++m) {
        if (mapping[m].box_index == box_idx) return m;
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
                        if (!targets[i].consumed && targets[i].pos == p) {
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
    // [DIAG-MUTE] 濞戞挸鐡ㄥ鍌滀沪韫囨碍鏉哥紓鍐╁灦閻楀摜鈧稒顨堥浣规綇閹惧啿姣夐柨娑樼焸娴尖晠宕楀鍛海闂佹彃绻掔划鎾剁博椤栨艾鏁堕悗鍦攰椤╊偊鎯?DIAG 閻犲洤锕ラ弻鍥籍閵夈儳绠???
    // 闁诡厹鍨归ˇ鏌ュ棘鐟欏嫮銆婇柨娑欒壘閸ㄥ綊姊介妶鍕憮???return; 妤犵偠娉涜ぐ鍥р槈?#if 0 / #endif 闁告牕鎳撻敍娆撳Υ?
    return;
#if 0
    if (debug_stats) rt_kprintf("[SOLVER] print_grid enter\n");
    // Update LCD
    // [DISABLED] draw_grid_lcd() 鐎规瓕灏欓々锕傛偨椤帞绀夐柛妯煎枎濞叉粓鏁?
    // 闁革负鍔嶉惇鎵喆閿濆洤娈犵紒瀣儎閼垫垹鎷崘顏呮殢 draw_grid_lcd() 濞村吋鐭???main 缂佹崘娉曢埢濂告儍?ipsPhone_show 妤犵偠娉涜ぐ鍌炲箼瀹ュ嫮绋?
    // 闁告艾濂???SPI 闁诡剝宕???LCD 闁硅矇鍐ㄧ厬闁革綆鐓夌槐婵嬪籍閻樿京闉嶉柡鍌樺劙缁绘岸骞庨妶鍡橆槯閻熸瑱绠???HardFault 婵繄绮┃鈧柨娑樼墕閸戯繝鏌呭宕囩畺閻犲洤锕ラ弻鍥籍閵夈儳绠剁痪顓у枦椤撳鏁嶆径鍫氬亾?
    // main 缂佹崘娉曢埢濂告儍?ipsPhone_show 缂侇垵顕ч崹顏嗘嫬閸愵亝鏆忕€圭寮舵竟娆撳箯閸涱喖顣查柡鍫濐槸閻棝鐛弴鐔糕枖缂佲偓妤﹀じ鎹嶉悹鎰剁祷???
    // [闁诡厹鍨归ˇ鏌ュ级閳ュ弶顐絔 闁兼眹鍎插﹢顓㈠级閵夆晜浠橀柟顓滃灩椤︽煡鏁嶇仦鐣岀畱濡炪倛顕х槐鈺呭礂閵夈儱寮块悘鐐╁亾 LCD 濞存粍甯楅弸濂告煥娴ｇ懓鐏楅柡鈧崷顓熸殢濞戞捁宕甸崵搴ｇ矙鐎ｂ晛鏁╅柣鐐叉閸╂盯寮悧鍫熺厵婵℃鐗???
    // draw_grid_lcd() 鐎瑰憡鐓￠埀顒佷亢???#if 0 缂佸倷鑳堕弫銈夋晬閸綆娼屽☉鎾愁儜???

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
                            if (!targets[i].consumed && targets[i].pos == p) {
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
    // 閻庣數绮竟妯肩矚閸噮鏆伴悹渚灠缁剁偤鏁嶇仦鐓庣槣閻熸洑鑳跺ú浼存儍閸曨剚笑閻犲洤妫楅崺鍡涙⒓缂佹ê鐨???
    // 闊洨鏅弳鎰板礂閺堢數閾傜紒鐘插船閻℃瑩鎯冮崟顖涒枎闁圭硶妲勭槐娆戞喆閸℃洝绀嬮柛娆樺灣浜涢柛鏂诲姂濞堟壆鍠婂蹇曠濞寸媴绲奸悳顖涙綇閸愵喚褰ù锝呮濞碱亪寮悩缁橆€???
    // 濠⒀勭懃椤ュ棛鎲撮崱鏇＄闁告瑯鍨抽埞娑氭惥婵犲洦顔囩痪鏉跨▌缁辨繃绂掗敐鍕箚???
    
    SimpleVector<AStarNode> open_list;
    open_list.push_back({start, 0, heuristic(start, end), point(-1,-1)});
    
    static int g_score[32][32];
    static point parent_map[32][32];
    static bool in_open_list[32][32]; // 缂佺姭鍋撻柛妤佹礈濞堟垶瀵煎Ο鍝勵嚙闁挎稑鐭傚Σ璇差潰閵忋倕娅㈠璺虹Т婵偤宕?
    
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
        // 缂佸顭峰▍搴ㄥ嫉閳ь剛浜歌箛鎾冲笚???
        open_list[min_idx] = open_list[open_list.size - 1];
        open_list.size--;
        in_open_list[current.p.x][current.p.y] = false; // 闁惧繒鏅崝褎绋夊鍛櫃 open_list 濞戞搩鍙忕槐婵囨媴?g_score 濞寸姴绉烽鍥亹?
        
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
            
            // 閻犱緤绱曢悾缁樼閿濆嫮骞?
            int step_cost = 10;
            
            // 濠⒀勭懃椤ュ棙绂掗敐鍕箚???
            if (is_wall(next.x, next.y)) step_cost += 1000;
            
            // 闁稿繑婀圭划顒傜不閸楃偟鎽嶅ù鐙呯导閻滎垱绋夐鐘垫惣闁挎稑鐗嗘禍锝囨媼閹冭濞寸姰鍎茬敮鐟邦嚕閳ь剟鏁?
            bool is_box = false;
            for(int k=0; k<box_count; ++k) {
                if (boxes[k].active && boxes[k].pos == next && next != end) {
                    is_box = true; break;
                }
            }
            if (is_box) step_cost += 500;
            
            // 闁绘劗顭堥懘濠勬喆閸℃洝绀嬮柡鍜佸櫍閳ь剚姘ㄦ晶鎸庢媴閹垮嫮绀夊┑鈥冲€归悘澶屸偓鐟板暞濡叉悂鎯勯鐣屽灱闁瑰瓨鐗為埀顒€鎳忓Σ鎼佹⒕濠婂拋鏆?
            bool is_bomb_obs = false;
            for(int k=0; k<bomb_count; ++k) {
                if (bombs[k] == next) { is_bomb_obs = true; break; }
            }
            if (is_bomb_obs) step_cost += 500;
            
            int tentative_g = current.g + step_cost;
            
            if (tentative_g < g_score[next.x][next.y]) {
                parent_map[next.x][next.y] = current.p;
                g_score[next.x][next.y] = tentative_g;
                
                // 闁告瑯浜濆﹢浣姐亹閹捐尙鐟???open_list 濞戞搩鍙忕槐婵嬪箣閺嶎兘鍋撻崨鐗堫仱闁绘帟娉涘﹢顏呮媴?g 闁哄洨绻濈槐顓㈠籍鐠佸湱绀勯弶鈺傜懇閸ｇ兘骞嬮幋婊勭拨缂佺姭鍋撻柛鏍ㄧ壄缁辨繈骞€缂佹ɑ笑闁告梻濮撮崣鍡涙晬鐏炶偐璐???g_score 閺夆晛娲﹂幎銈夊籍瑜忓▓鎴﹀礉閿濆牆绐涢悹渚灠缁剁偤鏁?
                // 濞戞捁妗ㄧ花锟犳焼閸喖甯?open_list 闁艰翰鍔忛崕澶愭晬鐏炵瓔娲ら柡瀣矊閸戯紕绱掕箛鎾磋含闂佹彃鐭傚浼存晬鐏炶棄璁插ù鐘劙缁楀宕濋悪鍛闁搞儳濮崇拹鐔煎箣閹存粍绮﹂柟顒傜帛濡叉悂宕ｉ弽銊︿粯???f???
                // 濞达絽妫欏Σ鍛婁繆閸屾稓浜柡鍥х摠閺屽﹥绂?g闁挎稑鐣?濞戞梻鍠嶇槐浼村矗濡櫣姣堥柨娑樿嫰瑜版煡鎳楁禒瀣粯閻熸洑绶氶崳鎼佸棘閻楀牆绗撻幖鏉戠箞閳ь剙鍊界换鏍煂瀹€鈧悾婵嬪礌閺嵮屾П闁荤偛妫寸槐浼村箑缂佹ɑ笑闁告梻濮撮崣鍡涘Υ?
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
        
        // 婵☆偀鍋撻柡灞诲劜濡叉悂宕ラ敂鑺バ︾紒鐘插船???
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
    // 婵☆垪鍓濈€氭瑩鎮欑粙鑳墾???bomb_target_pos 闁绘牕妫涢崑銏ゅ触鎼达絾鐣遍柡鈧崜浣规妱
    // 1. 缂佸顭???3x3 闁肩厧鍟ú鍧楀礃閸涱垱鐣???
    // 2. 閻犱緤绱???box_pos ???box_target 闁汇劌瀚弻濠勬崉椤栨氨绐炲ù鐙呯导???
    // 3. Benefit = Old_Cost - New_Cost
    
    int old_cost = get_path_cost(box_pos, box_target);
    if (old_cost >= 999999) old_cost = 20000; // 閻犱礁褰炵拹鐔哥▔閳ь剚绋夐鍥╃獩濠㈠爢鍛暠闁哄牆顦靛娲磹绾绀夐悶娑栧妿閵囨碍绋夊鍛閺夊牆褰炵徊鐐▔瀹ュ棙笑闁哄啰濮???
    
    // 濞戞挸鐡ㄥ鍌涚┍椤旇姤鏆?grid
    // 2026-06-14 [bomb-radius] ???collect_blast_tiles / apply_blast_to_grid
    // 缂佺喍绔撮崗銉ュ經閿涙雹OMB_BLAST_RADIUS ???1 娑擃亝鏆熺€涙鎮撳銉ュ瀼閸楀﹤绶???
    SimpleVector<point> removed;
    collect_blast_tiles(bomb_target_pos, &removed, /*skip_player=*/true, /*skip_boxes=*/true);
    apply_blast_to_grid(grid, rows, cols, removed);
    
    // 濠碘€冲€归悘澶娾柦閳╁啯绠掗柣鎰啞鐢偓濞寸姾顔婄紞宥嗘櫠濞嗘瑧绀夐柡鈧崜浣规妱???0 (闂傚嫨鍊濆顏堝及椤栨瑨绀嬪ù婊冩缁斿姊介妶鍥т划鐎殿喛顫夊﹢浼寸叕椤愵剛绀夊ù锝呮濠€顏堝嫉椤掆偓閸ら亶寮０浣藉幀闁告瑯浜ｉ鍝ョ不濡ゅ嫮鐔呯€垫澘瀚弫褰掓儎?
    if (removed.size == 0) return 0;
    
    int new_cost = get_path_cost(box_pos, box_target);
    
    // 闁诡厹鍨???grid
    for(int i=0; i<removed.size; ++i) {
        grid[removed[i].x][removed[i].y] = '#';
    }
    
    int benefit = old_cost - new_cost;
    // 闁告梻濮崇粭鍌炴倷閸涘﹤绔村褎鐟﹀﹢浼寸叕椤愩倖鐣遍柛銉ユ惈閻ｉ箖寮ㄩ崜浣规妱闁挎稑鐗撶槐锕傚礉鏉堚晛浠褎鐟???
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
        
        // 婵☆偀鍋撻柡灞诲劜濡叉悂宕ラ敃渚囨蕉闁稿繑婀圭划顒傜不閸楃偟鎽嶉柟瀛樼墱閸嬨垹顕ｉ悷鏉跨獥???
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

// 2026-06-14 [chain-bomb-unlock-v2] 閻椻晝鎮婂锝団€橀惃鍕懠瀵繒鍋㈢拠鍕強:
// 鏉╊厺鍞Ο鈩冨珯"娓氭繃顐奸悙绋款樋???wall"???box 閺勵垰鎯侀崣妯虹繁閸欘垵袙.
// 濮ｅ繑顐煎Ο鈩冨珯: 娑撳瓨妞???grid (apply_blast_to_grid 濡剝瀚欐晶娆忓綁缁屽搫婀?
//         + 娑撳瓨妞???bombs[] 缁夊娅?1 ???bomb (濡剝瀚?bomb 閹剧偛顣惧☉鍫濄亼)
//         + ???count_pushable_moves_for_box 鐠囧嫪鍙?box 闁鐓?
// 闁偓??? box count_pushable_moves > 0, 鏉╂柨娲?wall 鎼村繐鍨?
// 濞夈劍鍓? 娑撳秶鐣?player 閸欘垵鎻???(鐎硅姤婢楅崚銈呯暰), 閻椻晝鎮婇崣顖濇彧閹呮暠 execute_bomb_task 閸愬懘鍎?
//        solve_subtask (A* ???bomb) 妤犲矁鐦?
// A chain unlock may require several bombs. Evaluate one dynamically proven
// wall at a time, then rebuild reachability from the updated physical state.
struct ChainUnlockResult {
    bool solvable;
    int bomb_count;
    point walls[3];  // Bounded output depth; neighbor discovery itself is dynamic.
};

static void apply_blast_sim(point wall, int radius, char** grid_save, int rows, int cols) {
    // 濡剝瀚???1 ???bomb ???wall 鐟欙箑褰?EXPLODE 1x1
    // 娑撳秵鏁?grid_save 閺佹壆绮? 閸欘亜婀拫鍐暏閺傞€涚炊閸忋儳娈?grid 娑撳﹥鏁?
    // (鐠嬪啰鏁ら弬纭呯???save/restore)
    // 鏉╂瑩鍣???collect_blast_tiles 鐠囶厺绠? 1x1 ???wall 閼奉亣闊?(???1x1 鐎圭偤妾弰顖滃仮娑擃厼绺?1 ??? 0 閸楀﹤绶?
    // 0 閸楀﹤绶?-> ???wall 娴ｅ秶鐤?
    if (wall.x >= 0 && wall.x < rows && wall.y >= 0 && wall.y < cols) {
        // 婢舵牕婀€婢ф瑤绗???(???collect_blast_tiles 娑撯偓???
        if (wall.x == 0 || wall.x == rows - 1 || wall.y == 0 || wall.y == cols - 1) return;
        // ???collect_blast_tiles 娑撯偓??? 鏉╁洦鎶?player/box/bomb
        // 鏉╂瑩鍣风粻鈧崠鏍﹁礋"婢ф瑥鐡ㄩ崷銊ユ皑閺€鍦敄??? (chain 鐠囧嫪鍙婃稉濠佺瑓??? 閻溾晛顔嶆稉宥囩彲???
        // box 娑撳秷鍏樼粩娆忣暰, bomb 娑旂喍绗?????????(???'#' 鐎涙顑? box/bomb ???box 鐎涙顑?
        // 鐎圭偤妾? 閸欘亝鏁?'#' -> '-', 閸忔湹绮€涙顑佹穱婵囧瘮
        // ???bombs[] 閺佹壆绮???const 閸︺劏鐨熼悽銊︽煙???
    }
}

// 2026-06-15 [chain-bomb-unlock-v3.5] essential bomb 濮掑倸搴?
//   essential = "閺屾劒绨?bomb 閺勵垱鐓?box 濮濆鏀ｆ晶娆忔暜娑撯偓閼宠姤鎸掗惃鍕降??? 娑撳秴绨插☉鍫ｂ偓妤冪舶 chain (闂勩倝娼???box 閼奉亜绻佸濠氭敚???"
//   compute_essential_bombs(exclude_box_idx): 鐎佃鐦???active box (閹烘帡娅?exclude_box_idx),
//     鐠烘垿鎽???chain 鐠囧嫪鍙? ???box 濮濆鏀ｆ晶娆愭寬??? 閸烆垯绔撮幘鐐寸爱 -> essential.
// A bomb is essential only when the current topology proves it is the sole
// remaining source for a required wall. No object identity or coordinate is used.
//   鐎圭偤妾? ???essential 閺冨墎鏁???solver 閼奉亜绻???solve_subtask_by_pos 娑撱儲鐗搁悧鈺冩倞 A*.
//   閹烘帡娅?exclude_box_idx: box 閼奉亜绻???chain ??? 閼奉亜绻侀惃鍕劥闁夸礁顣鹃幘鐐寸爱娑撳秶鐣?essential
//     (box 閼奉亜绻侀棁鈧???essential bomb 閹剧偠鍤滃杈劥闁夸礁顣? 娑撳秷鍏樼捄瀹犵箖).
uint32_t SemanticSolver::compute_essential_bombs(int exclude_box_idx) {
    if (bomb_count == 0) return 0;
    uint32_t essential_mask = 0;
    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active) continue;
        if (b == exclude_box_idx) continue;  // 閹烘帡娅庨懛顏勭箒
        int chain_count = 0;
        point chain_walls[3] = {point(-1, -1), point(-1, -1), point(-1, -1)};
        // 娑撳秳绱?essential (essential=0, ???bomb 閸欘垳鏁?, 闁灝鍘ゅ顏嗗箚娓氭繆绂?
        eval_chain_for_box(b, grid, rows, cols, 0, &chain_count, chain_walls);
        // 閺€鍫曟肠 chain 鐠囧嫪鍙婇幍鎯у煂???"韫囧懘銆忛幘鐐垫畱 wall", 鐎佃鐦???wall 缁犳鎽???bomb 閼宠姤鎸?
        for (int i = 0; i < chain_count; ++i) {
            point wall = chain_walls[i];
            if (wall.x < 0 || !is_wall(wall.x, wall.y)) continue;
            // 閹垫崘鍏橀幘鐐剁箹???wall ???bomb 閺佷即鍣?
            int reach_count = 0;
            int last_reach_bomb = -1;
            for (int bb = 0; bb < bomb_count; ++bb) {
                SubtaskResult br = solve_subtask_by_pos(bombs[bb], wall);
                if (br.success) { reach_count++; last_reach_bomb = bb; }
            }
            // 閸烆垯绔撮幘鐐寸爱 -> ???bomb essential
            if (reach_count == 1 && last_reach_bomb >= 0) {
                essential_mask |= (1u << last_reach_bomb);
            }
        }
    }
    return essential_mask;
}

void SemanticSolver::eval_chain_for_box(int box_idx,
                                        char** grid, int rows, int cols,
                                        uint32_t essential_bomb_mask,
                                        int* out_bomb_count,
                                        point* out_walls,
                                        point required_target) {
    *out_bomb_count = 0;
    for (int i = 0; i < 3; ++i) out_walls[i] = point(-1, -1);

    if (box_idx < 0 || box_idx >= box_count) return;
    if (bomb_count == 0) return;

    point box_pos = boxes[box_idx].pos;
    if (box_pos.x < 0) return;

    // 閺€鍫曟肠 box ???1-5 濮濄儳娈?inner_wall 閸???
    // 2026-06-14 [chain-bomb-unlock-v2.1] ???5 濮濄儴顩???box A 濮濆鏀?wall (5,2) 鐠烘繄顬?4 + 娴ｆ瑩鍣?
    SimpleVector<point> wall_cands;
    bool seen[32][32] = {};
    int dr4[] = {-1, 1, 0, 0};
    int dc4[] = {0, 0, -1, 1};
    SimpleVector<point> neighbors;
    // box 4 ???
    for (int k = 0; k < 4; ++k) {
        point n(box_pos.x + dr4[k], box_pos.y + dc4[k]);
        if (n.x >= 0 && n.x < rows && n.y >= 0 && n.y < cols) {
            if (!seen[n.x][n.y]) {
                seen[n.x][n.y] = true;
                neighbors.push_back(n);
            }
        }
    }
    // BFS 閹碘晛鍩?5 ???
    int nn_prev = 0;
    for (int step = 1; step <= 5; ++step) {
        int nn_curr = neighbors.size;
        for (int i = nn_prev; i < nn_curr; ++i) {
            for (int k = 0; k < 4; ++k) {
                point nn_p(neighbors[i].x + dr4[k], neighbors[i].y + dc4[k]);
                if (nn_p.x >= 0 && nn_p.x < rows && nn_p.y >= 0 && nn_p.y < cols) {
                    if (!seen[nn_p.x][nn_p.y]) {
                        seen[nn_p.x][nn_p.y] = true;
                        neighbors.push_back(nn_p);
                    }
                }
            }
        }
        nn_prev = nn_curr;
    }
    // 閺€鍫曟肠閹碘偓閺堝鍋?1-5 濮濄儳娈?inner_wall
    for (int i = 0; i < neighbors.size; ++i) {
        point p = neighbors[i];
        if (p.x == 0 || p.x == rows - 1 || p.y == 0 || p.y == cols - 1) continue;
        if (is_wall(p.x, p.y)) wall_cands.push_back(p);
    }
    if (wall_cands.size == 0) return;

    // 娣囨繂鐡?grid 瑜版挸澧犻悩???
    char** grid_save = (char**)solver_malloc(sizeof(char*) * rows);
    for (int r = 0; r < rows; ++r) {
        grid_save[r] = (char*)solver_malloc(sizeof(char) * cols);
        for (int c = 0; c < cols; ++c) grid_save[r][c] = grid[r][c];
    }
    // 娣囨繂鐡?bombs[] 閻???
    point bombs_save[16];
    int bomb_count_save = bomb_count;
    for (int b = 0; b < bomb_count; ++b) bombs_save[b] = bombs[b];

    // depth=1: 閸楁洟顣?bomb 鐠囧嫪鍙?
    // 鐎佃鐦???wall 閸??? 濡剝瀚?閻愭瓕绻???wall (???grid + 缁夊娅庨張鈧???1 ???bomb)"
    // 娑斿鎮???count_pushable_moves_for_box ???box 闁鐓?
    // 閹电偓娓???bomb 閺佹媽袙 (depth 1 娴兼ê鍘? 娑撳秷顢???depth 2, ???depth 3)
    int best_depth = 0;  // 0 = 閺堫亝澹???
    point best_walls[3] = {point(-1, -1), point(-1, -1), point(-1, -1)};
    int best_chain_score = CLASSIC_INF_COST;

    auto try_walls = [&](int depth, const point* walls_list) -> bool {
        // 濡剝瀚???depth ???bomb
        // 娣囨繂鐡?wall 閺€閫涚???char, restore 閺冩儼绻???
        char wall_orig[3];
        point wall_used[3];
        int wall_used_n = 0;
        // 娣囨繂鐡ㄧ悮顐ば???bomb 閻ㄥ嫪缍???(restore 閺冭埖鏁???grid '*')
        point removed_bombs[3];
        for (int d = 0; d < depth; ++d) {
            point wall = walls_list[d];
            if (wall.x < 0) continue;
            // ???grid
            if (wall.x > 0 && wall.x < rows - 1 && wall.y > 0 && wall.y < cols - 1) {
                if (grid[wall.x][wall.y] == '#') {
                    wall_orig[wall_used_n] = '#';
                    wall_used[wall_used_n] = wall;
                    wall_used_n++;
                    grid[wall.x][wall.y] = '-';
                }
            }
            // 缁夊娅?1 ???bomb (閹垫崘绐???wall 閺堚偓鏉╂垹娈?bomb)
            int nearest = -1;
            int nearest_dist = 999;
            for (int b = 0; b < bomb_count; ++b) {
                int d2 = abs(bombs[b].x - wall.x) + abs(bombs[b].y - wall.y);
                if (d2 < nearest_dist) { nearest_dist = d2; nearest = b; }
            }
            if (nearest >= 0) {
                // 鐠佹澘缍嶇悮顐ば???bomb 娴ｅ秶鐤? restore ???grid 鐠囥儰缍呯純顔芥暭???'*' (婵″倹鐏夎ぐ鎾冲???'-')
                removed_bombs[d] = bombs[nearest];
                // ???grid 鐠囥儰缍呯純顔荤矤 '*' (bomb 鐎涙顑? -> '-' (濡剝瀚?bomb 濞戝牆銇?
                if (grid[bombs[nearest].x][bombs[nearest].y] == '*') {
                    grid[bombs[nearest].x][bombs[nearest].y] = '-';
                }
                // ???bombs[] 缁夊娅?(swap with last)
                if (nearest < bomb_count - 1) {
                    bombs[nearest] = bombs[bomb_count - 1];
                }
                bomb_count--;
            }
        }
        // Evaluate whether this physical box can reach any target after the
        // simulated chain. Pre-ID may run before semantic mapping exists, so
        // this must be position based instead of solve_subtask(box, -1).
        // 2026-06-15 [chain-bomb-unlock-v3] depth>=2 娑旂喐鏁???solve_subtask 閻椻晝鎮婃宀冪槈,
        //   濞戝牓娅?v2.1 "depth>=2 娑旀劘顫?count_pushable 闁??? 闂呮劖鍋?
        //   鐠侊紕鐣婚柌蹇撳讲??? wall_cands ?????? (line 2757), C(3,2)*2 = 6 缂佸嫬鎮?
        //   濮ｅ繒绮?1 ???solve_subtask (~閸戠姴宕?iters), ???~30K ??? ???depth=1 閸氬矂鍣???
        //   v2.1 閹峰懎绺???"20*19=380 ??? ???wall_cands 閺堫亪妾洪崚鍓佹畱閸嬪洩顔?
        //   鐎圭偤妾?wall_cands BFS ???5 濮濄儰绲?depth=2 閸撳秴鍑?clamp ??????, 娑撳秳绱伴悥鍡欏仮.
        int pushable = 0;
        if (required_target.x >= 0) {
            SubtaskResult st_res =
                solve_subtask_by_pos(boxes[box_idx].pos, required_target);
            pushable = st_res.success ? 1 : 0;
        } else {
            for (int t = 0; t < target_count; ++t) {
                SubtaskResult st_res =
                    solve_subtask_by_pos(boxes[box_idx].pos, targets[t].pos);
                if (st_res.success) {
                    pushable = 1;
                    break;
                }
            }
        }
        // restore grid wall
        for (int i = 0; i < wall_used_n; ++i) {
            grid[wall_used[i].x][wall_used[i].y] = wall_orig[i];
        }
        // restore grid removed bomb 娴ｅ秶鐤?
        for (int d = 0; d < depth; ++d) {
            if (removed_bombs[d].x >= 0 && grid[removed_bombs[d].x][removed_bombs[d].y] == '-') {
                grid[removed_bombs[d].x][removed_bombs[d].y] = '*';
            }
        }
        bomb_count = bomb_count_save;
        for (int b = 0; b < bomb_count; ++b) bombs[b] = bombs_save[b];
        return pushable > 0;
    };

    // 2026-06-15 [chain-bomb-unlock-v3.4] 閻椻晝鎮婇崣顖濇彧閹勬－闁偓 (depth=1 + depth=2 閸忓彉闊?
    //   v3 娑斿澧?depth=1 鐠愵亜绺鹃幒銉ュ綀 try_walls(1, ws) ???true ???wall, 濞屸剝顥???bomb 閻椻晝鎮婇崣顖濇彧.
    // Re-evaluate every candidate against the current wall and object state.
    //   bomb 3 (8,12) ???box C ??? bomb 1 ???11 ??? bomb 2 ???3 濮濄儰绲???box C ???,
    //   execute_bomb_task ???Subtask OK(bomb) 娴ｅ棗鐤???box C 娴犲秵顒??? 娑撹鎯婇悳顖氬冀???chain 濮濊鎯???
    //   ??? depth=1 / depth=2 鐠囧嫪鍙?wall 閸撳秴鍘???bomb_can_reach_wall 閻椻晝鎮婇崣顖濇彧閹勵梾???
    //   depth=2 閹烘帒绨稊鐔烘暏閸氬奔绔???lambda (???v3.3 閸氬本顑? 娴ｅ棛些閸掓澘顦荤仦鍌氬彙???.
    //
    // 2026-06-15 [chain-bomb-unlock-v3.5] essential_bomb_mask:
    //   v3.4 瀵洖鍙嗛弬鏉垮娴ｆ粎鏁????chain 鐠囧嫪鍙婄拹顏勭妇濞???box A 濮濆鏀ｉ崬顖欑闂団偓鐟曚胶娈?bomb 0.
    //   閸氬孩鐏? box C chain wall0=(6,11) 0-based execute_bomb_task ???bomb 0 ???(???10 濮濄儳绮???,
    //   bomb 0 濞戝牐鈧鎮?box A 濮濆鏀???(5,2) 0-based 1-based (6,3) ???bomb 閸欘垱鎸? box A 濮濆鏀ｉ崚鐗堢槷鐠ф稓绮???
    //   ??? essential_bomb_mask bitmask 閺嶅洩鐦?"閸濐亙绨?bomb 閺勵垱鐓???box 濮濆鏀ｆ晶娆忔暜娑撯偓閼宠姤鎸掗惃鍕降???.
    //         bomb_can_reach_wall 閸欘亣鈧啳妾?non-essential bomb (essential 閻ｆ瑧绮?box 濮濆鏀???.
    //         chain 鐠囧嫪鍙?box C ???wall0 ??? 鐠哄疇绻冮柇锝勭昂閸欘亣鍏???essential bomb 閹剧偟娈?wall.
    //         闁板秴鎮?execute_bomb_task ???bomb ???essential 閹烘帗娓???(???v3.5.4 鐎圭偟骞?.
    // Essential resources are derived from sole-source topology, never labels.
    //             box C chain wall0 閸???(6,11)/(7,12)/(9,12) 0-based bomb 0/1/2 闁€熷厴???
    //             bomb 0 essential 鐠哄疇绻? 閸欘亞鏁?bomb 1/2. box A chain 閸氬海鐢???bomb 0 ???(5,2) 0-based.
    auto bomb_can_reach_wall = [&](point wall_target, uint32_t skip_mask) -> bool {
        if (!is_wall(wall_target.x, wall_target.y)) return false;
        for (int b = 0; b < bomb_count; ++b) {
            if (skip_mask & (1u << b)) continue;  // v3.5 鐠哄疇绻?essential bomb
            SubtaskResult br = solve_subtask_by_pos(bombs[b], wall_target);
            if (br.success) return true;
        }
        return false;
    };

    auto best_bomb_route_score_for_wall =
        [&](point wall_target, uint32_t skip_mask) -> int {
        if (!is_wall(wall_target.x, wall_target.y)) return CLASSIC_INF_COST;
        int best_score = CLASSIC_INF_COST;
        for (int b = 0; b < bomb_count; ++b) {
            if (skip_mask & (1u << b)) continue;
            SubtaskResult direct_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            SubtaskResult br =
                build_direct_bomb_push_plan(bombs[b], wall_target, &direct_res)
                    ? direct_res
                    : solve_subtask_by_pos(bombs[b], wall_target);
            if (!br.success) continue;
            int route_score = score_bomb_subtask_result(br, bombs[b], wall_target);
            int route_cost = score_subtask_result(br);
            int order_cost = abs(bombs[b].x - wall_target.x)
                           + abs(bombs[b].y - wall_target.y);
            int score = route_score * 8 + route_cost + order_cost * 3;
            if (score < best_score) best_score = score;
        }
        return best_score;
    };

    auto chain_wall_focus_score = [&](point wall_target) -> int {
        int score = heuristic(box_pos, wall_target) * 6;
        int target_dist = CLASSIC_INF_COST;
        if (required_target.x >= 0) {
            target_dist = heuristic(required_target, wall_target);
        } else {
            for (int t = 0; t < target_count; ++t) {
                int d = heuristic(targets[t].pos, wall_target);
                if (d < target_dist) target_dist = d;
            }
        }
        if (target_dist < CLASSIC_INF_COST) score += target_dist * 3;
        return score;
    };

    auto score_chain_candidate = [&](int depth,
                                     const point* walls_list) -> int {
        int score = depth * 500;
        for (int d = 0; d < depth; ++d) {
            int route_score =
                best_bomb_route_score_for_wall(walls_list[d],
                                               essential_bomb_mask);
            if (route_score >= CLASSIC_INF_COST) return CLASSIC_INF_COST;
            score += route_score + chain_wall_focus_score(walls_list[d]);
            if (d > 0) {
                score += heuristic(walls_list[d - 1], walls_list[d]) * 8;
            }
        }
        return score;
    };

    auto keep_best_chain_candidate = [&](int depth,
                                         const point* walls_list,
                                         int score) {
        if (score >= CLASSIC_INF_COST) return;
        if (best_depth == 0 ||
            score < best_chain_score ||
            (score == best_chain_score && depth < best_depth)) {
            best_depth = depth;
            best_chain_score = score;
            for (int d = 0; d < 3; ++d) {
                best_walls[d] = (d < depth) ? walls_list[d] : point(-1, -1);
            }
        }
    };

    // depth=1
    for (int w = 0; w < wall_cands.size; ++w) {
        if (!bomb_can_reach_wall(wall_cands[w], essential_bomb_mask)) continue;  // v3.4 閻椻晝鎮婇崣顖濇彧閹勬－闁偓 + v3.5 essential 鐠哄疇绻?
        point ws[1] = { wall_cands[w] };
        if (try_walls(1, ws)) {
            int score = score_chain_candidate(1, ws);
            keep_best_chain_candidate(1, ws, score);
        }
    }

    // depth=2 (if depth=1 閺堫亝澹??? 闂勬劕鍩?wall_cands ??????3 閹貉冨煑鐠侊紕鐣???
    // 2026-06-14 [chain-bomb-unlock-v2.1] wall_cands ??????3 = C(3,2)*2=6 缂佸嫬鎮?
    // 2026-06-15 [chain-bomb-unlock-v3] depth=2 娑旂喓鏁?solve_subtask 閻椻晝鎮婂锝団€?
    // 2026-06-15 [chain-bomb-unlock-v3.4] depth=2 鐠囧嫪鍙?wall 閸撳秳绡???bomb_can_reach_wall
    //   閸忓彉闊?lambda (娑撳﹥鏌熺€规矮绠?, ???depth=1 閸氬本顑欓弮鈺呪偓鈧?
    if (best_depth == 0) {
        const int top_limit = 8;
        int top_idx[top_limit];
        int top_score[top_limit];
        int top_count = 0;
        for (int w = 0; w < wall_cands.size; ++w) {
            int score = best_bomb_route_score_for_wall(wall_cands[w],
                                                       essential_bomb_mask);
            if (score >= CLASSIC_INF_COST) continue;
            score += chain_wall_focus_score(wall_cands[w]);
            int pos = top_count;
            if (top_count < top_limit) {
                ++top_count;
            } else {
                int worst = 0;
                for (int i = 1; i < top_count; ++i) {
                    if (top_score[i] > top_score[worst]) worst = i;
                }
                if (score >= top_score[worst]) continue;
                pos = worst;
            }
            while (pos > 0 && top_score[pos - 1] > score) {
                top_score[pos] = top_score[pos - 1];
                top_idx[pos] = top_idx[pos - 1];
                --pos;
            }
            top_score[pos] = score;
            top_idx[pos] = w;
        }
        for (int w1i = 0; w1i < top_count; ++w1i) {
            int w1 = top_idx[w1i];
            if (!bomb_can_reach_wall(wall_cands[w1], essential_bomb_mask)) continue;
            for (int w2i = 0; w2i < top_count; ++w2i) {
                int w2 = top_idx[w2i];
                if (w1 == w2) continue;
                if (!bomb_can_reach_wall(wall_cands[w2], essential_bomb_mask)) continue;
                point ws[2] = { wall_cands[w1], wall_cands[w2] };
                if (try_walls(2, ws)) {
                    int score = score_chain_candidate(2, ws);
                    keep_best_chain_candidate(2, ws, score);
                }
            }
        }
    }

    // depth=3 閸掔娀娅? 鐎圭偤妾?box 濮濆鏀ｉ柅姘埗 1-2 ???bomb 鐟欙絽鍠? 3 妫版ぞ绗夐懓鍐

    // restore grid (閾忕晫鍔?try_walls ???restore, 娴ｅ棔绻???
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) grid[r][c] = grid_save[r][c];
    }
    bomb_count = bomb_count_save;
    for (int b = 0; b < bomb_count; ++b) bombs[b] = bombs_save[b];

    // 2026-06-15 [chain-bomb-unlock-v3] wall 鎼村繐鍨幐澶屽⒖閻炲棔绶风挧鏍ㄥ笓???
    //   v2.1 best_walls 妞ゅ搫绨???BFS 闁鐓欓柆宥呭坊閸愬啿鐣?(dr4={-1,1,0,0}),
    // Execute only the first proven wall and replan before any later chain step.
    //   閹广垹娴橀崣顖濆厴闁挎瑥绨?-> ???1 妫版甯规稉宥呭煂 -> STUCK.
    //   閹烘帒绨憴鍕灟: ???1 妫版绻€妞ょ粯妲?瑜版挸澧犻崢鐔奉潗 grid ???bomb 閼崇晫澧块悶鍡樺腹??????wall.
    //   depth=2 閺冩儼鐦稉銈囶潚閹烘帒鍨? ???bomb 閼宠姤甯归崚鎵儑 1 妫版娈? 闁姤甯规稉宥呭煂娣囨繃瀵旈崢鐔风碍
    //   (execute_bomb_task 閹笛嗩攽閺冩湹绱伴崘宥夌崣, 婢惰精瑙﹂悽鍙樺瘜瀵邦亞骞嗘稉瀣枂闁插秷鐦庢导鏉垮幑???.
    // 2026-06-15 [chain-bomb-unlock-v3.3] 閸旂姴宸? 娑撱倝顣?wall 闁姤鐥???bomb ???
    //   閻椻晝鎮婇幒銊ュ煂??? 閻╁瓨甯撮弨鎯х磾 chain (best_depth=0), 闁灝鍘?execute 閻у€熺獓娑撯偓???
    //   娑斿澧???娣囨繃瀵旈崢鐔风碍"娴兼碍姘拹閫涚鏉烆喕瀵屽顏嗗箚閸樿鐨剧拠鏇熸暈鐎规艾銇戠拹銉ф畱 execute_bomb_task.
    if (best_depth == 2) {
        // 2026-06-15 [chain-bomb-unlock-v3.4] bomb_can_reach_wall 瀹告彃婀崙鑺ユ殶妞ゅ爼鍎?
        //   閹绘劒璐熼崗鍙橀煩 lambda (depth=1 + depth=2 + 閹烘帒绨柈鐣屾暏閸氬奔绔???, 鏉╂瑩鍣烽惄瀛樺复瀵洜鏁?
        // 2026-06-15 [chain-bomb-unlock-v3.5] 閹烘帒绨稊鐔剁炊 essential_bomb_mask (鐠哄疇绻?essential)
        point wa = best_walls[0], wb = best_walls[1];
        bool a_first_ok = bomb_can_reach_wall(wa, essential_bomb_mask);
        bool b_first_ok = bomb_can_reach_wall(wb, essential_bomb_mask);
        // ???a 閹恒劋绗夐崚棰佺稻 b 閹恒劌绶??? 娴溿倖宕?(b 閸忓牏鍋? a 閸氬海鍋?
        if (!a_first_ok && b_first_ok) {
            best_walls[0] = wb;
            best_walls[1] = wa;
        }
        // v3.3: 閼汇儲甯撴惔蹇撴倵 wall0 娴犲秵妫?bomb 閼宠姤甯??? 閺€鎯х磾 chain
        //   (娑撱倝顣奸柈鑺ュ腹娑撳秴鍩????execute 韫囧懎銇??????閻у€熺獓娑撯偓鏉烆喕瀵屽顏嗗箚)
        if (!bomb_can_reach_wall(best_walls[0], essential_bomb_mask)) {
            best_depth = 0;
        }
    }

    // 闁插﹥鏂?grid_save
    for (int r = 0; r < rows; ++r) solver_free(grid_save[r]);
    solver_free(grid_save);

    if (best_depth > 0) {
        // 鏉╁洦鎶? 鏉堟挸鍤?wall 韫囧懘銆忛弰顖氱秼???grid 娴犲秵妲?'#' (瀹歌尪顫﹂悙姝岀箖???wall 娑撳秴鍟€閻㈢喐鍨氭禒璇插)
        // 2026-06-14 [chain-bomb-unlock-v2.1] ??????evaluate 閺冨墎鍋㈡潻鍥╂畱 wall 鐠囶垰鍙嗘禒璇插"
        int real_depth = 0;
        for (int i = 0; i < best_depth; ++i) {
            if (is_wall(best_walls[i].x, best_walls[i].y)) {
                out_walls[real_depth++] = best_walls[i];
            }
        }
        *out_bomb_count = real_depth;
    }
}

// 2026-06-15 [chain-bomb-unlock-v3] eval_chain_for_box 鐠嬪啰鏁???
//   1. evaluate_tasks (semantic Phase2, line ~2963) - 閻㈢喐鍨?chain TASK_BOMB
//   2. try_chain_bomb_unlock (娑撳鏌熼悪顒傜彌閸戣姤鏆? - classic/semantic 闁氨鏁ら崗婊冪俺
//   depth 缂佺喍绔???solve_subtask A* 閻椻晝鎮婃宀冪槈, wall 鎼村繐鍨???bomb 閸欘垵鎻幀褎甯???

// 2026-06-15 [chain-bomb-unlock-v3] try_chain_bomb_unlock
//   mode-agnostic 閸忔粌绨? 鐎电懓宕???stuck box ???chain wall 鎼村繐鍨?
//   閹笛嗩攽???1 ???bomb (execute_bomb_task), 閹存劕濮涙潻鏂挎礀 true (grid 瀹告彃褰?.
//   娑撹鎯???continue 濠婃艾濮╅柌宥堢槑??? 娑撳鐤?grid 閸欐ê鎮?depth=1 閸楀啿褰茬憴锝囶儑 2 ???
//   classic / semantic 娑撱倛鐭鹃柅姘辨暏. reason 娴犲懐鏁ゆ禍搴㈡）???
bool SemanticSolver::try_chain_bomb_unlock(int box_idx, const char* reason) {
    if (box_idx < 0 || box_idx >= box_count) return false;
    if (!boxes[box_idx].active) return false;
    if (bomb_count == 0) return false;

    int chain_count = 0;
    point chain_walls[3] = {point(-1,-1), point(-1,-1), point(-1,-1)};
    // 2026-06-15 [chain-bomb-unlock-v3.5] ???essential bomb 闁灝鍘?chain 濞???
    //   box 濮濆鏀ｆ晶娆忔暜娑撯偓閼宠姤鎸???bomb. 缁犳鐦???box 濮濆鏀ｆ晶娆戞畱閹剧偞绨? 閸烆垯绔撮幘鐐寸爱 essential.
    //   閹烘帡娅?box_idx 閼奉亜绻?(閼奉亜绻???chain ??? 閼奉亜绻侀惃鍕劥闁夸礁顣鹃幘鐐寸爱娑撳秶鐣?essential,
    //   閸氾箑鍨懛顏勭箒 chain 娴兼俺鐑︽潻鍥殰瀹搁亶娓剁憰浣烘畱 bomb).
    uint32_t essential_mask = compute_essential_bombs(box_idx);
    eval_chain_for_box(box_idx, grid, rows, cols, essential_mask, &chain_count, chain_walls);
    if (chain_count == 0) return false;

    // 閹笛嗩攽???1 ???(chain_walls[0] 瀹稿弶瀵?bomb 閸欘垵鎻幀褎甯???
    point wall0 = chain_walls[0];
    if (wall0.x < 0 || !is_wall(wall0.x, wall0.y)) return false;

    if (debug_stats) {
        SDBG_LOG("[CHAIN-UNLOCK] %s box=%c chain=%d wall0=(%d,%d)\n",
                 reason ? reason : "unknown",
                 boxes[box_idx].id, chain_count,
                 wall0.x + 1, wall0.y + 1);
    }
    solver_log("Chain bomb %d/%d (%s): wall0=(%d,%d) for box %c unlock",
               1, chain_count,
               reason ? reason : "unknown",
               wall0.x + 1, wall0.y + 1, boxes[box_idx].id);
    SDBG_LOG("[BOMBEXEC] source=chain-unlock reason=%s wall0=(%d,%d) wall1=(%d,%d) box=%c\n",
               reason ? reason : "unknown",
               wall0.x, wall0.y, wall0.x + 1, wall0.y + 1,
               boxes[box_idx].id);

    if (!execute_bomb_task(wall0)) {
        solver_log("Chain bomb step 1 failed (execute_bomb_task): %s", last_action_status);
        return false;
    }
    // 閹存劕濮? grid 瀹告彃褰?(wall0 閻愬摜鈹? bomb 濞???, 娑撹鎯???continue 娑撳鐤嗛柌宥堢槑???
    return true;
}

// 2026-06-15 [chain-bomb-unlock-v3] classic wrapper
//   ???all-inf box (鐎佃澧???target cost=INF) 閹靛綊鍣???try_chain_bomb_unlock.
//   This is a topology-derived all-INF condition, independent of map identity.
bool SemanticSolver::classic_try_chain_bomb_unblock(const int* box_indices, int nb,
                                                    const int* target_indices, int nt,
                                                    const char* reason) {
    if (bomb_count <= 0 || nb <= 0 || nt <= 0) return false;

    for (int b = 0; b < nb; ++b) {
        // ???all-inf: 鐎佃澧???target cost=INF (婢跺秶鏁?classic_compute_real_cost)
        bool all_inf = true;
        for (int t = 0; t < nt; ++t) {
            if (classic_compute_real_cost(box_indices[b], target_indices[t]) <
                CLASSIC_INF_COST) {
                all_inf = false;
                break;
            }
        }
        if (!all_inf) continue;

        if (try_chain_bomb_unlock(box_indices[b], reason)) {
            capture_replay_frame();
            print_grid();
            return true;  // grid 瀹告彃褰? 娑撹鎯???continue 闁插秴缂?cost 閻晠妯€
        }
    }
    return false;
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
    
    // 1. 闁汇垻鍠愰崹姘跺箥閳ь剟寮垫径宀婂敻閻庢稒鍔掗幑銏ゅ礉?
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
             // 濠碘€冲€归悘澶屸偓鐟拌嫰閸欏繐鈻介埄鍐╃畳閻犱警鍨扮欢鐐烘晬閸綆娼跺褎鐟╁Ο鍡涘箰閳藉懐绀嗛柨娑樼焷椤旀洘绋夊ú顏嗗蒋闂傚啰绮???
             blocking_count = 999; 
        }

        int dist = heuristic(box_pos, target_pos);
        int prio = 10000 - (blocking_count * 1000) - dist;
        tasks.push_back({TaskType::TASK_BOX, id, m, target_pos, prio, 0, 0});
        
        // 2. 濠碘€冲€归悘澶愬嫉婢跺苯浠€殿喚娅㈢槐婵堟嫚閸曨亜寮烽柣鎰焾閼村﹥绂掔拠鎻掝潳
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
            // 2026-06-14 [chain-bomb-unlock-v2.1] ???solve_subtask 閺囧じ鍞?count_pushable_moves:
            //   count_pushable 鐠囧嫪鍙?1 濮濄儱褰???娑撳秴寮???A* 閻椻晝鎮婇崣顖濇彧, ??? ???1 ???OK ???
            //   player 鐠ч绗???push_from 閻椻晝鎮???(e.g. (5,2) 閻愮鎮?A* 閹垫儳绶遍崚鎷岀熅瀵板嫪绲?
            //   count_pushable 鐠囧嫪鍙?before=after=gain=0 濠曞繐鍨?. solve_subtask A* 鐎瑰本鏆ｉ悧鈺冩倞
            if (candidate_walls.size > 0) {
                SubtaskResult st_before = solve_subtask(id, m);
                bool before_ok = st_before.success;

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
                    // 2026-06-14 [bomb-radius] ???collect_blast_tiles / apply_blast_to_grid
                    SimpleVector<point> removed;
                    collect_blast_tiles(wp, &removed, /*skip_player=*/true, /*skip_boxes=*/true);
                    apply_blast_to_grid(grid, rows, cols, removed);

                    if (removed.size > 0) {
                        // 閻椻晝鎮?A* 鐠囧嫪鍙?(閺囧じ鍞?count_pushable)
                        SubtaskResult st_after = solve_subtask(id, m);
                        bool after_ok = st_after.success;
                        // gain: 0 (閻愮澧犲濠氭敚) -> 1 (閻愮鎮???
                        int gain = (after_ok && !before_ok) ? 1 : 0;
                        
                        // Benefit: Gain (deadlock 0->1) * 800 + Walls Removed * 50
                        //   閻椻晝鎮?A* 鐠囧嫪鍙??? gain=1 鐞涖劎銇?閻愭瓕绻???wall ???box 閸欘垵袙" (濮濆鏀?0->1)
                        int benefit = gain * 800 + removed.size * 50;

                        if (benefit > 0) {
                             int min_dist = 999;
                             for(int b=0; b<bomb_count; ++b) {
                                 int d = heuristic(bombs[b], wp);
                                 if (d < min_dist) min_dist = d;
                             }

                             int bomb_prio = 5000 + benefit - (min_dist * 10);
                             tasks.push_back({TaskType::TASK_BOMB, '*', -1, wp, bomb_prio, min_dist, benefit});

                             solver_log("[Plan] Bomb (%d,%d) A* %d->%d G:%d Ben:%d",
                                       wp.x, wp.y, before_ok, after_ok, gain, benefit);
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

    // 2026-06-15 [chain-bomb-unlock-v3] chain 鐠囧嫪鍙婂韫矤 evaluate_tasks 缁夎鍤?
    // 閺€鍦暠 Phase2 娑撹鎯婇悳顖氬幑鎼存洝鐨?try_chain_bomb_unlock (閻欘剛鐝涢崙鑺ユ殶, 閻椻晝鎮婂锝団€橀幍褑顢?.
    // 閻炲棛鏁? evaluate_tasks 閼卞矁鐭???鐠囧嫪鍙婇崡鏇燁劄娴犺濮?, chain ???婢舵碍顒炴惔蹇撳灙", 濞ｅ嘲婀崘鍛村劥鐎佃壈鍤?
    //       priority 閹烘帒绨径宥嗘絽 + is_chain_bomb (prio>=5500) 鐠哄疇绻?unlocks check 閼村棗鎬?
    //       閹惰棄鍩岄崗婊冪俺婢跺嫭娲垮〒鍛珰, 娑撴柧绗?classic 鐠侯垰绶炵€靛湱袨 (classic_try_chain_bomb_unblock).

    // 闁圭儤甯???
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
    int8_t last_push_dir;
    int16_t push_turns;
    int parent;
    int seg_start;
    int seg_len;
};

struct OpenEntry {
    int f;
    int16_t push_turns;
    int16_t h;
    int node_idx;
};

AT_SDRAM_SECTION(static StateNode g_subtask_node_pool[SUBTASK_NODE_POOL_CAP]);
AT_SDRAM_SECTION(static OpenEntry g_subtask_open_list[SUBTASK_OPEN_LIST_CAP]);
AT_SDRAM_SECTION(static Action    g_subtask_action_pool[SUBTASK_ACTION_POOL_CAP]);
static int g_subtask_node_pool_size = 0;
static int g_subtask_open_list_size = 0;
static int g_subtask_action_pool_size = 0;
AT_DTCM_SECTION(static point g_subtask_p_path_buf[256]);
AT_DTCM_SECTION(static point g_subtask_reversed_buf[256]);
static int g_subtask_p_path_size = 0;
static int g_subtask_reversed_size = 0;
static bool s_enable_subtask_direct_l_rewrite = true;
static bool s_compare_box_route_costs = false;
static bool s_use_vehicle_box_route_cost = true;
static bool s_preid_dependency_priority = false;

static SimpleVector<Action> reconstruct_path(const StateNode* node_pool,
                                             int node_pool_size,
                                             const Action* action_pool,
                                             int action_pool_size,
                                             int leaf_idx) {
    int chain[512];
    int chain_count = 0;
    int idx = leaf_idx;
    while (idx >= 0 && idx < node_pool_size && chain_count < (int)(sizeof(chain) / sizeof(chain[0]))) {
        chain[chain_count++] = idx;
        idx = node_pool[idx].parent;
    }

    SimpleVector<Action> out;
    for (int ci = chain_count - 1; ci >= 0; --ci) {
        const StateNode& nd = node_pool[chain[ci]];
        for (int ai = 0; ai < nd.seg_len; ++ai) {
            int src = nd.seg_start + ai;
            if (src >= 0 && src < action_pool_size) {
                out.push_back(action_pool[src]);
            }
        }
    }
    return out;
}

static point   s_cached_goal_target = {-1, -1};
static int     s_cached_goal_rows = -1;
static int     s_cached_goal_cols = -1;
static uint8_t s_cached_goal_wall_grid
    [SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
static int16_t s_cached_goal_dist[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];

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

SemanticSolver::SubtaskResult SemanticSolver::solve_phase2_box_route(char box_id,
                                                                      int map_idx) {
    bool saved_direct_l_rewrite = s_enable_subtask_direct_l_rewrite;
    bool saved_compare_route_costs = s_compare_box_route_costs;
    bool saved_vehicle_route_cost = s_use_vehicle_box_route_cost;

    s_enable_subtask_direct_l_rewrite = true;
    s_compare_box_route_costs = false;
    s_use_vehicle_box_route_cost = true;
    SubtaskResult result = solve_subtask(box_id, map_idx);

    s_use_vehicle_box_route_cost = saved_vehicle_route_cost;
    s_compare_box_route_costs = saved_compare_route_costs;
    s_enable_subtask_direct_l_rewrite = saved_direct_l_rewrite;
    return result;
}

SemanticSolver::SubtaskResult
SemanticSolver::solve_phase2_box_route_ignoring_inactive(char box_id,
                                                          int map_idx) {
    bool saved_direct_l_rewrite = s_enable_subtask_direct_l_rewrite;
    bool saved_compare_route_costs = s_compare_box_route_costs;
    bool saved_vehicle_route_cost = s_use_vehicle_box_route_cost;

    s_enable_subtask_direct_l_rewrite = true;
    s_compare_box_route_costs = false;
    s_use_vehicle_box_route_cost = true;
    SubtaskResult result = solve_subtask_ignoring_inactive_boxes(box_id, map_idx);

    s_use_vehicle_box_route_cost = saved_vehicle_route_cost;
    s_compare_box_route_costs = saved_compare_route_costs;
    s_enable_subtask_direct_l_rewrite = saved_direct_l_rewrite;
    return result;
}

SemanticSolver::SubtaskResult SemanticSolver::solve_subtask_ignoring_inactive_boxes(
    char box_id,
    int map_idx,
    point target_pos_override) {
    point saved_inactive_pos[MAX_BOXES];
    bool removed_inactive = false;
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        saved_inactive_pos[i] = boxes[i].pos;
        if (!boxes[i].active && boxes[i].pos.x >= 0 && boxes[i].pos.y >= 0) {
            boxes[i].pos = point(-1, -1);
            removed_inactive = true;
        }
    }
    if (!removed_inactive) {
        return solve_subtask(box_id, map_idx, target_pos_override);
    }
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    SubtaskResult res = solve_subtask(box_id, map_idx, target_pos_override);
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        boxes[i].pos = saved_inactive_pos[i];
    }
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    return res;
}
// BFS 閻犵儤绻勯‖鍥╂偘閵娧呭?????????target_pos 缂佷究鍨圭槐鈺呮晬瀹€鈧崙鑺ユ櫠濞嗘瑧绀勫☉鎾虫捣椤斿牏鈧稒鍔栧Λ銈夊礂缁涘湱绀???
// classic_solve_greedy 闁革负鍔嶉惁鈩冩姜椤斿灝鍤″ù鐙呯到缁辨垶鎱ㄧ€ｎ偅顦у鎯伴哺閺呫儲绋婄€ｃ劉鍋?

SemanticSolver::SubtaskResult
SemanticSolver::solve_subtask_by_pos_with_inactive_retry(point start_pos,
                                                         point target_pos) {
    SubtaskResult res = solve_subtask_by_pos(start_pos, target_pos);
    if (res.success) return res;

    point saved_inactive_pos[MAX_BOXES];
    bool removed_inactive = false;
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        saved_inactive_pos[i] = boxes[i].pos;
        if (!boxes[i].active && boxes[i].pos.x >= 0 && boxes[i].pos.y >= 0) {
            boxes[i].pos = point(-1, -1);
            removed_inactive = true;
        }
    }
    if (!removed_inactive) return res;

#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    res = solve_subtask_by_pos(start_pos, target_pos);
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        boxes[i].pos = saved_inactive_pos[i];
    }
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    return res;
}

AT_ITCM_SECTION_INIT(
SemanticSolver::SubtaskResult SemanticSolver::solve_subtask_by_pos(point start_pos,
                                                                   point target_pos)) {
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

    bool is_bomb_task = is_wall(target_pos.x, target_pos.y);
    bool use_vehicle_route_cost = s_use_vehicle_box_route_cost;
    int active_box_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++active_box_count;
    }

    if (!is_bomb_task && s_compare_box_route_costs && active_box_count == 1) {
        bool saved_compare = s_compare_box_route_costs;
        bool saved_vehicle_cost = s_use_vehicle_box_route_cost;
        s_compare_box_route_costs = false;

        s_use_vehicle_box_route_cost = false;
        SubtaskResult legacy = solve_subtask_by_pos(start_pos, target_pos);
        int legacy_deadlock_prunes = last_subtask_deadlock_prunes;
        point legacy_deadlock_box = last_subtask_deadlock_box;
        point legacy_deadlock_target = last_subtask_deadlock_target;
        s_use_vehicle_box_route_cost = true;
        SubtaskResult vehicle = solve_subtask_by_pos(start_pos, target_pos);

        s_use_vehicle_box_route_cost = saved_vehicle_cost;
        s_compare_box_route_costs = saved_compare;

        if (!legacy.success) return vehicle;
        if (!vehicle.success) {
            last_subtask_deadlock_prunes = legacy_deadlock_prunes;
            last_subtask_deadlock_box = legacy_deadlock_box;
            last_subtask_deadlock_target = legacy_deadlock_target;
            return legacy;
        }

        int legacy_distance = score_vehicle_grid_distance(legacy.path);
        int vehicle_distance = score_vehicle_grid_distance(vehicle.path);
        bool nonmonotone = false;
        point simulated_box = start_pos;
        int last_push_dir = -1;
        for (int i = 0; i < vehicle.path.size; ++i) {
            const Action& a = vehicle.path[i];
            if (a.type != ActionType::PUSH) continue;
            int before = heuristic(simulated_box, target_pos);
            int after = heuristic(a.pos, target_pos);
            int push_dir = -1;
            int dr = a.pos.x - a.player_to.x;
            int dc = a.pos.y - a.player_to.y;
            if (dr < 0) push_dir = 0;
            else if (dr > 0) push_dir = 1;
            else if (dc < 0) push_dir = 2;
            else if (dc > 0) push_dir = 3;
            if (after > before ||
                (last_push_dir >= 0 && push_dir == (last_push_dir ^ 1))) {
                nonmonotone = true;
            }
            simulated_box = a.pos;
            if (push_dir >= 0) last_push_dir = push_dir;
        }
        if (nonmonotone && vehicle_distance < legacy_distance) return vehicle;
        last_subtask_deadlock_prunes = legacy_deadlock_prunes;
        last_subtask_deadlock_box = legacy_deadlock_box;
        last_subtask_deadlock_target = legacy_deadlock_target;
        return legacy;
    }

    #define SUBTASK_CACHE_CAPACITY 16384
    #define SUBTASK_CACHE_BUCKET_COUNT 8192
    struct SubtaskCacheEntry {
        bool valid;
        uint32_t env_hash;
        uint32_t layout_epoch;
        int bucket_next;
        point start_pos;
        point target_pos;
        point player_pos;
        bool is_bomb_task;
        bool direct_l_rewrite;
        bool vehicle_route_cost;
        bool success;
        char box_char;
        int map_idx;
        point new_box_pos;
        point new_player_pos;
        SimpleVector<Action> path;
        int deadlock_prunes;
        point deadlock_box;
        point deadlock_target;

        SubtaskCacheEntry()
            : valid(false),
              env_hash(0),
              layout_epoch(0),
              bucket_next(-1),
              start_pos(-1, -1),
              target_pos(-1, -1),
              player_pos(-1, -1),
              is_bomb_task(false),
              direct_l_rewrite(false),
              vehicle_route_cost(false),
              success(false),
              box_char(0),
              map_idx(-1),
              new_box_pos(-1, -1),
              new_player_pos(-1, -1),
              path(0),
              deadlock_prunes(0),
              deadlock_box(-1, -1),
              deadlock_target(-1, -1) {}
    };

    AT_SDRAM_SECTION(static SubtaskCacheEntry
        s_subtask_cache[SUBTASK_CACHE_CAPACITY]);
    static int s_subtask_cache_bucket_heads[SUBTASK_CACHE_BUCKET_COUNT];
    static int s_subtask_cache_next = 0;
    static bool s_subtask_cache_buckets_initialized = false;

    if (!s_subtask_cache_buckets_initialized) {
        for (int i = 0; i < SUBTASK_CACHE_BUCKET_COUNT; ++i) {
            s_subtask_cache_bucket_heads[i] = -1;
        }
        s_subtask_cache_buckets_initialized = true;
    }

    const uint32_t layout_epoch =
        solver_cache_sync_layout(rows, cols, grid);
    uint32_t env_hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) {
        env_hash ^= v;
        env_hash *= 16777619u;
    };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)((uint8_t)p.x));
        mix_u32((uint32_t)((uint8_t)p.y));
    };

    mix_u32((uint32_t)rows);
    mix_u32((uint32_t)cols);
    mix_point(start_pos);
    mix_point(target_pos);
    mix_point(player);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_u32(grid[r][c] == '#' ? 1u : 0u);
        }
    }
    uint16_t obstacle_codes[MAX_BOXES * 2];
    int obstacle_code_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active) continue;
        point obstacle = boxes[i].pos;
        if (obstacle.x < 0 || obstacle.y < 0 || obstacle == start_pos) continue;
        obstacle_codes[obstacle_code_count++] =
            (uint16_t)(((uint16_t)(uint8_t)obstacle.x << 8) |
                       (uint16_t)(uint8_t)obstacle.y);
    }
    for (int i = 0; i < bomb_count; ++i) {
        point obstacle = bombs[i];
        if (obstacle.x < 0 || obstacle.y < 0 || obstacle == start_pos) continue;
        obstacle_codes[obstacle_code_count++] =
            (uint16_t)(((uint16_t)(uint8_t)obstacle.x << 8) |
                       (uint16_t)(uint8_t)obstacle.y);
    }
    for (int i = 1; i < obstacle_code_count; ++i) {
        uint16_t code = obstacle_codes[i];
        int j = i - 1;
        while (j >= 0 && obstacle_codes[j] > code) {
            obstacle_codes[j + 1] = obstacle_codes[j];
            --j;
        }
        obstacle_codes[j + 1] = code;
    }
    mix_u32((uint32_t)obstacle_code_count);
    for (int i = 0; i < obstacle_code_count; ++i) {
        mix_u32(obstacle_codes[i]);
    }

    auto unlink_subtask_cache_entry = [&](int entry_index) {
        SubtaskCacheEntry& entry = s_subtask_cache[entry_index];
        if (!entry.valid) {
            entry.bucket_next = -1;
            return;
        }

        int bucket = entry.env_hash % SUBTASK_CACHE_BUCKET_COUNT;
        int* link = &s_subtask_cache_bucket_heads[bucket];
        for (int traversed = 0;
             *link >= 0 && traversed < (int)(sizeof(s_subtask_cache) /
                                              sizeof(s_subtask_cache[0]));
             ++traversed) {
            if (*link == entry_index) {
                *link = entry.bucket_next;
                entry.bucket_next = -1;
                return;
            }
            link = &s_subtask_cache[*link].bucket_next;
        }
        entry.bucket_next = -1;
    };
    auto link_subtask_cache_entry = [&](int entry_index) {
        SubtaskCacheEntry& entry = s_subtask_cache[entry_index];
        int bucket = entry.env_hash % SUBTASK_CACHE_BUCKET_COUNT;
        entry.bucket_next = s_subtask_cache_bucket_heads[bucket];
        s_subtask_cache_bucket_heads[bucket] = entry_index;
    };

    int cache_index =
        s_subtask_cache_bucket_heads[env_hash % SUBTASK_CACHE_BUCKET_COUNT];
    for (int traversed = 0;
         cache_index >= 0 &&
         traversed < (int)(sizeof(s_subtask_cache) /
                           sizeof(s_subtask_cache[0]));
         ++traversed) {
        SubtaskCacheEntry& e = s_subtask_cache[cache_index];
        if (e.layout_epoch == layout_epoch &&
            e.env_hash == env_hash &&
            e.start_pos == start_pos &&
            e.target_pos == target_pos &&
            e.player_pos == player &&
            ((e.box_char == '*') == (box_char == '*')) &&
            e.is_bomb_task == is_bomb_task &&
            e.direct_l_rewrite == s_enable_subtask_direct_l_rewrite &&
            e.vehicle_route_cost == use_vehicle_route_cost) {
            last_subtask_deadlock_prunes = e.deadlock_prunes;
            last_subtask_deadlock_box = e.deadlock_box;
            last_subtask_deadlock_target = e.deadlock_target;
            if (debug_stats) {
                SDBG_LOG("[SDBG] Subtask cache hit start=(%d,%d) target=(%d,%d) ok=%d path=%d\n",
                         start_pos.x + 1, start_pos.y + 1,
                         target_pos.x + 1, target_pos.y + 1,
                         e.success ? 1 : 0,
                         e.path.size);
            }
            SubtaskResult cached =
                {e.success, box_char, e.map_idx, e.new_box_pos, e.path, e.new_player_pos};
            for (int pi = 0; pi < cached.path.size; ++pi) {
                if (cached.path[pi].type == ActionType::PUSH ||
                    cached.path[pi].type == ActionType::EXPLODE) {
                    cached.path[pi].box_char = box_char;
                }
            }
            return cached;
        }
        cache_index = e.bucket_next;
    }

    int iterations = 0;

    auto store_subtask_cache = [&](const SubtaskResult& result)
        __attribute__((always_inline)) {
        int entry_index = s_subtask_cache_next;
        SubtaskCacheEntry& e = s_subtask_cache[entry_index];
        s_subtask_cache_next =
            (s_subtask_cache_next + 1) %
            (int)(sizeof(s_subtask_cache) / sizeof(s_subtask_cache[0]));
        unlink_subtask_cache_entry(entry_index);
        e.valid = false;
        e.valid = true;
        e.env_hash = env_hash;
        e.layout_epoch = layout_epoch;
        e.start_pos = start_pos;
        e.target_pos = target_pos;
        e.player_pos = player;
        e.is_bomb_task = is_bomb_task;
        e.direct_l_rewrite = s_enable_subtask_direct_l_rewrite;
        e.vehicle_route_cost = use_vehicle_route_cost;
        e.success = result.success;
        e.box_char = result.box_char;
        e.map_idx = result.map_idx;
        e.new_box_pos = result.new_box_pos;
        e.new_player_pos = result.new_player_pos;
        e.path = result.path;
        e.deadlock_prunes = last_subtask_deadlock_prunes;
        e.deadlock_box = last_subtask_deadlock_box;
        e.deadlock_target = last_subtask_deadlock_target;
        link_subtask_cache_entry(entry_index);
    };
    
    // Prepare obstacles
    SimpleVector<point> other_boxes;
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].active &&
            boxes[i].pos.x >= 0 && boxes[i].pos.y >= 0 &&
            boxes[i].pos != start_pos) {
            other_boxes.push_back(boxes[i].pos);
        }
    }
    for(int i=0; i<bomb_count; ++i) {
        if (bombs[i] != start_pos) other_boxes.push_back(bombs[i]);
    }
    
    static bool wall_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    memset(wall_grid, 1, sizeof(wall_grid));
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            wall_grid[r][c] = (grid[r][c] == '#');
        }
    }

    static bool box_bomb_obs_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    memset(box_bomb_obs_grid, 0, sizeof(box_bomb_obs_grid));
    for (int k = 0; k < other_boxes.size; ++k) {
        const point& ob = other_boxes[k];
        if (ob.x >= 0 && ob.x < SOLVER_REPLAY_MAX_ROWS &&
            ob.y >= 0 && ob.y < SOLVER_REPLAY_MAX_COLS) {
            box_bomb_obs_grid[ob.x][ob.y] = true;
        }
    }

    static uint8_t box_mobility_grid
        [SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS][4];
    const int mobility_dr[4] = {-1, 1, 0, 0};
    const int mobility_dc[4] = {0, 0, -1, 1};
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            for (int rev = 0; rev < 4; ++rev) {
                int count = 0;
                for (int d = 0; d < 4; ++d) {
                    if (d == rev) continue;
                    int next_r = r + mobility_dr[d];
                    int next_c = c + mobility_dc[d];
                    int push_r = r - mobility_dr[d];
                    int push_c = c - mobility_dc[d];
                    if (next_r < 0 || next_r >= rows ||
                        next_c < 0 || next_c >= cols ||
                        push_r < 0 || push_r >= rows ||
                        push_c < 0 || push_c >= cols) {
                        continue;
                    }
                    if (wall_grid[next_r][next_c] ||
                        box_bomb_obs_grid[next_r][next_c] ||
                        wall_grid[push_r][push_c] ||
                        box_bomb_obs_grid[push_r][push_c]) {
                        continue;
                    }
                    ++count;
                }
                box_mobility_grid[r][c][rev] = (uint8_t)count;
            }
        }
    }

    static bool dl_for_target[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    memset(dl_for_target, 0, sizeof(dl_for_target));
    if (!is_bomb_task) {
        for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
            for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
                dl_for_target[r][c] = is_box_deadlocked_for_target(point(r, c), target_pos);
            }
        }
    }

    static bool ws_static[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    static uint8_t prefix_blk_h[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS + 1];
    static uint8_t prefix_blk_v[SOLVER_REPLAY_MAX_COLS][SOLVER_REPLAY_MAX_ROWS + 1];
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        prefix_blk_h[r][0] = 0;
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            ws_static[r][c] = !wall_grid[r][c] && !box_bomb_obs_grid[r][c];
            prefix_blk_h[r][c + 1] =
                (uint8_t)(prefix_blk_h[r][c] + (ws_static[r][c] ? 0 : 1));
        }
    }
    for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
        prefix_blk_v[c][0] = 0;
        for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
            prefix_blk_v[c][r + 1] =
                (uint8_t)(prefix_blk_v[c][r] + (ws_static[r][c] ? 0 : 1));
        }
    }

    auto validate_L_bitmap = [&](point from, point to, bool row_first, point curr_box)
        __attribute__((always_inline)) -> bool {
        if (from.x == to.x && from.y == to.y) return true;
        int r1 = from.x < to.x ? from.x : to.x;
        int r2 = from.x > to.x ? from.x : to.x;
        int c1 = from.y < to.y ? from.y : to.y;
        int c2 = from.y > to.y ? from.y : to.y;
        if (r1 < 0 || r2 >= SOLVER_REPLAY_MAX_ROWS ||
            c1 < 0 || c2 >= SOLVER_REPLAY_MAX_COLS) {
            return false;
        }
        if (row_first) {
            if (prefix_blk_v[from.y][r2 + 1] != prefix_blk_v[from.y][r1]) return false;
            if (prefix_blk_h[to.x][c2 + 1] != prefix_blk_h[to.x][c1]) return false;
            if (curr_box.y == from.y && curr_box.x >= r1 && curr_box.x <= r2) return false;
            if (curr_box.x == to.x && curr_box.y >= c1 && curr_box.y <= c2) return false;
        } else {
            if (prefix_blk_h[from.x][c2 + 1] != prefix_blk_h[from.x][c1]) return false;
            if (prefix_blk_v[to.y][r2 + 1] != prefix_blk_v[to.y][r1]) return false;
            if (curr_box.x == from.x && curr_box.y >= c1 && curr_box.y <= c2) return false;
            if (curr_box.y == to.y && curr_box.x >= r1 && curr_box.x <= r2) return false;
        }
        return true;
    };

    static point reduce_scratch[SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS + 8];
    auto reduce_path_turns_bitmap = [&](point* path_buf, int& path_size, int path_cap,
                                        point curr_box) __attribute__((always_inline)) {
        if (path_size <= 2) return;
        int in_size = path_size;
        int scratch_cap = (int)(sizeof(reduce_scratch) / sizeof(reduce_scratch[0]));
        if (in_size > scratch_cap) return;
        for (int k = 0; k < in_size; ++k) reduce_scratch[k] = path_buf[k];

        path_size = 0;
        path_buf[path_size++] = reduce_scratch[0];
        int i = 0;
        while (i < in_size - 1 && path_size < path_cap) {
            int best_j = -1;
            bool best_row_first = true;
            bool prefer_row_first = true;
            if (path_size >= 2) {
                point prev = path_buf[path_size - 2];
                point cur = path_buf[path_size - 1];
                prefer_row_first = (cur.x != prev.x);
            }
            for (int j = in_size - 1; j >= i + 2; --j) {
                if (validate_L_bitmap(reduce_scratch[i], reduce_scratch[j],
                                      prefer_row_first, curr_box)) {
                    best_j = j;
                    best_row_first = prefer_row_first;
                    break;
                }
                if (validate_L_bitmap(reduce_scratch[i], reduce_scratch[j],
                                      !prefer_row_first, curr_box)) {
                    best_j = j;
                    best_row_first = !prefer_row_first;
                    break;
                }
            }
            if (best_j > 0) {
                point from = reduce_scratch[i];
                point to = reduce_scratch[best_j];
                int dr = to.x - from.x;
                int dc = to.y - from.y;
                int step_r = (dr > 0) ? 1 : ((dr < 0) ? -1 : 0);
                int step_c = (dc > 0) ? 1 : ((dc < 0) ? -1 : 0);
                point p = from;
                if (best_row_first) {
                    for (int r = 0; r < solver_fast_abs(dr) && path_size < path_cap; ++r) {
                        p.x += step_r;
                        path_buf[path_size++] = p;
                    }
                    for (int c = 0; c < solver_fast_abs(dc) && path_size < path_cap; ++c) {
                        p.y += step_c;
                        path_buf[path_size++] = p;
                    }
                } else {
                    for (int c = 0; c < solver_fast_abs(dc) && path_size < path_cap; ++c) {
                        p.y += step_c;
                        path_buf[path_size++] = p;
                    }
                    for (int r = 0; r < solver_fast_abs(dr) && path_size < path_cap; ++r) {
                        p.x += step_r;
                        path_buf[path_size++] = p;
                    }
                }
                i = best_j;
            } else {
                ++i;
                path_buf[path_size++] = reduce_scratch[i];
            }
        }

        auto dir_between = [&](point a, point b) -> int {
            int dr = b.x - a.x;
            int dc = b.y - a.y;
            if (dr < 0) return 0;
            if (dr > 0) return 1;
            if (dc < 0) return 2;
            if (dc > 0) return 3;
            return -1;
        };

        auto direction_turn_score = [&](const int* dirs, int n) -> int {
            int score = 0;
            int last_dir = -1;
            for (int k = 0; k < n; ++k) {
                int d = dirs[k];
                if (last_dir >= 0 && d >= 0 && d != last_dir) ++score;
                if (d >= 0) last_dir = d;
            }
            return score;
        };

        for (int w = 0; w + 3 < path_size; ++w) {
            point from = path_buf[w];
            point to = path_buf[w + 3];
            int delta_r = to.x - from.x;
            int delta_c = to.y - from.y;
            int dr = solver_fast_abs(delta_r);
            int dc = solver_fast_abs(delta_c);
            if (dr == 0 || dc == 0 || dr + dc != 3) continue;

            int current_dirs[5];
            int current_n = 0;
            if (w > 0) {
                current_dirs[current_n++] =
                    dir_between(path_buf[w - 1], path_buf[w]);
            }
            for (int k = 1; k <= 3; ++k) {
                current_dirs[current_n++] =
                    dir_between(path_buf[w + k - 1], path_buf[w + k]);
            }
            if (w + 4 < path_size) {
                current_dirs[current_n++] =
                    dir_between(path_buf[w + 3], path_buf[w + 4]);
            }
            int current_score = direction_turn_score(current_dirs, current_n);

            int best_row_first = -1;
            int best_score = current_score;
            for (int rf = 0; rf < 2; ++rf) {
                bool row_first = (rf == 0);
                if (!validate_L_bitmap(from, to, row_first, curr_box)) continue;
                int cand_dirs[5];
                int cand_n = 0;
                if (w > 0) {
                    cand_dirs[cand_n++] =
                        dir_between(path_buf[w - 1], from);
                }
                int row_dir = delta_r < 0 ? 0 : 1;
                int col_dir = delta_c < 0 ? 2 : 3;
                if (row_first) {
                    for (int k = 0; k < dr; ++k) cand_dirs[cand_n++] = row_dir;
                    for (int k = 0; k < dc; ++k) cand_dirs[cand_n++] = col_dir;
                } else {
                    for (int k = 0; k < dc; ++k) cand_dirs[cand_n++] = col_dir;
                    for (int k = 0; k < dr; ++k) cand_dirs[cand_n++] = row_dir;
                }
                if (w + 4 < path_size) {
                    cand_dirs[cand_n++] =
                        dir_between(to, path_buf[w + 4]);
                }
                int cand_score = direction_turn_score(cand_dirs, cand_n);
                if (cand_score < best_score) {
                    best_score = cand_score;
                    best_row_first = row_first ? 1 : 0;
                }
            }

            if (best_row_first >= 0) {
                int step_r = delta_r > 0 ? 1 : -1;
                int step_c = delta_c > 0 ? 1 : -1;
                int row_left = dr;
                int col_left = dc;
                point p = from;
                for (int k = 1; k <= 3; ++k) {
                    bool take_row = best_row_first ? (row_left > 0) : (col_left == 0);
                    if (take_row) {
                        p.x += step_r;
                        --row_left;
                    } else {
                        p.y += step_c;
                        --col_left;
                    }
                    path_buf[w + k] = p;
                }
            }
        }
    };

    auto count_grid_path_turns = [&](const point* path_buf, int path_size)
        __attribute__((always_inline)) -> int {
        int turns = 0;
        int last_dir = -1;
        for (int pi = 1; pi < path_size; ++pi) {
            int step_r = path_buf[pi].x - path_buf[pi - 1].x;
            int step_c = path_buf[pi].y - path_buf[pi - 1].y;
            int dir = -1;
            if (step_r < 0) dir = 0;
            else if (step_r > 0) dir = 1;
            else if (step_c < 0) dir = 2;
            else if (step_c > 0) dir = 3;
            if (last_dir >= 0 && dir >= 0 && dir != last_dir) {
                ++turns;
            }
            if (dir >= 0) last_dir = dir;
        }
        return turns;
    };

    auto count_action_push_turns = [&](const SimpleVector<Action>& actions) -> int {
        int turns = 0;
        int last_dir = -1;
        for (int ai = 0; ai < actions.size; ++ai) {
            const Action& a = actions[ai];
            if (a.type != ActionType::PUSH) continue;
            point push_dir = normalize_axis_step(a.player_to, a.pos);
            int dir = -1;
            if (push_dir.x < 0) dir = 0;
            else if (push_dir.x > 0) dir = 1;
            else if (push_dir.y < 0) dir = 2;
            else if (push_dir.y > 0) dir = 3;
            if (last_dir >= 0 && dir >= 0 && dir != last_dir) ++turns;
            if (dir >= 0) last_dir = dir;
        }
        return turns;
    };

    auto build_direct_axis_candidate = [&](SubtaskResult* out) -> bool {
        if (!out || is_bomb_task) return false;
        if (start_pos == target_pos) return false;

        int dir = -1;
        int steps = 0;
        if (start_pos.x == target_pos.x) {
            dir = (target_pos.y < start_pos.y) ? 2 : 3;
            steps = solver_fast_abs(target_pos.y - start_pos.y);
        } else if (start_pos.y == target_pos.y) {
            dir = (target_pos.x < start_pos.x) ? 0 : 1;
            steps = solver_fast_abs(target_pos.x - start_pos.x);
        } else {
            return false;
        }
        if (steps <= 0) return false;

        point sim_box = start_pos;
        point sim_player = player;
        SimpleVector<Action> actions;
        const int dr_local[4] = {-1, 1, 0, 0};
        const int dc_local[4] = {0, 0, -1, 1};

        for (int si = 0; si < steps; ++si) {
            point next_box(sim_box.x + dr_local[dir], sim_box.y + dc_local[dir]);
            point push_pos(sim_box.x - dr_local[dir], sim_box.y - dc_local[dir]);

            if (next_box.x < 0 || next_box.x >= rows ||
                next_box.y < 0 || next_box.y >= cols ||
                push_pos.x < 0 || push_pos.x >= rows ||
                push_pos.y < 0 || push_pos.y >= cols) {
                return false;
            }
            if (wall_grid[next_box.x][next_box.y] ||
                wall_grid[push_pos.x][push_pos.y]) {
                return false;
            }
            if (box_bomb_obs_grid[next_box.x][next_box.y] ||
                box_bomb_obs_grid[push_pos.x][push_pos.y]) {
                return false;
            }
            if (dl_for_target[next_box.x][next_box.y]) {
                return false;
            }

            SimpleVector<point> walk_obstacles;
            for (int oi = 0; oi < other_boxes.size; ++oi) {
                walk_obstacles.push_back(other_boxes[oi]);
            }
            walk_obstacles.push_back(sim_box);
            SimpleVector<point> walk = bfs_path(sim_player, push_pos, walk_obstacles);
            if (walk.empty()) return false;

            for (int wi = 1; wi < walk.size; ++wi) {
                Action mv;
                mv.type = ActionType::MOVE;
                mv.pos = walk[wi];
                mv.box_char = 0;
                mv.player_to = point();
                actions.push_back(mv);
            }

            Action push;
            push.type = ActionType::PUSH;
            push.pos = next_box;
            push.box_char = box_char;
            push.player_to = sim_box;
            actions.push_back(push);

            sim_player = sim_box;
            sim_box = next_box;
        }

        if (!(sim_box == target_pos)) return false;
        *out = {true, box_char, -1, sim_box, actions, sim_player};
        return true;
    };

    auto build_direct_l_candidate = [&](bool row_first, SubtaskResult* out) -> bool {
        if (!out || is_bomb_task) return false;
        if (start_pos == target_pos) return false;

        point sim_box = start_pos;
        point sim_player = player;
        SimpleVector<Action> actions;

        const int dr_local[4] = {-1, 1, 0, 0};
        const int dc_local[4] = {0, 0, -1, 1};
        int dirs[64];
        int dir_count = 0;

        auto append_axis = [&](bool row_axis) {
            if (row_axis) {
                int dx = target_pos.x - sim_box.x;
                int d = (dx < 0) ? 0 : 1;
                for (int k = 0; k < solver_fast_abs(dx) && dir_count < (int)(sizeof(dirs) / sizeof(dirs[0])); ++k) {
                    dirs[dir_count++] = d;
                }
                sim_box.x = target_pos.x;
            } else {
                int dy = target_pos.y - sim_box.y;
                int d = (dy < 0) ? 2 : 3;
                for (int k = 0; k < solver_fast_abs(dy) && dir_count < (int)(sizeof(dirs) / sizeof(dirs[0])); ++k) {
                    dirs[dir_count++] = d;
                }
                sim_box.y = target_pos.y;
            }
        };

        sim_box = start_pos;
        append_axis(row_first);
        append_axis(!row_first);
        sim_box = start_pos;

        for (int si = 0; si < dir_count; ++si) {
            int d = dirs[si];
            point next_box(sim_box.x + dr_local[d], sim_box.y + dc_local[d]);
            point push_pos(sim_box.x - dr_local[d], sim_box.y - dc_local[d]);

            if (next_box.x < 0 || next_box.x >= rows ||
                next_box.y < 0 || next_box.y >= cols ||
                push_pos.x < 0 || push_pos.x >= rows ||
                push_pos.y < 0 || push_pos.y >= cols) {
                return false;
            }
            if (wall_grid[next_box.x][next_box.y] ||
                wall_grid[push_pos.x][push_pos.y]) {
                return false;
            }
            if (box_bomb_obs_grid[next_box.x][next_box.y] ||
                box_bomb_obs_grid[push_pos.x][push_pos.y]) {
                return false;
            }
            if (!dl_for_target[next_box.x][next_box.y]) {
                // ok
            } else {
                return false;
            }

            SimpleVector<point> walk_obstacles;
            for (int oi = 0; oi < other_boxes.size; ++oi) {
                walk_obstacles.push_back(other_boxes[oi]);
            }
            walk_obstacles.push_back(sim_box);
            SimpleVector<point> walk = bfs_path(sim_player, push_pos, walk_obstacles);
            if (walk.empty()) return false;

            for (int wi = 1; wi < walk.size; ++wi) {
                Action mv;
                mv.type = ActionType::MOVE;
                mv.pos = walk[wi];
                mv.box_char = 0;
                mv.player_to = point();
                actions.push_back(mv);
            }

            Action push;
            push.type = ActionType::PUSH;
            push.pos = next_box;
            push.box_char = box_char;
            push.player_to = sim_box;
            actions.push_back(push);

            sim_player = sim_box;
            sim_box = next_box;
        }

        if (!(sim_box == target_pos)) return false;
        *out = {true, box_char, -1, sim_box, actions, sim_player};
        return true;
    };

    auto choose_direct_l_candidate = [&]() -> SubtaskResult {
        SubtaskResult fail = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        SubtaskResult cand_a = fail;
        SubtaskResult cand_b = fail;
        bool ok_a = build_direct_l_candidate(true, &cand_a);
        bool ok_b = build_direct_l_candidate(false, &cand_b);
        if (!ok_a && !ok_b) return fail;
        if (ok_a && !ok_b) return cand_a;
        if (!ok_a && ok_b) return cand_b;

        int score_a = use_vehicle_route_cost
                    ? score_vehicle_grid_distance(cand_a.path)
                    : score_subtask_result(cand_a);
        int score_b = use_vehicle_route_cost
                    ? score_vehicle_grid_distance(cand_b.path)
                    : score_subtask_result(cand_b);
        int turns_a = use_vehicle_route_cost
                    ? score_vehicle_turns(cand_a.path)
                    : count_action_push_turns(cand_a.path);
        int turns_b = use_vehicle_route_cost
                    ? score_vehicle_turns(cand_b.path)
                    : count_action_push_turns(cand_b.path);
        if (score_b < score_a || (score_b == score_a && turns_b < turns_a)) {
            return cand_b;
        }
        return cand_a;
    };

    /* ------------------------------------------------------------------
     * C-2: 闁告凹鍨拌ぐ鍌炲礄閼恒儲娈堕柛妤€娲ㄦ鍥灳閺傝　鍋撻弨鏈紃get 闁告瑥绉???BFS 闂侇剙鐏濋。楣冩焼?box 閻犵儤绻勯‖鍥╂偘?
     *   闁告鍠庨悿鍕偝鐢喚绐梙euristic() = Manhattan闁挎稑鑻顔界鎼淬垺绠???闁哄牆顦靛〒鐑芥儍閸曨偅鍕鹃柛銉﹀劤娴滃憡鎷呮惔顖滅闁圭鏅涚槐鍫曟煂韫囨挶浜?
     *   闁哄倹婢橀悿鍕偝鐢喚绐楅柛蹇嬪劚瑜版盯宕?1 ???BFS闁炽儲鏌￠埀顒佹閹癸綁鎮?target_pos闁挎稑鐭傞崑锔句沪閸涚繝缂夌€殿喒鍋?wall +
     *         other_boxes闁挎稑婢僽btask 闁告劕鎳庨崣鐐閺嶎偒鍞稿☉鎾崇Т婵晠鏁嶆径娑氱???dist 閻炴侗鐓???
     *         婵絽绻戦濂稿箥閳轰胶娼?O(1) 闁哄被鍎撮妴鍐晬鐏炶偐鐭?admissible闁挎稑鐗呯粭鍛存偩瀹€瀣
     *   闁绘顫夐悾鈺呮晬濮濇笝mb task ???target 闁哄牜鍓濋棅鈺呭及?wall闁挎稑濂旂划鈺冪磼閸℃洑绨?target ???dist=0 閻犙囶棑???
     *         闁告鍟胯ぐ鏌ユ晬瀹€鍕桓閻忕偛鎳忔晶璺ㄤ沪閺囩喐顦уù鐘茬У椤ュ懘寮?is_wall闁挎稑鑻ぐ褔寮垫径搴㈠闯???wall 濞戞挸绉甸ˉ鍛村蓟?
     *   濞戞挸绉磋ぐ鍙夋綇?fallback闁挎稒淇洪妴鍐╃▔椤撴繆绀?-1 闁哄啫鐖奸埀顑藉亾???Manhattan闁挎稑鐗撴导鈺呭礂瀹ュ鏅╅悹鍥跺灡濡倗绮氬畡鑸海???
     *   濞村吋锚鐎垫煡鏁嶅顓炵樆 target_pos 缂傚倹鎸搁悺銊х棯椤栨凹鏆?BFS 閻炴侗鐓夌槐婊簎ngarian 闂傚啳鍩栭宀勫触鐏炶偐顏遍柣鈺婂枟閻栵絿鎮锕€娅???
     *         BFS N 婵炲棌妲勭槐婵堢磽閹惧磭鎽犻柛姘凹缁孩锛冮弽顭戝仹 BFS闁挎稑鑻幃妤冪磼?O(rows閼寸牚ols) 闁归鏌夌粈澶愬Υ?
     * ------------------------------------------------------------------ */
    static int16_t goal_dist_tbl[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];

#ifdef CLASSIC_BFS_CACHE
    bool goal_environment_matches =
        s_cached_goal_rows == rows &&
        s_cached_goal_cols == cols;
    if (goal_environment_matches) {
        for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri) {
            for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci) {
                if (s_cached_goal_wall_grid[ri][ci] !=
                    (wall_grid[ri][ci] ? 1u : 0u)) {
                    goal_environment_matches = false;
                    break;
                }
            }
            if (!goal_environment_matches) break;
        }
    }

    if (s_cached_goal_target == target_pos &&
        goal_environment_matches) {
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
                    if (wall_grid[np.x][np.y]) continue;
#ifdef CLASSIC_BFS_CACHE
                    // 缂佺虎鍨???BFS闁挎稒鐭粭澶愬炊閻愯桨缂夌紒鐘插船閻℃瑩鏁嶇仦鐓庘枏缂傚倹鎸搁悺銊︾▔鎼达綆鍞稿ù锝呯Ф閻ゅ棝寮悩鎻掑綘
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
        for (int ri = 0; ri < rows && ri < SOLVER_REPLAY_MAX_ROWS; ++ri) {
            for (int ci = 0; ci < cols && ci < SOLVER_REPLAY_MAX_COLS; ++ci) {
                s_cached_goal_dist[ri][ci] = goal_dist_tbl[ri][ci];
                s_cached_goal_wall_grid[ri][ci] =
                    wall_grid[ri][ci] ? 1u : 0u;
            }
        }
        s_cached_goal_target = target_pos;
        s_cached_goal_rows = rows;
        s_cached_goal_cols = cols;
#endif
    }
    #define GOAL_H(bp)  \
        (((bp).x >= 0 && (bp).x < SOLVER_REPLAY_MAX_ROWS && \
          (bp).y >= 0 && (bp).y < SOLVER_REPLAY_MAX_COLS && \
          goal_dist_tbl[(bp).x][(bp).y] >= 0) \
            ? (int)goal_dist_tbl[(bp).x][(bp).y] \
            : (solver_fast_abs((bp).x - target_pos.x) + \
               solver_fast_abs((bp).y - target_pos.y)))

    StateNode* const node_pool = g_subtask_node_pool;
    OpenEntry* const open_list = g_subtask_open_list;
    Action*    const action_pool = g_subtask_action_pool;
    int& node_pool_size = g_subtask_node_pool_size;
    int& open_list_size = g_subtask_open_list_size;
    int& action_pool_size = g_subtask_action_pool_size;
    node_pool_size = 0;
    open_list_size = 0;
    action_pool_size = 0;
    bool pool_overflow_logged = false;

    int h_val = GOAL_H(box_pos);
    last_subtask_deadlock_prunes = 0;
    last_subtask_deadlock_box = point(-1, -1);
    last_subtask_deadlock_target = target_pos;
    int max_open_size = 0;

    auto open_less = [&](const OpenEntry& a, const OpenEntry& b)
        __attribute__((always_inline)) -> bool {
        if (a.f != b.f) return a.f < b.f;
        if (a.push_turns != b.push_turns) return a.push_turns < b.push_turns;
        if (a.h != b.h) return a.h < b.h;
        return a.node_idx < b.node_idx;
    };
    auto open_swap = [&](int a, int b) __attribute__((always_inline)) {
        OpenEntry tmp = open_list[a];
        open_list[a] = open_list[b];
        open_list[b] = tmp;
    };
    auto open_push = [&](const OpenEntry& e) __attribute__((always_inline)) {
        if (open_list_size >= SUBTASK_OPEN_LIST_CAP) return;
        int idx = open_list_size++;
        open_list[idx] = e;
        while (idx > 0) {
            int parent_idx = (idx - 1) / 2;
            if (!open_less(open_list[idx], open_list[parent_idx])) break;
            open_swap(idx, parent_idx);
            idx = parent_idx;
        }
        if (open_list_size > max_open_size) max_open_size = open_list_size;
    };
    auto open_pop = [&]() __attribute__((always_inline)) -> OpenEntry {
        OpenEntry out = open_list[0];
        --open_list_size;
        if (open_list_size > 0) {
            open_list[0] = open_list[open_list_size];
            int idx = 0;
            while (true) {
                int left = idx * 2 + 1;
                int right = left + 1;
                int best = idx;
                if (left < open_list_size && open_less(open_list[left], open_list[best])) {
                    best = left;
                }
                if (right < open_list_size && open_less(open_list[right], open_list[best])) {
                    best = right;
                }
                if (best == idx) break;
                open_swap(idx, best);
                idx = best;
            }
        }
        return out;
    };

    int initial_h = h_val *
                    (use_vehicle_route_cost ? 1 : PLAN_COST_PUSH_STEP);
    node_pool[node_pool_size++] = {initial_h, 0,
                                   initial_h,
                                   box_pos, player, -1, 0,
                                   -1, 0, 0};
    open_push({initial_h, 0, (int16_t)initial_h, 0});

    int best_goal_idx = -1;
    int best_goal_g = CLASSIC_INF_COST;
    int16_t best_goal_turns = 32767;

    /* ------------------------------------------------------------------
     * A* 閻庢稒鍔掗幑銏ゅ礉?best-g ???闁炽儲鏌???2026-05 濞村吋锚鐎垫煡鏁???1 + A-2???
     *   缂備焦娼欑€规娊鏁?2x16x12x16闁挎稑鐗???SOLVER_REPLAY_MAX_ROWS/COLS 閻庨潧缍婄紞鍫ユ晬?
     *   閻庢稒锚閸嬪秹鏁嶅▎鐧焈OCRAM_SECTION 闁衡偓閹勮含 OCRAM???12KB 婵炲牏顣槐姘舵晬鐏炵偓锟ラ梻鍥ｅ亾 SDRAM cache flush
     *   婵炴挸鎳樺ù鍌炴晬濮濈rsion 闁瑰顒茬槐妾渋nt16_t闁挎稑顧€缁卞崬袙韫囨棏鍋?solve ???++ver闁挎稑鐬兼晶妤呭嫉椤掆偓濞叉牜绱掗弴鐔割槯???memset
     *   闁告鍠庨悿鍕偝鐢喚绐?2x32x32x32 bool 闁衡偓?SDRAM闁挎稑鏈惁鈥斥枎?memset 1MB + DCache flush闁挎稑鏈悗顒勫箞?
     *   闁告濮烽弫銈夋晬濮濈en + best_g 濞戞挶鍊???uint16 閻炴侗鐓???
     *         12*16*12*16*2*2 = 147,456 B ???144 KB???
     *   ???visited 闁革负鍔戦々璇测枎閳ュ啿鐓傞弶鍫㈠亾濡炲倻浜告担璇″姤闁绘鍩栭埀顑跨筏缁辨繃瀵煎鑸垫櫓閺夆晛娲ら幃鎾寸▔???(box,player) ???
     *   闁哄洨绻濈紞鍡涘礉閵娿倗绋婇柟顒冾唺閸烆剚绂掗悿顖滅唴鐎垫澘瀚哥槐鐪€est-g ???score_plan_actions 闁汇劌瀚崬顒佺閻ゎ垼鍤斿☉鏂款槷缁旀挳鎳涘ǎ顑藉亾?
     * ------------------------------------------------------------------ */
    #define SUBTASK_VIS_R SOLVER_REPLAY_MAX_ROWS  /* 12 */
    #define SUBTASK_VIS_C SOLVER_REPLAY_MAX_COLS  /* 16 */
    struct SubtaskVisitEntry {
        uint16_t version;
        uint16_t best_g;
        uint16_t best_push_turns;
        uint8_t best_push_dir;
        uint8_t reserved;
    };
    AT_OCRAM_SECTION(static SubtaskVisitEntry subtask_visit_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]);
    static uint16_t subtask_visited_version = 0;

    /* 闁规亽鍔忕换姗€鎮ч崼鐔告嫳闁告瑥鍤栫槐閬嶆嚐閵夈儲绀€缂備焦娲???0闁挎稑鑻崹顖炲磻濮橆偆顏辨繛鍡忓墲閳ь儸鍐ㄥ伎闂佹彃绻戠粩濠氭⒖鐠佸湱绀夐梺顒€鐏濋崢銈夊箮婵犲倸鍧???0 閻犲浂鍨甸缁樼▔閸濆嫬鍤掗悹浣告健???*/
    ++subtask_visited_version;
    if (subtask_visited_version == 0) {
        memset(subtask_visit_table, 0, sizeof(subtask_visit_table));
        subtask_visited_version = 1;
    }
    const uint16_t cur_ver = subtask_visited_version;

    /* best-g 閻炴侗鐓夌槐浼村触鐏炶偐顏?(box, player) 闁绘鍩栭埀顑跨瑜把囧捶閵婏腹鍋撶拋鍐叉暕濞寸娀鏀卞ú鎸庢媴鎼淬垺顦ч梺鎻掔У閺屽﹪宕楅妷鈺傂???*/
    #define VIS_IN_BOUND(bx, by, px, py) \
        ((bx) >= 0 && (bx) < SUBTASK_VIS_R && (by) >= 0 && (by) < SUBTASK_VIS_C && \
         (px) >= 0 && (px) < SUBTASK_VIS_R && (py) >= 0 && (py) < SUBTASK_VIS_C)
    #define VIS_GET_G(bx, by, px, py) \
        (VIS_IN_BOUND(bx, by, px, py) && \
         subtask_visit_table[bx][by][px][py].version == cur_ver ? \
            (int)subtask_visit_table[bx][by][px][py].best_g : CLASSIC_INF_COST)
    #define VIS_GET_PUSH_TURNS(bx, by, px, py) \
        (VIS_IN_BOUND(bx, by, px, py) && \
         subtask_visit_table[bx][by][px][py].version == cur_ver ? \
            (int)subtask_visit_table[bx][by][px][py].best_push_turns : CLASSIC_INF_COST)
    #define VIS_GET_PUSH_DIR(bx, by, px, py) \
        (VIS_IN_BOUND(bx, by, px, py) && \
         subtask_visit_table[bx][by][px][py].version == cur_ver ? \
            ((int)subtask_visit_table[bx][by][px][py].best_push_dir - 1) : -2)
    #define VIS_SET_BEST(bx, by, px, py, gv, pt, pd) \
        do { if (VIS_IN_BOUND(bx, by, px, py)) { \
                SubtaskVisitEntry* vis_e = \
                    &subtask_visit_table[bx][by][px][py]; \
                vis_e->version = cur_ver; \
                vis_e->best_g = \
                    (uint16_t)(((gv) > 65534) ? 65534 : (gv)); \
                vis_e->best_push_turns = \
                    (uint16_t)((((int)(pt)) > 65534) ? 65534 : ((int)(pt))); \
                vis_e->best_push_dir = \
                    (uint8_t)(((int)(pd)) + 1); \
             } } while (0)

    VIS_SET_BEST(box_pos.x, box_pos.y, player.x, player.y, 0, 0, -1);

    static bool player_obs_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    for (int ri = 0; ri < SOLVER_REPLAY_MAX_ROWS; ++ri) {
        for (int ci = 0; ci < SOLVER_REPLAY_MAX_COLS; ++ci) {
            player_obs_grid[ri][ci] = false;
        }
    }
    for (int k = 0; k < other_boxes.size; ++k) {
        const point& ob = other_boxes[k];
        if (ob.x >= 0 && ob.x < SOLVER_REPLAY_MAX_ROWS &&
            ob.y >= 0 && ob.y < SOLVER_REPLAY_MAX_COLS) {
            player_obs_grid[ob.x][ob.y] = true;
        }
    }
    static uint8_t player_neighbor_code
        [SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS][4];
    const int player_neighbor_dr[4] = {-1, 1, 0, 0};
    const int player_neighbor_dc[4] = {0, 0, -1, 1};
    for (int r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c) {
            for (int d = 0; d < 4; ++d) {
                int next_r = r + player_neighbor_dr[d];
                int next_c = c + player_neighbor_dc[d];
                uint8_t code = 0xFFu;
                if (r < rows && c < cols &&
                    next_r >= 0 && next_r < rows &&
                    next_c >= 0 && next_c < cols &&
                    !wall_grid[next_r][next_c] &&
                    !player_obs_grid[next_r][next_c]) {
                    code = (uint8_t)(((uint8_t)next_r << 4) |
                                     (uint8_t)next_c);
                }
                player_neighbor_code[r][c][d] = code;
            }
        }
    }

    SimpleVector<Action> segment_actions_scratch;
    SimpleVector<point> segment_obstacles_scratch;

    auto build_segment_push_candidate = [&](const int* seg_dirs,
                                             const int* seg_lens,
                                             int seg_count,
                                             SubtaskResult* out) -> bool {
        if (!out || is_bomb_task || seg_count <= 0) return false;

        point sim_box = start_pos;
        point sim_player = player;
        segment_actions_scratch.clear();
        const int dr_local[4] = {-1, 1, 0, 0};
        const int dc_local[4] = {0, 0, -1, 1};

        for (int si = 0; si < seg_count; ++si) {
            int d = seg_dirs[si];
            if (d < 0 || d >= 4 || seg_lens[si] <= 0) return false;
            for (int step = 0; step < seg_lens[si]; ++step) {
                point next_box(sim_box.x + dr_local[d], sim_box.y + dc_local[d]);
                point push_pos(sim_box.x - dr_local[d], sim_box.y - dc_local[d]);
                if (next_box.x < 0 || next_box.x >= rows ||
                    next_box.y < 0 || next_box.y >= cols ||
                    push_pos.x < 0 || push_pos.x >= rows ||
                    push_pos.y < 0 || push_pos.y >= cols) {
                    return false;
                }
                if (wall_grid[next_box.x][next_box.y] ||
                    wall_grid[push_pos.x][push_pos.y]) {
                    return false;
                }
                if (box_bomb_obs_grid[next_box.x][next_box.y] ||
                    box_bomb_obs_grid[push_pos.x][push_pos.y]) {
                    return false;
                }
                if (dl_for_target[next_box.x][next_box.y]) return false;

                if (!(sim_player == push_pos)) {
                    segment_obstacles_scratch.clear();
                    for (int oi = 0; oi < other_boxes.size; ++oi) {
                        segment_obstacles_scratch.push_back(other_boxes[oi]);
                    }
                    segment_obstacles_scratch.push_back(sim_box);
                    SimpleVector<point> walk =
                        bfs_path(sim_player, push_pos, segment_obstacles_scratch);
                    if (walk.empty()) return false;
                    for (int wi = 1; wi < walk.size; ++wi) {
                        Action move;
                        move.type = ActionType::MOVE;
                        move.pos = walk[wi];
                        move.box_char = 0;
                        move.player_to = point();
                        segment_actions_scratch.push_back(move);
                    }
                }

                Action push;
                push.type = ActionType::PUSH;
                push.pos = next_box;
                push.box_char = box_char;
                push.player_to = sim_box;
                segment_actions_scratch.push_back(push);

                sim_player = sim_box;
                sim_box = next_box;
            }
        }

        if (!(sim_box == target_pos)) return false;
        *out = {true, box_char, -1, sim_box,
                segment_actions_scratch, sim_player};
        return true;
    };

    auto choose_monotone_three_segment_candidate =
        [&](int incumbent_score, int incumbent_turns) -> SubtaskResult {
        SubtaskResult best = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        int best_score = incumbent_score;
        int best_turns = incumbent_turns;

        auto dir_from_delta = [](int delta, bool row_axis) -> int {
            if (row_axis) return (delta < 0) ? 0 : 1;
            return (delta < 0) ? 2 : 3;
        };

        auto try_segments = [&](const int* dirs_in, const int* lens_in, int in_count) {
            int dirs[3];
            int lens[3];
            int count = 0;
            for (int si = 0; si < in_count; ++si) {
                if (lens_in[si] <= 0) continue;
                if (count > 0 && dirs[count - 1] == dirs_in[si]) {
                    lens[count - 1] += lens_in[si];
                } else {
                    if (count >= 3) return;
                    dirs[count] = dirs_in[si];
                    lens[count] = lens_in[si];
                    ++count;
                }
            }
            if (count <= 0 || count > 3) return;

            int lower_bound = 0;
            point bound_box = start_pos;
            point bound_player = player;
            const int bound_dr[4] = {-1, 1, 0, 0};
            const int bound_dc[4] = {0, 0, -1, 1};
            for (int si = 0; si < count; ++si) {
                const int d = dirs[si];
                point push_pos(bound_box.x - bound_dr[d],
                               bound_box.y - bound_dc[d]);
                lower_bound += heuristic(bound_player, push_pos) + lens[si];
                bound_player = point(
                    bound_box.x + bound_dr[d] * (lens[si] - 1),
                    bound_box.y + bound_dc[d] * (lens[si] - 1));
                bound_box = point(bound_box.x + bound_dr[d] * lens[si],
                                  bound_box.y + bound_dc[d] * lens[si]);
            }
            if (use_vehicle_route_cost && lower_bound > best_score) return;

            SubtaskResult cand =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            if (!build_segment_push_candidate(dirs, lens, count, &cand)) return;

            int cand_score = use_vehicle_route_cost
                           ? score_vehicle_grid_distance(cand.path)
                           : score_box_subtask_result(cand, start_pos, target_pos);
            int cand_turns = use_vehicle_route_cost
                           ? score_vehicle_turns(cand.path)
                           : count_action_push_turns(cand.path);
            if (cand_score < best_score ||
                (cand_score == best_score && cand_turns < best_turns)) {
                best = cand;
                best_score = cand_score;
                best_turns = cand_turns;
            }
        };

        for (int pivot_row = 0; pivot_row < rows; ++pivot_row) {
            int d0 = pivot_row - start_pos.x;
            int d1 = target_pos.y - start_pos.y;
            int d2 = target_pos.x - pivot_row;
            int dirs[3] = {
                dir_from_delta(d0, true),
                dir_from_delta(d1, false),
                dir_from_delta(d2, true)
            };
            int lens[3] = {solver_fast_abs(d0), solver_fast_abs(d1), solver_fast_abs(d2)};
            try_segments(dirs, lens, 3);
        }

        for (int pivot_col = 0; pivot_col < cols; ++pivot_col) {
            int d0 = pivot_col - start_pos.y;
            int d1 = target_pos.x - start_pos.x;
            int d2 = target_pos.y - pivot_col;
            int dirs[3] = {
                dir_from_delta(d0, false),
                dir_from_delta(d1, true),
                dir_from_delta(d2, false)
            };
            int lens[3] = {solver_fast_abs(d0), solver_fast_abs(d1), solver_fast_abs(d2)};
            try_segments(dirs, lens, 3);
        }

        return best;
    };

    auto try_alternating_tail_rewrite = [&](const SubtaskResult& original,
                                            SubtaskResult* out) -> bool {
        if (!out || is_bomb_task || !original.success) return false;

        int seg_dirs[16];
        int seg_lens[16];
        int seg_count = 0;
        int last_dir = -1;
        int push_count = 0;

        for (int ai = 0; ai < original.path.size; ++ai) {
            const Action& a = original.path[ai];
            if (a.type != ActionType::PUSH) continue;
            point push_dir = normalize_axis_step(a.player_to, a.pos);
            int d = -1;
            if (push_dir.x < 0) d = 0;
            else if (push_dir.x > 0) d = 1;
            else if (push_dir.y < 0) d = 2;
            else if (push_dir.y > 0) d = 3;
            if (d < 0) return false;

            ++push_count;
            if (d == last_dir && seg_count > 0) {
                ++seg_lens[seg_count - 1];
            } else {
                if (seg_count >= (int)(sizeof(seg_dirs) / sizeof(seg_dirs[0]))) return false;
                seg_dirs[seg_count] = d;
                seg_lens[seg_count] = 1;
                ++seg_count;
                last_dir = d;
            }
        }

        if (seg_count != 4 || push_count <= 0) return false;
        if (seg_dirs[0] != seg_dirs[2] || seg_dirs[1] != seg_dirs[3]) return false;

        int new_dirs[3] = {seg_dirs[0], seg_dirs[1], seg_dirs[2]};
        int new_lens[3] = {
            seg_lens[0],
            seg_lens[1] + seg_lens[3],
            seg_lens[2]
        };

        SubtaskResult candidate = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        if (!build_segment_push_candidate(new_dirs, new_lens, 3, &candidate)) return false;

        int original_turns = use_vehicle_route_cost
                           ? score_vehicle_turns(original.path)
                           : count_action_push_turns(original.path);
        int candidate_turns = use_vehicle_route_cost
                            ? score_vehicle_turns(candidate.path)
                            : count_action_push_turns(candidate.path);
        int original_score = use_vehicle_route_cost
                           ? score_vehicle_grid_distance(original.path)
                           : score_subtask_result(original);
        int candidate_score = use_vehicle_route_cost
                            ? score_vehicle_grid_distance(candidate.path)
                            : score_subtask_result(candidate);
        if (use_vehicle_route_cost) {
            if (candidate_score > original_score) return false;
            if (candidate_score == original_score &&
                candidate_turns >= original_turns) return false;
        } else {
            if (candidate_turns >= original_turns) return false;
            if (candidate_score >= original_score) return false;
        }

        *out = candidate;
        return true;
    };

    auto make_subtask_success = [&](int leaf_idx) -> SubtaskResult {
        if (debug_stats) SDBG_LOG("[SDBG] Subtask OK: iters=%d, max_open=%d\n", iterations, max_open_size);
        const StateNode& leaf = node_pool[leaf_idx];
        SimpleVector<Action> full = reconstruct_path(node_pool, node_pool_size,
                                                     action_pool, action_pool_size,
                                                     leaf_idx);
        SubtaskResult result = {true, box_char, -1, leaf.b_pos, full, leaf.p_pos};

        int result_turns = use_vehicle_route_cost
                         ? score_vehicle_turns(result.path)
                         : count_action_push_turns(result.path);
        if (!is_bomb_task &&
            s_enable_subtask_direct_l_rewrite &&
            (start_pos.x == target_pos.x || start_pos.y == target_pos.y)) {
            SubtaskResult direct_axis =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            if (build_direct_axis_candidate(&direct_axis)) {
                int direct_score = use_vehicle_route_cost
                                 ? score_vehicle_grid_distance(direct_axis.path)
                                 : score_subtask_result(direct_axis);
                int result_score = use_vehicle_route_cost
                                 ? score_vehicle_grid_distance(result.path)
                                 : score_subtask_result(result);
                int direct_turns = use_vehicle_route_cost
                                 ? score_vehicle_turns(direct_axis.path)
                                 : count_action_push_turns(direct_axis.path);
                if (direct_score < result_score ||
                    (direct_score == result_score && direct_turns < result_turns)) {
                    result = direct_axis;
                    result_turns = direct_turns;
                }
            }
        }
        if (!is_bomb_task &&
            s_enable_subtask_direct_l_rewrite &&
            start_pos.x != target_pos.x &&
            start_pos.y != target_pos.y) {
            SubtaskResult direct_l = choose_direct_l_candidate();
            if (direct_l.success) {
                int direct_score = use_vehicle_route_cost
                                 ? score_vehicle_grid_distance(direct_l.path)
                                 : score_subtask_result(direct_l);
                int result_score = use_vehicle_route_cost
                                 ? score_vehicle_grid_distance(result.path)
                                 : score_subtask_result(result);
                int direct_turns = use_vehicle_route_cost
                                 ? score_vehicle_turns(direct_l.path)
                                 : count_action_push_turns(direct_l.path);
                if (direct_score < result_score ||
                    (direct_score == result_score && direct_turns < result_turns)) {
                    result = direct_l;
                    result_turns = direct_turns;
                }
            }
        }
        if (!is_bomb_task &&
            s_enable_subtask_direct_l_rewrite &&
            start_pos.x != target_pos.x &&
            start_pos.y != target_pos.y &&
            result_turns > 1) {
            int result_score = use_vehicle_route_cost
                             ? score_vehicle_grid_distance(result.path)
                             : score_box_subtask_result(result, start_pos, target_pos);
            SubtaskResult monotone3 =
                choose_monotone_three_segment_candidate(result_score,
                                                         result_turns);
            if (monotone3.success) {
                int monotone_score = use_vehicle_route_cost
                                   ? score_vehicle_grid_distance(monotone3.path)
                                   : score_box_subtask_result(monotone3, start_pos, target_pos);
                int monotone_turns = use_vehicle_route_cost
                                   ? score_vehicle_turns(monotone3.path)
                                   : count_action_push_turns(monotone3.path);
                if (monotone_score < result_score ||
                    (monotone_score == result_score && monotone_turns < result_turns)) {
                    result = monotone3;
                    result_turns = monotone_turns;
                }
            }
        }
        if (!is_bomb_task &&
            s_enable_subtask_direct_l_rewrite &&
            result_turns > 1) {
            SubtaskResult rewritten =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            if (try_alternating_tail_rewrite(result, &rewritten)) {
                result = rewritten;
            }
        }

        store_subtask_cache(result);
        return result;
    };

    while (open_list_size > 0) {
        iterations++;

        OpenEntry current_open = open_pop();
        int curr_idx = current_open.node_idx;
        StateNode curr = node_pool[curr_idx];

        const SubtaskVisitEntry& state_visit =
            subtask_visit_table[curr.b_pos.x][curr.b_pos.y]
                               [curr.p_pos.x][curr.p_pos.y];
        bool state_seen = state_visit.version == cur_ver;
        int state_best_g = state_seen ? (int)state_visit.best_g : CLASSIC_INF_COST;
        int state_best_turns = state_seen
                             ? (int)state_visit.best_push_turns
                             : CLASSIC_INF_COST;
        int state_best_dir = state_seen
                           ? ((int)state_visit.best_push_dir - 1)
                           : -2;
        if (state_best_dir == curr.last_push_dir &&
            (curr.g > state_best_g ||
             (curr.g == state_best_g && curr.push_turns > state_best_turns))) {
            continue;
        }

        if (best_goal_idx >= 0 &&
            (curr.f > best_goal_g ||
             (curr.f == best_goal_g && curr.push_turns >= best_goal_turns))) {
            return make_subtask_success(best_goal_idx);
        }
        
        // Check Goal
        if (curr.b_pos == target_pos) {
            if (curr.g < best_goal_g ||
                (curr.g == best_goal_g && curr.push_turns < best_goal_turns)) {
                best_goal_idx = curr_idx;
                best_goal_g = curr.g;
                best_goal_turns = curr.push_turns;
            }
            continue;
        }

        /* ------------------------------------------------------------------
         * 濡澘瀚鍝ョ不濡ゅ啫璐熼悗纭呮硾瑜板弶娼忛幑鎰崺缂佸倽顕???(B-2 濞村吋锚???
         *   闁告鍠庨悿鍕偝鐢喚绐? 濞戞搩浜濈敮褰掑礉閵婏附鐓欓柛姘灦閻︹剝绋夐鍫濆幋???bfs_path(curr.p_pos, push_pos, obs)
         *              ???闁告艾濂???curr ???4 婵炲棴绱曠€氼厾绮╃€ｎ亜寮???BFS闁挎稑鑻妵鍥煂韫囨稑娅???
         *   闁哄倹婢橀悿鍕偝鐢喚绐楁慨锝呯箣???curr pop 闁告艾楠告禒娑欑▔閳ь剙鈻?multi-source???BFS闁挎稑鑻敐鐐差煥閳ュ啿寮???
         *              dist + parent 閻炴侗鐓??? 濞戞搩浜濋弻鐔煎触閹寸儐娲?O(1) 闁哄被鍎???+ O(path) 闂佹彃绉???
         *   闁轰礁鐗婇悘澶愭晬濞嗙洉S 閻犲鍟伴弫銈夊礄韫囨挾姣?3/4闁挎稒鍩爈ayer_obs 濞寸姴鎳忛悗顖炴焻閻樿京顏???
         *   閻庢稒锚閸嬪秹鏁嶅纾榓tic 閻忕偐鍋撻梺顔哄妽閺嗙喓绱掗崟鍓佺缂備焦娼欑€瑰磭鈧潧缍???SOLVER_REPLAY_MAX_*
         * ------------------------------------------------------------------ */
        static uint8_t player_dist_code
            [SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS];
        static uint8_t player_parent_code
            [SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS];
        uint32_t player_seen[6] = {0, 0, 0, 0, 0, 0};
        uint8_t player_code =
            (uint8_t)(((uint8_t)curr.p_pos.x << 4) |
                      (uint8_t)curr.p_pos.y);
        uint8_t box_code =
            (uint8_t)(((uint8_t)curr.b_pos.x << 4) |
                      (uint8_t)curr.b_pos.y);
        {
            uint8_t bfs_buf[SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS];
            int q_head = 0;
            int q_tail = 0;
            const int bfs_dr[4] = {-1, 1, 0, 0};
            const int bfs_dc[4] = {0, 0, -1, 1};
#if SOLVER_BFS_EARLY_EXIT
            static bool push_target_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
            uint8_t early_targets[4];
            int targets_needed = 0;
            int targets_found = 0;
            for (int d = 0; d < 4; ++d) {
                int push_r = curr.b_pos.x - bfs_dr[d];
                int push_c = curr.b_pos.y - bfs_dc[d];
                if (push_r < 0 || push_r >= rows ||
                    push_c < 0 || push_c >= cols) continue;
                if (wall_grid[push_r][push_c]) continue;
                if (player_obs_grid[push_r][push_c]) continue;
                if (push_target_grid[push_r][push_c]) continue;
                push_target_grid[push_r][push_c] = true;
                early_targets[targets_needed++] =
                    (uint8_t)(((uint8_t)push_r << 4) | (uint8_t)push_c);
            }
#endif
            if (curr.p_pos.x >= 0 && curr.p_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                curr.p_pos.y >= 0 && curr.p_pos.y < SOLVER_REPLAY_MAX_COLS) {
                player_dist_code[player_code] = 0;
                player_parent_code[player_code] = 0xFFu;
                player_seen[player_code >> 5] |= 1u << (player_code & 31);
                bfs_buf[q_tail++] = player_code;
#if SOLVER_BFS_EARLY_EXIT
                if (push_target_grid[curr.p_pos.x][curr.p_pos.y]) ++targets_found;
#endif
            }
            while (q_head < q_tail) {
                uint8_t cur_code = bfs_buf[q_head++];
                int cur_r = cur_code >> 4;
                int cur_c = cur_code & 0x0F;
                for (int ni = 0; ni < 4; ++ni) {
                    uint8_t next_code = player_neighbor_code[cur_r][cur_c][ni];
                    if (next_code == 0xFFu || next_code == box_code) continue;
                    uint32_t next_bit = 1u << (next_code & 31);
                    uint32_t* next_seen_word = &player_seen[next_code >> 5];
                    if ((*next_seen_word & next_bit) != 0u) continue;
                    player_dist_code[next_code] =
                        (uint8_t)(player_dist_code[cur_code] + 1u);
                    player_parent_code[next_code] = cur_code;
                    *next_seen_word |= next_bit;
                    if (q_tail < (int)(sizeof(bfs_buf) / sizeof(bfs_buf[0]))) {
                        bfs_buf[q_tail++] = next_code;
                    }
#if SOLVER_BFS_EARLY_EXIT
                    int next_r = next_code >> 4;
                    int next_c = next_code & 0x0F;
                    if (push_target_grid[next_r][next_c]) ++targets_found;
#endif
                }
#if SOLVER_BFS_EARLY_EXIT
                if (targets_needed > 0 && targets_found >= targets_needed) break;
#endif
            }
#if SOLVER_BFS_EARLY_EXIT
            for (int d = 0; d < targets_needed; ++d) {
                int target_r = early_targets[d] >> 4;
                int target_c = early_targets[d] & 0x0F;
                push_target_grid[target_r][target_c] = false;
            }
#endif
        }

        // Expand Pushes
        int dr[] = {-1, 1, 0, 0};
        int dc[] = {0, 0, -1, 1};

        // 缂備胶鍠嶇粩鎾棘閻熺増鍊婚悹鍥у閸ㄥ酣鏁嶅鈺沘fter闁挎稑鐗愮粔鍏兼交閹寸姵绐楅柡宥呮祫缁辨碍绋夋潪鏉跨槣闁挎稑顔卭bility闁挎稑鐗呯花鈺侇潰閵夈儱顤呴柛姘灱閸ゆ粓鎮介崡鐐差唺闁挎稑顦拹鐔告綇閸涱偀鍋?
        // 閺夆晝鍋熼悽濠氬箑瑜嶉〃娑㈠礉闁秶澶勯柛鏂垮船閹绱掗鐔疯吂缂佺姴褰夌换姘跺箰娴ｈ鐓欓柛姘煀缁辨繈宕欒箛鎾舵瘜閺夌儐鍓欓梿鍡涘Υ?
        int mobility[4] = {0, 0, 0, 0};
        int h_after[4] = {9999, 9999, 9999, 9999};
        for (int d = 0; d < 4; ++d) {
            point nb(curr.b_pos.x + dr[d], curr.b_pos.y + dc[d]);
            point pp(curr.b_pos.x - dr[d], curr.b_pos.y - dc[d]);
            if (nb.x < 0 || nb.x >= rows || nb.y < 0 || nb.y >= cols) continue;
            if (wall_grid[nb.x][nb.y]) continue;
            if (pp.x < 0 || pp.x >= rows || pp.y < 0 || pp.y >= cols) continue;
            if (wall_grid[pp.x][pp.y]) continue;

            {
                int h_val = GOAL_H(nb);
                int aligned = (solver_fast_abs(nb.x - target_pos.x) == 0 ||
                               solver_fast_abs(nb.y - target_pos.y) == 0) ? 0 : 1;
                h_after[d] = h_val * SUBTASK_DIR_H_WEIGHT + aligned;
            }

            int m1 = box_mobility_grid[nb.x][nb.y][d ^ 1];
            if (m1 == 0) { mobility[d] = 0; continue; }

            point nb2(nb.x + dr[d], nb.y + dc[d]);
            if (nb2.x < 0 || nb2.x >= rows || nb2.y < 0 || nb2.y >= cols) {
                mobility[d] = m1; continue;
            }
            if (wall_grid[nb2.x][nb2.y]) {
                mobility[d] = m1; continue;
            }
            int m2 = box_mobility_grid[nb2.x][nb2.y][d ^ 1];
            mobility[d] = m1 < m2 ? m1 : m2;
        }

        // 閻犲洤瀚???= continuity_bonus ???h_after??? + mobility闁挎稑鐗愮粔鐑橆殗濡法楔濞村吋锕???
        int sorted[4] = {0, 1, 2, 3};
        for (int a = 0; a < 3; ++a)
            for (int b = a + 1; b < 4; ++b) {
                int da = sorted[a], db = sorted[b];
                int ca = (curr.last_push_dir >= 0 && da == curr.last_push_dir) ? SUBTASK_DIR_CONTINUITY_BONUS : 0;
                int cb = (curr.last_push_dir >= 0 && db == curr.last_push_dir) ? SUBTASK_DIR_CONTINUITY_BONUS : 0;
                int sa = ca - h_after[da] * SUBTASK_DIR_H_AFTER_WEIGHT + mobility[da];
                int sb = cb - h_after[db] * SUBTASK_DIR_H_AFTER_WEIGHT + mobility[db];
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
            g_subtask_p_path_size = 0;
            g_subtask_reversed_size = 0;
            int i = dir_order[di];
            point next_box(curr.b_pos.x + dr[i], curr.b_pos.y + dc[i]);
            point push_pos(curr.b_pos.x - dr[i], curr.b_pos.y - dc[i]); // Player stands here
            
            // Check boundaries
            if (next_box.x < 0 || next_box.x >= rows || next_box.y < 0 || next_box.y >= cols) continue;
            if (push_pos.x < 0 || push_pos.x >= rows || push_pos.y < 0 || push_pos.y >= cols) continue;
            
            // Check Walls (Box cannot move into wall, UNLESS it is a bomb targeting that wall)
            bool wall_collision = wall_grid[next_box.x][next_box.y];
            if (wall_collision) {
                if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                    // This is valid: Bomb moves into target wall
                } else {
                    continue; // Normal box cannot hit wall
                }
            }
            
            // Check Obstacles (Other boxes/bombs)
            if (box_bomb_obs_grid[next_box.x][next_box.y]) continue;
            
            if (!is_bomb_task && dl_for_target[next_box.x][next_box.y]) {
                ++last_subtask_deadlock_prunes;
                last_subtask_deadlock_box = next_box;
                last_subtask_deadlock_target = target_pos;
                if (debug_stats) {
                    SDBG_LOG("[SDBG] Deadlock prune box=(%d,%d) target=(%d,%d)\n",
                             next_box.x + 1,
                             next_box.y + 1,
                             target_pos.x + 1,
                             target_pos.y + 1);
                }
                continue;
            }

            // Check Obstacles at PushFrom (Except Player)
            if (box_bomb_obs_grid[push_pos.x][push_pos.y]) continue;
            
            // Check Player Reachability闁挎稑婀?2闁挎稒鐡?1) ???dist ???+ O(path) 闁搞儳鍋???parent 闂佹彃绉寸紓鎾绘晬?
            // 闁告鍠庨悿鍕偝鐢喚绐楁慨锝呯箣闁叉粓寮悷鐗堝€婚梺顔垮Г鐎氬墽鎲?player_obs闁挎稑娼祎her_boxes + curr.b_pos闁挎稑顦懟鐔烘嫬?bfs_path
            // 缂佹稑顦悳顖炲箑瑜濈槐鐗堢▔?bfs_path 濞达綀娉曢弫銈夋儎缁嬫寧鍊遍柣銊ュ濞堟壆鍠婂澶嬭偁闁告粌鑻ú鎾存交閻愯　鍋撳鎰佹綈闁告帗鐟辩槐婵堟崉椤栨氨绐???start..end 闁告牕鎳庨幆鍫熺▔閵堝浂浼傞柣銊ュ缁參宕?
            bool player_reachable = false;
            int walk_grid_steps = 0;
            SubtaskVisitEntry* next_visit =
                &subtask_visit_table[next_box.x][next_box.y]
                                    [curr.b_pos.x][curr.b_pos.y];
            bool next_seen = next_visit->version == cur_ver;
            int prev_g = next_seen ? (int)next_visit->best_g : CLASSIC_INF_COST;
            int prev_turns = next_seen
                           ? (int)next_visit->best_push_turns
                           : CLASSIC_INF_COST;
            int prev_dir = next_seen
                         ? ((int)next_visit->best_push_dir - 1)
                         : -2;
            if (curr.p_pos == push_pos) {
                // 闁绘壕鏅涢宥咁啅閹绘帗韬柟鎭掑妼婵晜鎷呭鍐ｅ亾閸屾瑧绠介柟闀愭缁楀矂宕㈤悢椋庢澖闁绘粓顣︾粩鎾嚊鏉堝墽绐梡_path 濞戞捁娅ｉ埞鏍晬鐏炵偓锟?MOVE action???
                player_reachable = true;
            } else if (push_pos.x >= 0 && push_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                       push_pos.y >= 0 && push_pos.y < SOLVER_REPLAY_MAX_COLS) {
                uint8_t push_code =
                    (uint8_t)(((uint8_t)push_pos.x << 4) |
                              (uint8_t)push_pos.y);
                if ((player_seen[push_code >> 5] &
                     (1u << (push_code & 31))) == 0u) {
                    continue;
                }
                // ???push_pos 闁搞儳鍋為崙浠嬫嚊?curr.p_pos闁挎稑鐭傞崳绋款嚈?path
                walk_grid_steps = player_dist_code[push_code];
                int min_step_cost = 0;
                if (use_vehicle_route_cost) {
                    min_step_cost = walk_grid_steps + 1;
                } else {
                    min_step_cost = walk_grid_steps * PLAN_COST_MOVE_STEP +
                                    PLAN_COST_PUSH_STEP;
                    if (curr.p_pos.x != push_pos.x &&
                        curr.p_pos.y != push_pos.y) {
                        ++min_step_cost;
                    }
                    if (curr.last_push_dir < 0) {
                        min_step_cost +=
                            walk_grid_steps * PLAN_COST_INITIAL_WALK_FACTOR;
                    } else if (curr.last_push_dir != i) {
                        min_step_cost += PLAN_COST_PUSH_DIR_CHANGE;
                    }
                    if (curr.last_push_dir >= 0 && walk_grid_steps > 0 &&
                        PLAN_COST_COMPOUND_PUSH_PENALTY > 0) {
                        min_step_cost += PLAN_COST_COMPOUND_PUSH_PENALTY;
                    }
                    if (mobility[i] == 0 && h_after[i] != 0) {
                        min_step_cost += PLAN_COST_DOOMED_PUSH_PENALTY;
                    }
                    if (!is_bomb_task) {
                        int before_dist = solver_fast_abs(curr.b_pos.x - target_pos.x) +
                                          solver_fast_abs(curr.b_pos.y - target_pos.y);
                        int after_dist = solver_fast_abs(next_box.x - target_pos.x) +
                                         solver_fast_abs(next_box.y - target_pos.y);
                        if (after_dist > before_dist) {
                            min_step_cost += BOX_ROUTE_AWAY_PENALTY;
                        }
                        if (curr.last_push_dir >= 0 && curr.last_push_dir != i) {
                            min_step_cost += BOX_ROUTE_DIR_CHANGE_PENALTY;
                            if (i == (curr.last_push_dir ^ 1)) {
                                min_step_cost += BOX_ROUTE_REVERSE_PENALTY;
                            }
                        }
                    }
                }

                int min_next_g = curr.g + min_step_cost;
                int min_next_turns = curr.push_turns;
                if (!use_vehicle_route_cost) {
                    min_next_turns +=
                        (curr.last_push_dir >= 0 && curr.last_push_dir != i) ? 1 : 0;
                }
                if (prev_dir == i &&
                    (min_next_g > prev_g ||
                     (min_next_g == prev_g && min_next_turns >= prev_turns))) {
                } else {
                uint8_t p_code =
                    (uint8_t)(((uint8_t)push_pos.x << 4) | (uint8_t)push_pos.y);
                uint8_t start_code =
                    (uint8_t)(((uint8_t)curr.p_pos.x << 4) | (uint8_t)curr.p_pos.y);
                int guard = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS + 8;
                while (p_code != start_code && guard-- > 0) {
                    if (g_subtask_reversed_size >= 256) break;
                    int p_r = p_code >> 4;
                    int p_c = p_code & 0x0F;
                    g_subtask_reversed_buf[g_subtask_reversed_size++] = point(p_r, p_c);
                    uint8_t parent_code = player_parent_code[p_code];
                    if (parent_code == 0xFFu) break;
                    p_code = parent_code;
                }
                if (p_code == start_code) {
                    if (g_subtask_reversed_size < 256) {
                        g_subtask_reversed_buf[g_subtask_reversed_size++] = curr.p_pos;
                    }
                    for (int ri = g_subtask_reversed_size - 1; ri >= 0; --ri) {
                        if (g_subtask_p_path_size >= 256) break;
                        g_subtask_p_path_buf[g_subtask_p_path_size++] = g_subtask_reversed_buf[ri];
                    }
                    player_reachable = true;
                    if (g_subtask_p_path_size > 2) {
                        reduce_path_turns_bitmap(g_subtask_p_path_buf,
                                                 g_subtask_p_path_size,
                                                 256,
                                                 curr.b_pos);
                    }
                }
                }
            }

            if (player_reachable) {
                // 闁哄牆顦伴弲銉╁箳閵娧屽敻
                StateNode next_node;
                int walk_steps = walk_grid_steps;
                int walk_turns = count_grid_path_turns(g_subtask_p_path_buf,
                                                       g_subtask_p_path_size);
                int step_cost = walk_steps * PLAN_COST_MOVE_STEP
                              + walk_turns
                              + PLAN_COST_PUSH_STEP;
                if (use_vehicle_route_cost) {
                    step_cost = walk_steps + 1;
                } else {
                    if (curr.last_push_dir < 0) {
                        step_cost += walk_steps * PLAN_COST_INITIAL_WALK_FACTOR;
                    } else if (curr.last_push_dir != i) {
                        step_cost += PLAN_COST_PUSH_DIR_CHANGE;
                    }
                    if (curr.last_push_dir >= 0 && walk_steps > 0 &&
                        PLAN_COST_COMPOUND_PUSH_PENALTY > 0) {
                        step_cost += PLAN_COST_COMPOUND_PUSH_PENALTY;
                    }
                }
                // Vehicle-mode candidates use executable car travel only. The
                // legacy mode remains available for stable monotone box routes.
                // doom_penalty: ???box ???m1==0 鐞涖劎銇氱拠銉︽煙閸氭垶甯归崚鐗堫劥??? A* 娴犲秳绱版潻顓濆敩
                // 娴ｅ棔绱伴崶鐘冲腹娑撳秴濮╅崣宥咁槻閸ョ偤鈧偓闁姵鍨氶弶銉ユ礀閹割垵宕?(???box B idx 6 L+RR 閸戔偓娴ｅ秶些 0).
                // 闂勩倝娼?box 瀹歌尙绮￠崚鎷屾彧 target (h_after==0), 濮濄倖妞?A* 閼奉亞鍔х紒鍫燁剾.
                // 2026-06-15: ???box B idx 6+10 閺夈儱娲栭幐顖濆幢, 闁灝鍘?A* 闁甯归崥搴㈩劥???
                if (!use_vehicle_route_cost &&
                    mobility[i] == 0 && h_after[i] != 0) {
                    step_cost += PLAN_COST_DOOMED_PUSH_PENALTY;
                }
                if (!is_bomb_task && !use_vehicle_route_cost) {
                    int before_dist = solver_fast_abs(curr.b_pos.x - target_pos.x) +
                                      solver_fast_abs(curr.b_pos.y - target_pos.y);
                    int after_dist = solver_fast_abs(next_box.x - target_pos.x) +
                                     solver_fast_abs(next_box.y - target_pos.y);
                    if (after_dist > before_dist) {
                        step_cost += BOX_ROUTE_AWAY_PENALTY;
                    }
                    if (curr.last_push_dir >= 0 && curr.last_push_dir != i) {
                        step_cost += BOX_ROUTE_DIR_CHANGE_PENALTY;
                        if (i == (curr.last_push_dir ^ 1)) {
                            step_cost += BOX_ROUTE_REVERSE_PENALTY;
                        }
                    }
                }

                next_node.g = curr.g + step_cost;
                next_node.b_pos = next_box;
                next_node.p_pos = curr.b_pos; // Player moves to where box was
                next_node.last_push_dir = i;
                if (use_vehicle_route_cost) {
                    int transition_turns = 0;
                    int last_vehicle_dir = curr.last_push_dir;
                    for (int pi = 1; pi < g_subtask_p_path_size; ++pi) {
                        int step_r = g_subtask_p_path_buf[pi].x -
                                     g_subtask_p_path_buf[pi - 1].x;
                        int step_c = g_subtask_p_path_buf[pi].y -
                                     g_subtask_p_path_buf[pi - 1].y;
                        int vehicle_dir = -1;
                        if (step_r < 0) vehicle_dir = 0;
                        else if (step_r > 0) vehicle_dir = 1;
                        else if (step_c < 0) vehicle_dir = 2;
                        else if (step_c > 0) vehicle_dir = 3;
                        if (last_vehicle_dir >= 0 && vehicle_dir >= 0 &&
                            last_vehicle_dir != vehicle_dir) {
                            ++transition_turns;
                        }
                        if (vehicle_dir >= 0) last_vehicle_dir = vehicle_dir;
                    }
                    if (last_vehicle_dir >= 0 && last_vehicle_dir != i) {
                        ++transition_turns;
                    }
                    next_node.push_turns = curr.push_turns + transition_turns;
                } else {
                    next_node.push_turns = curr.push_turns +
                        ((curr.last_push_dir >= 0 && curr.last_push_dir != i) ? 1 : 0);
                }
                if (prev_dir == i &&
                    (next_node.g > prev_g ||
                     (next_node.g == prev_g && next_node.push_turns >= prev_turns))) {
                    continue;
                }

                next_node.h = GOAL_H(next_box) *
                              (use_vehicle_route_cost ? 1 : PLAN_COST_PUSH_STEP);
                next_node.f = next_node.g + next_node.h;
                next_node.parent = curr_idx;
                int actions_needed = g_subtask_p_path_size + 2;
                if (action_pool_size + actions_needed > SUBTASK_ACTION_POOL_CAP ||
                    node_pool_size + 1 > SUBTASK_NODE_POOL_CAP ||
                    open_list_size + 1 > SUBTASK_OPEN_LIST_CAP) {
                    if (!pool_overflow_logged) {
                        PRINT_MSG("[SOLVER] subtask pool overflow, dropping branch (iters=%d)\n",
                                  iterations);
                        pool_overflow_logged = true;
                    }
                    continue;
                }

                next_node.seg_start = action_pool_size;
                
                // Add Player Moves
                for(int k=1; k<g_subtask_p_path_size; ++k) { // Skip start pos (index 0)
                    // MOVE actions
                     action_pool[action_pool_size++] = {ActionType::MOVE, g_subtask_p_path_buf[k], 0, point()};
                }
                
                // Add Push Action (bomb: push into wall, then explode as separate step)
                Action push_action;
                push_action.type = ActionType::PUSH;
                push_action.pos = next_box; // Box moves to here
                push_action.box_char = box_char;
                push_action.player_to = curr.b_pos; // Player ends up here
                action_pool[action_pool_size++] = push_action;

                if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                    // Bomb reached target wall ???push complete, now explode at wall.
                    // Separate EXPLODE action so sdbg replay shows bomb at wall
                    // before it disappears.
                    Action boom;
                    boom.type        = ActionType::EXPLODE;
                    boom.pos         = target_pos;       // explosion centre
                    boom.box_char    = '*';
                    boom.player_to   = curr.b_pos;       // player does not move
                    action_pool[action_pool_size++] = boom;
                }
                next_node.seg_len = action_pool_size - next_node.seg_start;

                // Mark best known cost for this state.
                next_visit->version = cur_ver;
                next_visit->best_g =
                    (uint16_t)((next_node.g > 65534) ? 65534 : next_node.g);
                next_visit->best_push_turns = (uint16_t)next_node.push_turns;
                next_visit->best_push_dir =
                    (uint8_t)(next_node.last_push_dir + 1);

                int next_idx = node_pool_size;
                node_pool[node_pool_size++] = next_node;
                open_push({next_node.f, next_node.push_turns,
                           (int16_t)next_node.h, next_idx});
            }
        }
    }
    
    if (best_goal_idx >= 0) {
        return make_subtask_success(best_goal_idx);
    }

    if (debug_stats) SDBG_LOG("[SDBG] Subtask FAIL: iters=%d, max_open=%d\n", iterations, max_open_size);
    #undef SUBTASK_VIS_R
    #undef SUBTASK_VIS_C
    #undef VIS_IN_BOUND
    #undef VIS_GET_G
    #undef VIS_GET_PUSH_TURNS
    #undef VIS_GET_PUSH_DIR
    #undef VIS_SET_BEST
    #undef GOAL_H
    {
        SubtaskResult result = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        store_subtask_cache(result);
        return result;
    }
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

static bool route_distance_better(int distance,
                                  int secondary,
                                  int tertiary,
                                  int order,
                                  int best_distance,
                                  int best_secondary,
                                  int best_tertiary,
                                  int best_order) {
    if (distance != best_distance) return distance < best_distance;
    if (secondary != best_secondary) return secondary < best_secondary;
    if (tertiary != best_tertiary) return tertiary < best_tertiary;
    return order < best_order;
}

AT_ITCM_SECTION_INIT(
SimpleVector<point> SemanticSolver::bfs_path(point start,
                                             point end,
                                             const SimpleVector<point>& obstacles,
                                             int initial_dir)) {
    if (start.x < 0 || start.y < 0 || end.x < 0 || end.y < 0) {
        return SimpleVector<point>(0);
    }
    if (start.x >= rows || start.y >= cols || end.x >= rows || end.y >= cols ||
        start.x >= 32 || start.y >= 32 || end.x >= 32 || end.y >= 32) {
        return SimpleVector<point>(0);
    }
    if (start == end) {
        SimpleVector<point> path;
        path.push_back(start);
        return path;
    }

    #define BFS_PATH_CACHE_CAPACITY 16384
    #define BFS_PATH_CACHE_BUCKET_COUNT 8192
    struct BfsPathCacheEntry {
        bool valid;
        uint32_t hash;
        uint32_t layout_epoch;
        int bucket_next;
        point start;
        point end;
        int8_t initial_dir;
        int obstacle_count;
        point obstacles[MAX_BOXES * 2];
        SimpleVector<point> path;

        BfsPathCacheEntry()
            : valid(false),
              hash(0),
              layout_epoch(0),
              bucket_next(-1),
              start(-1, -1),
              end(-1, -1),
              initial_dir(-1),
              obstacle_count(0),
              path(0) {}
    };

    AT_SDRAM_SECTION(static BfsPathCacheEntry
        s_bfs_path_cache[BFS_PATH_CACHE_CAPACITY]);
    static int s_bfs_path_cache_bucket_heads[BFS_PATH_CACHE_BUCKET_COUNT];
    static int s_bfs_path_cache_next = 0;
    static bool s_bfs_path_cache_buckets_initialized = false;

    if (!s_bfs_path_cache_buckets_initialized) {
        for (int i = 0; i < BFS_PATH_CACHE_BUCKET_COUNT; ++i) {
            s_bfs_path_cache_bucket_heads[i] = -1;
        }
        s_bfs_path_cache_buckets_initialized = true;
    }

    const uint32_t layout_epoch =
        solver_cache_sync_layout(rows, cols, grid);
    uint32_t path_hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) {
        path_hash ^= v;
        path_hash *= 16777619u;
    };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)(uint8_t)p.x);
        mix_u32((uint32_t)(uint8_t)p.y);
    };
    int normalized_initial_dir = (initial_dir >= 0 && initial_dir < 4) ? initial_dir : -1;
    mix_u32((uint32_t)rows);
    mix_u32((uint32_t)cols);
    mix_point(start);
    mix_point(end);
    mix_u32((uint32_t)(normalized_initial_dir + 1));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_u32((uint32_t)(uint8_t)grid[r][c]);
        }
    }
    mix_u32((uint32_t)obstacles.size);
    for (int i = 0; i < obstacles.size; ++i) {
        mix_point(obstacles[i]);
    }

    auto bfs_path_bucket_index = [](uint32_t hash) -> int {
        hash ^= hash >> 16;
        hash *= 0x7feb352du;
        hash ^= hash >> 15;
        return (int)(hash % BFS_PATH_CACHE_BUCKET_COUNT);
    };

    auto bfs_path_cache_matches = [&](const BfsPathCacheEntry& e)
        __attribute__((always_inline)) -> bool {
        if (!e.valid || e.layout_epoch != layout_epoch ||
            e.hash != path_hash) return false;
        if (!(e.start == start) || !(e.end == end)) return false;
        if (e.initial_dir != normalized_initial_dir) return false;
        if (e.obstacle_count != obstacles.size) return false;
        for (int i = 0; i < obstacles.size && i < MAX_BOXES * 2; ++i) {
            if (!(e.obstacles[i] == obstacles[i])) return false;
        }
        return true;
    };

    auto unlink_bfs_path_cache_entry = [&](int entry_index) {
        BfsPathCacheEntry& entry = s_bfs_path_cache[entry_index];
        if (!entry.valid) {
            entry.bucket_next = -1;
            return;
        }
        int bucket = bfs_path_bucket_index(entry.hash);
        int* link = &s_bfs_path_cache_bucket_heads[bucket];
        for (int traversed = 0;
             *link >= 0 && traversed < BFS_PATH_CACHE_CAPACITY;
             ++traversed) {
            if (*link == entry_index) {
                *link = entry.bucket_next;
                entry.bucket_next = -1;
                return;
            }
            link = &s_bfs_path_cache[*link].bucket_next;
        }
        entry.bucket_next = -1;
    };
    auto link_bfs_path_cache_entry = [&](int entry_index) {
        BfsPathCacheEntry& entry = s_bfs_path_cache[entry_index];
        int bucket = bfs_path_bucket_index(entry.hash);
        entry.bucket_next = s_bfs_path_cache_bucket_heads[bucket];
        s_bfs_path_cache_bucket_heads[bucket] = entry_index;
    };

    int cache_index =
        s_bfs_path_cache_bucket_heads[bfs_path_bucket_index(path_hash)];
    for (int traversed = 0;
         cache_index >= 0 && traversed < BFS_PATH_CACHE_CAPACITY;
         ++traversed) {
        const BfsPathCacheEntry& e = s_bfs_path_cache[cache_index];
        if (bfs_path_cache_matches(e)) {
            return e.path;
        }
        cache_index = e.bucket_next;
    }

    auto store_bfs_path_cache = [&](const SimpleVector<point>& path)
        __attribute__((always_inline)) {
        int entry_index = s_bfs_path_cache_next;
        BfsPathCacheEntry& e = s_bfs_path_cache[entry_index];
        s_bfs_path_cache_next =
            (s_bfs_path_cache_next + 1) %
            (int)(sizeof(s_bfs_path_cache) / sizeof(s_bfs_path_cache[0]));
        unlink_bfs_path_cache_entry(entry_index);
        e.valid = false;
        e.valid = true;
        e.hash = path_hash;
        e.layout_epoch = layout_epoch;
        e.start = start;
        e.end = end;
        e.initial_dir = (int8_t)normalized_initial_dir;
        e.obstacle_count = obstacles.size;
        for (int i = 0; i < MAX_BOXES * 2; ++i) {
            e.obstacles[i] = (i < obstacles.size) ? obstacles[i] : point(-1, -1);
        }
        e.path = path;
        link_bfs_path_cache_entry(entry_index);
    };

    const int DIR_START = 4;
    const int INF = 999999;
    static int best_steps[32][32][5];
    static int best_turns[32][32][5];
    static bool closed[32][32][5];
    static point parent[32][32][5];
    static int8_t parent_dir[32][32][5];

    for (int r = 0; r < rows && r < 32; ++r) {
        for (int c = 0; c < cols && c < 32; ++c) {
            for (int d = 0; d < 5; ++d) {
                best_steps[r][c][d] = INF;
                best_turns[r][c][d] = INF;
                closed[r][c][d] = false;
                parent[r][c][d] = point(-1, -1);
                parent_dir[r][c][d] = -1;
            }
        }
    }

    static bool blocked_grid[32][32];
    for (int r = 0; r < rows && r < 32; ++r) {
        for (int c = 0; c < cols && c < 32; ++c) {
            blocked_grid[r][c] = (grid[r][c] == '#');
        }
    }
    for (int k = 0; k < obstacles.size; ++k) {
        const point& obstacle = obstacles[k];
        if (obstacle.x >= 0 && obstacle.x < rows &&
            obstacle.y >= 0 && obstacle.y < cols &&
            obstacle.x < 32 && obstacle.y < 32) {
            blocked_grid[obstacle.x][obstacle.y] = true;
        }
    }

    auto blocked = [&](point p) __attribute__((always_inline)) -> bool {
        if (p.x < 0 || p.x >= rows || p.y < 0 || p.y >= cols) return true;
        return blocked_grid[p.x][p.y];
    };

    if (blocked(start) || blocked(end)) {
        SimpleVector<point> empty;
        store_bfs_path_cache(empty);
        return empty;
    }

    int start_dir = (normalized_initial_dir >= 0) ? normalized_initial_dir : DIR_START;
    best_steps[start.x][start.y][start_dir] = 0;
    best_turns[start.x][start.y][start_dir] = 0;
    int end_dir = -1;
    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    struct BfsOpenState {
        point p;
        int8_t dir;
    };
    static BfsOpenState open_states[32 * 32 * 5];
    static int16_t open_pos[32][32][5];
    int open_count = 0;

    for (int r = 0; r < rows && r < 32; ++r) {
        for (int c = 0; c < cols && c < 32; ++c) {
            for (int d = 0; d < 5; ++d) {
                open_pos[r][c][d] = -1;
            }
        }
    }

    auto open_state_better = [&](const BfsOpenState& a,
                                 const BfsOpenState& b)
        __attribute__((always_inline)) -> bool {
        int sa = best_steps[a.p.x][a.p.y][a.dir];
        int sb = best_steps[b.p.x][b.p.y][b.dir];
        int ta = best_turns[a.p.x][a.p.y][a.dir];
        int tb = best_turns[b.p.x][b.p.y][b.dir];
        return route_distance_better(sa, ta, a.p.x * 32 + a.p.y, a.dir,
                                     sb, tb, b.p.x * 32 + b.p.y, b.dir);
    };

    auto open_swap = [&](int a, int b) __attribute__((always_inline)) {
        BfsOpenState tmp = open_states[a];
        open_states[a] = open_states[b];
        open_states[b] = tmp;
        open_pos[open_states[a].p.x][open_states[a].p.y][open_states[a].dir] = (int16_t)a;
        open_pos[open_states[b].p.x][open_states[b].p.y][open_states[b].dir] = (int16_t)b;
    };
    auto open_push_or_decrease = [&](const BfsOpenState& state)
        __attribute__((always_inline)) {
        int idx = open_pos[state.p.x][state.p.y][state.dir];
        if (idx < 0) {
            if (open_count >= (int)(sizeof(open_states) / sizeof(open_states[0]))) return;
            idx = open_count++;
            open_states[idx] = state;
            open_pos[state.p.x][state.p.y][state.dir] = (int16_t)idx;
        }
        while (idx > 0) {
            int parent_idx = (idx - 1) / 2;
            if (!open_state_better(open_states[idx], open_states[parent_idx])) break;
            open_swap(idx, parent_idx);
            idx = parent_idx;
        }
    };
    auto open_pop = [&]() __attribute__((always_inline)) -> BfsOpenState {
        BfsOpenState out = open_states[0];
        open_pos[out.p.x][out.p.y][out.dir] = -1;
        --open_count;
        if (open_count > 0) {
            open_states[0] = open_states[open_count];
            open_pos[open_states[0].p.x][open_states[0].p.y][open_states[0].dir] = 0;
            int idx = 0;
            while (true) {
                int left = idx * 2 + 1;
                int right = left + 1;
                int best = idx;
                if (left < open_count &&
                    open_state_better(open_states[left], open_states[best])) {
                    best = left;
                }
                if (right < open_count &&
                    open_state_better(open_states[right], open_states[best])) {
                    best = right;
                }
                if (best == idx) break;
                open_swap(idx, best);
                idx = best;
            }
        }
        return out;
    };

    open_push_or_decrease({start, (int8_t)start_dir});

    while (open_count > 0) {
        BfsOpenState state = open_pop();
        point curr = state.p;
        int curr_dir = state.dir;
        if (closed[curr.x][curr.y][curr_dir]) continue;
        int curr_steps = best_steps[curr.x][curr.y][curr_dir];
        int curr_turns = best_turns[curr.x][curr.y][curr_dir];
        closed[curr.x][curr.y][curr_dir] = true;
        if (curr == end) {
            end_dir = curr_dir;
            break;
        }

        for (int d = 0; d < 4; ++d) {
            point next(curr.x + dr[d], curr.y + dc[d]);
            if (next.x < 0 || next.x >= 32 || next.y < 0 || next.y >= 32) continue;
            if (blocked(next)) continue;
            int next_steps = curr_steps + 1;
            int next_turns = curr_turns + ((curr_dir != DIR_START && curr_dir != d) ? 1 : 0);
            if (!route_distance_better(next_steps,
                                       next_turns,
                                       0,
                                       d,
                                       best_steps[next.x][next.y][d],
                                       best_turns[next.x][next.y][d],
                                       0,
                                       d)) {
                continue;
            }
            best_steps[next.x][next.y][d] = next_steps;
            best_turns[next.x][next.y][d] = next_turns;
            parent[next.x][next.y][d] = curr;
            parent_dir[next.x][next.y][d] = (int8_t)curr_dir;
            open_push_or_decrease({next, (int8_t)d});
        }
    }

    if (end_dir >= 0) {
        SimpleVector<point> path;
        point p = end;
        int dir = end_dir;
        int guard = rows * cols * 5 + 8;
        while (!(p == start) && dir >= 0 && guard-- > 0) {
            path.push_back(p);
            point pp = parent[p.x][p.y][dir];
            int pd = parent_dir[p.x][p.y][dir];
            p = pp;
            dir = pd;
        }
        if (p == start) {
            path.push_back(start);
            SimpleVector<point> reversed_path;
            for (int i = path.size - 1; i >= 0; --i) reversed_path.push_back(path[i]);
            SimpleVector<point> reduced_path = reduce_path_turns(reversed_path, obstacles);
            store_bfs_path_cache(reduced_path);
            return reduced_path;
        }
    }

    SimpleVector<point> empty;
    store_bfs_path_cache(empty);
    return empty;
}

void SemanticSolver::build_identification_obstacles(SimpleVector<point>& obstacles) {
    obstacles.clear();
    for (int k = 0; k < box_count; ++k) {
        if (boxes[k].pos.x >= 0 && boxes[k].pos.y >= 0) {
            obstacles.push_back(boxes[k].pos);
        }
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
    int best_turns = 999999;
    int best_push_station_penalty = 999999;
    int best_push_corridor = -1;
    int best_side_penalty = 999999;
    int best_axis_penalty = 999999;

    bool target_is_pushable = false;
    for (int b = 0; b < box_count; ++b) {
        if (boxes[b].active && boxes[b].pos == target_pos) {
            target_is_pushable = true;
            break;
        }
    }
    if (!target_is_pushable) {
        for (int b = 0; b < bomb_count; ++b) {
            if (bombs[b] == target_pos) {
                target_is_pushable = true;
                break;
            }
        }
    }

    auto observation_obstacle_at = [&](point p) -> bool {
        for (int k = 0; k < obstacles.size; ++k) {
            if (obstacles[k] == p && !(p == target_pos)) return true;
        }
        return false;
    };

    auto observation_cell_free = [&](point p) -> bool {
        if (p.x < 0 || p.x >= rows || p.y < 0 || p.y >= cols) return false;
        if (is_wall(p.x, p.y)) return false;
        if (observation_obstacle_at(p)) return false;
        return true;
    };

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
                candidate_cost = 0;
                for (int i = 1; i < candidate_path.size; ++i) {
                    candidate_cost += abs(candidate_path[i].x - candidate_path[i - 1].x) +
                                      abs(candidate_path[i].y - candidate_path[i - 1].y);
                }
            } else {
                candidate_cost = ar + ac;
            }
#else
            candidate_path = bfs_path(current_pos, nb, obstacles);
            if (candidate_path.empty()) continue;
            for (int i = 1; i < candidate_path.size; ++i) {
                candidate_cost += abs(candidate_path[i].x - candidate_path[i - 1].x) +
                                  abs(candidate_path[i].y - candidate_path[i - 1].y);
            }
#endif
        }

        int candidate_turns = 0;
        int prev_dir = -1;
        for (int i = 1; i < candidate_path.size; ++i) {
            int dr = candidate_path[i].x - candidate_path[i - 1].x;
            int dc = candidate_path[i].y - candidate_path[i - 1].y;
            int dir = -1;
            if (dr < 0) dir = 0;
            else if (dr > 0) dir = 1;
            else if (dc < 0) dir = 2;
            else if (dc > 0) dir = 3;
            if (prev_dir >= 0 && dir >= 0 && dir != prev_dir) {
                ++candidate_turns;
            }
            if (dir >= 0) prev_dir = dir;
        }

        int side_penalty = 2;
        int axis_penalty = 2;
        int rel_r = current_pos.x - target_pos.x;
        int rel_c = current_pos.y - target_pos.y;
        if (abs(rel_r) >= abs(rel_c) && rel_r != 0) {
            side_penalty = ((nb.x - target_pos.x) == ((rel_r > 0) ? 1 : -1)) ? 0 : 1;
            axis_penalty = (nb.x == target_pos.x) ? 1 : 0;
        } else if (rel_c != 0) {
            side_penalty = ((nb.y - target_pos.y) == ((rel_c > 0) ? 1 : -1)) ? 0 : 1;
            axis_penalty = (nb.y == target_pos.y) ? 1 : 0;
        }

        int push_station_penalty = 1;
        int push_corridor = 0;
        if (target_is_pushable) {
            point push_dir(target_pos.x - nb.x, target_pos.y - nb.y);
            if (point_manhattan_len(push_dir) == 1) {
                point p(target_pos.x + push_dir.x, target_pos.y + push_dir.y);
                while (observation_cell_free(p)) {
                    push_station_penalty = 0;
                    ++push_corridor;
                    p.x += push_dir.x;
                    p.y += push_dir.y;
                }
            }
        }

        bool better = false;
        if (candidate_cost < *best_cost) {
            better = true;
        } else if (candidate_cost == *best_cost) {
            if (candidate_turns < best_turns) {
                better = true;
            } else if (candidate_turns == best_turns) {
                if (push_station_penalty < best_push_station_penalty) {
                    better = true;
                } else if (push_station_penalty == best_push_station_penalty) {
                    if (push_corridor > best_push_corridor) {
                        better = true;
                    } else if (push_corridor == best_push_corridor) {
                        if (side_penalty < best_side_penalty) {
                            better = true;
                        } else if (side_penalty == best_side_penalty) {
                            if (axis_penalty < best_axis_penalty) {
                                better = true;
                            } else if (axis_penalty == best_axis_penalty &&
                                       (best_neighbor->x == -1 ||
                                        heuristic(nb, current_pos) < heuristic(*best_neighbor, current_pos))) {
                                better = true;
                            }
                        }
                    }
                }
            }
        }

        if (better) {
            *best_cost = candidate_cost;
            best_turns = candidate_turns;
            best_push_station_penalty = push_station_penalty;
            best_push_corridor = push_corridor;
            best_side_penalty = side_penalty;
            best_axis_penalty = axis_penalty;
            *best_neighbor = nb;
            *best_path = candidate_path;
        }
    }

    return best_neighbor->x != -1;
}

bool SemanticSolver::find_best_observation_plan_for_target(
    point current_pos,
    point target_pos,
    const SimpleVector<point>& obstacles,
    ObservationPlan* candidate) {
    if (!candidate) return false;

    SimpleVector<point> object_obstacles;
    for (int k = 0; k < obstacles.size; ++k) {
        if (obstacles[k] == target_pos) continue;
        object_obstacles.push_back(obstacles[k]);
    }

    int object_cost = 999999;
    if (current_pos == target_pos) {
        object_cost = 0;
    } else {
        SimpleVector<point> object_path = bfs_path(current_pos,
                                                   target_pos,
                                                   object_obstacles);
        if (!object_path.empty()) {
            object_cost = 0;
            for (int i = 1; i < object_path.size; ++i) {
                object_cost += abs(object_path[i].x - object_path[i - 1].x) +
                               abs(object_path[i].y - object_path[i - 1].y);
            }
        }
    }
    candidate->object_path_cost = object_cost;

    point best_neighbor(-1, -1);
    SimpleVector<point> best_path(0);
    int best_cost = 999999;
    if (!find_best_observation_path(current_pos,
                                    target_pos,
                                    obstacles,
                                    &best_neighbor,
                                    &best_path,
                                    &best_cost)) {
        return false;
    }

    candidate->reachable = true;
    candidate->target_pos = target_pos;
    candidate->observe_pos = best_neighbor;
    candidate->path = best_path;
    candidate->path_cost = best_cost;
    return true;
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
        if (targets[i].consumed || !targets[i].verified) continue;
        if (targets[i].real_id < '0' || targets[i].real_id > '9') return false;
        ++target_slot_count[targets[i].real_id - '0'];
    }

    return true;
}

bool SemanticSolver::semantic_verified_counts_closed() const {
    int active_box_count = 0;
    int available_target_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active) continue;
        ++active_box_count;
        if (!boxes[i].verified) return false;
    }
    for (int i = 0; i < target_count; ++i) {
        if (targets[i].consumed) continue;
        ++available_target_count;
        if (!targets[i].verified) return false;
    }
    if (active_box_count != available_target_count) return false;

    int box_slot_count[10];
    int target_slot_count[10];
    if (!collect_verified_semantic_slot_counts(box_slot_count, target_slot_count)) {
        return false;
    }
    for (int k = 0; k < 10; ++k) {
        if (box_slot_count[k] != target_slot_count[k]) return false;
    }
    return true;
}

bool SemanticSolver::reopen_semantic_closure_conflicts() {
    int active_box_count = 0;
    int available_target_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++active_box_count;
    }
    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].consumed) ++available_target_count;
    }
    if (active_box_count != available_target_count) {
        SDBG_LOG("[OBS-CLOSURE] cardinality mismatch active_boxes=%d available_targets=%d\n",
                 active_box_count,
                 available_target_count);
        return false;
    }

    int box_slot_count[10];
    int target_slot_count[10];
    if (!collect_verified_semantic_slot_counts(box_slot_count, target_slot_count)) {
        return false;
    }

    bool conflict_slot[10] = {false};
    int conflict_slot_count = 0;
    for (int k = 0; k < 10; ++k) {
        if (box_slot_count[k] == target_slot_count[k]) continue;
        conflict_slot[k] = true;
        ++conflict_slot_count;
        SDBG_LOG("[OBS-CLOSURE] mismatch pair=%c/%c boxes=%d targets=%d\n",
                 (char)('A' + k),
                 (char)('0' + k),
                 box_slot_count[k],
                 target_slot_count[k]);
    }
    if (conflict_slot_count <= 0) return false;

    int reopened_boxes = 0;
    int reopened_targets = 0;
    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active || !boxes[i].verified) continue;
        int slot = boxes[i].real_id - 'A';
        if (slot < 0 || slot >= 10 || !conflict_slot[slot]) continue;
        boxes[i].verified = false;
        boxes[i].inferred = false;
        boxes[i].real_id = 0;
        boxes[i].show_id = false;
        boxes[i].obs_failed = false;
        boxes[i].obs_attempts = 0;
        ++reopened_boxes;
    }
    for (int i = 0; i < target_count; ++i) {
        if (targets[i].consumed || !targets[i].verified) continue;
        int slot = targets[i].real_id - '0';
        if (slot < 0 || slot >= 10 || !conflict_slot[slot]) continue;
        targets[i].verified = false;
        targets[i].inferred = false;
        targets[i].real_id = 0;
        targets[i].show_id = false;
        targets[i].obs_failed = false;
        targets[i].obs_attempts = 0;
        ++reopened_targets;
    }
    SDBG_LOG("[OBS-CLOSURE] reopen conflicts slots=%d boxes=%d targets=%d\n",
             conflict_slot_count,
             reopened_boxes,
             reopened_targets);
    return reopened_boxes > 0 || reopened_targets > 0;
}

bool SemanticSolver::mark_semantic_closure_inference(bool is_box,
                                                      int index,
                                                      char real_id) {
    if (index < 0) return false;
    const bool valid_id = is_box
                        ? (real_id >= 'A' && real_id <= 'J')
                        : (real_id >= '0' && real_id <= '9');
    if (!valid_id) return false;

    if (is_box) {
        if (index >= box_count || !boxes[index].active || boxes[index].verified) {
            return false;
        }
        boxes[index].real_id = real_id;
        boxes[index].verified = true;
        boxes[index].inferred = true;
        boxes[index].show_id = true;
        boxes[index].obs_failed = false;
        boxes[index].obs_attempts = 0;
        return true;
    }

    if (index >= target_count || targets[index].consumed ||
        targets[index].verified) {
        return false;
    }
    targets[index].real_id = real_id;
    targets[index].verified = true;
    targets[index].inferred = true;
    targets[index].show_id = true;
    targets[index].obs_failed = false;
    targets[index].obs_attempts = 0;
    return true;
}

bool SemanticSolver::apply_semantic_closure_inference() {
    int active_box_count = 0;
    int available_target_count = 0;
    int unverified_boxes = 0;
    int unverified_targets = 0;
    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active) continue;
        ++active_box_count;
        if (!boxes[i].verified) ++unverified_boxes;
    }
    for (int i = 0; i < target_count; ++i) {
        if (targets[i].consumed) continue;
        ++available_target_count;
        if (!targets[i].verified) ++unverified_targets;
    }
    if (active_box_count <= 0 ||
        active_box_count != available_target_count ||
        (unverified_boxes == 0 && unverified_targets == 0)) {
        return false;
    }

    int box_slot_count[10];
    int target_slot_count[10];
    if (!collect_verified_semantic_slot_counts(box_slot_count,
                                               target_slot_count)) {
        return false;
    }

    int full_multiset[10] = {0};
    bool multiset_known = false;
    if (unverified_boxes == 0) {
        memcpy(full_multiset, box_slot_count, sizeof(full_multiset));
        multiset_known = true;
    } else if (unverified_targets == 0) {
        memcpy(full_multiset, target_slot_count, sizeof(full_multiset));
        multiset_known = true;
    } else {
        int confirmed_total = 0;
        for (int k = 0; k < 10; ++k) {
            full_multiset[k] = box_slot_count[k] > target_slot_count[k]
                             ? box_slot_count[k]
                             : target_slot_count[k];
            confirmed_total += full_multiset[k];
        }
        multiset_known = confirmed_total == active_box_count;
    }
    if (!multiset_known) return false;

    for (int k = 0; k < 10; ++k) {
        if (box_slot_count[k] > full_multiset[k] ||
            target_slot_count[k] > full_multiset[k]) {
            return false;
        }
    }

    bool changed = false;
    if (unverified_boxes > 0) {
        int missing_slots = 0;
        int missing_slot = -1;
        int missing_total = 0;
        for (int k = 0; k < 10; ++k) {
            int missing = full_multiset[k] - box_slot_count[k];
            if (missing <= 0) continue;
            ++missing_slots;
            missing_slot = k;
            missing_total += missing;
        }
        if (missing_slots == 1 && missing_total == unverified_boxes) {
            for (int i = 0; i < box_count; ++i) {
                if (!boxes[i].active || boxes[i].verified) continue;
                if (mark_semantic_closure_inference(
                        true, i, (char)('A' + missing_slot))) {
                    SDBG_LOG("[OBS-CLOSURE] infer box[%d]=%c source=unique-multiset\n",
                             i,
                             (char)('A' + missing_slot));
                    changed = true;
                }
            }
        }
    }

    if (unverified_targets > 0) {
        int missing_slots = 0;
        int missing_slot = -1;
        int missing_total = 0;
        for (int k = 0; k < 10; ++k) {
            int missing = full_multiset[k] - target_slot_count[k];
            if (missing <= 0) continue;
            ++missing_slots;
            missing_slot = k;
            missing_total += missing;
        }
        if (missing_slots == 1 && missing_total == unverified_targets) {
            for (int i = 0; i < target_count; ++i) {
                if (targets[i].consumed || targets[i].verified) continue;
                if (mark_semantic_closure_inference(
                        false, i, (char)('0' + missing_slot))) {
                    SDBG_LOG("[OBS-CLOSURE] infer target[%d]=%c source=unique-multiset\n",
                             i,
                             (char)('0' + missing_slot));
                    changed = true;
                }
            }
        }
    }
    return changed;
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

bool SemanticSolver::semantic_observation_pose_is_valid(point observe_pos,
                                                        point object_pos) const {
    return player == observe_pos &&
           abs(player.x - object_pos.x) + abs(player.y - object_pos.y) == 1;
}

bool SemanticSolver::mark_semantic_observation_success(bool is_box, int index,
                                                       char real_id,
                                                       point observe_pos) {
    if (index < 0) return false;

    const bool valid_id = is_box
                        ? (real_id >= 'A' && real_id <= 'J')
                        : (real_id >= '0' && real_id <= '9');
    if (!valid_id) return false;

    point object_pos(-1, -1);
    if (is_box) {
        if (index >= box_count || !boxes[index].active) return false;
        object_pos = boxes[index].pos;
    } else {
        if (index >= target_count || targets[index].consumed) return false;
        object_pos = targets[index].pos;
    }
    if (!semantic_observation_pose_is_valid(observe_pos, object_pos)) {
        SDBG_LOG("[OBS-GUARD] reject semantic ID type=%s idx=%d player=(%d,%d) observe=(%d,%d) object=(%d,%d)\n",
                 is_box ? "box" : "target",
                 index,
                 player.x + 1, player.y + 1,
                 observe_pos.x + 1, observe_pos.y + 1,
                 object_pos.x + 1, object_pos.y + 1);
        return false;
    }

    if (is_box) {
        boxes[index].real_id = real_id;
        boxes[index].verified = true;
        boxes[index].inferred = false;
        boxes[index].show_id = true;
        boxes[index].obs_failed = false;
        boxes[index].obs_attempts = 0;
        return true;
    }

    targets[index].real_id = real_id;
    targets[index].verified = true;
    targets[index].inferred = false;
    targets[index].show_id = true;
    targets[index].obs_failed = false;
    targets[index].obs_attempts = 0;
    return true;
}

void SemanticSolver::mark_semantic_observation_failure(bool is_box, int index) {
    if (index < 0) return;

    if (is_box) {
        if (index >= box_count) return;
        boxes[index].verified = false;
        boxes[index].inferred = false;
        boxes[index].real_id = 0;
        boxes[index].show_id = false;
        boxes[index].obs_failed = true;
        if (boxes[index].obs_attempts < 255) ++boxes[index].obs_attempts;
        return;
    }

    if (index >= target_count) return;
    if (targets[index].consumed) return;
    targets[index].verified = false;
    targets[index].inferred = false;
    targets[index].real_id = 0;
    targets[index].show_id = false;
    targets[index].obs_failed = true;
    if (targets[index].obs_attempts < 255) ++targets[index].obs_attempts;
}

bool SemanticSolver::semantic_has_unverified_objects() const {
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && !boxes[i].verified) return true;
    }
    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].consumed && !targets[i].verified) return true;
    }
    return false;
}

bool SemanticSolver::plan_next_semantic_observation(ObservationPlan* plan) {
    if (!plan) return false;

    ObservationPlan best_plan;
    bool has_best = false;
    bool has_pending = false;

    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && !boxes[i].verified &&
            !semantic_observation_retry_exhausted(true, i)) {
            has_pending = true;
            break;
        }
    }
    if (!has_pending) {
        for (int i = 0; i < target_count; ++i) {
            if (!targets[i].consumed && !targets[i].verified &&
                !semantic_observation_retry_exhausted(false, i)) {
                has_pending = true;
                break;
            }
        }
    }
    if (!has_pending) {
        *plan = ObservationPlan();
        return false;
    }

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    if (semantic_find_current_observation(plan)) {
        return true;
    }

    auto plan_better = [&](const ObservationPlan& candidate,
                           const ObservationPlan& incumbent) -> bool {
        return candidate.object_path_cost < incumbent.object_path_cost;
    };

    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active) continue;
        if (boxes[i].verified) continue;
        if (semantic_observation_retry_exhausted(true, i)) continue;

        has_pending = true;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::BOX;
        candidate.index = i;
        candidate.target_pos = boxes[i].pos;

        find_best_observation_plan_for_target(player,
                                              boxes[i].pos,
                                              obstacles,
                                              &candidate);
        if (!has_best || plan_better(candidate, best_plan)) {
            best_plan = candidate;
            has_best = true;
        }
    }

    for (int i = 0; i < target_count; ++i) {
        if (targets[i].consumed || targets[i].verified) continue;
        if (semantic_observation_retry_exhausted(false, i)) continue;

        has_pending = true;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::TARGET;
        candidate.index = i;
        candidate.target_pos = targets[i].pos;

        find_best_observation_plan_for_target(player,
                                              targets[i].pos,
                                              obstacles,
                                              &candidate);
        if (!has_best || plan_better(candidate, best_plan)) {
            best_plan = candidate;
            has_best = true;
        }
    }

    if (has_best) {
        *plan = best_plan;
        return true;
    }

    *plan = ObservationPlan();
    return false;
}

bool SemanticSolver::semantic_find_current_observation(ObservationPlan* out_plan) {
    if (!out_plan) return false;

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    ObservationPlan best_plan;
    bool has_best = false;
    int best_object_distance = 999999;

    auto is_better = [&](const ObservationPlan& candidate) -> bool {
        if (!has_best) return true;
        return candidate.object_path_cost < best_object_distance;
    };

    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active || boxes[b].verified) continue;
        if (semantic_observation_retry_exhausted(true, b)) continue;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::BOX;
        candidate.index = b;
        candidate.target_pos = boxes[b].pos;
        if (!find_best_observation_plan_for_target(player,
                                                   boxes[b].pos,
                                                   obstacles,
                                                   &candidate)) {
            continue;
        }
        if (candidate.path_cost != 0 || !(candidate.observe_pos == player)) continue;

        if (is_better(candidate)) {
            best_plan = candidate;
            best_object_distance = candidate.object_path_cost;
            has_best = true;
        }
    }

    for (int t = 0; t < target_count; ++t) {
        if (targets[t].consumed || targets[t].verified) continue;
        if (semantic_observation_retry_exhausted(false, t)) continue;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::TARGET;
        candidate.index = t;
        candidate.target_pos = targets[t].pos;
        if (!find_best_observation_plan_for_target(player,
                                                   targets[t].pos,
                                                   obstacles,
                                                   &candidate)) {
            continue;
        }
        if (candidate.path_cost != 0 || !(candidate.observe_pos == player)) continue;

        if (is_better(candidate)) {
            best_plan = candidate;
            best_object_distance = candidate.object_path_cost;
            has_best = true;
        }
    }

    if (!has_best) return false;

    SDBG_LOG("[OBS-P1] current-observable select type=%s idx=%d observe=(%d,%d)\n",
               best_plan.type == ObservationTargetType::BOX ? "box" : "target",
               best_plan.index,
               best_plan.observe_pos.x + 1,
               best_plan.observe_pos.y + 1);
    *out_plan = best_plan;
    return true;
}

bool SemanticSolver::semantic_box_verified_at(point pos) const {
    for (int i = 0; i < box_count; ++i) {
        if (!boxes[i].active) continue;
        if (boxes[i].pos == pos) return boxes[i].verified;
    }
    return false;
}

bool SemanticSolver::semantic_target_verified_at(point pos) const {
    for (int i = 0; i < target_count; ++i) {
        if (targets[i].pos == pos) return targets[i].consumed || targets[i].verified;
    }
    return false;
}

bool SemanticSolver::semantic_should_defer_bomb_for_observation() const {
    if (game_mode == GAME_MODE_CLASSIC) return false;

    bool has_unverified_box = false;
    bool has_unverified_target = false;
    bool has_adjacent_unverified = false;
    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active || boxes[b].verified) continue;
        has_unverified_box = true;
        if (abs(player.x - boxes[b].pos.x) + abs(player.y - boxes[b].pos.y) == 1) {
            has_adjacent_unverified = true;
        }
    }
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].consumed || targets[t].verified) continue;
        has_unverified_target = true;
        if (abs(player.x - targets[t].pos.x) + abs(player.y - targets[t].pos.y) == 1) {
            has_adjacent_unverified = true;
        }
    }
    if (!has_unverified_box && !has_unverified_target) return false;
    if (has_adjacent_unverified) return true;
    return false;
}

bool SemanticSolver::semantic_find_enroute_box_observation(const ObservationPlan& plan,
                                                           ObservationPlan* out_plan,
                                                           int* out_path_index,
                                                           int* out_near_dist) {
    return semantic_find_enroute_observation(plan,
                                             false,
                                             out_plan,
                                             out_path_index,
                                             out_near_dist);
}

bool SemanticSolver::semantic_find_enroute_observation(const ObservationPlan& plan,
                                                       bool include_targets,
                                                       ObservationPlan* out_plan,
                                                       int* out_path_index,
                                                       int* out_near_dist) {
    if (!out_plan) return false;
    if (!plan.exists || !plan.reachable) return false;
    if (plan.path.size <= 1) return false;

    ObservationPlan best_obj_plan;
    int best_path_index = -1;
    int best_near_dist = 999999;
    int best_near_cost = 999999;
    int best_path_cost = 999999;
    bool best_is_box = false;

    auto is_better = [&](const ObservationPlan& candidate,
                         bool is_box,
                         int near_cost,
                         int near_dist) -> bool {
        if (!best_obj_plan.exists) return true;
        if (near_cost != best_near_cost) return near_cost < best_near_cost;
        if (near_dist != best_near_dist) return near_dist < best_near_dist;
        if (is_box != best_is_box) return is_box;
        if (candidate.path_cost != best_path_cost) {
            return candidate.path_cost < best_path_cost;
        }
        return point_row_major_less(candidate.target_pos, best_obj_plan.target_pos);
    };

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    auto prefix_path_to_index = [&](const SimpleVector<point>& src,
                                    int end_index,
                                    SimpleVector<point>* out_path,
                                    int* out_cost) -> bool {
        if (!out_path || end_index < 0 || end_index >= src.size) return false;
        out_path->clear();
        int cost = 0;
        for (int i = 0; i <= end_index; ++i) {
            out_path->push_back(src[i]);
            if (i > 0) {
                cost += heuristic(src[i - 1], src[i]);
            }
        }
        if (out_cost) *out_cost = cost;
        return true;
    };

    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active || boxes[b].verified) continue;
        if (semantic_observation_retry_exhausted(true, b)) continue;
        if (plan.type == ObservationTargetType::BOX && plan.index == b) continue;

        ObservationPlan candidate;
        candidate.exists = true;
        candidate.type = ObservationTargetType::BOX;
        candidate.index = b;
        candidate.target_pos = boxes[b].pos;
        if (!find_best_observation_plan_for_target(player,
                                                   boxes[b].pos,
                                                   obstacles,
                                                   &candidate)) {
            continue;
        }

        int near_index = -1;
        int near_dist = 999999;
        int near_cost = -1;
        for (int pi = 1; pi < plan.path.size; ++pi) {
            int target_dist = heuristic(plan.path[pi], boxes[b].pos);
            if (target_dist == 1) {
                near_index = pi;
                near_dist = 0;
                candidate.observe_pos = plan.path[pi];
                prefix_path_to_index(plan.path,
                                     near_index,
                                     &candidate.path,
                                     &candidate.path_cost);
                near_cost = candidate.path_cost;
                break;
            }
            int dist = heuristic(plan.path[pi], candidate.observe_pos);
            if (dist > 1) continue;
            near_index = pi;
            near_dist = dist;
            break;
        }
        if (near_index < 0) continue;
        if (near_cost < 0) {
            near_cost = 0;
            for (int pi = 1; pi <= near_index; ++pi) {
                near_cost += heuristic(plan.path[pi - 1], plan.path[pi]);
            }
        }
        if (candidate.path_cost > near_cost + near_dist + 2) continue;

        if (!is_better(candidate, true, near_cost, near_dist)) continue;

        best_obj_plan = candidate;
        best_path_index = near_index;
        best_near_dist = near_dist;
        best_near_cost = near_cost;
        best_path_cost = candidate.path_cost;
        best_is_box = true;
    }

    if (include_targets) {
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].consumed || targets[t].verified) continue;
            if (semantic_observation_retry_exhausted(false, t)) continue;
            if (plan.type == ObservationTargetType::TARGET && plan.index == t) continue;

            ObservationPlan candidate;
            candidate.exists = true;
            candidate.type = ObservationTargetType::TARGET;
            candidate.index = t;
            candidate.target_pos = targets[t].pos;
            if (!find_best_observation_plan_for_target(player,
                                                       targets[t].pos,
                                                       obstacles,
                                                       &candidate)) {
                continue;
            }

            int near_index = -1;
            int near_dist = 999999;
            int near_cost = -1;
            for (int pi = 1; pi < plan.path.size; ++pi) {
                int target_dist = heuristic(plan.path[pi], targets[t].pos);
                if (target_dist == 1) {
                    near_index = pi;
                    near_dist = 0;
                    candidate.observe_pos = plan.path[pi];
                    prefix_path_to_index(plan.path,
                                         near_index,
                                         &candidate.path,
                                         &candidate.path_cost);
                    near_cost = candidate.path_cost;
                    break;
                }
                int dist = heuristic(plan.path[pi], candidate.observe_pos);
                if (dist > 1) continue;
                near_index = pi;
                near_dist = dist;
                break;
            }
            if (near_index < 0) continue;
            if (near_cost < 0) {
                near_cost = 0;
                for (int pi = 1; pi <= near_index; ++pi) {
                    near_cost += heuristic(plan.path[pi - 1], plan.path[pi]);
                }
            }
            if (candidate.path_cost > near_cost + near_dist + 2) continue;

            if (!is_better(candidate, false, near_cost, near_dist)) continue;

            best_obj_plan = candidate;
            best_path_index = near_index;
            best_near_dist = near_dist;
            best_near_cost = near_cost;
            best_path_cost = candidate.path_cost;
            best_is_box = false;
        }
    }

    if (best_path_index <= 0 || !best_obj_plan.exists) return false;

    *out_plan = best_obj_plan;
    if (out_path_index) *out_path_index = best_path_index;
    if (out_near_dist) *out_near_dist = best_near_dist;
    return true;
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
    int blocked_walk_cost = blocked_plan.path_cost;
    if (blocked_plan.reachable && blocked_plan.path.size > 0) {
        blocked_walk_cost = 0;
        for (int i = 1; i < blocked_plan.path.size; ++i) {
            blocked_walk_cost += abs(blocked_plan.path[i].x - blocked_plan.path[i - 1].x) +
                                 abs(blocked_plan.path[i].y - blocked_plan.path[i - 1].y);
        }
    }
    bool cost_reduction_mode = blocked_plan.reachable;

    point best_wall(-1, -1);
    int best_score = -CLASSIC_INF_COST;
    int best_reachable = 0;
    int best_blocked_reachable = 0;
    int best_bomb_cost = CLASSIC_INF_COST;
    int best_after_obs_cost = CLASSIC_INF_COST;
    int best_saving = -CLASSIC_INF_COST;
    int evaluated = 0;

    SimpleVector<point> candidate_walls;
    auto add_candidate_wall = [&](point wall) {
        if (wall.x <= 0 || wall.x >= rows - 1 ||
            wall.y <= 0 || wall.y >= cols - 1) return;
        if (!is_wall(wall.x, wall.y)) return;
        for (int i = 0; i < candidate_walls.size; ++i) {
            if (candidate_walls[i] == wall) return;
        }
        candidate_walls.push_back(wall);
    };

    const int dr4[4] = {-1, 1, 0, 0};
    const int dc4[4] = {0, 0, -1, 1};
    for (int b = 0; b < bomb_count; ++b) {
        for (int d = 0; d < 4; ++d) {
            add_candidate_wall(point(bombs[b].x + dr4[d],
                                     bombs[b].y + dc4[d]));
        }
    }
    for (int r = 1; r < rows - 1; ++r) {
        for (int c = 1; c < cols - 1; ++c) {
            add_candidate_wall(point(r, c));
        }
    }

    auto observation_reachable_after_bomb =
        [&](point object_pos, int* out_cost) -> bool {
        SimpleVector<point> obstacles;
        build_identification_obstacles(obstacles);
        point best_neighbor(-1, -1);
        SimpleVector<point> path;
        int path_cost = CLASSIC_INF_COST;
        bool ok = find_best_observation_path(player,
                                             object_pos,
                                             obstacles,
                                             &best_neighbor,
                                             &path,
                                             &path_cost);
        if (ok && out_cost) *out_cost = path_cost;
        return ok;
    };

    for (int wi = 0; wi < candidate_walls.size; ++wi) {
            point wall = candidate_walls[wi];

            SimpleVector<point> removed;
            collect_blast_tiles(wall, &removed,
                                /*skip_player=*/true,
                                /*skip_boxes=*/true);
            if (removed.empty()) continue;

            int wall_bomb_cost = CLASSIC_INF_COST;
            int wall_bomb_idx = -1;
            SubtaskResult wall_bomb_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            for (int b = 0; b < bomb_count; ++b) {
                SubtaskResult bomb_res = solve_subtask_by_pos(bombs[b], wall);
                if (!bomb_res.success) continue;
                int cost = score_vehicle_grid_distance(bomb_res.path);
                if (cost < wall_bomb_cost) {
                    wall_bomb_cost = cost;
                    wall_bomb_idx = b;
                    wall_bomb_res = bomb_res;
                }
            }
            if (wall_bomb_idx < 0) continue;

            point saved_player = player;
            point saved_bombs[MAX_BOXES];
            int saved_bomb_count = bomb_count;
            for (int b = 0; b < saved_bomb_count; ++b) {
                saved_bombs[b] = bombs[b];
            }

            apply_blast_to_grid(grid, rows, cols, removed);
            if (wall_bomb_idx < bomb_count - 1) {
                bombs[wall_bomb_idx] = bombs[bomb_count - 1];
            }
            --bomb_count;
            player = wall_bomb_res.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            int reachable_count = 0;
            int blocked_reachable = 0;
            int total_obs_cost = 0;
            int min_obs_cost = CLASSIC_INF_COST;
            for (int bi = 0; bi < box_count; ++bi) {
                if (!boxes[bi].active || boxes[bi].verified) continue;
                int obs_cost = CLASSIC_INF_COST;
                if (observation_reachable_after_bomb(boxes[bi].pos, &obs_cost)) {
                    ++reachable_count;
                    if (blocked_plan.type == ObservationTargetType::BOX &&
                        blocked_plan.index == bi) {
                        blocked_reachable = 1;
                    }
                    if (obs_cost < CLASSIC_INF_COST) total_obs_cost += obs_cost;
                    if (obs_cost < min_obs_cost) min_obs_cost = obs_cost;
                }
            }
            for (int ti = 0; ti < target_count; ++ti) {
                if (targets[ti].consumed || targets[ti].verified) continue;
                int obs_cost = CLASSIC_INF_COST;
                if (observation_reachable_after_bomb(targets[ti].pos, &obs_cost)) {
                    ++reachable_count;
                    if (blocked_plan.type == ObservationTargetType::TARGET &&
                        blocked_plan.index == ti) {
                        blocked_reachable = 1;
                    }
                    if (obs_cost < CLASSIC_INF_COST) total_obs_cost += obs_cost;
                    if (obs_cost < min_obs_cost) min_obs_cost = obs_cost;
                }
            }

            player = saved_player;
            bomb_count = saved_bomb_count;
            for (int b = 0; b < bomb_count; ++b) {
                bombs[b] = saved_bombs[b];
            }
            for (int ri = 0; ri < removed.size; ++ri) {
                grid[removed[ri].x][removed[ri].y] = '#';
            }
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            if (reachable_count <= 0) continue;

            ++evaluated;
            int saving = -CLASSIC_INF_COST;
            int score = 0;
            if (cost_reduction_mode) {
                if (min_obs_cost >= CLASSIC_INF_COST) continue;
                saving = blocked_walk_cost - (wall_bomb_cost + min_obs_cost);
                if (saving <= 0) continue;
                score = saving * 100000
                      + reachable_count * 1000
                      + blocked_reachable * 200
                      - wall_bomb_cost * 20
                      - min_obs_cost
                      - heuristic(wall, blocked_plan.target_pos);
            } else {
                score = reachable_count * 100000
                      + blocked_reachable * 20000
                      - wall_bomb_cost * 20
                      - total_obs_cost
                      - heuristic(wall, blocked_plan.target_pos);
            }
            if (score > best_score ||
                (score == best_score && wall_bomb_cost < best_bomb_cost)) {
                best_score = score;
                best_wall = wall;
                best_reachable = reachable_count;
                best_blocked_reachable = blocked_reachable;
                best_bomb_cost = wall_bomb_cost;
                best_after_obs_cost = min_obs_cost;
                best_saving = saving;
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
    SDBG_LOG("[OBS-BOMB] choose wall0=(%d,%d) wall1=(%d,%d) mode=%s reachable=%d blocked=%d score=%d bomb_cost=%d after_obs=%d saving=%d eval=%d\n",
               best_wall.x, best_wall.y,
               best_wall.x + 1, best_wall.y + 1,
               cost_reduction_mode ? "cost" : "unblock",
               best_reachable,
               best_blocked_reachable,
               best_score,
               best_bomb_cost,
               best_after_obs_cost,
               best_saving,
               evaluated);
    SDBG_LOG("[BOMBEXEC] source=phase1-observation-unblock wall0=(%d,%d) wall1=(%d,%d) obs1=(%d,%d)\n",
               best_wall.x, best_wall.y,
               best_wall.x + 1, best_wall.y + 1,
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
    // 闁告瑥鏈幉姘跺几閼哥數鈧垶鏁嶅鍗炩挅濞达絾鎸搁幏浼村极閺夎法鎽熸俊顖椻偓宕団偓閿嬫叏鐎ｎ剛鐭掗柛鎺戞閸╁棛浜告潏鈺佸磿闁挎稑鏈Λ銈夋閳ь剟宕氶崶銊ュ簥
    (void)is_box; (void)target_pos; (void)observe_pos;
}

static bool observation_wait_model_ready(bool is_box, uint32_t timeout_ms)
{
    // 闁告瑥鏈幉姘跺几閼哥數鈧垶鏁嶅顒€钃熸俊顖椻偓宕団偓閿嬫叏鐎ｎ剛鐭掗悘蹇氫含???
    (void)is_box; (void)timeout_ms;
    return true;
}

} // namespace

bool SemanticSolver::execute_observation_turn(point target_pos, const char* pause_reason
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                                              , bool face_bias_prepared
#endif
                                              ) {
    if (dry_run) {
        solver_log("dry_run: skip turn to (%d,%d)", target_pos.x + 1, target_pos.y + 1);
        return true;
    }

    bool turned_to_target;
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
    if (face_bias_prepared) {
        int dx = target_pos.x - player.x;
        int dy = target_pos.y - player.y;
        float target_angle = 0.0f;
        if (dx > 0) target_angle = 0.0f;
        else if (dx < 0) target_angle = 180.0f;
        else if (dy > 0) target_angle = 90.0f;
        else if (dy < 0) target_angle = -90.0f;
        turned_to_target = turn_to_angle(target_angle) || face_bias_prepared;
    } else
#endif
    {
        turned_to_target = turn_to_face_static(player, target_pos);
    }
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

int SemanticSolver::score_vehicle_grid_distance(const SimpleVector<Action>& path) const {
    int distance = 0;
    point sim_player = player;
    auto manhattan = [](point a, point b) -> int {
        return abs(a.x - b.x) + abs(a.y - b.y);
    };
    for (int i = 0; i < path.size; ++i) {
        const Action& a = path.data[i];
        if (a.type == ActionType::MOVE) {
            distance += manhattan(sim_player, a.pos);
            sim_player = a.pos;
        } else if (a.type == ActionType::PUSH) {
            int push_steps = manhattan(sim_player, a.player_to);
            if (push_steps <= 0) push_steps = manhattan(a.player_to, a.pos);
            if (push_steps <= 0) push_steps = 1;
            distance += push_steps;
            sim_player = a.player_to;
        } else if (a.type == ActionType::EXPLODE) {
            sim_player = a.player_to;
        }
    }
    return distance;
}

int SemanticSolver::score_vehicle_turns(const SimpleVector<Action>& path) const {
    int turns = 0;
    int last_dir = -1;
    point sim_player = player;
    for (int i = 0; i < path.size; ++i) {
        const Action& a = path.data[i];
        point next_player = sim_player;
        if (a.type == ActionType::MOVE) {
            next_player = a.pos;
        } else if (a.type == ActionType::PUSH) {
            next_player = a.player_to;
        } else {
            continue;
        }

        int dr = next_player.x - sim_player.x;
        int dc = next_player.y - sim_player.y;
        int dir = -1;
        if (dr < 0 && dc == 0) dir = 0;
        else if (dr > 0 && dc == 0) dir = 1;
        else if (dc < 0 && dr == 0) dir = 2;
        else if (dc > 0 && dr == 0) dir = 3;
        if (last_dir >= 0 && dir >= 0 && last_dir != dir) ++turns;
        if (dir >= 0) last_dir = dir;
        sim_player = next_player;
    }
    return turns;
}

int SemanticSolver::score_plan_actions(const SimpleVector<Action>& path) const {
    int cost = 0;
    int initial_walk = 0;
    bool before_first_push = true;
    int last_push_dir = -1;
    int push_segment_count = 0;  // 閻欘剛鐝?PUSH 濞堜絻顓搁弫甯礄娑擃參妫跨粚鎸庡絻 MOVE 閸楀厖璐熼弬鐗堫唽???
    point sim_player = player;
    auto manhattan = [](point a, point b) -> int {
        return abs(a.x - b.x) + abs(a.y - b.y);
    };

    for (int i = 0; i < path.size; ++i) {
        const Action& a = path.data[i];
        if (a.type == ActionType::MOVE) {
            int move_steps = manhattan(sim_player, a.pos);
            cost += move_steps * PLAN_COST_MOVE_STEP;
            if (before_first_push) initial_walk += move_steps;
            sim_player = a.pos;
            continue;
        }
        if (a.type == ActionType::PUSH) {
            // 鏉╂稑鍙???PUSH 濞堢绱版俊鍌涚亯娑撳﹣绔撮崝銊ょ稊???PUSH閿涘牆鎮撻弬鐟版倻鏉╃偟鐢婚幒顭掔礆閸掓瑤绗夌拋鈩冩殶
            bool new_segment = (i == 0) || (path.data[i - 1].type != ActionType::PUSH);
            if (new_segment) ++push_segment_count;

            before_first_push = false;
            int push_steps = manhattan(sim_player, a.player_to);
            if (push_steps <= 0) {
                push_steps = manhattan(a.player_to, a.pos);
            }
            if (push_steps <= 0) {
                push_steps = 1;
            }
            cost += push_steps * PLAN_COST_PUSH_STEP;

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
            sim_player = a.player_to;
            continue;
        }
        if (a.type == ActionType::EXPLODE) {
            // Explosion itself does not move the car; the preceding bomb push paid movement cost.
            before_first_push = false;
            sim_player = a.player_to;
        }
    }

    if (PLAN_COST_INITIAL_WALK_FACTOR > 0) {
        cost += initial_walk * PLAN_COST_INITIAL_WALK_FACTOR;
    }

    // 婢跺秴鎮庨幒銊﹀劦缂冩熬绱??? ???PUSH 濞堢绱???娑擃參妫跨粚鎸庡絻 MOVE"???L ???Z 閸ㄥ顦查崥鍫熷腹閿涘绱?
    // 濮ｅ繐顦挎稉鈧???+PLAN_COST_COMPOUND_PUSH_PENALTY???-step lookahead 鐎硅妲?
    // 鐠???閸忓牆浠涙径宥呮値閹恒劏顔€ player 閸嬫粌婀惄顔界垼闂勫嫯绻?閻ㄥ嫮鐡ラ悾銉礉閺堫剚鍎电純姘愁唨 cost_now
    // 閺堫剝闊╅弴纾嬪垱???閹恒劋绔村▎鈥冲煂娴ｅ秶娈戠粻鈧崡鏇熷腹娴兼ü绨紒鏇＄熅婢跺秴鎮???閻ㄥ嫪姹夊銉ф纯鐟???
    if (PLAN_COST_COMPOUND_PUSH_PENALTY > 0 && push_segment_count > 1) {
        cost += (push_segment_count - 1) * PLAN_COST_COMPOUND_PUSH_PENALTY;
    }

    return cost;
}

int SemanticSolver::score_subtask_result(const SubtaskResult& res) const {
    if (!res.success) return CLASSIC_INF_COST;
    return score_plan_actions(res.path);
}

int SemanticSolver::score_box_subtask_result(const SubtaskResult& res,
                                             point box_start,
                                             point target_pos) const {
    if (!res.success) return CLASSIC_INF_COST;

    int cost = score_plan_actions(res.path);
    point box_pos = box_start;
    int last_push_dir = -1;
    auto manhattan = [](point a, point b) -> int {
        return abs(a.x - b.x) + abs(a.y - b.y);
    };

    for (int i = 0; i < res.path.size; ++i) {
        const Action& a = res.path.data[i];
        if (a.type != ActionType::PUSH) continue;

        int push_dir = -1;
        int dr = a.pos.x - a.player_to.x;
        int dc = a.pos.y - a.player_to.y;
        if (dr < 0) push_dir = 0;
        else if (dr > 0) push_dir = 1;
        else if (dc < 0) push_dir = 2;
        else if (dc > 0) push_dir = 3;

        int before_dist = manhattan(box_pos, target_pos);
        int after_dist = manhattan(a.pos, target_pos);
        if (after_dist > before_dist) {
            cost += BOX_ROUTE_AWAY_PENALTY;
        }
        if (last_push_dir >= 0 && push_dir >= 0 && push_dir != last_push_dir) {
            cost += BOX_ROUTE_DIR_CHANGE_PENALTY;
        }
        if (last_push_dir >= 0 && push_dir >= 0 && push_dir == (last_push_dir ^ 1)) {
            cost += BOX_ROUTE_REVERSE_PENALTY;
        }

        box_pos = a.pos;
        if (push_dir >= 0) last_push_dir = push_dir;
    }

    return cost;
}

int SemanticSolver::score_bomb_subtask_result(const SubtaskResult& res,
                                              point bomb_start,
                                              point target_wall) const {
    if (!res.success) return CLASSIC_INF_COST;

    int cost = score_plan_actions(res.path);
    point bomb_pos = bomb_start;
    int last_push_dir = -1;
    int push_segment_count = 0;
    auto manhattan = [](point a, point b) -> int {
        return abs(a.x - b.x) + abs(a.y - b.y);
    };

    for (int i = 0; i < res.path.size; ++i) {
        const Action& a = res.path.data[i];
        if (a.type != ActionType::PUSH) continue;

        bool new_segment = (i == 0) || (res.path.data[i - 1].type != ActionType::PUSH);
        if (new_segment) ++push_segment_count;

        int push_dir = -1;
        int dr = a.pos.x - a.player_to.x;
        int dc = a.pos.y - a.player_to.y;
        if (dr < 0) push_dir = 0;
        else if (dr > 0) push_dir = 1;
        else if (dc < 0) push_dir = 2;
        else if (dc > 0) push_dir = 3;

        int before_dist = manhattan(bomb_pos, target_wall);
        int after_dist = manhattan(a.pos, target_wall);
        if (after_dist > before_dist) {
            cost += BOMB_ROUTE_AWAY_PENALTY;
        } else if (after_dist == before_dist && before_dist > 0) {
            cost += BOMB_ROUTE_SIDEWAYS_PENALTY;
        }

        if (last_push_dir >= 0 && push_dir >= 0 && push_dir == (last_push_dir ^ 1)) {
            cost += BOMB_ROUTE_REVERSE_PENALTY;
        }

        bomb_pos = a.pos;
        if (push_dir >= 0) last_push_dir = push_dir;
    }

    if (push_segment_count > 1) {
        cost += (push_segment_count - 1) * PLAN_COST_COMPOUND_PUSH_PENALTY;
    }

    if (bomb_start.x == target_wall.x) {
        for (int i = 0; i < res.path.size; ++i) {
            const Action& a = res.path.data[i];
            if (a.type == ActionType::PUSH && a.pos.x != target_wall.x) {
                cost += BOMB_ROUTE_OFF_AXIS_PENALTY;
                break;
            }
        }
    } else if (bomb_start.y == target_wall.y) {
        for (int i = 0; i < res.path.size; ++i) {
            const Action& a = res.path.data[i];
            if (a.type == ActionType::PUSH && a.pos.y != target_wall.y) {
                cost += BOMB_ROUTE_OFF_AXIS_PENALTY;
                break;
            }
        }
    }

    return cost;
}

bool SemanticSolver::build_direct_bomb_push_plan(point bomb_start,
                                                 point target_wall,
                                                 SubtaskResult* out) {
    if (!out) return false;
    *out = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    if (bomb_start.x != target_wall.x && bomb_start.y != target_wall.y) {
        return false;
    }

    int dr = 0;
    int dc = 0;
    if (bomb_start.x == target_wall.x) {
        dc = (target_wall.y > bomb_start.y) ? 1 : -1;
    } else {
        dr = (target_wall.x > bomb_start.x) ? 1 : -1;
    }

    point push_from(bomb_start.x - dr, bomb_start.y - dc);
    if (push_from.x < 0 || push_from.x >= rows ||
        push_from.y < 0 || push_from.y >= cols) {
        return false;
    }
    if (is_wall(push_from.x, push_from.y)) return false;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && boxes[i].pos == push_from) return false;
    }
    for (int i = 0; i < bomb_count; ++i) {
        if (bombs[i] == push_from) return false;
    }

    point p(bomb_start.x + dr, bomb_start.y + dc);
    while (!(p == target_wall)) {
        if (p.x < 0 || p.x >= rows || p.y < 0 || p.y >= cols) return false;
        if (is_wall(p.x, p.y)) return false;
        for (int i = 0; i < box_count; ++i) {
            if (boxes[i].active && boxes[i].pos == p) return false;
        }
        for (int i = 0; i < bomb_count; ++i) {
            if (bombs[i] == p) return false;
        }
        p.x += dr;
        p.y += dc;
    }
    if (!is_wall(target_wall.x, target_wall.y)) return false;

    SimpleVector<point> obstacles;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].pos.x >= 0 && boxes[i].pos.y >= 0) {
            obstacles.push_back(boxes[i].pos);
        }
    }
    for (int i = 0; i < bomb_count; ++i) {
        obstacles.push_back(bombs[i]);
    }
    SimpleVector<point> walk_path;
    if (player == push_from) {
        walk_path.push_back(player);
    } else {
        walk_path = bfs_path(player, push_from, obstacles);
        if (walk_path.empty()) return false;
    }

    auto direct_bomb_path_dir = [&](point a, point b) -> int {
        int dr0 = b.x - a.x;
        int dc0 = b.y - a.y;
        if (dr0 < 0) return 0;
        if (dr0 > 0) return 1;
        if (dc0 < 0) return 2;
        if (dc0 > 0) return 3;
        return -1;
    };
    auto direct_bomb_turn_score = [&](const point* pts, int n) -> int {
        int turns = 0;
        int last_dir = -1;
        for (int i = 1; i < n; ++i) {
            int d = direct_bomb_path_dir(pts[i - 1], pts[i]);
            if (last_dir >= 0 && d >= 0 && d != last_dir) ++turns;
            if (d >= 0) last_dir = d;
        }
        return turns;
    };
    auto direct_bomb_emit_l = [&](point from, point to, bool row_first, point* out) -> int {
        int dr0 = to.x - from.x;
        int dc0 = to.y - from.y;
        int sr = (dr0 > 0) ? 1 : ((dr0 < 0) ? -1 : 0);
        int sc = (dc0 > 0) ? 1 : ((dc0 < 0) ? -1 : 0);
        int n = 0;
        point p = from;
        out[n++] = p;
        if (row_first) {
            for (int r = 0; r < abs(dr0); ++r) {
                p.x += sr;
                out[n++] = p;
            }
            for (int c = 0; c < abs(dc0); ++c) {
                p.y += sc;
                out[n++] = p;
            }
        } else {
            for (int c = 0; c < abs(dc0); ++c) {
                p.y += sc;
                out[n++] = p;
            }
            for (int r = 0; r < abs(dr0); ++r) {
                p.x += sr;
                out[n++] = p;
            }
        }
        return n;
    };
    for (int w = 0; w + 3 < walk_path.size; ++w) {
        point from = walk_path[w];
        point to = walk_path[w + 3];
        int ar = abs(to.x - from.x);
        int ac = abs(to.y - from.y);
        if (ar == 0 || ac == 0 || ar + ac != 3) continue;

        point current_pts[6];
        int current_n = 0;
        if (w > 0) current_pts[current_n++] = walk_path[w - 1];
        for (int k = 0; k <= 3; ++k) current_pts[current_n++] = walk_path[w + k];
        if (w + 4 < walk_path.size) current_pts[current_n++] = walk_path[w + 4];
        int best_score = direct_bomb_turn_score(current_pts, current_n);

        point best_l[4];
        int best_n = 0;
        for (int rf = 0; rf < 2; ++rf) {
            bool row_first = (rf == 0);
            if (!validate_L_path(from, to, row_first, obstacles)) continue;
            point cand_l[4];
            int cand_l_n = direct_bomb_emit_l(from, to, row_first, cand_l);
            if (cand_l_n != 4) continue;
            point cand_pts[6];
            int cand_n = 0;
            if (w > 0) cand_pts[cand_n++] = walk_path[w - 1];
            for (int k = 0; k < cand_l_n; ++k) cand_pts[cand_n++] = cand_l[k];
            if (w + 4 < walk_path.size) cand_pts[cand_n++] = walk_path[w + 4];
            int cand_score = direct_bomb_turn_score(cand_pts, cand_n);
            if (cand_score < best_score) {
                best_score = cand_score;
                best_n = cand_l_n;
                for (int k = 0; k < cand_l_n; ++k) best_l[k] = cand_l[k];
            }
        }
        if (best_n == 4) {
            for (int k = 1; k < best_n; ++k) {
                walk_path[w + k] = best_l[k];
            }
        }
    }

    SimpleVector<Action> actions;
    for (int i = 1; i < walk_path.size; ++i) {
        Action move;
        move.type = ActionType::MOVE;
        move.pos = walk_path[i];
        move.box_char = 0;
        move.player_to = point();
        actions.push_back(move);
    }

    point bomb_pos = bomb_start;
    point player_pos = push_from;
    while (!(bomb_pos == target_wall)) {
        point next_bomb(bomb_pos.x + dr, bomb_pos.y + dc);
        Action push;
        push.type = ActionType::PUSH;
        push.pos = next_bomb;
        push.box_char = '*';
        push.player_to = bomb_pos;
        actions.push_back(push);
        player_pos = bomb_pos;
        bomb_pos = next_bomb;
    }

    Action boom;
    boom.type = ActionType::EXPLODE;
    boom.pos = target_wall;
    boom.box_char = '*';
    boom.player_to = player_pos;
    actions.push_back(boom);

    *out = {true, '*', -1, target_wall, actions, player_pos};
    return true;
}

void SemanticSolver::classic_apply_enroute_target_truncate(SubtaskResult* res,
                                                           point intended_target) const {
    if (!res || !res->success) return;
    (void)intended_target;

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

int SemanticSolver::estimate_phase2_sequence_cost(const SimpleVector<int>& pending_tasks,
                                                  int depth_limit,
                                                  int* best_next_map_idx) {
    if (best_next_map_idx) *best_next_map_idx = -1;
    if (pending_tasks.empty()) return 0;
    if (depth_limit <= 0) {
        return estimate_remaining_assignment_cost(pending_tasks,
                                                  -1,
                                                  player,
                                                  best_next_map_idx);
    }

    #define PHASE2_SEQUENCE_MEMO_CAPACITY 8192
    #define PHASE2_SEQUENCE_BUCKET_COUNT 4096
    struct Phase2SequenceMemoEntry {
        bool valid;
        uint32_t hash;
        int bucket_next;
        uint32_t layout_epoch;
        uint32_t environment_hash;
        int depth_limit;
        int pending_count;
        int pending[MAX_BOXES];
        point player_pos;
        int box_count;
        point box_pos[MAX_BOXES];
        bool box_active[MAX_BOXES];
        int target_count;
        point target_pos[MAX_TARGETS];
        bool target_consumed[MAX_TARGETS];
        int bomb_count;
        point bomb_pos[MAX_BOXES];
        int mapping_count;
        char mapping_box[MAX_BOXES];
        char mapping_target[MAX_BOXES];
        int mapping_box_index[MAX_BOXES];
        int mapping_target_index[MAX_BOXES];
        int cost;
        int best_next;

        Phase2SequenceMemoEntry()
            : valid(false),
              hash(0),
              bucket_next(-1),
              layout_epoch(0),
              environment_hash(0),
              depth_limit(0),
              pending_count(0),
              player_pos(-1, -1),
              box_count(0),
              target_count(0),
              bomb_count(0),
              mapping_count(0),
              cost(CLASSIC_INF_COST),
              best_next(-1) {
            for (int i = 0; i < MAX_BOXES; ++i) {
                pending[i] = -1;
                box_pos[i] = point(-1, -1);
                box_active[i] = false;
                bomb_pos[i] = point(-1, -1);
                mapping_box[i] = 0;
                mapping_target[i] = 0;
                mapping_box_index[i] = -1;
                mapping_target_index[i] = -1;
            }
            for (int i = 0; i < MAX_TARGETS; ++i) {
                target_pos[i] = point(-1, -1);
                target_consumed[i] = false;
            }
        }
    };

    AT_SDRAM_SECTION(static Phase2SequenceMemoEntry
        s_phase2_sequence_memo[PHASE2_SEQUENCE_MEMO_CAPACITY]);
    static int s_phase2_sequence_bucket_heads[PHASE2_SEQUENCE_BUCKET_COUNT];
    static int s_phase2_sequence_memo_next = 0;
    static bool s_phase2_sequence_buckets_initialized = false;

    if (!s_phase2_sequence_buckets_initialized) {
        for (int i = 0; i < PHASE2_SEQUENCE_BUCKET_COUNT; ++i) {
            s_phase2_sequence_bucket_heads[i] = -1;
        }
        s_phase2_sequence_buckets_initialized = true;
    }

    const uint32_t layout_epoch =
        solver_cache_sync_layout(rows, cols, grid);
    uint32_t environment_hash = 2166136261u;
    auto mix_environment = [&](uint32_t v) {
        environment_hash ^= v;
        environment_hash *= 16777619u;
    };
    mix_environment((uint32_t)rows);
    mix_environment((uint32_t)cols);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_environment(grid[r][c] == '#' ? 1u : 0u);
        }
    }
    mix_environment((uint32_t)bomb_count);
    for (int b = 0; b < bomb_count && b < MAX_BOXES; ++b) {
        mix_environment((uint32_t)(uint8_t)bombs[b].x);
        mix_environment((uint32_t)(uint8_t)bombs[b].y);
    }

    uint32_t seq_hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) {
        seq_hash ^= v;
        seq_hash *= 16777619u;
    };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)(uint8_t)p.x);
        mix_u32((uint32_t)(uint8_t)p.y);
    };
    mix_u32(environment_hash);
    mix_u32((uint32_t)depth_limit);
    mix_u32((uint32_t)pending_tasks.size);
    for (int i = 0; i < pending_tasks.size; ++i) {
        mix_u32((uint32_t)(uint8_t)pending_tasks[i]);
    }
    mix_point(player);
    mix_u32((uint32_t)box_count);
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        mix_u32(boxes[b].active ? 1u : 0u);
        mix_point(boxes[b].pos);
    }
    mix_u32((uint32_t)target_count);
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        mix_u32(targets[t].consumed ? 1u : 0u);
        mix_point(targets[t].pos);
    }
    mix_u32((uint32_t)mapping_count);
    for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
        mix_u32((uint32_t)(uint8_t)mapping[m].box);
        mix_u32((uint32_t)(uint8_t)mapping[m].target);
        mix_u32((uint32_t)mapping[m].box_index);
        mix_u32((uint32_t)mapping[m].target_index);
    }

    auto sequence_memo_matches = [&](const Phase2SequenceMemoEntry& e) -> bool {
        if (!e.valid || e.layout_epoch != layout_epoch ||
            e.hash != seq_hash ||
            e.environment_hash != environment_hash ||
            e.depth_limit != depth_limit) {
            return false;
        }
        if (e.pending_count != pending_tasks.size ||
            !(e.player_pos == player) ||
            e.box_count != box_count ||
            e.target_count != target_count ||
            e.bomb_count != bomb_count ||
            e.mapping_count != mapping_count) {
            return false;
        }
        for (int i = 0; i < pending_tasks.size && i < MAX_BOXES; ++i) {
            if (e.pending[i] != pending_tasks[i]) return false;
        }
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            if (e.box_active[b] != boxes[b].active ||
                !(e.box_pos[b] == boxes[b].pos)) {
                return false;
            }
        }
        for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
            if (e.target_consumed[t] != targets[t].consumed ||
                !(e.target_pos[t] == targets[t].pos)) return false;
        }
        for (int b = 0; b < bomb_count && b < MAX_BOXES; ++b) {
            if (!(e.bomb_pos[b] == bombs[b])) return false;
        }
        for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
            if (e.mapping_box[m] != mapping[m].box ||
                e.mapping_target[m] != mapping[m].target ||
                e.mapping_box_index[m] != mapping[m].box_index ||
                e.mapping_target_index[m] != mapping[m].target_index) {
                return false;
            }
        }
        return true;
    };

    auto unlink_sequence_memo_entry = [&](int entry_index) {
        Phase2SequenceMemoEntry& entry = s_phase2_sequence_memo[entry_index];
        if (!entry.valid) {
            entry.bucket_next = -1;
            return;
        }

        int bucket = entry.hash % PHASE2_SEQUENCE_BUCKET_COUNT;
        int* link = &s_phase2_sequence_bucket_heads[bucket];
        for (int traversed = 0;
             *link >= 0 && traversed < (int)(sizeof(s_phase2_sequence_memo) /
                                              sizeof(s_phase2_sequence_memo[0]));
             ++traversed) {
            if (*link == entry_index) {
                *link = entry.bucket_next;
                entry.bucket_next = -1;
                return;
            }
            link = &s_phase2_sequence_memo[*link].bucket_next;
        }
        entry.bucket_next = -1;
    };
    auto link_sequence_memo_entry = [&](int entry_index) {
        Phase2SequenceMemoEntry& entry = s_phase2_sequence_memo[entry_index];
        int bucket = entry.hash % PHASE2_SEQUENCE_BUCKET_COUNT;
        entry.bucket_next = s_phase2_sequence_bucket_heads[bucket];
        s_phase2_sequence_bucket_heads[bucket] = entry_index;
    };

    int memo_index =
        s_phase2_sequence_bucket_heads[seq_hash % PHASE2_SEQUENCE_BUCKET_COUNT];
    for (int traversed = 0;
         memo_index >= 0 &&
         traversed < (int)(sizeof(s_phase2_sequence_memo) /
                           sizeof(s_phase2_sequence_memo[0]));
         ++traversed) {
        const Phase2SequenceMemoEntry& e = s_phase2_sequence_memo[memo_index];
        if (sequence_memo_matches(e)) {
            if (best_next_map_idx) *best_next_map_idx = e.best_next;
            return e.cost;
        }
        memo_index = e.bucket_next;
    }

    auto store_sequence_memo = [&](int cost, int best_next) {
        int entry_index = s_phase2_sequence_memo_next;
        Phase2SequenceMemoEntry& e = s_phase2_sequence_memo[entry_index];
        s_phase2_sequence_memo_next =
            (s_phase2_sequence_memo_next + 1) %
            (int)(sizeof(s_phase2_sequence_memo) / sizeof(s_phase2_sequence_memo[0]));
        unlink_sequence_memo_entry(entry_index);
        e.valid = false;
        e.valid = true;
        e.hash = seq_hash;
        e.layout_epoch = layout_epoch;
        e.environment_hash = environment_hash;
        e.depth_limit = depth_limit;
        e.pending_count = pending_tasks.size;
        for (int i = 0; i < MAX_BOXES; ++i) {
            e.pending[i] = (i < pending_tasks.size) ? pending_tasks[i] : -1;
            e.box_pos[i] = (i < box_count) ? boxes[i].pos : point(-1, -1);
            e.box_active[i] = (i < box_count) ? boxes[i].active : false;
            e.mapping_box[i] = (i < mapping_count) ? mapping[i].box : 0;
            e.mapping_target[i] = (i < mapping_count) ? mapping[i].target : 0;
            e.mapping_box_index[i] =
                (i < mapping_count) ? mapping[i].box_index : -1;
            e.mapping_target_index[i] =
                (i < mapping_count) ? mapping[i].target_index : -1;
        }
        e.player_pos = player;
        e.box_count = box_count;
        e.target_count = target_count;
        e.bomb_count = bomb_count;
        e.mapping_count = mapping_count;
        for (int i = 0; i < MAX_TARGETS; ++i) {
            e.target_pos[i] = (i < target_count) ? targets[i].pos : point(-1, -1);
            e.target_consumed[i] = (i < target_count) ? targets[i].consumed : false;
        }
        for (int i = 0; i < MAX_BOXES; ++i) {
            e.bomb_pos[i] = (i < bomb_count) ? bombs[i] : point(-1, -1);
        }
        e.cost = cost;
        e.best_next = best_next;
        link_sequence_memo_entry(entry_index);
    };

    int best_score = CLASSIC_INF_COST;
    int best_next = -1;

    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;

        int bi = get_box_index_by_map_idx(m);
        if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;

        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;
        if (box_reached_completion_target(bi, box_pos)) continue;

        SubtaskResult res = solve_phase2_box_route(mapping[m].box, m);
        if (!res.success) continue;

        int immediate = score_vehicle_grid_distance(res.path);

        point saved_player = player;
        point saved_box_pos[MAX_BOXES];
        bool saved_box_active[MAX_BOXES];
        bool saved_target_consumed[MAX_TARGETS];
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            saved_box_pos[b] = boxes[b].pos;
            saved_box_active[b] = boxes[b].active;
        }
        for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
            saved_target_consumed[t] = targets[t].consumed;
        }

        boxes[bi].pos = res.new_box_pos;
        int completed_target_idx = find_completion_target_index(bi, res.new_box_pos);
        if (completed_target_idx < 0 && res.new_box_pos == target_pos) {
            completed_target_idx = get_target_index_by_map_idx(m);
        }
        if (box_reached_completion_target(bi, res.new_box_pos) ||
            res.new_box_pos == target_pos) {
            boxes[bi].active = false;
            if (completed_target_idx >= 0 && completed_target_idx < target_count) {
                targets[completed_target_idx].consumed = true;
            }
        }
        player = res.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        SimpleVector<int> next_pending;
        for (int k = 0; k < pending_tasks.size; ++k) {
            if (pending_tasks[k] != m) next_pending.push_back(pending_tasks[k]);
        }

        int tail = 0;
        if (!next_pending.empty()) {
            tail = estimate_phase2_sequence_cost(next_pending,
                                                 depth_limit - 1,
                                                 RT_NULL);
        }
        int score = (tail >= CLASSIC_INF_COST) ? CLASSIC_INF_COST
                                               : immediate + tail;

        player = saved_player;
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            boxes[b].pos = saved_box_pos[b];
            boxes[b].active = saved_box_active[b];
        }
        for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
            targets[t].consumed = saved_target_consumed[t];
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        if (score < best_score) {
            best_score = score;
            best_next = m;
        }
    }

    if (best_next_map_idx) *best_next_map_idx = best_next;
    store_sequence_memo(best_score, best_next);
    return best_score;
}

int SemanticSolver::estimate_phase2_after_task_cost(const SimpleVector<int>& pending_tasks,
                                                    int completed_map_idx,
                                                    const SubtaskResult& completed_res,
                                                    int* best_next_map_idx) {
    if (best_next_map_idx) *best_next_map_idx = -1;

    int bi = get_box_index_by_map_idx(completed_map_idx);
    if (bi < 0 || bi >= box_count) {
        return estimate_remaining_assignment_cost(pending_tasks,
                                                  completed_map_idx,
                                                  completed_res.new_player_pos,
                                                  best_next_map_idx);
    }

    point target_pos = get_target_pos_by_map_idx(completed_map_idx);
    point saved_player = player;
    point saved_box_pos[MAX_BOXES];
    bool saved_box_active[MAX_BOXES];
    bool saved_target_consumed[MAX_TARGETS];
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        saved_box_pos[b] = boxes[b].pos;
        saved_box_active[b] = boxes[b].active;
    }
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        saved_target_consumed[t] = targets[t].consumed;
    }

    boxes[bi].pos = completed_res.new_box_pos;
    int completed_target_idx = find_completion_target_index(
        bi, completed_res.new_box_pos);
    if (completed_target_idx < 0 && completed_res.new_box_pos == target_pos) {
        completed_target_idx = get_target_index_by_map_idx(completed_map_idx);
    }
    bool completed =
        box_reached_completion_target(bi, completed_res.new_box_pos) ||
        completed_res.new_box_pos == target_pos;
    if (completed) {
        boxes[bi].active = false;
        if (completed_target_idx >= 0 && completed_target_idx < target_count) {
            targets[completed_target_idx].consumed = true;
        }
    }
    player = completed_res.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif

    SimpleVector<int> next_pending;
    for (int k = 0; k < pending_tasks.size; ++k) {
        if (!completed || pending_tasks[k] != completed_map_idx) {
            next_pending.push_back(pending_tasks[k]);
        }
    }

    int total = 0;
    if (!next_pending.empty()) {
        total = estimate_phase2_sequence_cost(next_pending,
                                              next_pending.size,
                                              best_next_map_idx);
    }

    player = saved_player;
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        boxes[b].pos = saved_box_pos[b];
        boxes[b].active = saved_box_active[b];
    }
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        targets[t].consumed = saved_target_consumed[t];
    }
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif

    return total;
}

int SemanticSolver::semantic_estimate_pending_total_cost(const SimpleVector<int>& pending_tasks,
                                                         bool* all_solvable) {
    if (all_solvable) *all_solvable = true;

    int total = 0;
    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;

        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;

        SubtaskResult res = solve_phase2_box_route(mapping[m].box, m);
        if (!res.success) {
            if (all_solvable) *all_solvable = false;
            return CLASSIC_INF_COST;
        }
        int cost = score_vehicle_grid_distance(res.path);
        if (cost >= CLASSIC_INF_COST) {
            if (all_solvable) *all_solvable = false;
            return CLASSIC_INF_COST;
        }
        total += cost;
        if (total >= CLASSIC_INF_COST) return CLASSIC_INF_COST;
    }
    return total;
}

SemanticSolver::ResidualGainResult
SemanticSolver::semantic_try_residual_bomb_gain(
    SimpleVector<int>& pending_tasks,
    int max_vehicle_distance) {
    if (bomb_count <= 0 || pending_tasks.empty()) {
        return ResidualGainResult::NONE;
    }

    bool base_solvable = false;
    int base_total = semantic_estimate_pending_total_cost(pending_tasks,
                                                         &base_solvable);
    if (!base_solvable || base_total >= CLASSIC_INF_COST) {
        base_total = CLASSIC_INF_COST;
    }
    const bool base_infeasible = (base_total >= CLASSIC_INF_COST);

    int before_cost[MAX_BOXES];
    for (int i = 0; i < MAX_BOXES; ++i) before_cost[i] = CLASSIC_INF_COST;
    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count || m >= MAX_BOXES) continue;
        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;
        SubtaskResult res = solve_phase2_box_route(mapping[m].box, m);
        if (res.success) {
            before_cost[m] = score_vehicle_grid_distance(res.path);
        }
    }

    struct ResidualBombCandidate {
        point wall;
        int priority;
        uint8_t source_mask;
    };
    const uint8_t RESIDUAL_SRC_PATH = 1u << 0;
    const uint8_t RESIDUAL_SRC_NEAR_BOMB = 1u << 1;
    SimpleVector<ResidualBombCandidate> cand;

    auto add_candidate = [&](point wall, int priority, uint8_t source_mask) {
        if (wall.x <= 0 || wall.x >= rows - 1 ||
            wall.y <= 0 || wall.y >= cols - 1) return;
        if (!is_wall(wall.x, wall.y)) return;
        for (int i = 0; i < cand.size; ++i) {
            if (cand[i].wall == wall) {
                if (priority > cand[i].priority) cand[i].priority = priority;
                cand[i].source_mask |= source_mask;
                return;
            }
        }
        cand.push_back({wall, priority, source_mask});
    };

    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;

        SimpleVector<point> through_path =
            astar_path_through_walls(box_pos, target_pos);
        SimpleVector<point> walls = get_walls_in_path(through_path);
        for (int w = 0; w < walls.size; ++w) {
            add_candidate(walls[w], 2200 - w * 10, RESIDUAL_SRC_PATH);
        }
    }

    for (int bi = 0; bi < bomb_count; ++bi) {
        point bp = bombs[bi];
        for (int r = bp.x - 4; r <= bp.x + 4; ++r) {
            for (int c = bp.y - 4; c <= bp.y + 4; ++c) {
                point wall(r, c);
                int d = heuristic(bp, wall);
                if (d <= 4) {
                    add_candidate(wall, 700 - d * 20, RESIDUAL_SRC_NEAR_BOMB);
                }
            }
        }
    }

    for (int a = 0; a < cand.size - 1; ++a) {
        for (int b = a + 1; b < cand.size; ++b) {
            if (cand[b].priority > cand[a].priority) {
                ResidualBombCandidate tmp = cand[a];
                cand[a] = cand[b];
                cand[b] = tmp;
            }
        }
    }

    int eval_limit = cand.size;
    int best_gain = 0;
    point best_wall(-1, -1);
    int best_after_total = CLASSIC_INF_COST;
    int best_bomb_cost = CLASSIC_INF_COST;
    int best_bomb_distance = CLASSIC_INF_COST;
    int best_total_vehicle_distance = CLASSIC_INF_COST;
    int best_removed_count = 0;
    int best_saving = 0;
    uint8_t best_source_mask = 0;
    uint32_t best_affected_mask = 0;
    BombRouteSelection best_route;

    for (int ci = 0; ci < eval_limit; ++ci) {
        point wall = cand[ci].wall;
        uint8_t source_mask = cand[ci].source_mask;
        SimpleVector<point> removed;
        collect_blast_tiles(wall, &removed,
                            /*skip_player=*/true,
                            /*skip_boxes=*/true);
        if (removed.empty()) continue;

        BombRouteSelection route;
        if (!select_distance_first_bomb_route(wall, false, &route)) {
            continue;
        }
        int route_cost = route.route_cost;
        int route_bomb_idx = route.bomb_index;
        int route_distance = route.route_distance;
        if (route_distance >= max_vehicle_distance) continue;
        point route_player = route.result.new_player_pos;

        point saved_bombs[MAX_BOXES];
        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }

        apply_blast_to_grid(grid, rows, cols, removed);
        bombs[route_bomb_idx] = bombs[bomb_count - 1];
        --bomb_count;
        player = route_player;

        bool after_solvable = false;
        int after_total = semantic_estimate_pending_total_cost(pending_tasks,
                                                              &after_solvable);
        point after_route_player = player;
        player = saved_player;
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
        uint32_t affected_mask = 0;
        for (int pi = 0; pi < pending_tasks.size; ++pi) {
            int m = pending_tasks[pi];
            if (m < 0 || m >= mapping_count || m >= MAX_BOXES) {
                continue;
            }
            point bp = get_box_pos_by_map_idx(m);
            point tp = get_target_pos_by_map_idx(m);
            if (bp.x < 0 || tp.x < 0) continue;
            SubtaskResult after = solve_phase2_box_route(mapping[m].box, m);
            if (!after.success) continue;
            int after_cost = score_vehicle_grid_distance(after.path);
            if (before_cost[m] >= CLASSIC_INF_COST ||
                after_cost < before_cost[m]) {
                affected_mask |= (1u << m);
            }
        }
        player = after_route_player;
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        player = saved_player;
        bomb_count = saved_bomb_count;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            bombs[bi] = saved_bombs[bi];
        }
        for (int ri = 0; ri < removed.size; ++ri) {
            grid[removed[ri].x][removed[ri].y] = '#';
        }

        if (!after_solvable || after_total >= CLASSIC_INF_COST) continue;
        if (affected_mask == 0) {
            if (debug_stats) {
                SDBG_LOG("[BOMB-GAIN] defer wall0=(%d,%d) reason=no-affected-box\n",
                         wall.x,
                         wall.y);
            }
            continue;
        }

        int total_vehicle_distance = route_distance + after_total;
        if (total_vehicle_distance >= CLASSIC_INF_COST) continue;
        int saving = base_infeasible ? 0 : base_total - after_total;
        int gain = base_infeasible ? 0 : base_total - total_vehicle_distance;
        bool path_candidate = (source_mask & RESIDUAL_SRC_PATH) != 0;
        if (!base_infeasible && !path_candidate) {
            // Near-bomb walls are only a discovery fallback.  They can look
            // good in the aggregate estimate while wasting a real detour, so
            // require a much stronger net and gross saving before using them.
            if (gain < SEMANTIC_RESIDUAL_NEAR_BOMB_MIN_GAIN ||
                saving < route_distance * SEMANTIC_RESIDUAL_NEAR_BOMB_SAVE_RATIO) {
                continue;
            }
        }
        bool better = best_wall.x < 0 ||
                      route_distance_better(
                          total_vehicle_distance,
                          route_cost,
                          -removed.size,
                          wall.x * SOLVER_REPLAY_MAX_COLS + wall.y,
                          best_total_vehicle_distance,
                          best_bomb_cost,
                          -best_removed_count,
                          best_wall.x * SOLVER_REPLAY_MAX_COLS + best_wall.y);
        if (better) {
            best_gain = gain;
            best_wall = wall;
            best_after_total = after_total;
            best_bomb_cost = route_cost;
            best_bomb_distance = route_distance;
            best_total_vehicle_distance = total_vehicle_distance;
            best_removed_count = removed.size;
            best_saving = saving;
            best_source_mask = source_mask;
            best_affected_mask = affected_mask;
            best_route = route;
        }
    }

    if (best_wall.x < 0 ||
        (!base_infeasible && best_gain < SEMANTIC_RESIDUAL_BOMB_MIN_GAIN)) {
        if (debug_stats) {
            SDBG_LOG("[BOMB-GAIN] skip cand=%d eval=%d base=%d best_gain=%d\n",
                       cand.size, eval_limit, base_total, best_gain);
        }
        return ResidualGainResult::NONE;
    }

    if (best_bomb_distance >= max_vehicle_distance) {
        SDBG_LOG("[BOMB-GAIN] defer-for-observation bomb_distance=%d obs_distance=%d\n",
                 best_bomb_distance,
                 max_vehicle_distance);
        return ResidualGainResult::NONE;
    }

    if (semantic_verified_counts_closed()) {
        SimpleVector<int> unaffected_pending;
        for (int pi = 0; pi < pending_tasks.size; ++pi) {
            int m = pending_tasks[pi];
            if (m >= 0 && m < 32 && (best_affected_mask & (1u << m))) {
                continue;
            }
            unaffected_pending.push_back(m);
        }
        if (!unaffected_pending.empty()) {
            Task box_task;
            SimpleVector<Action> box_prefix;
            point box_prefix_pos(-1, -1);
            point box_prefix_player(-1, -1);
            int box_cost = CLASSIC_INF_COST;
            int box_score = CLASSIC_INF_COST;
            bool has_unaffected_box = false;
            for (int pi = 0; pi < unaffected_pending.size; ++pi) {
                int m = unaffected_pending[pi];
                if (m < 0 || m >= mapping_count) continue;
                point bp = get_box_pos_by_map_idx(m);
                point tp = get_target_pos_by_map_idx(m);
                if (bp.x < 0 || tp.x < 0) continue;
                SubtaskResult candidate_res =
                    solve_phase2_box_route(mapping[m].box, m);
                if (!candidate_res.success) {
                    semantic_build_improving_box_progress(pending_tasks,
                                                          m,
                                                          &candidate_res);
                }
                if (!candidate_res.success) continue;
                SimpleVector<Action> candidate_prefix;
                point candidate_box(-1, -1);
                point candidate_player(-1, -1);
                if (!truncate_to_first_push_segment(candidate_res.path,
                                                    &candidate_prefix,
                                                    &candidate_box,
                                                    &candidate_player)) {
                    continue;
                }
                if (!semantic_box_prefix_preserves_known_reachability(
                        pending_tasks,
                        m,
                        candidate_box,
                        candidate_player,
                        best_wall,
                        true)) {
                    continue;
                }
                SubtaskResult first_segment =
                    {true, mapping[m].box, m, candidate_box,
                     candidate_prefix, candidate_player};
                int distance = score_vehicle_grid_distance(candidate_prefix);
                int score = score_box_subtask_result(first_segment, bp, tp);
                if (!has_unaffected_box ||
                    distance < box_cost ||
                    (distance == box_cost && score < box_score)) {
                    box_task = {TaskType::TASK_BOX, mapping[m].box, m,
                                tp, 0, 0, 0};
                    box_prefix = candidate_prefix;
                    box_prefix_pos = candidate_box;
                    box_prefix_player = candidate_player;
                    box_cost = distance;
                    box_score = score;
                    has_unaffected_box = true;
                }
            }
            if (has_unaffected_box && box_cost < best_bomb_distance) {
                SDBG_LOG("[BOMB-GAIN] defer-for-box map=%d box=%c box_cost=%d bomb_cost=%d affected=0x%08x\n",
                         box_task.map_idx, box_task.id, box_cost,
                         best_bomb_cost, (unsigned)best_affected_mask);
                if (!execute_plan_step_by_step(box_prefix)) {
                    return ResidualGainResult::EXECUTION_FAILED;
                }
                set_box_pos_by_map_idx(box_task.map_idx, box_prefix_pos);
                player = box_prefix_player;
                int bi = get_box_index_by_map_idx(box_task.map_idx);
                bool completed = false;
                if (bi >= 0 && bi < box_count && !boxes[bi].active) {
                    completed = true;
                } else if (bi >= 0 && bi < box_count && boxes[bi].active) {
                    completed = box_reached_completion_target(
                        bi, boxes[bi].pos);
                }
                if (completed) {
                    if (bi >= 0 && bi < box_count && boxes[bi].active) {
                        deactivate_box_by_map_idx(box_task.map_idx);
                    }
                    SimpleVector<int> remaining;
                    for (int pi = 0; pi < pending_tasks.size; ++pi) {
                        if (pending_tasks[pi] != box_task.map_idx) {
                            remaining.push_back(pending_tasks[pi]);
                        }
                    }
                    pending_tasks = remaining;
                }
                capture_replay_frame();
                print_grid();
                return ResidualGainResult::ACTION_TAKEN;
            }
        }
    }

    SDBG_LOG("[BOMB-GAIN] action wall0=(%d,%d) wall1=(%d,%d) src=%u required=%d gain=%d saving=%d base=%d after=%d bomb=%d removed=%d\n",
               best_wall.x, best_wall.y,
               best_wall.x + 1, best_wall.y + 1,
               (unsigned)best_source_mask,
               base_infeasible ? 1 : 0,
               best_gain,
               best_saving,
               base_total,
               best_after_total,
               best_bomb_cost,
               best_removed_count);
    if (!execute_bomb_route(best_route, false, RT_NULL)) {
        return ResidualGainResult::EXECUTION_FAILED;
    }
    capture_replay_frame();
    print_grid();
    return ResidualGainResult::ACTION_TAKEN;
}

SemanticSolver::ResidualGainResult
SemanticSolver::semantic_try_scored_residual_bomb_gain(int next_observation_cost) {
#if !ENABLE_SEMANTIC_RESIDUAL_BOMB_GAIN
    (void)next_observation_cost;
    return ResidualGainResult::NONE;
#endif
    if (game_mode == GAME_MODE_CLASSIC || bomb_count <= 0) {
        return ResidualGainResult::NONE;
    }
    if (semantic_should_defer_bomb_for_observation()) {
        return ResidualGainResult::NONE;
    }

    struct ResidualBombSkipMemoEntry {
        bool valid;
        uint32_t hash;
        int next_observation_cost;

        ResidualBombSkipMemoEntry()
            : valid(false),
              hash(0),
              next_observation_cost(0) {}
    };
    static ResidualBombSkipMemoEntry s_residual_bomb_skip_memo[64];
    static int s_residual_bomb_skip_memo_next = 0;

    uint32_t skip_hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) {
        skip_hash ^= v;
        skip_hash *= 16777619u;
    };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)(uint8_t)p.x);
        mix_u32((uint32_t)(uint8_t)p.y);
    };
    mix_u32((uint32_t)next_observation_cost);
    mix_u32((uint32_t)rows);
    mix_u32((uint32_t)cols);
    mix_point(player);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_u32((uint32_t)(uint8_t)grid[r][c]);
        }
    }
    mix_u32((uint32_t)box_count);
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        mix_u32((uint32_t)(uint8_t)boxes[b].id);
        mix_u32(boxes[b].active ? 1u : 0u);
        mix_u32(boxes[b].verified ? 1u : 0u);
        mix_u32((uint32_t)(uint8_t)boxes[b].real_id);
        mix_point(boxes[b].pos);
    }
    mix_u32((uint32_t)bomb_count);
    for (int b = 0; b < bomb_count && b < MAX_BOXES; ++b) {
        mix_point(bombs[b]);
    }
    mix_u32((uint32_t)target_count);
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        mix_u32(targets[t].consumed ? 1u : 0u);
        mix_u32(targets[t].verified ? 1u : 0u);
        mix_u32((uint32_t)(uint8_t)targets[t].real_id);
        mix_point(targets[t].pos);
    }

    for (int ci = 0;
         ci < (int)(sizeof(s_residual_bomb_skip_memo) / sizeof(s_residual_bomb_skip_memo[0]));
         ++ci) {
        const ResidualBombSkipMemoEntry& e = s_residual_bomb_skip_memo[ci];
        if (e.valid &&
            e.hash == skip_hash &&
            e.next_observation_cost == next_observation_cost) {
            return ResidualGainResult::NONE;
        }
    }

    auto store_residual_bomb_skip = [&]() {
        ResidualBombSkipMemoEntry& e =
            s_residual_bomb_skip_memo[s_residual_bomb_skip_memo_next];
        s_residual_bomb_skip_memo_next =
            (s_residual_bomb_skip_memo_next + 1) %
            (int)(sizeof(s_residual_bomb_skip_memo) / sizeof(s_residual_bomb_skip_memo[0]));
        e.valid = true;
        e.hash = skip_hash;
        e.next_observation_cost = next_observation_cost;
    };

    int old_mapping_count = mapping_count;
    SemanticMappingEntry old_mapping[MAX_BOXES];
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        old_mapping[i] = mapping[i];
    }

    int known_pairs = rebuild_verified_semantic_mapping(false);
    SimpleVector<int> pending_tasks;
    if (known_pairs > 0) {
        for (int m = 0; m < mapping_count; ++m) {
            point bp = get_box_pos_by_map_idx(m);
            point tp = get_target_pos_by_map_idx(m);
            if (bp.x < 0 || tp.x < 0) continue;

            int bi = get_box_index_by_map_idx(m);
            if (bi >= 0 && bi < box_count &&
                box_reached_completion_target(bi, bp)) {
                continue;
            }
            pending_tasks.push_back(m);
        }
    }

    ResidualGainResult result = ResidualGainResult::NONE;
    if (!pending_tasks.empty()) {
        int optional_bomb_distance_limit =
            (next_observation_cost > 0 &&
             next_observation_cost < CLASSIC_INF_COST)
                ? next_observation_cost
                : CLASSIC_INF_COST;
        result = semantic_try_residual_bomb_gain(
            pending_tasks,
            optional_bomb_distance_limit);
        if (result == ResidualGainResult::ACTION_TAKEN) {
            SDBG_LOG("[ROLL] action=residual-bomb-before-observe obs_cost=%d known_pairs=%d pending=%d\n",
                       next_observation_cost,
                       known_pairs,
                       pending_tasks.size);
        }
    }

    mapping_count = old_mapping_count;
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        mapping[i] = old_mapping[i];
    }
    if (result == ResidualGainResult::NONE) {
        store_residual_bomb_skip();
    }
    return result;
}

bool SemanticSolver::semantic_build_improving_box_progress(
    const SimpleVector<int>& pending_tasks,
    int map_idx,
    SubtaskResult* result) {
    if (!result || map_idx < 0 || map_idx >= mapping_count) return false;

    int box_idx = get_box_index_by_map_idx(map_idx);
    point box_pos = get_box_pos_by_map_idx(map_idx);
    point target_pos = get_target_pos_by_map_idx(map_idx);
    if (box_idx < 0 || box_idx >= box_count ||
        box_pos.x < 0 || target_pos.x < 0) {
        return false;
    }
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].pos == target_pos && targets[t].consumed) {
            return false;
        }
    }

    const int dr4[4] = {-1, 1, 0, 0};
    const int dc4[4] = {0, 0, -1, 1};
    bool found = false;
    int best_remaining = CLASSIC_INF_COST;
    int best_distance = CLASSIC_INF_COST;
    int best_score = CLASSIC_INF_COST;
    SubtaskResult best =
        {false, 0, -1, point(), SimpleVector<Action>(0), point()};

    for (int k = 0; k < 4; ++k) {
        point push_from(box_pos.x - dr4[k], box_pos.y - dc4[k]);
        if (is_wall(push_from.x, push_from.y) || is_occupied(push_from)) {
            continue;
        }

        SimpleVector<point> obstacles;
        for (int b = 0; b < box_count; ++b) {
            if (boxes[b].active) obstacles.push_back(boxes[b].pos);
        }
        for (int b = 0; b < bomb_count; ++b) {
            obstacles.push_back(bombs[b]);
        }
        SimpleVector<point> walk = bfs_path(player, push_from, obstacles);
        if (player != push_from && walk.empty()) continue;

        SimpleVector<Action> path;
        for (int wi = 0; wi < walk.size; ++wi) {
            if (walk[wi] == player) continue;
            Action move;
            move.type = ActionType::MOVE;
            move.pos = walk[wi];
            move.box_char = 0;
            move.player_to = walk[wi];
            path.push_back(move);
        }

        point run_box = box_pos;
        point run_player = push_from;
        bool pushed = false;
        while (true) {
            point next(run_box.x + dr4[k], run_box.y + dc4[k]);
            if (heuristic(next, target_pos) >= heuristic(run_box, target_pos) ||
                is_wall(next.x, next.y) || is_occupied(next) ||
                is_box_deadlocked_for_target(next, target_pos)) {
                break;
            }
            if (!semantic_box_prefix_preserves_known_reachability(
                    pending_tasks,
                    map_idx,
                    next,
                    run_box,
                    point(-1, -1),
                    true)) {
                break;
            }

            Action push;
            push.type = ActionType::PUSH;
            push.pos = next;
            push.box_char = mapping[map_idx].box;
            push.player_to = run_box;
            path.push_back(push);
            run_player = run_box;
            run_box = next;
            pushed = true;
        }
        if (!pushed) continue;

        SubtaskResult progress =
            {true, mapping[map_idx].box, map_idx, run_box, path, run_player};

        int remaining = heuristic(run_box, target_pos);
        int distance = score_vehicle_grid_distance(progress.path);
        int score = score_box_subtask_result(progress, box_pos, target_pos);
        if (!found || remaining < best_remaining ||
            (remaining == best_remaining &&
             (distance < best_distance ||
              (distance == best_distance && score < best_score)))) {
            best = progress;
            best_remaining = remaining;
            best_distance = distance;
            best_score = score;
            found = true;
        }
    }

    if (!found) return false;
    *result = best;
    return true;
}

bool SemanticSolver::select_phase2_box_task(const SimpleVector<int>& pending_tasks,
                                            const SimpleVector<Task>& tasks,
                                            Task* selected,
                                            SubtaskResult* selected_result,
                                            int* selected_total_vehicle_distance) {
    if (!selected || !selected_result) return false;
    if (selected_total_vehicle_distance) {
        *selected_total_vehicle_distance = CLASSIC_INF_COST;
    }

    int decision_order[MAX_BOXES];
    int decision_order_count = 0;
    bool has_decision_order =
        decision_rank_phase2_tasks(pending_tasks,
                                   decision_order,
                                   &decision_order_count);

    int ordered_task_indices[MAX_BOXES];
    int ordered_task_count = 0;
    auto add_ordered_task = [&](int task_index) {
        if (task_index < 0 || task_index >= tasks.size) return;
        if (ordered_task_count >= MAX_BOXES) return;
        for (int oi = 0; oi < ordered_task_count; ++oi) {
            if (ordered_task_indices[oi] == task_index) return;
        }
        ordered_task_indices[ordered_task_count++] = task_index;
    };

    if (has_decision_order) {
        for (int oi = 0; oi < decision_order_count; ++oi) {
            int m = decision_order[oi];
            for (int ti = 0; ti < tasks.size; ++ti) {
                Task t = tasks[ti];
                if (t.type != TaskType::TASK_BOX || t.map_idx != m) continue;
                add_ordered_task(ti);
                break;
            }
        }
    }
    for (int ti = 0; ti < tasks.size; ++ti) {
        if (tasks[ti].type != TaskType::TASK_BOX) continue;
        add_ordered_task(ti);
    }

    struct CandidateEval {
        bool valid;
        bool partial;
        bool sequence_feasible;
        int first_push_distance;
        int vehicle_distance;
        int immediate;
        int remain;
        int score;
        int best_next;
        SubtaskResult result;

        CandidateEval()
            : valid(false),
              partial(false),
              sequence_feasible(false),
              first_push_distance(CLASSIC_INF_COST),
              vehicle_distance(CLASSIC_INF_COST),
              immediate(CLASSIC_INF_COST),
              remain(CLASSIC_INF_COST),
              score(CLASSIC_INF_COST),
              best_next(-1),
              result{false, 0, -1, point(), SimpleVector<Action>(0), point()} {}
    };

    auto evaluate_candidate = [&](const Task& task,
                                  point box_pos,
                                  const SubtaskResult& candidate,
                                  bool partial,
                                  CandidateEval* eval) {
        if (!eval) return;
        *eval = CandidateEval();
        if (!candidate.success) return;

        SimpleVector<Action> first_push_segment;
        point first_box(-1, -1);
        point first_player(-1, -1);
        if (!truncate_to_first_push_segment(candidate.path,
                                            &first_push_segment,
                                            &first_box,
                                            &first_player)) {
            return;
        }

        int best_next = -1;
        int remain = estimate_phase2_after_task_cost(pending_tasks,
                                                     task.map_idx,
                                                     candidate,
                                                     &best_next);
        bool sequence_feasible = remain < CLASSIC_INF_COST;
        if (remain >= CLASSIC_INF_COST) {
            remain = estimate_remaining_assignment_cost(pending_tasks,
                                                        partial ? -1 : task.map_idx,
                                                        candidate.new_player_pos,
                                                        &best_next);
        }
        int immediate = score_box_subtask_result(candidate,
                                                 box_pos,
                                                 task.target);
        int vehicle_distance = score_vehicle_grid_distance(candidate.path);
        int score = vehicle_distance + remain * PHASE2_LOOKAHEAD_REMAIN_WEIGHT;

        eval->valid = true;
        eval->partial = partial;
        eval->sequence_feasible = sequence_feasible;
        eval->first_push_distance =
            score_vehicle_grid_distance(first_push_segment);
        eval->vehicle_distance = vehicle_distance;
        eval->immediate = immediate;
        eval->remain = remain;
        eval->score = score;
        eval->best_next = best_next;
        eval->result = candidate;
    };

    auto candidate_better = [](const CandidateEval& candidate,
                               const CandidateEval& current) -> bool {
        if (!candidate.valid) return false;
        if (!current.valid) return true;
        if (candidate.sequence_feasible != current.sequence_feasible) {
            return candidate.sequence_feasible;
        }
        if (candidate.score != current.score) {
            return candidate.score < current.score;
        }
        if (candidate.immediate != current.immediate) {
            return candidate.immediate < current.immediate;
        }
        return candidate.first_push_distance < current.first_push_distance;
    };

    Task best_task;
    SubtaskResult best_result =
        {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    int best_score = CLASSIC_INF_COST;
    int best_immediate_cost = CLASSIC_INF_COST;
    int best_first_push_distance = CLASSIC_INF_COST;
    int best_remain_cost = 0;
    bool best_sequence_feasible = false;
    bool has_best = false;

    for (int oi = 0; oi < ordered_task_count; ++oi) {
        int i = ordered_task_indices[oi];
        Task t = tasks[i];
        if (t.type != TaskType::TASK_BOX) continue;

        point box_pos = get_box_pos_by_map_idx(t.map_idx);
        SubtaskResult full_res = solve_phase2_box_route(t.id, t.map_idx);
        if (!full_res.success && pending_tasks.size == 1) {
            full_res = solve_phase2_box_route_ignoring_inactive(t.id,
                                                                t.map_idx);
        }
        CandidateEval chosen;
        evaluate_candidate(t, box_pos, full_res, false, &chosen);

        if ((!chosen.valid || !chosen.sequence_feasible) &&
            box_pos.x >= 0 && t.target.x >= 0) {
            SubtaskResult progress =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            if (semantic_build_improving_box_progress(pending_tasks,
                                                      t.map_idx,
                                                      &progress)) {
                CandidateEval progress_eval;
                evaluate_candidate(t,
                                   box_pos,
                                   progress,
                                   true,
                                   &progress_eval);
                if (candidate_better(progress_eval, chosen)) {
                    chosen = progress_eval;
                }
            }
        }
        if (!chosen.valid) continue;

        if (debug_stats) {
            SDBG_LOG("[PHASE2-BEAM] cand map=%d box=%c partial=%d first=%d dist=%d imm=%d seq=%d next=%d score=%d\n",
                     t.map_idx, t.id, chosen.partial ? 1 : 0,
                     chosen.first_push_distance,
                     chosen.vehicle_distance,
                     chosen.immediate,
                     chosen.remain,
                     chosen.best_next,
                     chosen.score);
        }

        if (!has_best ||
            (chosen.sequence_feasible && !best_sequence_feasible) ||
            (chosen.sequence_feasible == best_sequence_feasible &&
             (chosen.score < best_score ||
              (chosen.score == best_score &&
               (chosen.immediate < best_immediate_cost ||
                (chosen.immediate == best_immediate_cost &&
                 chosen.first_push_distance < best_first_push_distance)))))) {
            best_task = t;
            best_result = chosen.result;
            best_score = chosen.score;
            best_immediate_cost = chosen.immediate;
            best_first_push_distance = chosen.first_push_distance;
            best_remain_cost = chosen.remain;
            best_sequence_feasible = chosen.sequence_feasible;
            has_best = true;
        }
    }

    if (!has_best) return false;
    *selected = best_task;
    *selected_result = best_result;
    if (selected_total_vehicle_distance) {
        *selected_total_vehicle_distance = best_score;
    }
    if (debug_stats) {
        SDBG_LOG("[PHASE2-SELECT] map=%d box=%c first=%d imm=%d seq=%d score=%d\n",
                   selected->map_idx,
                   selected->id,
                   best_first_push_distance,
                   best_immediate_cost,
                   best_remain_cost,
                   best_score);
    }
    return true;
}

bool SemanticSolver::select_phase2_ready_action(
    const SimpleVector<int>& pending_tasks,
    const SimpleVector<Task>& tasks,
    Phase2ReadyAction* selected) {
    if (!selected) return false;
    *selected = Phase2ReadyAction();

    auto action_mixed_score = [&](const Phase2ReadyAction& action) -> int {
        if (action.kind == Phase2ReadyActionKind::BOX) {
            point box_pos = get_box_pos_by_map_idx(action.box_task.map_idx);
            return score_box_subtask_result(action.box_result,
                                            box_pos,
                                            action.box_task.target);
        }
        if (action.kind == Phase2ReadyActionKind::BOMB) {
            return action.bomb_route.route_score;
        }
        return CLASSIC_INF_COST;
    };
    auto action_turns = [&](const Phase2ReadyAction& action) -> int {
        if (action.kind == Phase2ReadyActionKind::BOX) {
            return score_vehicle_turns(action.box_result.path);
        }
        if (action.kind == Phase2ReadyActionKind::BOMB) {
            return score_vehicle_turns(action.bomb_route.result.path);
        }
        return CLASSIC_INF_COST;
    };
    auto action_better = [&](const Phase2ReadyAction& candidate,
                             const Phase2ReadyAction& best) -> bool {
        if (candidate.kind == Phase2ReadyActionKind::NONE) return false;
        if (best.kind == Phase2ReadyActionKind::NONE) return true;
        if (candidate.total_vehicle_distance < best.total_vehicle_distance) {
            return true;
        }
        if (candidate.total_vehicle_distance > best.total_vehicle_distance) {
            return false;
        }
        int candidate_mixed = action_mixed_score(candidate);
        int best_mixed = action_mixed_score(best);
        if (candidate_mixed != best_mixed) return candidate_mixed < best_mixed;
        int candidate_turns = action_turns(candidate);
        int best_turns = action_turns(best);
        if (candidate_turns != best_turns) return candidate_turns < best_turns;
        if (candidate.kind == Phase2ReadyActionKind::BOX &&
            best.kind == Phase2ReadyActionKind::BOX) {
            return candidate.box_task.map_idx < best.box_task.map_idx;
        }
        if (candidate.kind == Phase2ReadyActionKind::BOMB &&
            best.kind == Phase2ReadyActionKind::BOMB) {
            if (candidate.bomb_route.route_order != best.bomb_route.route_order) {
                return candidate.bomb_route.route_order < best.bomb_route.route_order;
            }
            if (candidate.bomb_wall.x != best.bomb_wall.x) {
                return candidate.bomb_wall.x < best.bomb_wall.x;
            }
            return candidate.bomb_wall.y < best.bomb_wall.y;
        }
        return false;
    };

    Task box_task;
    SubtaskResult box_result =
        {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    int box_total = CLASSIC_INF_COST;
    if (select_phase2_box_task(pending_tasks,
                               tasks,
                               &box_task,
                               &box_result,
                               &box_total)) {
        selected->kind = Phase2ReadyActionKind::BOX;
        selected->box_task = box_task;
        selected->box_result = box_result;
        selected->total_vehicle_distance = box_total;
    }

    if (bomb_count <= 0 || pending_tasks.empty()) {
        return selected->kind != Phase2ReadyActionKind::NONE;
    }

    bool before_solvable[MAX_BOXES] = {};
    int before_distance[MAX_BOXES];
    for (int i = 0; i < MAX_BOXES; ++i) {
        before_distance[i] = CLASSIC_INF_COST;
    }
    for (int i = 0; i < pending_tasks.size && i < MAX_BOXES; ++i) {
        int map_idx = pending_tasks[i];
        if (map_idx < 0 || map_idx >= mapping_count) continue;
        SubtaskResult before =
            solve_phase2_box_route(mapping[map_idx].box, map_idx);
        if (!before.success && pending_tasks.size == 1) {
            before = solve_phase2_box_route_ignoring_inactive(
                mapping[map_idx].box, map_idx);
        }
        before_solvable[i] = before.success;
        if (before.success) {
            before_distance[i] = score_vehicle_grid_distance(before.path);
        }
    }

    struct BombWallCandidate {
        point wall;
        uint32_t chain_dependency_mask;
    };
    SimpleVector<BombWallCandidate> bomb_walls;
    auto add_exact_bomb_wall = [&](point wall,
                                   uint32_t chain_dependency_mask) {
        if (wall.x <= 0 || wall.x >= rows - 1 ||
            wall.y <= 0 || wall.y >= cols - 1 ||
            !is_wall(wall.x, wall.y)) {
            return;
        }
        for (int i = 0; i < bomb_walls.size; ++i) {
            if (bomb_walls[i].wall == wall) {
                bomb_walls[i].chain_dependency_mask |= chain_dependency_mask;
                return;
            }
        }
        bomb_walls.push_back({wall, chain_dependency_mask});
    };
    auto blast_removes_required_wall = [&](point blast_center,
                                           point required_wall) -> bool {
        SimpleVector<point> removed;
        collect_blast_tiles(blast_center, &removed, true, true);
        for (int i = 0; i < removed.size; ++i) {
            if (removed[i] == required_wall) return true;
        }
        return false;
    };
    auto add_effective_blast_centers = [&](point required_wall,
                                           uint32_t chain_dependency_mask) {
        if (required_wall.x <= 0 || required_wall.x >= rows - 1 ||
            required_wall.y <= 0 || required_wall.y >= cols - 1 ||
            !is_wall(required_wall.x, required_wall.y)) {
            return;
        }
        for (int r = required_wall.x - BOMB_BLAST_RADIUS;
             r <= required_wall.x + BOMB_BLAST_RADIUS;
             ++r) {
            for (int c = required_wall.y - BOMB_BLAST_RADIUS;
                 c <= required_wall.y + BOMB_BLAST_RADIUS;
                 ++c) {
                point blast_center(r, c);
                if (blast_center.x <= 0 || blast_center.x >= rows - 1 ||
                    blast_center.y <= 0 || blast_center.y >= cols - 1 ||
                    !is_wall(blast_center.x, blast_center.y) ||
                    !blast_removes_required_wall(blast_center,
                                                 required_wall)) {
                    continue;
                }
                add_exact_bomb_wall(blast_center, chain_dependency_mask);
            }
        }
    };

    for (int i = 0; i < tasks.size; ++i) {
        if (tasks[i].type == TaskType::TASK_BOMB) {
            add_effective_blast_centers(tasks[i].target, 0);
        }
    }
    for (int i = 0; i < pending_tasks.size && i < MAX_BOXES; ++i) {
        if (before_solvable[i]) continue;
        int map_idx = pending_tasks[i];
        int box_idx = get_box_index_by_map_idx(map_idx);
        if (box_idx < 0 || box_idx >= box_count || !boxes[box_idx].active) {
            continue;
        }
        int chain_count = 0;
        point chain_walls[3] = {
            point(-1, -1), point(-1, -1), point(-1, -1)
        };
        uint32_t reserved_for_other_boxes = compute_essential_bombs(box_idx);
        eval_chain_for_box(box_idx,
                           grid,
                           rows,
                           cols,
                           reserved_for_other_boxes,
                           &chain_count,
                           chain_walls,
                           get_target_pos_by_map_idx(map_idx));
        if (chain_count > 0) {
            add_effective_blast_centers(chain_walls[0], (1u << i));
        }
    }

    uint32_t essential_bomb_mask = compute_essential_bombs(-1);
    for (int wi = 0; wi < bomb_walls.size; ++wi) {
        const BombWallCandidate& wall_candidate = bomb_walls[wi];
        Phase2ReadyAction best_for_wall;
        Phase2ReadyAction best_nonessential_for_wall;

        for (int bomb_index = 0; bomb_index < bomb_count; ++bomb_index) {
            int one_bomb[1] = {bomb_index};
            BombRouteSelection route;
            if (!select_bomb_route(wall_candidate.wall,
                                   false,
                                   one_bomb,
                                   1,
                                   BombRouteObjective::DISTANCE_FIRST,
                                   &route)) {
                continue;
            }

            point saved_player = player;
            point saved_bombs[MAX_BOXES];
            int saved_bomb_count = bomb_count;
            for (int i = 0; i < saved_bomb_count && i < MAX_BOXES; ++i) {
                saved_bombs[i] = bombs[i];
            }

            SimpleVector<point> removed;
            collect_blast_tiles(route.actual_wall,
                                &removed,
                                true,
                                true);
            apply_blast_to_grid(grid, rows, cols, removed);
            if (bomb_index < bomb_count - 1) {
                bombs[bomb_index] = bombs[bomb_count - 1];
            }
            --bomb_count;
            player = route.result.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            point after_bomb_player = player;
            player = saved_player;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif
            uint32_t dependency_mask = wall_candidate.chain_dependency_mask;
            uint32_t affected_mask = wall_candidate.chain_dependency_mask;
            for (int i = 0; i < pending_tasks.size && i < MAX_BOXES; ++i) {
                int map_idx = pending_tasks[i];
                if (map_idx < 0 || map_idx >= mapping_count) continue;
                SubtaskResult after =
                    solve_phase2_box_route(mapping[map_idx].box, map_idx);
                if (!after.success && pending_tasks.size == 1) {
                    after = solve_phase2_box_route_ignoring_inactive(
                        mapping[map_idx].box, map_idx);
                }
                if (!before_solvable[i] && after.success) {
                    dependency_mask |= (1u << i);
                    affected_mask |= (1u << i);
                } else if (before_solvable[i] && after.success) {
                    int after_distance = score_vehicle_grid_distance(after.path);
                    if (after_distance < before_distance[i]) {
                        affected_mask |= (1u << i);
                    }
                }
            }

            player = after_bomb_player;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif
            int after_total = estimate_phase2_sequence_cost(
                pending_tasks,
                pending_tasks.size,
                RT_NULL);
            if (after_total >= CLASSIC_INF_COST) {
                after_total = estimate_remaining_assignment_cost(
                    pending_tasks,
                    -1,
                    player,
                    RT_NULL);
            }

            Phase2ReadyAction candidate;
            if (after_total < CLASSIC_INF_COST) {
                candidate.kind = Phase2ReadyActionKind::BOMB;
                candidate.bomb_route = route;
                candidate.bomb_wall = wall_candidate.wall;
                candidate.dependency_mask = dependency_mask;
                candidate.affected_mask = affected_mask;
                candidate.total_vehicle_distance = route.route_distance + after_total;
            }

            player = saved_player;
            bomb_count = saved_bomb_count;
            for (int i = 0; i < saved_bomb_count && i < MAX_BOXES; ++i) {
                bombs[i] = saved_bombs[i];
            }
            for (int i = 0; i < removed.size; ++i) {
                grid[removed[i].x][removed[i].y] = '#';
            }
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            if (action_better(candidate, best_for_wall)) {
                best_for_wall = candidate;
            }
            if ((essential_bomb_mask & (1u << bomb_index)) == 0 &&
                action_better(candidate, best_nonessential_for_wall)) {
                best_nonessential_for_wall = candidate;
            }
        }

        if (best_for_wall.kind == Phase2ReadyActionKind::BOMB &&
            (essential_bomb_mask &
             (1u << best_for_wall.bomb_route.bomb_index)) != 0 &&
            best_nonessential_for_wall.kind == Phase2ReadyActionKind::BOMB) {
            best_for_wall = best_nonessential_for_wall;
        }
        if (action_better(best_for_wall, *selected)) {
            *selected = best_for_wall;
        }
    }

    auto best_box_before_selected_bomb =
        [&](const Phase2ReadyAction& selected_bomb) -> Phase2ReadyAction {
        Phase2ReadyAction best_box_first;
        for (int pi = 0; pi < pending_tasks.size && pi < MAX_BOXES; ++pi) {
            if (selected_bomb.affected_mask & (1u << pi)) continue;

            int map_idx = pending_tasks[pi];
            if (map_idx < 0 || map_idx >= mapping_count) continue;
            int box_idx = get_box_index_by_map_idx(map_idx);
            if (box_idx < 0 || box_idx >= box_count ||
                !boxes[box_idx].active) {
                continue;
            }

            SubtaskResult box_first =
                solve_phase2_box_route(mapping[map_idx].box, map_idx);
            if (!box_first.success) continue;

            point target_pos = get_target_pos_by_map_idx(map_idx);
            bool completed =
                box_reached_completion_target(box_idx, box_first.new_box_pos) ||
                box_first.new_box_pos == target_pos;
            if (!completed) continue;

            point saved_player = player;
            point saved_box_pos[MAX_BOXES];
            bool saved_box_active[MAX_BOXES];
            bool saved_target_consumed[MAX_TARGETS];
            point saved_bombs[MAX_BOXES];
            int saved_bomb_count = bomb_count;
            for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
                saved_box_pos[i] = boxes[i].pos;
                saved_box_active[i] = boxes[i].active;
            }
            for (int i = 0; i < target_count && i < MAX_TARGETS; ++i) {
                saved_target_consumed[i] = targets[i].consumed;
            }
            for (int i = 0; i < saved_bomb_count && i < MAX_BOXES; ++i) {
                saved_bombs[i] = bombs[i];
            }

            boxes[box_idx].pos = box_first.new_box_pos;
            boxes[box_idx].active = false;
            int completed_target_idx = find_completion_target_index(
                box_idx, box_first.new_box_pos);
            if (completed_target_idx < 0 &&
                box_first.new_box_pos == target_pos) {
                completed_target_idx = get_target_index_by_map_idx(map_idx);
            }
            if (completed_target_idx >= 0 &&
                completed_target_idx < target_count) {
                targets[completed_target_idx].consumed = true;
            }
            player = box_first.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            SimpleVector<int> deferred_pending;
            for (int i = 0; i < pending_tasks.size; ++i) {
                if (pending_tasks[i] != map_idx) {
                    deferred_pending.push_back(pending_tasks[i]);
                }
            }

            BombRouteSelection deferred_route;
            SimpleVector<point> deferred_removed;
            bool deferred_valid =
                !deferred_pending.empty() &&
                select_bomb_route(selected_bomb.bomb_wall,
                                  false,
                                  RT_NULL,
                                  0,
                                  BombRouteObjective::DISTANCE_FIRST,
                                  &deferred_route);
            int deferred_tail = CLASSIC_INF_COST;
            if (deferred_valid) {
                collect_blast_tiles(deferred_route.actual_wall,
                                    &deferred_removed,
                                    true,
                                    true);
                apply_blast_to_grid(grid,
                                    rows,
                                    cols,
                                    deferred_removed);
                int deferred_bomb_index = deferred_route.bomb_index;
                if (deferred_bomb_index >= 0 &&
                    deferred_bomb_index < bomb_count) {
                    if (deferred_bomb_index < bomb_count - 1) {
                        bombs[deferred_bomb_index] = bombs[bomb_count - 1];
                    }
                    --bomb_count;
                    player = deferred_route.result.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
                    s_cached_goal_target = {-1, -1};
#endif
                    deferred_tail = estimate_phase2_sequence_cost(
                        deferred_pending,
                        deferred_pending.size,
                        RT_NULL);
                    if (deferred_tail >= CLASSIC_INF_COST) {
                        deferred_tail = estimate_remaining_assignment_cost(
                            deferred_pending,
                            -1,
                            player,
                            RT_NULL);
                    }
                }
            }

            int box_distance = score_vehicle_grid_distance(box_first.path);
            Phase2ReadyAction box_before_bomb;
            if (deferred_tail < CLASSIC_INF_COST &&
                box_distance < CLASSIC_INF_COST &&
                deferred_route.route_distance < CLASSIC_INF_COST) {
                box_before_bomb.kind = Phase2ReadyActionKind::BOX;
                box_before_bomb.box_task = {
                    TaskType::TASK_BOX,
                    mapping[map_idx].box,
                    map_idx,
                    target_pos,
                    0,
                    0,
                    0
                };
                box_before_bomb.box_result = box_first;
                box_before_bomb.total_vehicle_distance =
                    box_distance + deferred_route.route_distance + deferred_tail;
            }

            for (int i = 0; i < deferred_removed.size; ++i) {
                grid[deferred_removed[i].x][deferred_removed[i].y] = '#';
            }
            player = saved_player;
            bomb_count = saved_bomb_count;
            for (int i = 0; i < saved_bomb_count && i < MAX_BOXES; ++i) {
                bombs[i] = saved_bombs[i];
            }
            for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
                boxes[i].pos = saved_box_pos[i];
                boxes[i].active = saved_box_active[i];
            }
            for (int i = 0; i < target_count && i < MAX_TARGETS; ++i) {
                targets[i].consumed = saved_target_consumed[i];
            }
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            if (action_better(box_before_bomb, best_box_first)) {
                best_box_first = box_before_bomb;
            }
        }
        return best_box_first;
    };

    if (selected->kind == Phase2ReadyActionKind::BOMB) {
        Phase2ReadyAction selected_bomb = *selected;
        Phase2ReadyAction box_first =
            best_box_before_selected_bomb(selected_bomb);
        // An optional blast precedes only boxes that it improves.  A feasible
        // unaffected box is a peer action, and its simulated suffix already
        // proves that deferring this blast preserves a complete solution.
        if (box_first.kind == Phase2ReadyActionKind::BOX &&
            (selected_bomb.dependency_mask == 0 ||
             action_better(box_first, *selected))) {
            *selected = box_first;
        }
    }

    return selected->kind != Phase2ReadyActionKind::NONE;
}

int SemanticSolver::rebuild_verified_semantic_mapping(bool require_all) {
    mapping_count = 0;
    int active_count = 0;
    for (int b = 0; b < box_count; ++b) {
        if (boxes[b].active) ++active_count;
    }

    bool saved_direct_l_rewrite = s_enable_subtask_direct_l_rewrite;
    bool saved_compare_route_costs = s_compare_box_route_costs;
    bool saved_vehicle_route_cost = s_use_vehicle_box_route_cost;
    s_enable_subtask_direct_l_rewrite = true;
    s_compare_box_route_costs = false;
    s_use_vehicle_box_route_cost = true;

    for (int semantic_slot = 0; semantic_slot < 10; ++semantic_slot) {
        int box_indices[MAX_BOXES];
        int target_indices[MAX_TARGETS];
        int matched_targets[MAX_BOXES];
        int nb = 0;
        int nt = 0;
        char box_real_id = (char)('A' + semantic_slot);
        char target_real_id = (char)('0' + semantic_slot);

        for (int b = 0; b < box_count; ++b) {
            if (boxes[b].active && boxes[b].verified &&
                boxes[b].real_id == box_real_id) {
                box_indices[nb++] = b;
            }
        }
        for (int t = 0; t < target_count; ++t) {
            if (!targets[t].consumed && targets[t].verified &&
                targets[t].real_id == target_real_id) {
                target_indices[nt++] = t;
            }
        }
        if (nb == 0 || nt == 0) continue;

        int n = nb > nt ? nb : nt;
        int costs[MAX_BOXES * MAX_TARGETS];
        for (int i = 0; i < n * n; ++i) costs[i] = 0;
        for (int bi = 0; bi < nb; ++bi) {
            for (int ti = 0; ti < nt; ++ti) {
                point box_pos = boxes[box_indices[bi]].pos;
                point target_pos = targets[target_indices[ti]].pos;
                SubtaskResult route = solve_subtask_by_pos(box_pos, target_pos);
                int route_cost = route.success
                               ? score_vehicle_grid_distance(route.path)
                               : CLASSIC_INF_COST / 2 + heuristic(box_pos, target_pos);
                costs[bi * n + ti] = route_cost;
            }
        }
        for (int i = 0; i < n; ++i) matched_targets[i] = -1;
        classic_hungarian(costs, n, matched_targets);

        for (int bi = 0; bi < nb && mapping_count < MAX_BOXES; ++bi) {
            int assigned = matched_targets[bi];
            if (assigned < 0 || assigned >= nt) continue;
            int box_index = box_indices[bi];
            int target_index = target_indices[assigned];
            mapping[mapping_count].box = boxes[box_index].id;
            mapping[mapping_count].target = targets[target_index].id;
            mapping[mapping_count].box_index = box_index;
            mapping[mapping_count].target_index = target_index;
            ++mapping_count;
        }
    }

    s_use_vehicle_box_route_cost = saved_vehicle_route_cost;
    s_compare_box_route_costs = saved_compare_route_costs;
    s_enable_subtask_direct_l_rewrite = saved_direct_l_rewrite;

    if (require_all && mapping_count < active_count) {
        return mapping_count;
    }
    return mapping_count;
}

bool SemanticSolver::truncate_to_first_push_segment(
    const SimpleVector<Action>& full_path,
    SimpleVector<Action>* truncated,
    point* final_box_pos,
    point* final_player_pos) const {
    if (!truncated) return false;
    truncated->clear();

    bool seen_push = false;
    char push_box = 0;
    point last_box(-1, -1);
    point last_player = player;

    for (int i = 0; i < full_path.size; ++i) {
        Action a = full_path[i];
        if (!seen_push) {
            truncated->push_back(a);
            if (a.type == ActionType::MOVE) {
                last_player = a.pos;
                continue;
            }
            if (a.type == ActionType::PUSH) {
                seen_push = true;
                push_box = a.box_char;
                last_box = a.pos;
                last_player = a.player_to;
                continue;
            }
            if (a.type == ActionType::EXPLODE) {
                last_player = a.player_to;
                break;
            }
            continue;
        }

        if (a.type != ActionType::PUSH || a.box_char != push_box) {
            break;
        }
        truncated->push_back(a);
        last_box = a.pos;
        last_player = a.player_to;
    }

    if (!seen_push) {
        truncated->clear();
        return false;
    }
    if (final_box_pos) *final_box_pos = last_box;
    if (final_player_pos) *final_player_pos = last_player;
    return truncated->size > 0;
}

bool SemanticSolver::truncate_to_common_push_prefix(
    const SimpleVector<Action>& reference,
    const SimpleVector<Action>& candidate,
    int* common_push_count,
    int* common_action_count) const {
    if (common_push_count) *common_push_count = 0;
    if (common_action_count) *common_action_count = 0;

    int ref_first = -1;
    int cand_first = -1;
    for (int i = 0; i < reference.size; ++i) {
        if (reference[i].type == ActionType::PUSH) {
            ref_first = i;
            break;
        }
    }
    for (int i = 0; i < candidate.size; ++i) {
        if (candidate[i].type == ActionType::PUSH) {
            cand_first = i;
            break;
        }
    }
    if (ref_first < 0 || cand_first < 0) return false;

    int common = 0;
    while (ref_first + common < reference.size &&
           cand_first + common < candidate.size) {
        const Action& ra = reference[ref_first + common];
        const Action& ca = candidate[cand_first + common];
        if (ra.type != ActionType::PUSH || ca.type != ActionType::PUSH) {
            break;
        }
        if (!(ra.pos == ca.pos) || !(ra.player_to == ca.player_to)) {
            break;
        }
        ++common;
    }

    if (common <= 0) return false;
    if (common_push_count) *common_push_count = common;
    if (common_action_count) *common_action_count = ref_first + common;
    return true;
}

bool SemanticSolver::semantic_try_uncertain_box_prefix(
    const char* reason,
    int max_vehicle_distance) {
#if !ENABLE_SEMANTIC_UNCERTAIN_BOX_PREFIX
    return false;
#else
    if (game_mode == GAME_MODE_CLASSIC) return false;

    bool has_unverified_target = false;
    for (int t = 0; t < target_count; ++t) {
        if (!targets[t].consumed && !targets[t].verified) {
            has_unverified_target = true;
            break;
        }
    }
    if (!has_unverified_target) return false;

    int box_order[MAX_BOXES];
    int box_order_count = 0;
    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active) continue;
        if (!boxes[b].verified || boxes[b].real_id < 'A' || boxes[b].real_id > 'J') {
            continue;
        }
        if (box_order_count < MAX_BOXES) {
            box_order[box_order_count++] = b;
        }
    }
    if (box_order_count <= 0) return false;

    for (int i = 0; i < box_order_count - 1; ++i) {
        for (int j = i + 1; j < box_order_count; ++j) {
            int bi = box_order[i];
            int bj = box_order[j];
            int si = heuristic(player, boxes[bi].pos);
            int sj = heuristic(player, boxes[bj].pos);
            if (sj < si) {
                int tmp = box_order[i];
                box_order[i] = box_order[j];
                box_order[j] = tmp;
            }
        }
    }

    SimpleVector<Action> best_partial(0);
    int best_box = -1;
    point best_final_box(-1, -1);
    point best_final_player(-1, -1);
    int best_distance = CLASSIC_INF_COST;
    int best_score = CLASSIC_INF_COST;
    int best_pushes = 0;
    for (int oi = 0; oi < box_order_count; ++oi) {
        int b = box_order[oi];

        point box_pos = boxes[b].pos;
        if (box_reached_completion_target(b, box_pos)) continue;

        char expected_target_real = (char)('0' + (boxes[b].real_id - 'A'));
        bool expected_target_verified = false;
        for (int t = 0; t < target_count; ++t) {
            if (!targets[t].consumed && targets[t].verified &&
                targets[t].real_id == expected_target_real) {
                expected_target_verified = true;
                break;
            }
        }
        if (expected_target_verified) {
            continue;
        }

        int target_order[MAX_TARGETS];
        int target_order_count = 0;
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].consumed || targets[t].verified) continue;
            if (target_order_count < MAX_TARGETS) {
                target_order[target_order_count++] = t;
            }
        }
        if (target_order_count < 2) continue;

        for (int i = 0; i < target_order_count - 1; ++i) {
            for (int j = i + 1; j < target_order_count; ++j) {
                int ti = target_order[i];
                int tj = target_order[j];
                int si = heuristic(box_pos, targets[ti].pos);
                int sj = heuristic(box_pos, targets[tj].pos);
                if (sj < si) {
                    int tmp = target_order[i];
                    target_order[i] = target_order[j];
                    target_order[j] = tmp;
                }
            }
        }
        SimpleVector<Action> reference_path(0);
        bool have_reference = false;
        int common_pushes = 0;
        int common_actions = 0;
        int success_count = 0;
        int fail_count = 0;

        for (int ti = 0; ti < target_order_count; ++ti) {
            int target_idx = target_order[ti];
            point target_pos = targets[target_idx].pos;
            SubtaskResult res = solve_subtask_by_pos(box_pos, target_pos);
            if (!res.success) {
                ++fail_count;
                continue;
            }

            int cand_pushes = 0;
            int cand_actions = 0;
            if (!truncate_to_common_push_prefix(res.path, res.path,
                                                &cand_pushes,
                                                &cand_actions)) {
                ++fail_count;
                continue;
            }

            if (!have_reference) {
                reference_path = res.path;
                common_pushes = cand_pushes;
                common_actions = cand_actions;
                have_reference = true;
            } else {
                int next_pushes = 0;
                int next_actions = 0;
                if (!truncate_to_common_push_prefix(reference_path, res.path,
                                                    &next_pushes,
                                                    &next_actions)) {
                    common_pushes = 0;
                    common_actions = 0;
                    break;
                }
                if (next_pushes < common_pushes) {
                    common_pushes = next_pushes;
                    common_actions = next_actions;
                }
            }
            ++success_count;
        }

        if (!have_reference || success_count < 2 || common_pushes < SEMANTIC_PREFIX_MIN_PUSHES) {
            if (debug_stats) {
                SDBG_LOG("[ROLL-PREFIX] skip box=%c reason=no_common success=%d fail=%d pushes=%d\n",
                         boxes[b].id, success_count, fail_count, common_pushes);
            }
            continue;
        }
        if (common_actions <= 0 || common_actions > SEMANTIC_PREFIX_MAX_ACTIONS) {
            if (debug_stats) {
                SDBG_LOG("[ROLL-PREFIX] skip box=%c reason=prefix_len actions=%d pushes=%d\n",
                         boxes[b].id, common_actions, common_pushes);
            }
            continue;
        }

        SimpleVector<Action> partial(0);
        point final_box = box_pos;
        point final_player = player;
        for (int ai = 0; ai < common_actions && ai < reference_path.size; ++ai) {
            Action a = reference_path[ai];
            partial.push_back(a);
            if (a.type == ActionType::MOVE) {
                final_player = a.pos;
            } else if (a.type == ActionType::PUSH) {
                final_box = a.pos;
                final_player = a.player_to;
            }
        }
        if (partial.empty()) continue;

        bool lands_on_target = false;
        for (int t = 0; t < target_count; ++t) {
            if (!targets[t].consumed && targets[t].pos == final_box) {
                lands_on_target = true;
                break;
            }
        }
        if (lands_on_target) {
            if (debug_stats) {
                SDBG_LOG("[ROLL-PREFIX] skip box=%c reason=lands_on_target at=(%d,%d)\n",
                         boxes[b].id, final_box.x + 1, final_box.y + 1);
            }
            continue;
        }

        bool dead_for_any_candidate = false;
        for (int ti = 0; ti < target_order_count; ++ti) {
            int target_idx = target_order[ti];
            if (is_box_deadlocked_for_target(final_box, targets[target_idx].pos)) {
                dead_for_any_candidate = true;
                break;
            }
        }
        if (dead_for_any_candidate) {
            if (debug_stats) {
                SDBG_LOG("[ROLL-PREFIX] skip box=%c reason=dead_after at=(%d,%d)\n",
                         boxes[b].id, final_box.x + 1, final_box.y + 1);
            }
            continue;
        }

        int score = score_plan_actions(partial)
                  + heuristic(player, box_pos) * PLAN_COST_MOVE_STEP
                  + fail_count * 20;
        int distance = score_vehicle_grid_distance(partial);
        if (distance > max_vehicle_distance) continue;
        if (best_box < 0 ||
            route_distance_better(distance,
                                  score,
                                  fail_count,
                                  b,
                                  best_distance,
                                  best_score,
                                  0,
                                  best_box)) {
            best_distance = distance;
            best_score = score;
            best_box = b;
            best_final_box = final_box;
            best_final_player = final_player;
            best_pushes = common_pushes;
            best_partial = partial;
        }
    }

    if (best_box < 0 || best_partial.empty()) return false;

    SDBG_LOG("[ROLL-PREFIX] reason=%s box=%c real=%c actions=%d pushes=%d final=(%d,%d) distance=%d score=%d\n",
               reason ? reason : "unknown",
               boxes[best_box].id,
               boxes[best_box].real_id,
               best_partial.size,
               best_pushes,
               best_final_box.x + 1,
               best_final_box.y + 1,
               best_distance,
               best_score);

    if (!execute_plan_step_by_step(best_partial)) {
        return false;
    }
    if (best_box >= 0 && best_box < box_count && boxes[best_box].active) {
        boxes[best_box].pos = best_final_box;
    }
    player = best_final_player;
    capture_replay_frame();
    print_grid();
    return true;
#endif
}

bool SemanticSolver::semantic_try_enroute_observation_prefix(const SimpleVector<Action>& plan,
                                                             const char* reason) {
    if (game_mode == GAME_MODE_CLASSIC) return false;
    if (plan.empty()) return false;
    int best_action_index = -1;
    bool best_is_box = false;
    int best_obj_index = -1;
    point best_observe(-1, -1);
    point best_target(-1, -1);
    point sim_player = player;

    auto consider_observe_position = [&](int action_index) -> bool {
        bool found = false;
        for (int b = 0; b < box_count; ++b) {
            if (!boxes[b].active || boxes[b].verified) continue;
            if (heuristic(sim_player, boxes[b].pos) != 1) continue;
            bool better = best_action_index < 0 ||
                          action_index < best_action_index ||
                          (action_index == best_action_index && !best_is_box) ||
                          (action_index == best_action_index && best_is_box &&
                           point_row_major_less(boxes[b].pos, best_target));
            if (!better) continue;
            best_action_index = action_index;
            best_is_box = true;
            best_obj_index = b;
            best_observe = sim_player;
            best_target = boxes[b].pos;
            found = true;
        }

        for (int t = 0; t < target_count; ++t) {
            if (targets[t].consumed || targets[t].verified) continue;
            if (heuristic(sim_player, targets[t].pos) != 1) continue;
            bool better = best_action_index < 0 ||
                          action_index < best_action_index ||
                          (action_index == best_action_index && !best_is_box &&
                           point_row_major_less(targets[t].pos, best_target));
            if (!better) continue;
            best_action_index = action_index;
            best_is_box = false;
            best_obj_index = t;
            best_observe = sim_player;
            best_target = targets[t].pos;
            found = true;
        }
        return found;
    };

    consider_observe_position(-1);

    for (int ai = 0; ai < plan.size; ++ai) {
        const Action& a = plan[ai];
        bool safe_checkpoint = false;
        if (a.type == ActionType::MOVE) {
            sim_player = a.pos;
            safe_checkpoint = true;
        } else if (a.type == ActionType::PUSH) {
            sim_player = a.player_to;
            bool next_same_push =
                (ai + 1 < plan.size &&
                 plan[ai + 1].type == ActionType::PUSH &&
                 plan[ai + 1].box_char == a.box_char);
            bool next_is_bomb_explode =
                (a.box_char == '*' &&
                 ai + 1 < plan.size &&
                 plan[ai + 1].type == ActionType::EXPLODE);
            safe_checkpoint = !next_same_push && !next_is_bomb_explode;
        } else if (a.type == ActionType::EXPLODE) {
            sim_player = a.player_to;
            safe_checkpoint = true;
        }
        if (safe_checkpoint && consider_observe_position(ai)) break;
    }

    if (best_action_index < 0) return false;

    SimpleVector<Action> prefix(0);
    for (int i = 0; i <= best_action_index && i < plan.size; ++i) {
        prefix.push_back(plan[i]);
    }
    if (prefix.empty() && !(player == best_observe)) return false;

    SDBG_LOG("[ROLL-OBS] reason=%s type=%s idx=%d observe=(%d,%d) prefix_actions=%d\n",
               reason ? reason : "unknown",
               best_is_box ? "box" : "target",
               best_obj_index,
               best_observe.x + 1,
               best_observe.y + 1,
               prefix.size);

    if (!prefix.empty()) {
        if (!execute_plan_step_by_step(prefix)) {
            return false;
        }
    }
    player = best_observe;
    capture_replay_frame();
    print_grid();
    return true;
}

bool SemanticSolver::semantic_box_prefix_preserves_known_reachability(
    const SimpleVector<int>& pending_tasks,
    int changed_map_idx,
    point changed_box_pos,
    point changed_player,
    point required_bomb_wall,
    bool preserve_only_existing_routes) {
    if (changed_map_idx < 0 || changed_map_idx >= mapping_count) return false;

    int changed_box_idx = get_box_index_by_map_idx(changed_map_idx);
    if (changed_box_idx < 0 || changed_box_idx >= box_count) return false;

    bool route_was_solvable[MAX_BOXES] = {false};
    if (preserve_only_existing_routes) {
        for (int i = 0; i < pending_tasks.size; ++i) {
            int m = pending_tasks[i];
            if (m < 0 || m >= mapping_count || m >= MAX_BOXES) continue;
            int bi = get_box_index_by_map_idx(m);
            if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
            route_was_solvable[m] =
                solve_phase2_box_route(mapping[m].box, m).success;
        }
    }

    point saved_player = player;
    point saved_box_pos = boxes[changed_box_idx].pos;
    bool saved_active = boxes[changed_box_idx].active;

    player = changed_player;
    boxes[changed_box_idx].pos = changed_box_pos;

    bool ok = true;
    for (int i = 0; i < pending_tasks.size && ok; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        int bi = get_box_index_by_map_idx(m);
        if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
        if (preserve_only_existing_routes &&
            m < MAX_BOXES &&
            !route_was_solvable[m]) {
            continue;
        }
        if (m == changed_map_idx &&
            box_reached_completion_target(bi, changed_box_pos)) {
            continue;
        }
        SubtaskResult probe = solve_phase2_box_route(mapping[m].box, m);
        if (!probe.success) ok = false;
    }
    if (ok && required_bomb_wall.x >= 0) {
        BombRouteSelection bomb_probe;
        ok = select_bomb_route(required_bomb_wall,
                               false,
                               RT_NULL,
                               0,
                               BombRouteObjective::DISTANCE_FIRST,
                               &bomb_probe);
    }

    boxes[changed_box_idx].pos = saved_box_pos;
    boxes[changed_box_idx].active = saved_active;
    player = saved_player;
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    return ok;
}

bool SemanticSolver::semantic_try_interleaved_progress(
    const char* reason,
    bool allow_box_push,
    bool allow_closed_bomb_progress) {
    if (game_mode == GAME_MODE_CLASSIC) return false;
    if (!semantic_verified_counts_closed()) {
        SDBG_LOG("[INTERLEAVE] reason=%s defer=semantic-closure-open\n",
                 reason ? reason : "unknown");
        return false;
    }
    bool skip_bomb_interleave = false;
    int old_mapping_count = mapping_count;
    SemanticMappingEntry old_mapping[MAX_BOXES];
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        old_mapping[i] = mapping[i];
    }

    bool observations_closed = !semantic_has_unverified_objects();
    if (observations_closed && !allow_closed_bomb_progress) return false;
    if (observations_closed) allow_box_push = false;

    int known_pairs = rebuild_verified_semantic_mapping(false);
    if (known_pairs <= 0) {
        mapping_count = old_mapping_count;
        for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
            mapping[i] = old_mapping[i];
        }
        return false;
    }

    SimpleVector<int> pending_tasks;
    for (int m = 0; m < mapping_count; ++m) {
        int mi_box = get_box_index_by_map_idx(m);
        point bp = get_box_pos_by_map_idx(m);
        point tp = get_target_pos_by_map_idx(m);
        if (bp.x < 0 || tp.x < 0) continue;
        int bi = mi_box;
        if (bi >= 0 && bi < box_count &&
            box_reached_completion_target(bi, bp)) {
            continue;
        }
        pending_tasks.push_back(m);
    }

    bool action_taken = false;
    if (!pending_tasks.empty()) {
        bool known_task_physically_blocked = false;
        for (int m = 0; bomb_count > 0 && m < mapping_count; ++m) {
            int bi = get_box_index_by_map_idx(m);
            point bp = get_box_pos_by_map_idx(m);
            if (bi < 0 || bi >= box_count || !boxes[bi].active ||
                box_reached_completion_target(bi, bp)) {
                continue;
            }
            if (!solve_phase2_box_route(mapping[m].box, m).success) {
                known_task_physically_blocked = true;
                break;
            }
        }
        bool proven_preid_dependency =
            known_task_physically_blocked && bomb_count > 0;
        bool has_unverified_object = semantic_has_unverified_objects();
        bool prefer_next_observation = false;
        bool current_observation_pending = false;
        int next_observation_distance = CLASSIC_INF_COST;
        if (allow_box_push && has_unverified_object) {
            ObservationPlan next_obs;
            if (plan_next_semantic_observation(&next_obs) && next_obs.exists) {
                has_unverified_object = semantic_has_unverified_objects();
                current_observation_pending =
                    next_obs.reachable &&
                    next_obs.path_cost == 0 &&
                    next_obs.observe_pos == player;
                if (next_obs.reachable) {
                    next_observation_distance = next_obs.path_cost;
                }
                if (current_observation_pending) {
                    prefer_next_observation = true;
                    SDBG_LOG("[INTERLEAVE] reason=%s skip=progress observe-current type=%s idx=%d obs_cost=%d\n",
                               reason ? reason : "unknown",
                               next_obs.type == ObservationTargetType::BOX ? "box" : "target",
                               next_obs.index,
                               next_obs.path_cost);
                }
            } else {
                has_unverified_object = semantic_has_unverified_objects();
            }
        }
        int optional_bomb_distance_limit = has_unverified_object
            ? next_observation_distance
            : CLASSIC_INF_COST;

        SimpleVector<Task> tasks;
        bool tasks_ready = false;
        auto ensure_tasks = [&]() -> SimpleVector<Task>& {
            if (!tasks_ready) {
                tasks = evaluate_tasks(pending_tasks);
                tasks_ready = true;
            }
            return tasks;
        };

        if (!action_taken && allow_box_push && !has_unverified_object) {
            Task selected;
            SubtaskResult selected_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            SimpleVector<Task>& focus_tasks = ensure_tasks();
            if (select_phase2_box_task(pending_tasks, focus_tasks, &selected, &selected_res)) {
                bool preserves_known_routes = true;
                int selected_bi = get_box_index_by_map_idx(selected.map_idx);
                bool completes_selected =
                    selected_bi >= 0 && selected_bi < box_count &&
                    box_reached_completion_target(selected_bi,
                                                  selected_res.new_box_pos);
                if (completes_selected) {
                    bool route_was_solvable[MAX_BOXES] = {false};
                    for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
                        if (m == selected.map_idx) continue;
                        int bi = get_box_index_by_map_idx(m);
                        point bp = get_box_pos_by_map_idx(m);
                        if (bi < 0 || bi >= box_count || !boxes[bi].active ||
                            bp.x < 0 || box_reached_completion_target(bi, bp)) {
                            continue;
                        }
                        route_was_solvable[m] =
                            solve_phase2_box_route(mapping[m].box, m).success;
                    }

                    point saved_player = player;
                    point saved_box_pos = boxes[selected_bi].pos;
                    bool saved_box_active = boxes[selected_bi].active;
                    player = selected_res.new_player_pos;
                    boxes[selected_bi].pos = selected_res.new_box_pos;
                    boxes[selected_bi].active = false;

                    for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
                        if (!route_was_solvable[m]) continue;
                        SubtaskResult remaining =
                            solve_phase2_box_route(mapping[m].box, m);
                        if (!remaining.success) {
                            remaining = solve_phase2_box_route_ignoring_inactive(
                                mapping[m].box,
                                m);
                        }
                        if (!remaining.success) {
                            preserves_known_routes = false;
                            break;
                        }
                    }

                    boxes[selected_bi].active = saved_box_active;
                    boxes[selected_bi].pos = saved_box_pos;
                    player = saved_player;
#ifdef CLASSIC_BFS_CACHE
                    s_cached_goal_target = {-1, -1};
#endif
                }

                SDBG_LOG("[INTERLEAVE] reason=%s action=box box=%c map=%d actions=%d target1=(%d,%d)\n",
                           reason ? reason : "unknown",
                           selected.id,
                           selected.map_idx,
                           selected_res.path.size,
                           selected.target.x + 1,
                           selected.target.y + 1);
                if (preserves_known_routes &&
                    execute_plan_step_by_step(selected_res.path)) {
                    set_box_pos_by_map_idx(selected.map_idx, selected_res.new_box_pos);
                    int bi = get_box_index_by_map_idx(selected.map_idx);
                    if (bi >= 0 && bi < box_count &&
                        box_reached_completion_target(bi, selected_res.new_box_pos)) {
                        deactivate_box_by_map_idx(selected.map_idx);
                    }
                    player = selected_res.new_player_pos;
                    capture_replay_frame();
                    print_grid();
                    action_taken = true;
                } else if (!preserves_known_routes) {
                    SimpleVector<Action> partial;
                    point partial_box(-1, -1);
                    point partial_player(-1, -1);
                    if (truncate_to_first_push_segment(selected_res.path,
                                                       &partial,
                                                       &partial_box,
                                                       &partial_player) &&
                        !box_reached_completion_target(selected_bi, partial_box) &&
                        semantic_box_prefix_preserves_known_reachability(
                            pending_tasks,
                            selected.map_idx,
                            partial_box,
                            partial_player)) {
                        SDBG_LOG("[INTERLEAVE] reason=%s action=safe-box-prefix box=%c map=%d actions=%d final=(%d,%d)\n",
                                   reason ? reason : "unknown",
                                   selected.id,
                                   selected.map_idx,
                                   partial.size,
                                   partial_box.x + 1,
                                   partial_box.y + 1);
                        if (execute_plan_step_by_step(partial)) {
                            set_box_pos_by_map_idx(selected.map_idx, partial_box);
                            player = partial_player;
                            capture_replay_frame();
                            print_grid();
                            action_taken = true;
                        }
                    }
                }
            }
        }

        if (!action_taken && bomb_count > 0 && !skip_bomb_interleave) {
            if (current_observation_pending ||
                (prefer_next_observation && !proven_preid_dependency)) {
                SDBG_LOG("[INTERLEAVE] reason=%s skip=bomb reason=next_observation_near\n",
                           reason ? reason : "unknown");
            } else {
                PreIdReachabilityReport physical_ready =
                    semantic_preid_evaluate_physical_reachability();
                if (physical_ready.perfect_matching) {
                    SDBG_LOG("[INTERLEAVE] reason=%s skip=bomb reason=physical_perfect phys_reach=%d\n",
                               reason ? reason : "unknown",
                               physical_ready.reachable_count);
                    skip_bomb_interleave = true;
                }
            }
        }

        if (!action_taken && bomb_count > 0 && !skip_bomb_interleave) {
            if (current_observation_pending ||
                (prefer_next_observation && !proven_preid_dependency)) {
                // Already logged above; keep observing before optional bomb work.
            } else {
                bool global_preid_action = false;
                bool saved_dependency_priority = s_preid_dependency_priority;
                s_preid_dependency_priority = proven_preid_dependency;
                bool preid_ok = semantic_preid_run_loop(&global_preid_action,
                                                        optional_bomb_distance_limit);
                s_preid_dependency_priority = saved_dependency_priority;
                if (!preid_ok) {
                    mapping_count = old_mapping_count;
                    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
                        mapping[i] = old_mapping[i];
                    }
                    return false;
                }
                if (global_preid_action) {
                    mapping_count = old_mapping_count;
                    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
                        mapping[i] = old_mapping[i];
                    }
                    return true;
                }
            }
        }

        SimpleVector<Task>* task_list = RT_NULL;
        if (!prefer_next_observation && !current_observation_pending &&
            !action_taken) {
            task_list = &ensure_tasks();
        }

        for (int i = 0; task_list && i < task_list->size && !action_taken; ++i) {
            Task t = (*task_list)[i];
            if (t.type != TaskType::TASK_BOMB) continue;
            if (skip_bomb_interleave) continue;
            if (current_observation_pending ||
                (prefer_next_observation && !proven_preid_dependency)) {
                continue;
            }
            int unlock_score = CLASSIC_INF_COST;
            if (!phase2_bomb_unlocks_pending(t.target, pending_tasks, &unlock_score)) {
                continue;
            }
            SDBG_LOG("[INTERLEAVE] reason=%s action=bomb wall0=(%d,%d) wall1=(%d,%d) priority=%d unlock=%d\n",
                       reason ? reason : "unknown",
                       t.target.x, t.target.y,
                       t.target.x + 1, t.target.y + 1,
                       t.priority,
                       unlock_score);
            if (execute_bomb_task(
                    t.target,
                    true,
                    RT_NULL,
                    false,
                    optional_bomb_distance_limit)) {
                capture_replay_frame();
                print_grid();
                action_taken = true;
            }
        }

        if (!action_taken && allow_box_push && !prefer_next_observation) {
            if (semantic_try_uncertain_box_prefix(reason,
                                                   next_observation_distance)) {
                action_taken = true;
            }
        }

        if (!action_taken && allow_box_push && has_unverified_object &&
            !prefer_next_observation) {
            Task selected;
            SubtaskResult selected_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            SimpleVector<Task>& box_tasks = ensure_tasks();
            if (select_phase2_box_task(pending_tasks, box_tasks, &selected, &selected_res)) {
                SimpleVector<Action> partial;
                point partial_box(-1, -1);
                point partial_player(-1, -1);
                if (truncate_to_first_push_segment(selected_res.path,
                                                   &partial,
                                                   &partial_box,
                                                   &partial_player)) {
                    int partial_distance = score_vehicle_grid_distance(partial);
                    if (semantic_try_enroute_observation_prefix(partial,
                                                                "box-enroute")) {
                        action_taken = true;
                    } else if (partial_distance > next_observation_distance) {
                        SDBG_LOG("[INTERLEAVE] reason=%s skip=box-prefix-longer-than-observation box=%c map=%d distance=%d obs_distance=%d\n",
                                   reason ? reason : "unknown",
                                   selected.id,
                                   selected.map_idx,
                                   partial_distance,
                                   next_observation_distance);
                    } else if (!semantic_box_prefix_preserves_known_reachability(
                                   pending_tasks,
                                   selected.map_idx,
                                   partial_box,
                                   partial_player)) {
                        SDBG_LOG("[INTERLEAVE] reason=%s skip=box-prefix-unsafe box=%c map=%d final=(%d,%d)\n",
                                   reason ? reason : "unknown",
                                   selected.id,
                                   selected.map_idx,
                                   partial_box.x + 1,
                                   partial_box.y + 1);
                    } else {
                        SDBG_LOG("[INTERLEAVE] reason=%s action=box box=%c map=%d partial_actions=%d target1=(%d,%d)\n",
                                   reason ? reason : "unknown",
                                   selected.id,
                                   selected.map_idx,
                                   partial.size,
                                   selected.target.x + 1,
                                   selected.target.y + 1);
                        if (execute_plan_step_by_step(partial)) {
                            set_box_pos_by_map_idx(selected.map_idx, partial_box);
                            int bi = get_box_index_by_map_idx(selected.map_idx);
                            if (bi >= 0 && bi < box_count &&
                                box_reached_completion_target(bi, partial_box)) {
                                deactivate_box_by_map_idx(selected.map_idx);
                            }
                            player = partial_player;
                            capture_replay_frame();
                            print_grid();
                            action_taken = true;
                        }
                    }
                }
            }
        }
    }

    if (action_taken) {
        rebuild_verified_semantic_mapping(false);
    } else {
        mapping_count = old_mapping_count;
        for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
            mapping[i] = old_mapping[i];
        }
    }
    return action_taken;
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

bool SemanticSolver::is_box_deadlocked_for_target(point box_pos, point target_pos) const {
    if (box_pos == target_pos) return false;

    bool wall_up = is_wall(box_pos.x - 1, box_pos.y);
    bool wall_down = is_wall(box_pos.x + 1, box_pos.y);
    bool wall_left = is_wall(box_pos.x, box_pos.y - 1);
    bool wall_right = is_wall(box_pos.x, box_pos.y + 1);

    int wall_count = (wall_up ? 1 : 0) + (wall_down ? 1 : 0)
                   + (wall_left ? 1 : 0) + (wall_right ? 1 : 0);

    if (wall_count <= 1) return false;

    // 3+ walls: box has 0-1 free neighbors. The only possible push
    // requires the player to stand at one of the 3 wall positions
    // ("push from behind"), which is impossible ???provable deadlock.
    if (wall_count >= 3) return true;

    // Exactly 2 walls. Distinguish opposite walls (moveable) from
    // adjacent walls (corner ???also a local deadlock because the
    // player must stand at a wall to push into either free cell).
    bool vert_pair = wall_up && wall_down;
    bool hori_pair = wall_left && wall_right;
    if (vert_pair || hori_pair) return false;

    // 2 adjacent walls.  The box CANNOT be pushed locally: the two
    // pushes into free cells require the player at wall positions.
    // However, we apply a target-aware filter: if the target lies in
    // the same quadrant as the free cells (away from both walls), the
    // box might still be reachable via external state changes (bomb,
    // another box moved first).  Only flag as deadlocked when the
    // target is behind both walls ???i.e. the corner direction itself.
    int dr = target_pos.x - box_pos.x;
    int dc = target_pos.y - box_pos.y;

    if (wall_up && wall_left) {
        return (dr <= 0 && dc <= 0);
    }
    if (wall_up && wall_right) {
        return (dr <= 0 && dc >= 0);
    }
    if (wall_down && wall_left) {
        return (dr >= 0 && dc <= 0);
    }
    // wall_down && wall_right
    return (dr >= 0 && dc >= 0);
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
                 int bm_idx = get_map_idx_for_box_index(i);
                 point mapped_target(-1, -1);
                 if (bm_idx >= 0) {
                     mapped_target = get_target_pos_by_map_idx(bm_idx);
                 }
                 if (mapped_target.x >= 0 &&
                     !box_reached_completion_target(i, buffer_pos)) {
                     point saved_box_pos = boxes[i].pos;
                     point saved_player = player;
                     boxes[i].pos = buffer_pos;
                     player = try_move.new_player_pos;
                     SubtaskResult after_buffer =
                         solve_subtask_by_pos(buffer_pos, mapped_target);
                     boxes[i].pos = saved_box_pos;
                     player = saved_player;
                     if (!after_buffer.success) {
                         PRINT_MSG("  Skipping unsafe buffer for Box %c at (%d,%d)\n",
                                   boxes[i].id, buffer_pos.x, buffer_pos.y);
                         continue;
                     }
                 }
                 PRINT_MSG("Buffer Move Found: Box %c to (%d,%d)\n", boxes[i].id, buffer_pos.x, buffer_pos.y);
                 
                 // Update Last Buffer State
                 last_buffer_id = boxes[i].id;
                 last_buffer_from = boxes[i].pos; // Where we are moving FROM
                 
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

bool SemanticSolver::select_bomb_route(point required_wall,
                                       bool allow_equivalent_blast,
                                       const int* bomb_order,
                                       int bomb_order_count,
                                       BombRouteObjective objective,
                                       BombRouteSelection* selected,
                                       const bool* dependency_before_solvable,
                                       const SimpleVector<point>* rejected_walls) {
    if (!selected) return false;
    *selected = BombRouteSelection();
    if (bomb_count <= 0 ||
        required_wall.x <= 0 || required_wall.x >= rows - 1 ||
        required_wall.y <= 0 || required_wall.y >= cols - 1 ||
        !is_wall(required_wall.x, required_wall.y)) {
        return false;
    }

    SimpleVector<int> bomb_indices;
    if (bomb_order && bomb_order_count > 0) {
        for (int i = 0; i < bomb_order_count; ++i) {
            int b = bomb_order[i];
            if (b < 0 || b >= bomb_count) continue;
            bool duplicate = false;
            for (int j = 0; j < bomb_indices.size; ++j) {
                if (bomb_indices[j] == b) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate) bomb_indices.push_back(b);
        }
    } else {
        uint32_t essential = compute_essential_bombs(-1);
        for (int b = 0; b < bomb_count; ++b) bomb_indices.push_back(b);
        for (int i = 0; i < bomb_indices.size - 1; ++i) {
            for (int j = i + 1; j < bomb_indices.size; ++j) {
                int bi = bomb_indices[i];
                int bj = bomb_indices[j];
                int ri = bombs[bi].x - required_wall.x;
                int ci = bombs[bi].y - required_wall.y;
                int rj = bombs[bj].x - required_wall.x;
                int cj = bombs[bj].y - required_wall.y;
                if (ri < 0) ri = -ri;
                if (ci < 0) ci = -ci;
                if (rj < 0) rj = -rj;
                if (cj < 0) cj = -cj;
                int di = ri + ci + ((ri > 0 && ci > 0) ? 1 : 0);
                int dj = rj + cj + ((rj > 0 && cj > 0) ? 1 : 0);
                if (essential & (1u << bi)) di += 1000;
                if (essential & (1u << bj)) dj += 1000;
                if (di > dj) {
                    int tmp = bomb_indices[i];
                    bomb_indices[i] = bomb_indices[j];
                    bomb_indices[j] = tmp;
                }
            }
        }
    }
    if (bomb_indices.empty()) return false;

    SimpleVector<point> required_removed;
    collect_blast_tiles(required_wall, &required_removed,
                        /*skip_player=*/true,
                        /*skip_boxes=*/true);
    SimpleVector<point> equivalent_walls;
    equivalent_walls.push_back(required_wall);
    for (int r = required_wall.x - BOMB_BLAST_RADIUS;
         allow_equivalent_blast &&
         r <= required_wall.x + BOMB_BLAST_RADIUS;
         ++r) {
        for (int c = required_wall.y - BOMB_BLAST_RADIUS;
             c <= required_wall.y + BOMB_BLAST_RADIUS;
             ++c) {
            if (r <= 0 || r >= rows - 1 ||
                c <= 0 || c >= cols - 1) {
                continue;
            }
            point wall(r, c);
            if (wall == required_wall || !is_wall(r, c)) continue;
            SimpleVector<point> removed;
            collect_blast_tiles(wall, &removed,
                                /*skip_player=*/true,
                                /*skip_boxes=*/true);
            bool covers_required = true;
            for (int ri = 0; ri < required_removed.size; ++ri) {
                bool found = false;
                for (int ai = 0; ai < removed.size; ++ai) {
                    if (removed[ai] == required_removed[ri]) {
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    covers_required = false;
                    break;
                }
            }
            if (covers_required) equivalent_walls.push_back(wall);
        }
    }

    for (int idx = 0; idx < bomb_indices.size; ++idx) {
        int b = bomb_indices[idx];
        for (int wi = 0; wi < equivalent_walls.size; ++wi) {
            point actual_wall = equivalent_walls[wi];
            if (rejected_walls &&
                semantic_preid_candidate_rejected(actual_wall,
                                                  *rejected_walls)) {
                continue;
            }
            SubtaskResult direct_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            bool direct_success =
                build_direct_bomb_push_plan(bombs[b], actual_wall, &direct_res);
            SubtaskResult vehicle_res = solve_subtask_by_pos(bombs[b], actual_wall);
            if (!direct_success && !vehicle_res.success) continue;

            bool used_direct = direct_success;
            SubtaskResult res = direct_success ? direct_res : vehicle_res;
            if (direct_success && vehicle_res.success) {
                int direct_distance = score_vehicle_grid_distance(direct_res.path);
                int direct_score = score_bomb_subtask_result(direct_res,
                                                             bombs[b],
                                                             actual_wall);
                int direct_cost = score_subtask_result(direct_res);
                int vehicle_distance = score_vehicle_grid_distance(vehicle_res.path);
                int vehicle_score = score_bomb_subtask_result(vehicle_res,
                                                              bombs[b],
                                                              actual_wall);
                int vehicle_cost = score_subtask_result(vehicle_res);
                if (route_distance_better(vehicle_distance,
                                          vehicle_score,
                                          vehicle_cost,
                                          1,
                                          direct_distance,
                                          direct_score,
                                          direct_cost,
                                          0)) {
                    res = vehicle_res;
                    used_direct = false;
                }
            }

            int route_score = score_bomb_subtask_result(res,
                                                        bombs[b],
                                                        actual_wall);
            int route_cost = score_subtask_result(res);
            int route_distance = score_vehicle_grid_distance(res.path);
            int route_order = idx * equivalent_walls.size + wi;
            int dependency_gain = 0;
            if (objective == BombRouteObjective::DEPENDENCY_FIRST &&
                dependency_before_solvable) {
                SimpleVector<point> removed;
                collect_blast_tiles(actual_wall, &removed,
                                    /*skip_player=*/true,
                                    /*skip_boxes=*/true);
                point saved_player = player;
                point saved_bombs[MAX_BOXES];
                int saved_bomb_count = bomb_count;
                for (int sb = 0; sb < saved_bomb_count; ++sb) {
                    saved_bombs[sb] = bombs[sb];
                }

                apply_blast_to_grid(grid, rows, cols, removed);
                if (b < bomb_count - 1) bombs[b] = bombs[bomb_count - 1];
                --bomb_count;
                player = res.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
                s_cached_goal_target = {-1, -1};
#endif
                for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
                    if (dependency_before_solvable[m]) continue;
                    int bi = get_box_index_by_map_idx(m);
                    point bp = get_box_pos_by_map_idx(m);
                    if (bi < 0 || bi >= box_count || !boxes[bi].active ||
                        box_reached_completion_target(bi, bp)) {
                        continue;
                    }
                    if (solve_subtask(mapping[m].box, m).success) {
                        ++dependency_gain;
                    }
                }

                player = saved_player;
                bomb_count = saved_bomb_count;
                for (int sb = 0; sb < saved_bomb_count; ++sb) {
                    bombs[sb] = saved_bombs[sb];
                }
                for (int ri = 0; ri < removed.size; ++ri) {
                    grid[removed[ri].x][removed[ri].y] = '#';
                }
#ifdef CLASSIC_BFS_CACHE
                s_cached_goal_target = {-1, -1};
#endif
            }
            bool better = !selected->found;
            if (selected->found) {
                if (objective == BombRouteObjective::DEPENDENCY_FIRST) {
                    better = dependency_gain > selected->dependency_gain ||
                             (dependency_gain == selected->dependency_gain &&
                              route_distance_better(
                                  route_distance,
                                  route_score,
                                  route_cost,
                                  route_order,
                                  selected->route_distance,
                                  selected->route_score,
                                  selected->route_cost,
                                  selected->route_order));
                } else {
                    better = route_distance_better(
                        route_distance,
                        route_score,
                        route_cost,
                        route_order,
                        selected->route_distance,
                        selected->route_score,
                        selected->route_cost,
                        selected->route_order);
                }
            }
            if (!better) continue;

            selected->found = true;
            selected->bomb_index = b;
            selected->bomb_start = bombs[b];
            selected->player_start = player;
            selected->required_wall = required_wall;
            selected->actual_wall = actual_wall;
            selected->route_score = route_score;
            selected->route_cost = route_cost;
            selected->route_distance = route_distance;
            selected->route_order = route_order;
            selected->dependency_gain = dependency_gain;
            selected->used_direct_route = used_direct;
            selected->result = res;
        }
    }
    return selected->found;
}

bool SemanticSolver::select_distance_first_bomb_route(
    point required_wall,
    bool allow_equivalent_blast,
    BombRouteSelection* selected) {
    return select_bomb_route(required_wall,
                             allow_equivalent_blast,
                             RT_NULL,
                             0,
                             BombRouteObjective::DISTANCE_FIRST,
                             selected);
}

bool SemanticSolver::execute_bomb_task(point target_wall_in,
                                       bool allow_observation_prefix,
                                       bool* interrupted_for_observation,
                                       bool allow_equivalent_blast,
                                       int max_vehicle_distance) {
    if (interrupted_for_observation) *interrupted_for_observation = false;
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
    BombRouteSelection route;
    if (!select_distance_first_bomb_route(target_wall,
                                          allow_equivalent_blast,
                                          &route)) {
        return false;
    }
    if (route.route_distance >= max_vehicle_distance) {
        return false;
    }
    return execute_bomb_route(route,
                              allow_observation_prefix,
                              interrupted_for_observation);
}

bool SemanticSolver::execute_bomb_route(const BombRouteSelection& route,
                                        bool allow_observation_prefix,
                                        bool* interrupted_for_observation) {
    if (interrupted_for_observation) *interrupted_for_observation = false;
    if (!route.found || bomb_count <= 0 || player != route.player_start ||
        route.actual_wall.x <= 0 || route.actual_wall.x >= rows - 1 ||
        route.actual_wall.y <= 0 || route.actual_wall.y >= cols - 1 ||
        !is_wall(route.actual_wall.x, route.actual_wall.y) ||
        !route.result.success || route.result.path.empty()) {
        return false;
    }
    int current_bomb_index = -1;
    if (route.bomb_index >= 0 && route.bomb_index < bomb_count &&
        bombs[route.bomb_index] == route.bomb_start) {
        current_bomb_index = route.bomb_index;
    } else {
        for (int b = 0; b < bomb_count; ++b) {
            if (bombs[b] == route.bomb_start) {
                current_bomb_index = b;
                break;
            }
        }
    }
    const Action& final_action = route.result.path[route.result.path.size - 1];
    if (current_bomb_index < 0 ||
        final_action.type != ActionType::EXPLODE ||
        final_action.pos != route.actual_wall) {
        return false;
    }

    point target_wall = route.actual_wall;
    int best_bomb = current_bomb_index;
    int best_score = route.route_score;
    int best_cost = route.route_cost;
    const SubtaskResult& best_res = route.result;
    if (debug_stats && route.used_direct_route) {
        SDBG_LOG("[BOMBEXEC] direct-route bomb=%d from=(%d,%d) wall0=(%d,%d) cost=%d\n",
                 best_bomb,
                 route.bomb_start.x,
                 route.bomb_start.y,
                 target_wall.x,
                 target_wall.y,
                 best_cost);
    }
    PRINT_MSG("Bomb Push Plan Found! bomb=%d wall=(%d,%d) score=%d cost=%d\n",
              best_bomb, target_wall.x, target_wall.y, best_score, best_cost);

    auto try_pre_push_observations = [&]() -> bool {
        if (!allow_observation_prefix || game_mode == GAME_MODE_CLASSIC) return false;

        int first_push_index = best_res.path.size;
        for (int ai = 0; ai < best_res.path.size; ++ai) {
            if (best_res.path[ai].type == ActionType::PUSH ||
                best_res.path[ai].type == ActionType::EXPLODE) {
                first_push_index = ai;
                break;
            }
        }

        int executed_through = -1;
        bool observed_any = false;
        int max_observations = box_count + target_count;

        for (int round = 0; round < max_observations; ++round) {
            point sim_player = player;
            int observe_action_index = executed_through;
            bool observe_is_box = false;
            int observe_index = -1;
            point observe_pos(-1, -1);

            auto consider_position = [&](int action_index) -> bool {
                int best_box = -1;
                for (int b = 0; b < box_count; ++b) {
                    if (!boxes[b].active || boxes[b].verified) continue;
                    if (heuristic(sim_player, boxes[b].pos) != 1) continue;
                    if (best_box < 0 ||
                        point_row_major_less(boxes[b].pos, boxes[best_box].pos)) {
                        best_box = b;
                    }
                }
                if (best_box >= 0) {
                    observe_action_index = action_index;
                    observe_is_box = true;
                    observe_index = best_box;
                    observe_pos = sim_player;
                    return true;
                }

                int best_target = -1;
                for (int t = 0; t < target_count; ++t) {
                    if (targets[t].consumed || targets[t].verified) continue;
                    if (heuristic(sim_player, targets[t].pos) != 1) continue;
                    if (best_target < 0 ||
                        point_row_major_less(targets[t].pos, targets[best_target].pos)) {
                        best_target = t;
                    }
                }
                if (best_target >= 0) {
                    observe_action_index = action_index;
                    observe_is_box = false;
                    observe_index = best_target;
                    observe_pos = sim_player;
                    return true;
                }
                return false;
            };

            // Use the earliest observation checkpoint from the current route.
            // The observation changes semantic state, so the remaining route
            // must be discarded and selected again by the outer planner.
            bool found = !observed_any && consider_position(executed_through);
            for (int ai = executed_through + 1;
                 !found && ai < first_push_index;
                 ++ai) {
                const Action& action = best_res.path[ai];
                if (action.type == ActionType::MOVE) {
                    sim_player = action.pos;
                }
                found = consider_position(ai);
            }
            if (!found || observe_index < 0) break;

            SimpleVector<Action> prefix(0);
            for (int i = executed_through + 1;
                 i <= observe_action_index && i < best_res.path.size;
                 ++i) {
                prefix.push_back(best_res.path[i]);
            }
            point object_pos = observe_is_box
                             ? boxes[observe_index].pos
                             : targets[observe_index].pos;
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
            bool observe_turn_prepared = false;
            if (!prefix.empty() &&
                !execute_plan_step_by_step(prefix, 0.0f, 0.0f,
                                           &object_pos,
                                           &observe_turn_prepared)) {
#else
            if (!prefix.empty() && !execute_plan_step_by_step(prefix)) {
#endif
                return false;
            }
            player = observe_pos;
            executed_through = observe_action_index;
            observed_any = true;

            if (!semantic_observation_pose_is_valid(observe_pos, object_pos)) {
                SDBG_LOG("[ROLL-OBS] reject invalid pose type=%s idx=%d player=(%d,%d) observe=(%d,%d) object=(%d,%d)\n",
                         observe_is_box ? "box" : "target",
                         observe_index,
                         player.x + 1, player.y + 1,
                         observe_pos.x + 1, observe_pos.y + 1,
                         object_pos.x + 1, object_pos.y + 1);
                return false;
            }
            bool timeout = false;
            bool switch_timeout = false;
            char observed_id = 0;
            if (dry_run) {
                observed_id = observe_is_box
                            ? boxes[observe_index].id
                            : targets[observe_index].id;
            } else {
                observation_request_model_if_needed(observe_is_box,
                                                    object_pos,
                                                    observe_pos);
                if (!execute_observation_turn(object_pos,
                                              "bomb pre-push observation turn complete"
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                                              , observe_turn_prepared
#endif
                                              )) {
                    return false;
                }
                rt_snprintf(last_action_status, sizeof(last_action_status),
                            "bomb pre-push model");
                if (!observation_wait_model_ready(observe_is_box, 3000u)) {
                    switch_timeout = true;
                }
                if (!switch_timeout) {
                    waiting_for_id = true;
                    incoming_id = 0;
                    rt_snprintf(last_action_status, sizeof(last_action_status),
                                "bomb pre-push ID");
                    if (observe_is_box) {
                        openmv_request_object_identification();
                    } else {
                        openmv_request_digit_identification();
                    }
                    uint32_t req_start = rt_tick_get();
                    while (waiting_for_id) {
                        rt_thread_mdelay(100);
                        if (!g_demo_enabled) {
                            if (observe_is_box) {
                                openmv_cancel_object_identification_request();
                            } else {
                                openmv_cancel_digit_identification_request();
                            }
                            return false;
                        }
                        if (rt_tick_get() - req_start > 10000) {
                            timeout = true;
                            if (observe_is_box) {
                                openmv_cancel_object_identification_request();
                            } else {
                                openmv_cancel_digit_identification_request();
                            }
                            break;
                        }
                    }
                    observed_id = incoming_id;
                }
            }

            bool valid_id = observe_is_box
                          ? (observed_id >= 'A' && observed_id <= 'J')
                          : (observed_id >= '0' && observed_id <= '9');
            if (switch_timeout || timeout || !valid_id) {
                mark_semantic_observation_failure(observe_is_box, observe_index);
                SDBG_LOG("[ROLL-OBS] reason=bomb-prepush failed type=%s idx=%d switch_timeout=%d timeout=%d id=%c\n",
                         observe_is_box ? "box" : "target",
                         observe_index,
                         switch_timeout ? 1 : 0,
                         timeout ? 1 : 0,
                         (observed_id >= 32 && observed_id < 127) ? observed_id : '?');
            } else {
                if (!mark_semantic_observation_success(observe_is_box,
                                                       observe_index,
                                                       observed_id,
                                                       observe_pos)) {
                    return false;
                }
                SDBG_LOG("[ROLL-OBS] reason=bomb-prepush accepted type=%s id=%c idx=%d observe=(%d,%d) prefix_actions=%d\n",
                         observe_is_box ? "box" : "target",
                         observed_id,
                         observe_index,
                         observe_pos.x + 1,
                         observe_pos.y + 1,
                         prefix.size);
            }
            capture_replay_frame();
            print_grid();
            if (interrupted_for_observation) *interrupted_for_observation = true;
            return true;
        }

        return false;
    };

    if (try_pre_push_observations()) {
        return true;
    }

    if (allow_observation_prefix &&
        semantic_try_enroute_observation_prefix(best_res.path, "bomb-enroute")) {
        if (interrupted_for_observation) *interrupted_for_observation = true;
        return true;
    }

    if (!execute_plan_step_by_step(best_res.path)) {
        return false;
    }

    player = best_res.new_player_pos;
    return true;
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

    int before_success = 0;
    int before_best_cost = CLASSIC_INF_COST;
    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;

        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;

        SubtaskResult before = solve_phase2_box_route(mapping[m].box, m);
        if (!before.success) continue;

        ++before_success;
        int cost = score_vehicle_grid_distance(before.path);
        if (cost < before_best_cost) {
            before_best_cost = cost;
        }
    }

    // 2026-06-14 [bomb-radius] ???collect_blast_tiles / apply_blast_to_grid
    SimpleVector<point> removed;
    collect_blast_tiles(target_wall, &removed, /*skip_player=*/true, /*skip_boxes=*/true);
    apply_blast_to_grid(grid, rows, cols, removed);

    if (removed.empty()) {
        return false;
    }

    bool unlocks = false;
    int after_success = 0;
    int best_cost = CLASSIC_INF_COST;
    int best_map = -1;

    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;

        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;

        SubtaskResult res = solve_phase2_box_route(mapping[m].box, m);
        if (!res.success) continue;

        ++after_success;
        int cost = score_vehicle_grid_distance(res.path);
        if (cost < best_cost) {
            best_cost = cost;
            best_map = m;
        }
        unlocks = true;
    }

    for (int i = 0; i < removed.size; ++i) {
        grid[removed[i].x][removed[i].y] = '#';
    }

    if (!unlocks) {
        return false;
    }
    if (after_success <= before_success) {
        if (debug_stats) {
            SDBG_LOG("[BOMBUNLOCK] skip wall0=(%d,%d) reason=no_new_pending before=%d after=%d best_before=%d best_after=%d\n",
                       target_wall.x,
                       target_wall.y,
                       before_success,
                       after_success,
                       before_best_cost,
                       best_cost);
        }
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

bool SemanticSolver::semantic_preid_augment_match(
    int box_slot,
    const PreIdReachabilityReport& report,
    int seen_targets[MAX_TARGETS],
    int match_target_to_box_slot[MAX_TARGETS]) const {
    if (box_slot < 0 || box_slot >= report.active_box_count) return false;

    for (int target_slot = 0; target_slot < report.target_count; ++target_slot) {
        if (!report.can_reach[box_slot][target_slot] || seen_targets[target_slot]) {
            continue;
        }
        seen_targets[target_slot] = 1;
        int matched_box = match_target_to_box_slot[target_slot];
        if (matched_box < 0 ||
            semantic_preid_augment_match(matched_box, report,
                                         seen_targets,
                                         match_target_to_box_slot)) {
            match_target_to_box_slot[target_slot] = box_slot;
            return true;
        }
    }
    return false;
}

SemanticSolver::PreIdReachabilityReport
SemanticSolver::semantic_preid_evaluate_reachability() {
    struct GraphReachMemoEntry {
        bool valid;
        uint32_t hash;
        int box_count;
        point box_pos[MAX_BOXES];
        bool box_active[MAX_BOXES];
        int target_count;
        point target_pos[MAX_TARGETS];
        PreIdReachabilityReport report;

        GraphReachMemoEntry()
            : valid(false),
              hash(0),
              box_count(0),
              target_count(0) {
            for (int i = 0; i < MAX_BOXES; ++i) {
                box_pos[i] = point(-1, -1);
                box_active[i] = false;
            }
            for (int i = 0; i < MAX_TARGETS; ++i) {
                target_pos[i] = point(-1, -1);
            }
            memset(&report, 0, sizeof(report));
        }
    };

    // Large solver caches live in cached OCRAM so DTCM remains available to the
    // RT-Thread system heap and its main/FinSH thread stack allocations.
    AT_OCRAM_SECTION(static GraphReachMemoEntry s_graph_reach_memo[64]);
    static int s_graph_reach_memo_next = 0;

    uint32_t reach_hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) {
        reach_hash ^= v;
        reach_hash *= 16777619u;
    };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)(uint8_t)p.x);
        mix_u32((uint32_t)(uint8_t)p.y);
    };
    mix_u32((uint32_t)rows);
    mix_u32((uint32_t)cols);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_u32((uint32_t)(uint8_t)grid[r][c]);
        }
    }
    mix_u32((uint32_t)box_count);
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        mix_u32(boxes[b].active ? 1u : 0u);
        mix_point(boxes[b].pos);
    }
    mix_u32((uint32_t)target_count);
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        mix_point(targets[t].pos);
    }

    auto graph_reach_memo_matches = [&](const GraphReachMemoEntry& e) -> bool {
        if (!e.valid || e.hash != reach_hash) return false;
        if (e.box_count != box_count || e.target_count != target_count) {
            return false;
        }
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            if (e.box_active[b] != boxes[b].active ||
                !(e.box_pos[b] == boxes[b].pos)) {
                return false;
            }
        }
        for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
            if (!(e.target_pos[t] == targets[t].pos)) return false;
        }
        return true;
    };

    for (int ci = 0;
         ci < (int)(sizeof(s_graph_reach_memo) / sizeof(s_graph_reach_memo[0]));
         ++ci) {
        const GraphReachMemoEntry& e = s_graph_reach_memo[ci];
        if (graph_reach_memo_matches(e)) {
            return e.report;
        }
    }

    PreIdReachabilityReport report;
    memset(&report, 0, sizeof(report));
    report.perfect_matching = false;
    report.target_count = target_count < MAX_TARGETS ? target_count : MAX_TARGETS;
    for (int i = 0; i < MAX_TARGETS; ++i) {
        report.match_target_to_box_slot[i] = -1;
    }

    auto store_graph_reach_memo = [&]() {
        GraphReachMemoEntry& e =
            s_graph_reach_memo[s_graph_reach_memo_next];
        s_graph_reach_memo_next =
            (s_graph_reach_memo_next + 1) %
            (int)(sizeof(s_graph_reach_memo) / sizeof(s_graph_reach_memo[0]));
        e.valid = true;
        e.hash = reach_hash;
        e.box_count = box_count;
        e.target_count = target_count;
        for (int i = 0; i < MAX_BOXES; ++i) {
            e.box_pos[i] = (i < box_count) ? boxes[i].pos : point(-1, -1);
            e.box_active[i] = (i < box_count) ? boxes[i].active : false;
        }
        for (int i = 0; i < MAX_TARGETS; ++i) {
            e.target_pos[i] = (i < target_count) ? targets[i].pos : point(-1, -1);
        }
        e.report = report;
    };

    for (int b = 0; b < box_count && report.active_box_count < MAX_BOXES; ++b) {
        if (!boxes[b].active) continue;
        report.active_box_indices[report.active_box_count++] = b;
    }

    if (report.active_box_count == 0) {
        report.perfect_matching = true;
        store_graph_reach_memo();
        return report;
    }
    if (report.active_box_count != report.target_count) {
        store_graph_reach_memo();
        return report;
    }

    DecisionGraph* graph =
        (DecisionGraph*)solver_malloc(sizeof(DecisionGraph));
    if (!graph) {
        return report;
    }
    if (!decision_build_graph(graph)) {
        solver_free(graph);
        return report;
    }

    for (int box_slot = 0; box_slot < report.active_box_count; ++box_slot) {
        int bi = report.active_box_indices[box_slot];
        int box_node = decision_node_for_cell(*graph, boxes[bi].pos);
        if (box_node < 0) continue;

        int reachable_nodes[DECISION_MAX_REACH_NODES];
        int reachable_count = 0;
        decision_collect_reachable(*graph,
                                   box_node,
                                   true,
                                   reachable_nodes,
                                   &reachable_count,
                                   DECISION_MAX_REACH_NODES);

        for (int target_slot = 0; target_slot < report.target_count; ++target_slot) {
            int target_node = decision_node_for_cell(*graph,
                                                     targets[target_slot].pos);
            if (target_node < 0) continue;
            for (int ri = 0; ri < reachable_count; ++ri) {
                if (reachable_nodes[ri] == target_node) {
                    report.can_reach[box_slot][target_slot] = 1;
                    ++report.reachable_count;
                    break;
                }
            }
        }
    }

    for (int box_slot = 0; box_slot < report.active_box_count; ++box_slot) {
        int seen_targets[MAX_TARGETS] = {0};
        if (semantic_preid_augment_match(box_slot, report,
                                         seen_targets,
                                         report.match_target_to_box_slot)) {
            ++report.matched_count;
        }
    }
    report.perfect_matching = (report.matched_count == report.active_box_count);
    solver_free(graph);
    store_graph_reach_memo();
    return report;
}

SemanticSolver::PreIdReachabilityReport
SemanticSolver::semantic_preid_evaluate_physical_reachability() {
    struct PhysicalReachMemoEntry {
        bool valid;
        uint32_t hash;
        point player_pos;
        int box_count;
        point box_pos[MAX_BOXES];
        bool box_active[MAX_BOXES];
        int bomb_count;
        point bomb_pos[MAX_BOXES];
        int target_count;
        point target_pos[MAX_TARGETS];
        PreIdReachabilityReport report;

        PhysicalReachMemoEntry()
            : valid(false),
              hash(0),
              player_pos(-1, -1),
              box_count(0),
              bomb_count(0),
              target_count(0) {
            for (int i = 0; i < MAX_BOXES; ++i) {
                box_pos[i] = point(-1, -1);
                box_active[i] = false;
                bomb_pos[i] = point(-1, -1);
            }
            for (int i = 0; i < MAX_TARGETS; ++i) {
                target_pos[i] = point(-1, -1);
            }
            memset(&report, 0, sizeof(report));
        }
    };

    AT_OCRAM_SECTION(static PhysicalReachMemoEntry s_physical_reach_memo[64]);
    static int s_physical_reach_memo_next = 0;

    uint32_t reach_hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) {
        reach_hash ^= v;
        reach_hash *= 16777619u;
    };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)(uint8_t)p.x);
        mix_u32((uint32_t)(uint8_t)p.y);
    };
    mix_u32((uint32_t)rows);
    mix_u32((uint32_t)cols);
    mix_point(player);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_u32((uint32_t)(uint8_t)grid[r][c]);
        }
    }
    mix_u32((uint32_t)box_count);
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        mix_u32((uint32_t)(uint8_t)boxes[b].id);
        mix_u32(boxes[b].active ? 1u : 0u);
        mix_point(boxes[b].pos);
    }
    mix_u32((uint32_t)bomb_count);
    for (int b = 0; b < bomb_count && b < MAX_BOXES; ++b) {
        mix_point(bombs[b]);
    }
    mix_u32((uint32_t)target_count);
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        mix_point(targets[t].pos);
    }

    auto reach_memo_matches = [&](const PhysicalReachMemoEntry& e) -> bool {
        if (!e.valid || e.hash != reach_hash) return false;
        if (!(e.player_pos == player) ||
            e.box_count != box_count ||
            e.bomb_count != bomb_count ||
            e.target_count != target_count) {
            return false;
        }
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            if (e.box_active[b] != boxes[b].active ||
                !(e.box_pos[b] == boxes[b].pos)) {
                return false;
            }
        }
        for (int b = 0; b < bomb_count && b < MAX_BOXES; ++b) {
            if (!(e.bomb_pos[b] == bombs[b])) return false;
        }
        for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
            if (!(e.target_pos[t] == targets[t].pos)) return false;
        }
        return true;
    };

    for (int ci = 0;
         ci < (int)(sizeof(s_physical_reach_memo) / sizeof(s_physical_reach_memo[0]));
         ++ci) {
        const PhysicalReachMemoEntry& e = s_physical_reach_memo[ci];
        if (reach_memo_matches(e)) {
            return e.report;
        }
    }

    PreIdReachabilityReport report;
    memset(&report, 0, sizeof(report));
    report.perfect_matching = false;
    report.target_count = target_count < MAX_TARGETS ? target_count : MAX_TARGETS;
    for (int i = 0; i < MAX_TARGETS; ++i) {
        report.match_target_to_box_slot[i] = -1;
    }

    auto store_reach_memo = [&]() {
        PhysicalReachMemoEntry& e =
            s_physical_reach_memo[s_physical_reach_memo_next];
        s_physical_reach_memo_next =
            (s_physical_reach_memo_next + 1) %
            (int)(sizeof(s_physical_reach_memo) / sizeof(s_physical_reach_memo[0]));
        e.valid = true;
        e.hash = reach_hash;
        e.player_pos = player;
        e.box_count = box_count;
        e.bomb_count = bomb_count;
        e.target_count = target_count;
        for (int i = 0; i < MAX_BOXES; ++i) {
            e.box_pos[i] = (i < box_count) ? boxes[i].pos : point(-1, -1);
            e.box_active[i] = (i < box_count) ? boxes[i].active : false;
            e.bomb_pos[i] = (i < bomb_count) ? bombs[i] : point(-1, -1);
        }
        for (int i = 0; i < MAX_TARGETS; ++i) {
            e.target_pos[i] = (i < target_count) ? targets[i].pos : point(-1, -1);
        }
        e.report = report;
    };

    for (int b = 0; b < box_count && report.active_box_count < MAX_BOXES; ++b) {
        if (!boxes[b].active) continue;
        report.active_box_indices[report.active_box_count++] = b;
    }

    if (report.active_box_count == 0) {
        report.perfect_matching = true;
        store_reach_memo();
        return report;
    }
    if (report.active_box_count != report.target_count) {
        store_reach_memo();
        return report;
    }

    for (int bs = 0; bs < report.active_box_count; ++bs) {
        int bi = report.active_box_indices[bs];
        if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
        for (int ts = 0; ts < report.target_count; ++ts) {
            SubtaskResult res =
                solve_subtask_by_pos(boxes[bi].pos, targets[ts].pos);
            if (!res.success) continue;
            report.can_reach[bs][ts] = 1;
            ++report.reachable_count;
        }
    }

    for (int bs = 0; bs < report.active_box_count; ++bs) {
        int seen_targets[MAX_TARGETS] = {0};
        if (semantic_preid_augment_match(bs,
                                         report,
                                         seen_targets,
                                         report.match_target_to_box_slot)) {
            ++report.matched_count;
        }
    }
    report.perfect_matching = (report.matched_count == report.active_box_count);
    store_reach_memo();
    return report;
}

void SemanticSolver::semantic_preid_log_report(
    const PreIdReachabilityReport& report,
    const char* tag) {
    solver_log("PreID %s: unknown-match=%d/%d reach=%d perfect=%d bombs=%d",
               tag ? tag : "state",
               report.matched_count,
               report.active_box_count,
               report.reachable_count,
               report.perfect_matching ? 1 : 0,
               bomb_count);
    if (debug_stats) {
        SDBG_LOG("[PREID] %s match=%d/%d reach=%d perfect=%d bombs=%d\n",
                   tag ? tag : "state",
                   report.matched_count,
                   report.active_box_count,
                   report.reachable_count,
                   report.perfect_matching ? 1 : 0,
                   bomb_count);
    }
}

bool SemanticSolver::semantic_preid_candidate_rejected(
    point wall,
    const SimpleVector<point>& rejected) const {
    for (int i = 0; i < rejected.size; ++i) {
        if (rejected[i] == wall) return true;
    }
    return false;
}

uint32_t SemanticSolver::decision_compute_cache_hash() const {
    uint32_t h = 2166136261u;
    auto mix = [&](uint32_t v) {
        h ^= v;
        h *= 16777619u;
    };
    mix((uint32_t)rows);
    mix((uint32_t)cols);
    mix((uint32_t)BOMB_BLAST_RADIUS);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix((uint32_t)(unsigned char)grid[r][c]);
        }
    }
    return h;
}

void SemanticSolver::decision_invalidate_cache() const {
    decision_cache_valid = false;
    decision_cache_hash = 0;
    decision_cache_layout_epoch = 0;
}

bool SemanticSolver::decision_ensure_cache(DecisionGraph** graph,
                                           DecisionBombTable** table,
                                           bool allow_stale) const {
    if (graph) *graph = RT_NULL;
    if (table) *table = RT_NULL;
    if (!grid || rows <= 0 || cols <= 0) return false;

    const uint32_t layout_epoch =
        solver_cache_sync_layout(rows, cols, grid);
    uint32_t hash = decision_compute_cache_hash();
    if (decision_cache_valid &&
        decision_graph_cache &&
        decision_bomb_table_cache &&
        (allow_stale || (decision_cache_hash == hash &&
                         decision_cache_layout_epoch == layout_epoch))) {
        if (graph) *graph = decision_graph_cache;
        if (table) *table = decision_bomb_table_cache;
        return true;
    }

    if (!decision_graph_cache) {
        decision_graph_cache = (DecisionGraph*)solver_malloc(sizeof(DecisionGraph));
    }
    if (!decision_bomb_table_cache) {
        decision_bomb_table_cache = (DecisionBombTable*)solver_malloc(sizeof(DecisionBombTable));
    }
    if (!decision_graph_cache || !decision_bomb_table_cache) {
        decision_cache_valid = false;
        return false;
    }
    if (!decision_build_graph(decision_graph_cache) ||
        !decision_build_bomb_table(*decision_graph_cache, decision_bomb_table_cache)) {
        decision_cache_valid = false;
        return false;
    }

    decision_cache_hash = hash;
    decision_cache_layout_epoch = layout_epoch;
    decision_cache_valid = true;
    if (graph) *graph = decision_graph_cache;
    if (table) *table = decision_bomb_table_cache;
    return true;
}

bool SemanticSolver::decision_grid_is_wall(int r, int c,
                                           const point* removed,
                                           int removed_count) const {
    if (r < 0 || r >= rows || c < 0 || c >= cols) return true;
    for (int i = 0; i < removed_count; ++i) {
        if (removed[i].x == r && removed[i].y == c) return false;
    }
    return is_wall(r, c);
}

uint8_t SemanticSolver::decision_classify_cell(int r, int c,
                                               const point* removed,
                                               int removed_count) const {
    if (decision_grid_is_wall(r, c, removed, removed_count)) {
        return DECISION_CELL_WALL;
    }
    bool wall_up = decision_grid_is_wall(r - 1, c, removed, removed_count);
    bool wall_down = decision_grid_is_wall(r + 1, c, removed, removed_count);
    bool wall_left = decision_grid_is_wall(r, c - 1, removed, removed_count);
    bool wall_right = decision_grid_is_wall(r, c + 1, removed, removed_count);
    bool up_down = wall_up || wall_down;
    bool left_right = wall_left || wall_right;
    if (up_down && left_right) return DECISION_CELL_TRAP;
    if (up_down) return DECISION_CELL_HORIZ;
    if (left_right) return DECISION_CELL_VERT;
    return DECISION_CELL_FREE;
}

bool SemanticSolver::decision_merge_allowed(uint8_t type, int dr, int dc) const {
    if (type == DECISION_CELL_FREE) return true;
    if (type == DECISION_CELL_HORIZ) return (dr == 0 && dc != 0);
    if (type == DECISION_CELL_VERT) return (dr != 0 && dc == 0);
    return false;
}

bool SemanticSolver::decision_push_allowed(uint8_t type, int dr, int dc) const {
    if (type == DECISION_CELL_WALL) return false;
    if (type == DECISION_CELL_HORIZ) return (dr == 0 && dc != 0);
    if (type == DECISION_CELL_VERT) return (dr != 0 && dc == 0);
    return true;
}

int SemanticSolver::decision_node_index(const DecisionGraph& graph, int node_id) const {
    if (node_id >= 0) {
        int r = node_id / SOLVER_REPLAY_MAX_COLS;
        int c = node_id % SOLVER_REPLAY_MAX_COLS;
        if (r >= 0 && r < SOLVER_REPLAY_MAX_ROWS &&
            c >= 0 && c < SOLVER_REPLAY_MAX_COLS) {
            int idx = graph.node_index_by_cell[r][c];
            if (idx >= 0 && idx < graph.node_count &&
                graph.nodes[idx].valid &&
                graph.nodes[idx].id == node_id) {
                return idx;
            }
        }
    }
    for (int i = 0; i < graph.node_count; ++i) {
        if (graph.nodes[i].valid && graph.nodes[i].id == node_id) return i;
    }
    return -1;
}

int SemanticSolver::decision_node_for_cell(const DecisionGraph& graph, point p) const {
    if (p.x < 0 || p.x >= rows || p.x >= SOLVER_REPLAY_MAX_ROWS ||
        p.y < 0 || p.y >= cols || p.y >= SOLVER_REPLAY_MAX_COLS) {
        return -1;
    }
    return graph.cell_node[p.x][p.y];
}

bool SemanticSolver::decision_graph_has_edge(const DecisionGraph& graph,
                                             int from,
                                             int to) const {
    int idx = decision_node_index(graph, from);
    if (idx < 0) return false;
    for (int i = 0; i < graph.nodes[idx].out_count; ++i) {
        if (graph.nodes[idx].out_edges[i] == to) return true;
    }
    return false;
}

void SemanticSolver::decision_add_graph_edge(DecisionGraph* graph,
                                             int from,
                                             int to) const {
    if (!graph || from < 0 || to < 0 || from == to) return;
    int from_idx = decision_node_index(*graph, from);
    int to_idx = decision_node_index(*graph, to);
    if (from_idx < 0 || to_idx < 0) return;
    for (int i = 0; i < graph->nodes[from_idx].out_count; ++i) {
        if (graph->nodes[from_idx].out_edges[i] == to) return;
    }
    if (graph->nodes[from_idx].out_count < DECISION_MAX_NODE_EDGES) {
        graph->nodes[from_idx].out_edges[graph->nodes[from_idx].out_count++] = to;
    }
    for (int i = 0; i < graph->nodes[to_idx].in_count; ++i) {
        if (graph->nodes[to_idx].in_edges[i] == from) return;
    }
    if (graph->nodes[to_idx].in_count < DECISION_MAX_NODE_EDGES) {
        graph->nodes[to_idx].in_edges[graph->nodes[to_idx].in_count++] = from;
    }
}

bool SemanticSolver::decision_build_graph(DecisionGraph* graph) const {
    if (!graph || rows > SOLVER_REPLAY_MAX_ROWS || cols > SOLVER_REPLAY_MAX_COLS) {
        return false;
    }
    memset(graph, 0, sizeof(*graph));
    for (int r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c) {
            graph->cell_node[r][c] = -1;
            graph->node_index_by_cell[r][c] = -1;
            graph->cell_type[r][c] = DECISION_CELL_WALL;
        }
    }

    const int dr4[4] = {-1, 1, 0, 0};
    const int dc4[4] = {0, 0, -1, 1};
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            graph->cell_type[r][c] = decision_classify_cell(r, c, RT_NULL, 0);
        }
    }

    point queue[SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS];
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            uint8_t type = graph->cell_type[r][c];
            if (type == DECISION_CELL_WALL || graph->cell_node[r][c] >= 0) continue;
            if (graph->node_count >= DECISION_MAX_NODES) return false;
            int node_id = r * SOLVER_REPLAY_MAX_COLS + c;
            int node_idx = graph->node_count++;
            graph->node_ids[node_idx] = node_id;
            graph->nodes[node_idx].valid = true;
            graph->nodes[node_idx].id = node_id;
            graph->nodes[node_idx].type = type;

            int head = 0;
            int tail = 0;
            graph->cell_node[r][c] = node_id;
            graph->node_index_by_cell[r][c] = node_idx;
            queue[tail++] = point(r, c);
            while (head < tail) {
                point cur = queue[head++];
                for (int k = 0; k < 4; ++k) {
                    int nr = cur.x + dr4[k];
                    int nc = cur.y + dc4[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    if (graph->cell_node[nr][nc] >= 0) continue;
                    if (graph->cell_type[nr][nc] != type) continue;
                    if (!decision_merge_allowed(type, dr4[k], dc4[k])) continue;
                    graph->cell_node[nr][nc] = node_id;
                    graph->node_index_by_cell[nr][nc] = node_idx;
                    if (tail < SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS) {
                        queue[tail++] = point(nr, nc);
                    }
                }
            }
        }
    }

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int from = graph->cell_node[r][c];
            if (from < 0) continue;
            uint8_t type = graph->cell_type[r][c];
            for (int k = 0; k < 4; ++k) {
                int nr = r + dr4[k];
                int nc = c + dc4[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int to = graph->cell_node[nr][nc];
                if (to < 0 || to == from) continue;
                if (decision_push_allowed(type, dr4[k], dc4[k])) {
                    decision_add_graph_edge(graph, from, to);
                }
            }
        }
    }
    return true;
}

void SemanticSolver::decision_collect_reachable(const DecisionGraph& graph,
                                                int start_node,
                                                bool forward,
                                                int* out_nodes,
                                                int* out_count,
                                                int max_count) const {
    if (!out_nodes || !out_count || max_count <= 0) return;
    *out_count = 0;
    int start_idx = decision_node_index(graph, start_node);
    if (start_idx < 0) return;

    bool seen[DECISION_MAX_NODES];
    memset(seen, 0, sizeof(seen));
    int queue[DECISION_MAX_NODES];
    int head = 0;
    int tail = 0;
    seen[start_idx] = true;
    queue[tail++] = start_node;
    while (head < tail) {
        int node = queue[head++];
        if (*out_count < max_count) {
            out_nodes[(*out_count)++] = node;
        }
        int idx = decision_node_index(graph, node);
        if (idx < 0) continue;
        const DecisionNode& n = graph.nodes[idx];
        int edge_count = forward ? n.out_count : n.in_count;
        for (int i = 0; i < edge_count; ++i) {
            int next = forward ? n.out_edges[i] : n.in_edges[i];
            int next_idx = decision_node_index(graph, next);
            if (next_idx < 0 || seen[next_idx]) continue;
            seen[next_idx] = true;
            if (tail < DECISION_MAX_NODES) queue[tail++] = next;
        }
    }
}

void SemanticSolver::decision_collect_reachable_with_deltas(
    const DecisionGraph& graph,
    const int* start_nodes,
    int start_count,
    const DecisionBombDelta* deltas,
    int delta_count,
    bool forward,
    int* out_nodes,
    int* out_count,
    int max_count,
    const DecisionBombDelta* extra_delta) const {
    if (!out_nodes || !out_count || max_count <= 0) return;
    *out_count = 0;
    if (!start_nodes || start_count <= 0) return;

    int seen[DECISION_MAX_REACH_NODES];
    int seen_count = 0;
    int queue[DECISION_MAX_REACH_NODES];
    int head = 0;
    int tail = 0;

    auto seen_has = [&](int node) -> bool {
        for (int i = 0; i < seen_count; ++i) {
            if (seen[i] == node) return true;
        }
        return false;
    };
    auto mark_node = [&](int node) {
        if (node < 0 || seen_has(node)) return;
        if (seen_count >= DECISION_MAX_REACH_NODES ||
            tail >= DECISION_MAX_REACH_NODES) {
            return;
        }
        seen[seen_count++] = node;
        queue[tail++] = node;
        if (*out_count < max_count) {
            out_nodes[(*out_count)++] = node;
        }
    };

    for (int i = 0; i < start_count; ++i) {
        mark_node(start_nodes[i]);
    }

    while (head < tail) {
        int node_id = queue[head++];
        int idx = decision_node_index(graph, node_id);
        if (idx >= 0) {
            const DecisionNode& node = graph.nodes[idx];
            int edge_count = forward ? node.out_count : node.in_count;
            for (int i = 0; i < edge_count; ++i) {
                int next = forward ? node.out_edges[i] : node.in_edges[i];
                mark_node(next);
            }
        }

        auto scan_delta_edges = [&](const DecisionBombDelta& delta) {
            if (!delta.valid) return;
            for (int e = 0; e < delta.edge_count; ++e) {
                const DecisionEdge& edge = delta.edges[e];
                if (forward) {
                    if (edge.from == node_id) mark_node(edge.to);
                } else {
                    if (edge.to == node_id) mark_node(edge.from);
                }
            }
        };

        for (int di = 0; deltas && di < delta_count; ++di) {
            scan_delta_edges(deltas[di]);
        }
        if (extra_delta) {
            scan_delta_edges(*extra_delta);
        }
    }
}

int SemanticSolver::decision_graph_distance(const DecisionGraph& graph,
                                            int start_node,
                                            int target_node) const {
    int start_idx = decision_node_index(graph, start_node);
    if (start_idx < 0 || decision_node_index(graph, target_node) < 0) {
        return CLASSIC_INF_COST;
    }
    bool seen[DECISION_MAX_NODES];
    int dist[DECISION_MAX_NODES];
    int queue[DECISION_MAX_NODES];
    memset(seen, 0, sizeof(seen));
    for (int i = 0; i < DECISION_MAX_NODES; ++i) dist[i] = CLASSIC_INF_COST;
    int head = 0;
    int tail = 0;
    seen[start_idx] = true;
    dist[start_idx] = 0;
    queue[tail++] = start_node;
    while (head < tail) {
        int node = queue[head++];
        int idx = decision_node_index(graph, node);
        if (idx < 0) continue;
        if (node == target_node) return dist[idx];
        const DecisionNode& n = graph.nodes[idx];
        for (int i = 0; i < n.out_count; ++i) {
            int next = n.out_edges[i];
            int next_idx = decision_node_index(graph, next);
            if (next_idx < 0 || seen[next_idx]) continue;
            seen[next_idx] = true;
            dist[next_idx] = dist[idx] + 1;
            if (tail < DECISION_MAX_NODES) queue[tail++] = next;
        }
    }
    return CLASSIC_INF_COST;
}

bool SemanticSolver::decision_build_bomb_delta(const DecisionGraph& graph,
                                               point wall,
                                               DecisionBombDelta* delta) const {
    if (!delta || wall.x <= 0 || wall.x >= rows - 1 ||
        wall.y <= 0 || wall.y >= cols - 1 || !is_wall(wall.x, wall.y)) {
        return false;
    }
    memset(delta, 0, sizeof(*delta));
    delta->wall = wall;

    SimpleVector<point> removed_vec;
    collect_blast_tiles(wall, &removed_vec,
                        /*skip_player=*/true,
                        /*skip_boxes=*/true);
    if (removed_vec.empty()) return false;
    for (int i = 0; i < removed_vec.size && i < DECISION_MAX_BLAST_TILES; ++i) {
        delta->removed[delta->removed_count++] = removed_vec[i];
    }

    const int dr4[4] = {-1, 1, 0, 0};
    const int dc4[4] = {0, 0, -1, 1};
    auto add_delta_edge = [&](int from, int to) {
        if (from < 0 || to < 0 || from == to) return;
        if (decision_graph_has_edge(graph, from, to)) return;
        for (int e = 0; e < delta->edge_count; ++e) {
            if (delta->edges[e].from == from &&
                delta->edges[e].to == to) {
                return;
            }
        }
        if (delta->edge_count < DECISION_MAX_DELTA_EDGES) {
            delta->edges[delta->edge_count].from = from;
            delta->edges[delta->edge_count].to = to;
            ++delta->edge_count;
        }
    };

    for (int ri = 0; ri < delta->removed_count; ++ri) {
        point rp = delta->removed[ri];
        int new_node = DECISION_NEW_NODE_BASE + rp.x * SOLVER_REPLAY_MAX_COLS + rp.y;
        uint8_t new_type = decision_classify_cell(rp.x, rp.y,
                                                  delta->removed,
                                                  delta->removed_count);
        for (int k = 0; k < 4; ++k) {
            int nr = rp.x + dr4[k];
            int nc = rp.y + dc4[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int neighbor_node = -1;
            bool neighbor_is_removed = false;
            for (int j = 0; j < delta->removed_count; ++j) {
                if (delta->removed[j].x == nr && delta->removed[j].y == nc) {
                    neighbor_node = DECISION_NEW_NODE_BASE
                                  + nr * SOLVER_REPLAY_MAX_COLS + nc;
                    neighbor_is_removed = true;
                    break;
                }
            }
            if (!neighbor_is_removed) {
                neighbor_node = graph.cell_node[nr][nc];
            }
            if (neighbor_node < 0 || neighbor_node == new_node) continue;

            uint8_t neigh_type = decision_classify_cell(nr, nc,
                                                        delta->removed,
                                                        delta->removed_count);
            if (decision_push_allowed(new_type, dr4[k], dc4[k]) &&
                !decision_graph_has_edge(graph, new_node, neighbor_node)) {
                add_delta_edge(new_node, neighbor_node);
            }
            if (decision_push_allowed(neigh_type, -dr4[k], -dc4[k]) &&
                !decision_graph_has_edge(graph, neighbor_node, new_node)) {
                add_delta_edge(neighbor_node, new_node);
            }
        }
    }

    for (int ri = 0; ri < delta->removed_count; ++ri) {
        point rp = delta->removed[ri];
        for (int ak = 0; ak < 4; ++ak) {
            int ar = rp.x + dr4[ak];
            int ac = rp.y + dc4[ak];
            if (ar < 0 || ar >= rows || ac < 0 || ac >= cols) continue;
            if (decision_grid_is_wall(ar, ac, delta->removed, delta->removed_count)) {
                continue;
            }
            int from = graph.cell_node[ar][ac];
            if (from < 0) continue;
            uint8_t new_type = decision_classify_cell(ar, ac,
                                                      delta->removed,
                                                      delta->removed_count);
            for (int k = 0; k < 4; ++k) {
                int nr = ar + dr4[k];
                int nc = ac + dc4[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int to = -1;
                for (int j = 0; j < delta->removed_count; ++j) {
                    if (delta->removed[j].x == nr && delta->removed[j].y == nc) {
                        to = DECISION_NEW_NODE_BASE
                           + nr * SOLVER_REPLAY_MAX_COLS + nc;
                        break;
                    }
                }
                if (to < 0) to = graph.cell_node[nr][nc];
                if (to < 0 || to == from) continue;
                if (decision_push_allowed(new_type, dr4[k], dc4[k])) {
                    add_delta_edge(from, to);
                }
            }
        }
    }
    delta->valid = (delta->edge_count > 0);
    return delta->valid;
}

bool SemanticSolver::decision_build_bomb_table(const DecisionGraph& graph,
                                               DecisionBombTable* table) const {
    if (!table) return false;
    memset(table, 0, sizeof(*table));
    for (int r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c) {
            table->delta_index_by_cell[r][c] = -1;
        }
    }
    for (int r = 1; r < rows - 1; ++r) {
        for (int c = 1; c < cols - 1; ++c) {
            if (!is_wall(r, c)) continue;
            if (table->count >= DECISION_MAX_BOMB_DELTAS) return true;
            DecisionBombDelta delta;
            if (!decision_build_bomb_delta(graph, point(r, c), &delta)) {
                continue;
            }
            table->deltas[table->count] = delta;
            if (r < SOLVER_REPLAY_MAX_ROWS && c < SOLVER_REPLAY_MAX_COLS) {
                table->delta_index_by_cell[r][c] = table->count;
            }
            ++table->count;
        }
    }
    return true;
}

const SemanticSolver::DecisionBombDelta*
SemanticSolver::decision_find_bomb_delta(const DecisionBombTable& table,
                                         point wall) const {
    if (wall.x < 0 || wall.x >= SOLVER_REPLAY_MAX_ROWS ||
        wall.y < 0 || wall.y >= SOLVER_REPLAY_MAX_COLS) {
        return RT_NULL;
    }
    int idx = table.delta_index_by_cell[wall.x][wall.y];
    if (idx >= 0 && idx < table.count &&
        table.deltas[idx].valid &&
        table.deltas[idx].wall == wall) {
        return &table.deltas[idx];
    }
    return RT_NULL;
}

bool SemanticSolver::decision_delta_overlaps(const DecisionBombDelta& a,
                                             const DecisionBombDelta& b) const {
    if (!a.valid || !b.valid) return false;
    int reach = BOMB_BLAST_RADIUS * 2;
    int dr = a.wall.x - b.wall.x;
    int dc = a.wall.y - b.wall.y;
    if (dr < 0) dr = -dr;
    if (dc < 0) dc = -dc;
    if (dr <= reach && dc <= reach) return true;
    for (int i = 0; i < a.removed_count; ++i) {
        for (int j = 0; j < b.removed_count; ++j) {
            if (a.removed[i] == b.removed[j]) return true;
        }
    }
    return false;
}

bool SemanticSolver::decision_node_in_set(const int* nodes,
                                          int count,
                                          int node) const {
    if (!nodes) return false;
    for (int i = 0; i < count; ++i) {
        if (nodes[i] == node) return true;
    }
    return false;
}

int SemanticSolver::decision_score_delta_expansion(const DecisionGraph& graph,
                                                   const DecisionBombDelta& delta,
                                                   const DecisionBombDelta* applied_deltas,
                                                   int applied_delta_count,
                                                   const int* box_nodes,
                                                   int box_count_in,
                                                   const int* target_nodes,
                                                   int target_count_in,
                                                   bool* direct_bridge) const {
    if (direct_bridge) *direct_bridge = false;
    if (!delta.valid || !box_nodes || !target_nodes) return 0;

    int after_box[DECISION_MAX_REACH_NODES];
    int after_target[DECISION_MAX_REACH_NODES];
    int after_box_count = 0;
    int after_target_count = 0;
    decision_collect_reachable_with_deltas(graph,
                                           box_nodes,
                                           box_count_in,
                                           applied_deltas,
                                           applied_delta_count,
                                           true,
                                           after_box,
                                           &after_box_count,
                                           DECISION_MAX_REACH_NODES,
                                           &delta);
    decision_collect_reachable_with_deltas(graph,
                                           target_nodes,
                                           target_count_in,
                                           applied_deltas,
                                           applied_delta_count,
                                           false,
                                           after_target,
                                           &after_target_count,
                                           DECISION_MAX_REACH_NODES,
                                           &delta);

    int added_box_nodes = 0;
    for (int i = 0; i < after_box_count; ++i) {
        if (!decision_node_in_set(box_nodes, box_count_in, after_box[i])) {
            ++added_box_nodes;
        }
    }
    int added_target_nodes = 0;
    for (int i = 0; i < after_target_count; ++i) {
        if (!decision_node_in_set(target_nodes, target_count_in, after_target[i])) {
            ++added_target_nodes;
        }
    }

    bool bridge = false;
    for (int i = 0; i < after_box_count && !bridge; ++i) {
        if (decision_node_in_set(after_target, after_target_count, after_box[i])) {
            bridge = true;
        }
    }
    if (direct_bridge) *direct_bridge = bridge;

    if (!bridge && added_box_nodes <= 0 && added_target_nodes <= 0) {
        return 0;
    }

    int score = 0;
    if (bridge) score += 10000;
    score += added_box_nodes * 120;
    score += added_target_nodes * 100;
    score += delta.edge_count;
    score -= delta.removed_count * 2;
    (void)graph;
    return score;
}

bool SemanticSolver::decision_delta_pushable_from_reach(const DecisionBombDelta& delta,
                                                        const int* reach_nodes,
                                                        int reach_count) const {
    if (!delta.valid || !reach_nodes || reach_count <= 0) return false;
    for (int e = 0; e < delta.edge_count; ++e) {
        if (decision_node_in_set(reach_nodes, reach_count, delta.edges[e].from)) {
            return true;
        }
    }
    return false;
}

bool SemanticSolver::decision_delta_bridges(const DecisionGraph& graph,
                                            const DecisionBombDelta& delta,
                                            const int* box_nodes,
                                            int box_count_in,
                                            const int* target_nodes,
                                            int target_count_in,
                                            int* added_box_nodes,
                                            int* added_target_nodes) const {
    if (added_box_nodes) *added_box_nodes = 0;
    if (added_target_nodes) *added_target_nodes = 0;
    if (!delta.valid || !box_nodes || !target_nodes) return false;

    auto contains_node = [](const int* nodes, int count, int node) -> bool {
        for (int i = 0; i < count; ++i) {
            if (nodes[i] == node) return true;
        }
        return false;
    };

    int delta_nodes[DECISION_MAX_DELTA_EDGES * 2];
    int delta_node_count = 0;
    auto add_delta_node = [&](int node) {
        if (node < 0) return;
        for (int i = 0; i < delta_node_count; ++i) {
            if (delta_nodes[i] == node) return;
        }
        if (delta_node_count < (int)(sizeof(delta_nodes) / sizeof(delta_nodes[0]))) {
            delta_nodes[delta_node_count++] = node;
        }
    };

    for (int e = 0; e < delta.edge_count; ++e) {
        add_delta_node(delta.edges[e].from);
        add_delta_node(delta.edges[e].to);
    }

    bool seen_graph[DECISION_MAX_NODES];
    bool seen_delta[DECISION_MAX_DELTA_EDGES * 2];
    int queue[DECISION_MAX_NODES + DECISION_MAX_DELTA_EDGES * 2];
    memset(seen_graph, 0, sizeof(seen_graph));
    memset(seen_delta, 0, sizeof(seen_delta));
    int head = 0;
    int tail = 0;

    auto mark_node = [&](int node) {
        if (node < 0) return;
        int gidx = decision_node_index(graph, node);
        if (gidx >= 0) {
            if (seen_graph[gidx]) return;
            seen_graph[gidx] = true;
        } else {
            int didx = -1;
            for (int i = 0; i < delta_node_count; ++i) {
                if (delta_nodes[i] == node) { didx = i; break; }
            }
            if (didx < 0 || seen_delta[didx]) return;
            seen_delta[didx] = true;
        }
        if (tail < (int)(sizeof(queue) / sizeof(queue[0]))) {
            queue[tail++] = node;
        }
    };

    for (int i = 0; i < box_count_in; ++i) {
        mark_node(box_nodes[i]);
    }

    bool direct = false;
    while (head < tail) {
        int cur = queue[head++];
        if (contains_node(target_nodes, target_count_in, cur)) {
            direct = true;
            break;
        }
        int cur_idx = decision_node_index(graph, cur);
        if (cur_idx >= 0) {
            const DecisionNode& node = graph.nodes[cur_idx];
            for (int i = 0; i < node.out_count; ++i) {
                mark_node(node.out_edges[i]);
            }
        }
        for (int e = 0; e < delta.edge_count; ++e) {
            if (delta.edges[e].from != cur) continue;
            mark_node(delta.edges[e].to);
        }
    }

    for (int e = 0; e < delta.edge_count; ++e) {
        int from = delta.edges[e].from;
        int to = delta.edges[e].to;
        bool from_box = contains_node(box_nodes, box_count_in, from);
        bool to_box = contains_node(box_nodes, box_count_in, to);
        bool from_target = contains_node(target_nodes, target_count_in, from);
        bool to_target = contains_node(target_nodes, target_count_in, to);
        if (from_box && !to_box && added_box_nodes) ++(*added_box_nodes);
        if (to_target && !from_target && added_target_nodes) ++(*added_target_nodes);
        if (to_box && !from_box && added_box_nodes) ++(*added_box_nodes);
        if (from_target && !to_target && added_target_nodes) ++(*added_target_nodes);
    }
    (void)graph;
    return direct;
}

bool SemanticSolver::decision_rank_phase2_tasks(const SimpleVector<int>& pending_tasks,
                                                int ordered_maps[MAX_BOXES],
                                                int* ordered_count) {
    if (!ordered_maps || !ordered_count) return false;
    *ordered_count = 0;

    DecisionGraph* graph =
        (DecisionGraph*)solver_malloc(sizeof(DecisionGraph));
    if (!graph) return false;
    if (!decision_build_graph(graph)) {
        solver_free(graph);
        return false;
    }

    struct RankedTask {
        int map_idx;
        int score;
        int graph_dist;
    };
    RankedTask ranked[MAX_BOXES];
    int ranked_count = 0;

    for (int i = 0; i < pending_tasks.size && ranked_count < MAX_BOXES; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;

        int box_node = decision_node_for_cell(*graph, box_pos);
        int target_node = decision_node_for_cell(*graph, target_pos);
        int graph_dist = decision_graph_distance(*graph, box_node, target_node);
        int score = (graph_dist >= CLASSIC_INF_COST)
                  ? CLASSIC_INF_COST / 2
                  : graph_dist * 100;
        score += heuristic(box_pos, target_pos) * 10;
        if (score < 0) score = 0;

        int pos = ranked_count;
        while (pos > 0 && ranked[pos - 1].score > score) {
            ranked[pos] = ranked[pos - 1];
            --pos;
        }
        ranked[pos].map_idx = m;
        ranked[pos].score = score;
        ranked[pos].graph_dist = graph_dist;
        ++ranked_count;
    }

    for (int i = 0; i < ranked_count; ++i) {
        ordered_maps[i] = ranked[i].map_idx;
    }
    *ordered_count = ranked_count;
    if (debug_stats && ranked_count > 0) {
        SDBG_LOG("[DECISION-P2] order_count=%d first_map=%d dist=%d score=%d nodes=%d\n",
                 ranked_count,
                 ranked[0].map_idx,
                 ranked[0].graph_dist,
                 ranked[0].score,
                 graph->node_count);
    }
    solver_free(graph);
    return ranked_count > 0;
}

bool SemanticSolver::semantic_preid_pick_bomb_candidate(
    const PreIdReachabilityReport& before,
    const SimpleVector<point>& rejected,
    const DecisionBombDelta* applied_deltas,
    int applied_delta_count,
    const int initial_physical_box_any[MAX_BOXES],
    const int initial_physical_target_any[MAX_TARGETS],
    int max_candidate_cost,
    PreIdBombCandidate* out) {
    if (!out || bomb_count <= 0) return false;
    PreIdBombCandidate best;
    best.found = false;
    best.bomb_index = -1;
    best.wall = point(-1, -1);
    best.score = -CLASSIC_INF_COST;
    best.bomb_cost = CLASSIC_INF_COST;
    best.bomb_distance = CLASSIC_INF_COST;
    best.gain_box_any = 0;
    best.gain_target_any = 0;
    best.gain_reach = 0;
    best.dependency_gain = 0;
    best.after = before;

    bool mapping_before_solvable[MAX_BOXES] = {false};
    bool has_semantic_dependency = false;
    if (s_preid_dependency_priority) {
        for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
            int bi = get_box_index_by_map_idx(m);
            point bp = get_box_pos_by_map_idx(m);
            if (bi < 0 || bi >= box_count || !boxes[bi].active ||
                box_reached_completion_target(bi, bp)) {
                mapping_before_solvable[m] = true;
                continue;
            }
            mapping_before_solvable[m] = solve_subtask(mapping[m].box, m).success;
            if (!mapping_before_solvable[m]) has_semantic_dependency = true;
        }
    }

    int before_box_any[MAX_BOXES] = {0};
    int before_target_any[MAX_TARGETS] = {0};
    for (int bs = 0; bs < before.active_box_count; ++bs) {
        for (int ts = 0; ts < before.target_count; ++ts) {
            if (before.can_reach[bs][ts]) {
                before_box_any[bs] = 1;
                before_target_any[ts] = 1;
            }
        }
    }

    uint8_t verified_wall[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    memset(verified_wall, 0, sizeof(verified_wall));
    int verified_count = 0;
    int useful_verified = 0;
    int bomb_astar_trials = 0;
    int box_push_astar_trials = 0;

    PreIdReachabilityReport physical_before =
        semantic_preid_evaluate_physical_reachability();
    int physical_before_box_any[MAX_BOXES] = {0};
    int physical_before_target_any[MAX_TARGETS] = {0};
    for (int bs = 0; bs < physical_before.active_box_count; ++bs) {
        for (int ts = 0; ts < physical_before.target_count; ++ts) {
            if (!physical_before.can_reach[bs][ts]) continue;
            physical_before_box_any[bs] = 1;
            physical_before_target_any[ts] = 1;
        }
    }
    box_push_astar_trials +=
        physical_before.active_box_count * physical_before.target_count;
    if (physical_before.perfect_matching) {
        SDBG_LOG("[PREID] physical ready match=%d/%d reach=%d; skip bomb preprocessing\n",
                   physical_before.matched_count,
                   physical_before.active_box_count,
                   physical_before.reachable_count);
        return false;
    }
    memcpy(before_box_any, physical_before_box_any, sizeof(before_box_any));
    memcpy(before_target_any, physical_before_target_any, sizeof(before_target_any));
    auto bomb_wall_order_cost = [](point bomb, point wall) -> int {
        int dr = bomb.x - wall.x;
        int dc = bomb.y - wall.y;
        if (dr < 0) dr = -dr;
        if (dc < 0) dc = -dc;
        return dr + dc + ((dr > 0 && dc > 0) ? 1 : 0);
    };

    auto verify_wall_online = [&](point wall,
                                  const int* bomb_order,
                                  int bomb_order_count,
                                  int expansion_score,
                                  const char* source,
                                  bool allow_chain_prepare,
                                  int focus_box_slot,
                                  int chain_depth) -> bool {
        if (wall.x <= 0 || wall.x >= rows - 1 ||
            wall.y <= 0 || wall.y >= cols - 1) {
            return false;
        }
        if (wall.x >= SOLVER_REPLAY_MAX_ROWS ||
            wall.y >= SOLVER_REPLAY_MAX_COLS) {
            return false;
        }
        if (!is_wall(wall.x, wall.y)) return false;
        if (!has_semantic_dependency &&
            semantic_preid_candidate_rejected(wall, rejected)) {
            return false;
        }
        bool stuck_chain_source =
            source && strncmp(source, "preid-stuck", 11) == 0;
        uint8_t verify_bit = stuck_chain_source ? 4
                            : (allow_chain_prepare ? 2 : 1);
        if (verified_wall[wall.x][wall.y] & verify_bit) return false;
        verified_wall[wall.x][wall.y] |= verify_bit;
        ++verified_count;
        SDBG_LOG("[PREIDCHK] verify source=%s wall0=(%d,%d) wall1=(%d,%d) expansion=%d bombs=%d chain=%d box_slot=%d depth=%d\n",
                   source ? source : "unknown",
                   wall.x, wall.y, wall.x + 1, wall.y + 1,
                   expansion_score, bomb_order_count,
                   allow_chain_prepare ? 1 : 0,
                   focus_box_slot,
                   chain_depth);

        SimpleVector<int> bomb_indices;
        if (bomb_order && bomb_order_count > 0) {
            for (int i = 0; i < bomb_order_count; ++i) {
                if (bomb_order[i] >= 0 && bomb_order[i] < bomb_count) {
                    bomb_indices.push_back(bomb_order[i]);
                }
            }
        } else {
            for (int b = 0; b < bomb_count; ++b) {
                bomb_indices.push_back(b);
            }
            for (int i = 0; i < bomb_indices.size - 1; ++i) {
                for (int j = i + 1; j < bomb_indices.size; ++j) {
                    int di = bomb_wall_order_cost(bombs[bomb_indices[i]], wall);
                    int dj = bomb_wall_order_cost(bombs[bomb_indices[j]], wall);
                    if (di > dj) {
                        int tmp = bomb_indices[i];
                        bomb_indices[i] = bomb_indices[j];
                        bomb_indices[j] = tmp;
                    }
                }
            }
        }

        bool player_reach_before[32][32];
        compute_reachable(player, player_reach_before);
        auto bomb_has_reachable_push_start = [&](int b) -> bool {
            if (b < 0 || b >= bomb_count) return false;
            const int dr4[4] = {-1, 1, 0, 0};
            const int dc4[4] = {0, 0, -1, 1};
            point bp = bombs[b];
            for (int k = 0; k < 4; ++k) {
                point start(bp.x + dr4[k], bp.y + dc4[k]);
                point dest(bp.x - dr4[k], bp.y - dc4[k]);
                if (start.x < 0 || start.x >= rows ||
                    start.y < 0 || start.y >= cols ||
                    dest.x < 0 || dest.x >= rows ||
                    dest.y < 0 || dest.y >= cols) {
                    continue;
                }
                if (!player_reach_before[start.x][start.y]) continue;
                if (is_wall(dest.x, dest.y)) continue;
                bool blocked = false;
                for (int ob = 0; ob < box_count; ++ob) {
                    if (boxes[ob].active && boxes[ob].pos == dest) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;
                for (int ob = 0; ob < bomb_count; ++ob) {
                    if (ob == b) continue;
                    if (bombs[ob] == dest) {
                        blocked = true;
                        break;
                    }
                }
                if (!blocked) return true;
            }
            return false;
        };

        int selectable_bombs[MAX_BOXES];
        int selectable_bomb_count = 0;
        for (int bi = 0; bi < bomb_indices.size; ++bi) {
            int b = bomb_indices[bi];
            if (!bomb_has_reachable_push_start(b)) continue;
            ++bomb_astar_trials;
            if (selectable_bomb_count < MAX_BOXES) {
                selectable_bombs[selectable_bomb_count++] = b;
            }
        }
        BombRouteSelection bomb_route;
        BombRouteObjective route_objective = has_semantic_dependency
            ? BombRouteObjective::DEPENDENCY_FIRST
            : BombRouteObjective::DISTANCE_FIRST;
        if (selectable_bomb_count <= 0) return false;
        if (!select_bomb_route(wall,
                               has_semantic_dependency,
                               selectable_bombs,
                               selectable_bomb_count,
                               route_objective,
                               &bomb_route,
                               has_semantic_dependency
                                   ? mapping_before_solvable
                                   : RT_NULL,
                               &rejected)) {
            return false;
        }
        if (semantic_preid_candidate_rejected(bomb_route.actual_wall,
                                              rejected)) {
            return false;
        }
        int best_bomb = bomb_route.bomb_index;
        int best_bomb_cost = has_semantic_dependency
            ? bomb_route.route_cost
            : bomb_route.route_score;
        int best_bomb_distance = bomb_route.route_distance;
        if (best_bomb_distance >= max_candidate_cost) return false;
        SubtaskResult best_bomb_res = bomb_route.result;
        point required_wall = wall;
        wall = bomb_route.actual_wall;
        SimpleVector<point> removed;
        collect_blast_tiles(wall, &removed,
                            /*skip_player=*/true,
                            /*skip_boxes=*/true);
        if (removed.empty()) return false;
        if (wall != required_wall && debug_stats) {
            SDBG_LOG("[PREIDCHK] equivalent required0=(%d,%d) actual0=(%d,%d) bomb=%d cost=%d\n",
                     required_wall.x,
                     required_wall.y,
                     wall.x,
                     wall.y,
                     best_bomb,
                     best_bomb_cost);
        }

        point saved_player = player;
        point saved_bombs[MAX_BOXES];
        int saved_bomb_count = bomb_count;
        for (int b = 0; b < saved_bomb_count; ++b) {
            saved_bombs[b] = bombs[b];
        }

        apply_blast_to_grid(grid, rows, cols, removed);
        if (best_bomb < bomb_count - 1) {
            bombs[best_bomb] = bombs[bomb_count - 1];
        }
        --bomb_count;
        player = best_bomb_res.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif

        PreIdReachabilityReport after = semantic_preid_evaluate_reachability();
        int after_box_any[MAX_BOXES] = {0};
        int after_target_any[MAX_TARGETS] = {0};
        for (int bs = 0; bs < after.active_box_count; ++bs) {
            for (int ts = 0; ts < after.target_count; ++ts) {
                if (after.can_reach[bs][ts]) {
                    after_box_any[bs] = 1;
                    after_target_any[ts] = 1;
                }
            }
        }

        int gain_reach = 0;
        int gain_box_any = 0;
        int gain_target_any = 0;
        int cmp_boxes = before.active_box_count < after.active_box_count
                      ? before.active_box_count : after.active_box_count;
        int cmp_targets = before.target_count < after.target_count
                        ? before.target_count : after.target_count;
        for (int bs = 0; bs < cmp_boxes; ++bs) {
            if (!before_box_any[bs] && after_box_any[bs]) ++gain_box_any;
            for (int ts = 0; ts < cmp_targets; ++ts) {
                if (!before.can_reach[bs][ts] && after.can_reach[bs][ts]) {
                    ++gain_reach;
                }
            }
        }
        for (int ts = 0; ts < cmp_targets; ++ts) {
            if (!before_target_any[ts] && after_target_any[ts]) {
                ++gain_target_any;
            }
        }

        auto restore_after_verify = [&]() {
            player = saved_player;
            bomb_count = saved_bomb_count;
            for (int b = 0; b < bomb_count; ++b) {
                bombs[b] = saved_bombs[b];
            }
            for (int r = 0; r < removed.size; ++r) {
                grid[removed[r].x][removed[r].y] = '#';
            }
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif
        };

        bool accepted_chain_prepare =
            allow_chain_prepare &&
            focus_box_slot >= 0 &&
            focus_box_slot < cmp_boxes &&
            chain_depth > 0;
        bool pair_prepare_source =
            source && strncmp(source, "preid-pair-prepare", 19) == 0;

        if (!after.perfect_matching && !accepted_chain_prepare) {
            if (debug_stats) {
                SDBG_LOG("[PREIDCHK] reject wall0=(%d,%d) wall1=(%d,%d) reason=node_not_perfect node_match=%d/%d phys_before=%d/%d\n",
                           wall.x, wall.y, wall.x + 1, wall.y + 1,
                           after.matched_count, after.active_box_count,
                           physical_before.matched_count,
                           physical_before.active_box_count);
            }
            restore_after_verify();
            return false;
        }

        bool player_reach_after_blast[32][32];
        compute_reachable(player, player_reach_after_blast);

        PreIdReachabilityReport physical_after = after;
        memset(physical_after.can_reach, 0, sizeof(physical_after.can_reach));
        for (int ts = 0; ts < MAX_TARGETS; ++ts) {
            physical_after.match_target_to_box_slot[ts] = -1;
        }
        physical_after.reachable_count = 0;
        physical_after.matched_count = 0;
        physical_after.perfect_matching = false;

        int physical_after_box_any[MAX_BOXES] = {0};
        int physical_after_target_any[MAX_TARGETS] = {0};
        for (int bs = 0; bs < cmp_boxes; ++bs) {
            for (int ts = 0; ts < cmp_targets; ++ts) {
                if (!physical_before.can_reach[bs][ts]) continue;
                physical_after.can_reach[bs][ts] = 1;
                ++physical_after.reachable_count;
                physical_after_box_any[bs] = 1;
                physical_after_target_any[ts] = 1;
            }
        }
        bool any_new_push_verified = false;
        int best_push_cost = CLASSIC_INF_COST;
        auto box_has_reachable_push_start = [&](int bi) -> bool {
            if (bi < 0 || bi >= box_count || !boxes[bi].active) return false;
            const int dr4[4] = {-1, 1, 0, 0};
            const int dc4[4] = {0, 0, -1, 1};
            point bp = boxes[bi].pos;
            for (int k = 0; k < 4; ++k) {
                point dest(bp.x + dr4[k], bp.y + dc4[k]);
                point push_from(bp.x - dr4[k], bp.y - dc4[k]);
                if (dest.x < 0 || dest.x >= rows ||
                    dest.y < 0 || dest.y >= cols ||
                    push_from.x < 0 || push_from.x >= rows ||
                    push_from.y < 0 || push_from.y >= cols) {
                    continue;
                }
                if (is_wall(dest.x, dest.y)) continue;
                bool blocked = false;
                for (int ob = 0; ob < box_count; ++ob) {
                    if (ob == bi) continue;
                    if (boxes[ob].active && boxes[ob].pos == dest) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;
                for (int ob = 0; ob < bomb_count; ++ob) {
                    if (bombs[ob] == dest) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;
                if (player_reach_after_blast[push_from.x][push_from.y]) {
                    return true;
                }
            }
            return false;
        };
        auto verify_push_pair = [&](int bs, int ts) -> bool {
            if (bs < 0 || bs >= cmp_boxes || ts < 0 || ts >= cmp_targets) return false;
            if (!after.can_reach[bs][ts]) return false;
            if (physical_after.can_reach[bs][ts]) return true;
            int bi = after.active_box_indices[bs];
            if (bi < 0 || bi >= box_count || !boxes[bi].active) return false;
            if (!box_has_reachable_push_start(bi)) return false;
            ++box_push_astar_trials;
            SubtaskResult push_res =
                solve_subtask_by_pos(boxes[bi].pos, targets[ts].pos);
            if (!push_res.success) return false;
            int cost = score_subtask_result(push_res);
            if (cost < best_push_cost) best_push_cost = cost;
            physical_after.can_reach[bs][ts] = 1;
            ++physical_after.reachable_count;
            physical_after_box_any[bs] = 1;
            physical_after_target_any[ts] = 1;
            if (!physical_before.can_reach[bs][ts]) any_new_push_verified = true;
            return true;
        };

        for (int bs = 0; bs < cmp_boxes; ++bs) {
            for (int ts = 0; ts < cmp_targets; ++ts) {
                if (!after.can_reach[bs][ts]) continue;
                if (physical_before.can_reach[bs][ts]) continue;
                verify_push_pair(bs, ts);
            }
        }

        for (int bs = 0; bs < cmp_boxes; ++bs) {
            for (int ts = 0; ts < cmp_targets; ++ts) {
                verify_push_pair(bs, ts);
            }
        }
        for (int bs = 0; bs < physical_after.active_box_count; ++bs) {
            int seen_targets[MAX_TARGETS] = {0};
            if (semantic_preid_augment_match(bs,
                                             physical_after,
                                             seen_targets,
                                             physical_after.match_target_to_box_slot)) {
                ++physical_after.matched_count;
            }
        }
        physical_after.perfect_matching =
            (physical_after.matched_count == physical_after.active_box_count);
        int physical_gain_box_any = 0;
        int physical_gain_target_any = 0;
        int current_gain_box_any = 0;
        int current_gain_target_any = 0;
        int physical_gain_reach = 0;
        for (int bs = 0; bs < cmp_boxes; ++bs) {
            if (!initial_physical_box_any[bs] && physical_after_box_any[bs]) {
                ++physical_gain_box_any;
            }
            if (!physical_before_box_any[bs] && physical_after_box_any[bs]) {
                ++current_gain_box_any;
            }
            for (int ts = 0; ts < cmp_targets; ++ts) {
                if (!physical_before.can_reach[bs][ts] &&
                    physical_after.can_reach[bs][ts]) {
                    ++physical_gain_reach;
                }
            }
        }
        for (int ts = 0; ts < cmp_targets; ++ts) {
            if (!initial_physical_target_any[ts] && physical_after_target_any[ts]) {
                ++physical_gain_target_any;
            }
            if (!physical_before_target_any[ts] && physical_after_target_any[ts]) {
                ++current_gain_target_any;
            }
        }
        int physical_gain_match =
            physical_after.matched_count - physical_before.matched_count;
        bool physical_progress =
            (physical_gain_match > 0 || physical_gain_reach > 0);
        bool allow_chain_step_without_progress = false;
        if (!physical_progress &&
            accepted_chain_prepare &&
            saved_bomb_count > 1 &&
            focus_box_slot >= 0 &&
            focus_box_slot < physical_before.active_box_count) {
            int fbi = physical_before.active_box_indices[focus_box_slot];
            if (fbi >= 0 && fbi < box_count && boxes[fbi].active) {
                int focus_wall_dist = heuristic(boxes[fbi].pos, wall);
                allow_chain_step_without_progress =
                    (focus_wall_dist >= 2 && focus_wall_dist <= 4);
            }
        }
        if (!physical_progress && !allow_chain_step_without_progress) {
            if (debug_stats) {
                SDBG_LOG("[PREIDCHK] reject wall0=(%d,%d) wall1=(%d,%d) reason=no_physical_progress phys_before=%d/%d phys_after=%d/%d reach_gain=%d bombs=%d\n",
                           wall.x, wall.y, wall.x + 1, wall.y + 1,
                           physical_before.matched_count,
                           physical_before.active_box_count,
                           physical_after.matched_count,
                           physical_after.active_box_count,
                           physical_gain_reach,
                           bomb_count);
            }
            restore_after_verify();
            return false;
        }
        bool baseline_side_unlocked = (physical_gain_box_any > 0 ||
                                       physical_gain_target_any > 0);
        bool current_side_unlocked = (current_gain_box_any > 0 ||
                                      current_gain_target_any > 0);
        bool any_side_unlocked = (baseline_side_unlocked &&
                                  current_side_unlocked);
        if (!any_side_unlocked && !accepted_chain_prepare) {
            if (debug_stats) {
                SDBG_LOG("[PREIDCHK] reject wall0=(%d,%d) wall1=(%d,%d) reason=no_box_or_target_any_gain node_match=%d/%d phys_before=%d/%d phys_after=%d/%d reach=%d gain_reach=%d base_box=%d base_tgt=%d cur_box=%d cur_tgt=%d\n",
                           wall.x, wall.y, wall.x + 1, wall.y + 1,
                           after.matched_count, after.active_box_count,
                           physical_before.matched_count,
                           physical_before.active_box_count,
                           physical_after.matched_count,
                           physical_after.active_box_count,
                           physical_after.reachable_count,
                           physical_gain_reach,
                           physical_gain_box_any,
                           physical_gain_target_any,
                           current_gain_box_any,
                           current_gain_target_any);
            }
            restore_after_verify();
            return false;
        }

        int dependency_gain = 0;
        if (has_semantic_dependency) {
            for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
                if (mapping_before_solvable[m]) continue;
                int bi = get_box_index_by_map_idx(m);
                point bp = get_box_pos_by_map_idx(m);
                if (bi < 0 || bi >= box_count || !boxes[bi].active ||
                    box_reached_completion_target(bi, bp)) {
                    continue;
                }
                if (solve_subtask(mapping[m].box, m).success) {
                    ++dependency_gain;
                }
            }
        }
        if (accepted_chain_prepare && dependency_gain == 0) {
            dependency_gain = 1;
        }
        restore_after_verify();

        if (accepted_chain_prepare && best_push_cost >= CLASSIC_INF_COST) {
            best_push_cost = 0;
        }
        int focus_wall_dist = CLASSIC_INF_COST;
        int focus_target_dist = CLASSIC_INF_COST;
        if (pair_prepare_source &&
            focus_box_slot >= 0 &&
            focus_box_slot < physical_before.active_box_count) {
            int fbi = physical_before.active_box_indices[focus_box_slot];
            if (fbi >= 0 && fbi < box_count && boxes[fbi].active) {
                focus_wall_dist = heuristic(boxes[fbi].pos, wall);
            }
            for (int ts = 0; ts < cmp_targets; ++ts) {
                if (!before.can_reach[focus_box_slot][ts]) continue;
                if (physical_before.can_reach[focus_box_slot][ts]) continue;
                int d = heuristic(targets[ts].pos, wall);
                if (d < focus_target_dist) focus_target_dist = d;
            }
        }
        int score = physical_gain_box_any * 20000
                  + physical_gain_target_any * 20000
                  + physical_gain_match * 12000
                  + physical_gain_reach * 6000
                  + physical_after.matched_count * 3000
                  + gain_reach * 1000
                  + (accepted_chain_prepare ? (8000 + chain_depth * 1000) : 0)
                  + removed.size * 50
                  + expansion_score / 10
                  - best_bomb_cost * 24
                  - best_push_cost / 4;
        if (pair_prepare_source && best_bomb_cost > 24) {
            score -= 18000 + (best_bomb_cost - 24) * 260;
        }
        if (pair_prepare_source && focus_wall_dist < CLASSIC_INF_COST) {
            score += (8 - focus_wall_dist) * 2800;
            if (focus_wall_dist > 5) {
                score -= (focus_wall_dist - 5) * 9000;
            }
        }
        if (pair_prepare_source && focus_target_dist < CLASSIC_INF_COST) {
            score += (10 - focus_target_dist) * 900;
        }
        if (debug_stats) {
            SDBG_LOG("[PREIDCHK] accept source=%s wall0=(%d,%d) wall1=(%d,%d) bomb=%d bomb_cost=%d node_match=%d/%d phys_after=%d/%d reach=%d gain_box=%d gain_tgt=%d gain_match=%d gain_reach=%d perfect=%d chain=%d depth=%d score=%d\n",
                       source ? source : "unknown",
                       wall.x, wall.y, wall.x + 1, wall.y + 1,
                       best_bomb,
                       best_bomb_cost,
                       after.matched_count, after.active_box_count,
                       physical_after.matched_count,
                       physical_after.active_box_count,
                       physical_after.reachable_count,
                       physical_gain_box_any,
                       physical_gain_target_any,
                       physical_gain_match,
                       physical_gain_reach,
                       physical_after.perfect_matching ? 1 : 0,
                       accepted_chain_prepare ? 1 : 0,
                       chain_depth,
                       score);
        }
        PreIdBombCandidate* target_best = &best;
        if (!target_best->found ||
            dependency_gain > target_best->dependency_gain ||
            (dependency_gain == target_best->dependency_gain &&
             route_distance_better(best_bomb_distance,
                                   -score,
                                   best_bomb_cost,
                                   bomb_route.route_order,
                                   target_best->bomb_distance,
                                   -target_best->score,
                                   target_best->bomb_cost,
                                   target_best->route.route_order))) {
            target_best->found = true;
            target_best->bomb_index = best_bomb;
            target_best->wall = wall;
            target_best->score = score;
            target_best->bomb_cost = best_bomb_cost;
            target_best->bomb_distance = best_bomb_distance;
            target_best->gain_box_any = physical_gain_box_any;
            target_best->gain_target_any = physical_gain_target_any;
            target_best->gain_reach = physical_gain_reach;
            target_best->dependency_gain = dependency_gain;
            target_best->after = after;
            target_best->route = bomb_route;
        }
        ++useful_verified;
        return true;
    };

    /*
     * Do not scan walls from an A* path directly here. Pre-ID candidates must
     * first prove a decision-graph bridge, then verify physical pushability.
     * Stuck chain walls are still considered below as a fallback. They must not
     * short-circuit nearer bridge/near-bomb candidates before the rolling
     * scheduler has a chance to compare them.
     */

    auto build_local_delta_from_removed =
        [&](const DecisionGraph& graph,
            point wall,
            const point* removed,
            int removed_count,
            DecisionBombDelta* out_delta) -> bool {
        if (!out_delta || !removed || removed_count <= 0) return false;
        memset(out_delta, 0, sizeof(*out_delta));
        out_delta->wall = wall;
        for (int i = 0; i < removed_count && i < DECISION_MAX_BLAST_TILES; ++i) {
            out_delta->removed[out_delta->removed_count++] = removed[i];
        }

        const int dr4[4] = {-1, 1, 0, 0};
        const int dc4[4] = {0, 0, -1, 1};
        auto local_removed_node = [&](int r, int c) -> int {
            for (int i = 0; i < out_delta->removed_count; ++i) {
                if (out_delta->removed[i].x == r &&
                    out_delta->removed[i].y == c) {
                    return DECISION_NEW_NODE_BASE
                         + r * SOLVER_REPLAY_MAX_COLS + c;
                }
            }
            return -1;
        };
        auto add_delta_edge = [&](int from, int to) {
            if (from < 0 || to < 0 || from == to) return;
            if (decision_graph_has_edge(graph, from, to)) return;
            for (int e = 0; e < out_delta->edge_count; ++e) {
                if (out_delta->edges[e].from == from &&
                    out_delta->edges[e].to == to) {
                    return;
                }
            }
            if (out_delta->edge_count < DECISION_MAX_DELTA_EDGES) {
                out_delta->edges[out_delta->edge_count].from = from;
                out_delta->edges[out_delta->edge_count].to = to;
                ++out_delta->edge_count;
            }
        };

        for (int ri = 0; ri < out_delta->removed_count; ++ri) {
            point rp = out_delta->removed[ri];
            int new_node = DECISION_NEW_NODE_BASE
                         + rp.x * SOLVER_REPLAY_MAX_COLS + rp.y;
            uint8_t new_type = decision_classify_cell(rp.x, rp.y,
                                                      out_delta->removed,
                                                      out_delta->removed_count);
            for (int k = 0; k < 4; ++k) {
                int nr = rp.x + dr4[k];
                int nc = rp.y + dc4[k];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int neighbor_node = local_removed_node(nr, nc);
                if (neighbor_node < 0) neighbor_node = graph.cell_node[nr][nc];
                if (neighbor_node < 0 || neighbor_node == new_node) continue;

                uint8_t neigh_type = decision_classify_cell(nr, nc,
                                                            out_delta->removed,
                                                            out_delta->removed_count);
                if (decision_push_allowed(new_type, dr4[k], dc4[k])) {
                    add_delta_edge(new_node, neighbor_node);
                }
                if (decision_push_allowed(neigh_type, -dr4[k], -dc4[k])) {
                    add_delta_edge(neighbor_node, new_node);
                }
            }
        }

        for (int ri = 0; ri < out_delta->removed_count; ++ri) {
            point rp = out_delta->removed[ri];
            for (int ak = 0; ak < 4; ++ak) {
                int ar = rp.x + dr4[ak];
                int ac = rp.y + dc4[ak];
                if (ar < 0 || ar >= rows || ac < 0 || ac >= cols) continue;
                if (decision_grid_is_wall(ar, ac,
                                          out_delta->removed,
                                          out_delta->removed_count)) {
                    continue;
                }
                int from = local_removed_node(ar, ac);
                if (from < 0) from = graph.cell_node[ar][ac];
                if (from < 0) continue;
                uint8_t from_type = decision_classify_cell(ar, ac,
                                                           out_delta->removed,
                                                           out_delta->removed_count);
                for (int k = 0; k < 4; ++k) {
                    int nr = ar + dr4[k];
                    int nc = ac + dc4[k];
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    int to = local_removed_node(nr, nc);
                    if (to < 0) to = graph.cell_node[nr][nc];
                    if (to < 0 || to == from) continue;
                    if (decision_push_allowed(from_type, dr4[k], dc4[k])) {
                        add_delta_edge(from, to);
                    }
                }
            }
        }
        out_delta->valid = (out_delta->edge_count > 0);
        return out_delta->valid;
    };

    DecisionGraph* decision_graph = RT_NULL;
    DecisionBombTable* bomb_table = RT_NULL;
    int decision_nodes = 0;
    int table_count = 0;
    int expansion_hits = 0;
    int overlap_hits = 0;
    if (!best.found &&
        decision_ensure_cache(&decision_graph, &bomb_table,
                              applied_delta_count > 0)) {
        decision_nodes = decision_graph->node_count;
        table_count = bomb_table->count;

        int (*box_reach)[DECISION_MAX_REACH_NODES] =
            (int (*)[DECISION_MAX_REACH_NODES])solver_malloc(sizeof(int) * MAX_BOXES * DECISION_MAX_REACH_NODES);
        int (*target_reach)[DECISION_MAX_REACH_NODES] =
            (int (*)[DECISION_MAX_REACH_NODES])solver_malloc(sizeof(int) * MAX_TARGETS * DECISION_MAX_REACH_NODES);
        int* box_reach_count =
            (int*)solver_malloc(sizeof(int) * MAX_BOXES);
        int* target_reach_count =
            (int*)solver_malloc(sizeof(int) * MAX_TARGETS);
        int (*bomb_reach)[DECISION_MAX_REACH_NODES] =
            (int (*)[DECISION_MAX_REACH_NODES])solver_malloc(sizeof(int) * MAX_BOXES * DECISION_MAX_REACH_NODES);
        int* bomb_reach_count =
            (int*)solver_malloc(sizeof(int) * MAX_BOXES);

        if (box_reach && target_reach && box_reach_count && target_reach_count &&
            bomb_reach && bomb_reach_count) {
            memset(box_reach_count, 0, sizeof(int) * MAX_BOXES);
            memset(target_reach_count, 0, sizeof(int) * MAX_TARGETS);
            memset(bomb_reach_count, 0, sizeof(int) * MAX_BOXES);

            for (int box_slot = 0; box_slot < before.active_box_count; ++box_slot) {
                int bi = before.active_box_indices[box_slot];
                int box_node = decision_node_for_cell(*decision_graph, boxes[bi].pos);
                if (box_node < 0) continue;
                decision_collect_reachable_with_deltas(*decision_graph,
                                                       &box_node,
                                                       1,
                                                       applied_deltas,
                                                       applied_delta_count,
                                                       true,
                                                       box_reach[box_slot],
                                                       &box_reach_count[box_slot],
                                                       DECISION_MAX_REACH_NODES);
            }

            for (int target_slot = 0; target_slot < before.target_count; ++target_slot) {
                int target_node = decision_node_for_cell(*decision_graph,
                                                         targets[target_slot].pos);
                if (target_node < 0) continue;
                decision_collect_reachable_with_deltas(*decision_graph,
                                                       &target_node,
                                                       1,
                                                       applied_deltas,
                                                       applied_delta_count,
                                                       false,
                                                       target_reach[target_slot],
                                                       &target_reach_count[target_slot],
                                                       DECISION_MAX_REACH_NODES);
            }

            for (int bomb_slot = 0; bomb_slot < bomb_count && bomb_slot < MAX_BOXES; ++bomb_slot) {
                int bomb_node = decision_node_for_cell(*decision_graph, bombs[bomb_slot]);
                if (bomb_node < 0) continue;
                decision_collect_reachable_with_deltas(*decision_graph,
                                                       &bomb_node,
                                                       1,
                                                       applied_deltas,
                                                       applied_delta_count,
                                                       true,
                                                       bomb_reach[bomb_slot],
                                                       &bomb_reach_count[bomb_slot],
                                                       DECISION_MAX_REACH_NODES);
            }

            int* wall_order =
                (int*)solver_malloc(sizeof(int) * DECISION_MAX_BOMB_DELTAS);
            int* wall_order_score =
                (int*)solver_malloc(sizeof(int) * DECISION_MAX_BOMB_DELTAS);
            int (*wall_bomb_order)[MAX_BOXES] =
                (int (*)[MAX_BOXES])solver_malloc(sizeof(int) * DECISION_MAX_BOMB_DELTAS * MAX_BOXES);
            int* wall_bomb_order_count =
                (int*)solver_malloc(sizeof(int) * DECISION_MAX_BOMB_DELTAS);
            uint8_t* wall_scored =
                (uint8_t*)solver_malloc(sizeof(uint8_t) * DECISION_MAX_BOMB_DELTAS);
            uint8_t* wall_accepted =
                (uint8_t*)solver_malloc(sizeof(uint8_t) * DECISION_MAX_BOMB_DELTAS);
            int* wall_score_cache =
                (int*)solver_malloc(sizeof(int) * DECISION_MAX_BOMB_DELTAS);
            uint8_t* wall_sent_to_verify =
                (uint8_t*)solver_malloc(sizeof(uint8_t) * DECISION_MAX_BOMB_DELTAS);
            int wall_order_count = 0;
            if (wall_order && wall_order_score && wall_bomb_order &&
                wall_bomb_order_count && wall_scored && wall_accepted &&
                wall_score_cache && wall_sent_to_verify) {
                for (int i = 0; i < DECISION_MAX_BOMB_DELTAS; ++i) {
                    wall_bomb_order_count[i] = 0;
                    wall_scored[i] = 0;
                    wall_accepted[i] = 0;
                    wall_score_cache[i] = 0;
                    wall_sent_to_verify[i] = 0;
                }
                for (int di = 0; di < bomb_table->count; ++di) {
                    const DecisionBombDelta& delta = bomb_table->deltas[di];
                    if (!delta.valid) continue;
                    int best_dist = CLASSIC_INF_COST;
                    for (int b = 0; b < bomb_count; ++b) {
                        if (wall_bomb_order_count[di] >= MAX_BOXES) break;
                        int d = bomb_wall_order_cost(bombs[b], delta.wall);
                        int bpos = wall_bomb_order_count[di];
                        while (bpos > 0 &&
                               bomb_wall_order_cost(bombs[wall_bomb_order[di][bpos - 1]],
                                                    delta.wall) > d) {
                            wall_bomb_order[di][bpos] =
                                wall_bomb_order[di][bpos - 1];
                            --bpos;
                        }
                        if (wall_bomb_order_count[di] < MAX_BOXES) {
                            wall_bomb_order[di][bpos] = b;
                            ++wall_bomb_order_count[di];
                        }
                        if (d < best_dist) {
                            best_dist = d;
                        }
                    }
                    int pos = wall_order_count;
                    while (pos > 0 && wall_order_score[pos - 1] > best_dist) {
                        wall_order[pos] = wall_order[pos - 1];
                        wall_order_score[pos] = wall_order_score[pos - 1];
                        --pos;
                    }
                    wall_order[pos] = di;
                    wall_order_score[pos] = best_dist;
                    ++wall_order_count;
                }
            }

            for (int box_slot = 0;
                 box_slot < before.active_box_count &&
                 (!best.found || has_semantic_dependency);
                 ++box_slot) {
                if (box_reach_count[box_slot] <= 0) continue;
                for (int target_slot = 0;
                     target_slot < before.target_count &&
                     (!best.found || has_semantic_dependency);
                     ++target_slot) {
                    if (physical_before.can_reach[box_slot][target_slot]) continue;
                    if (before_box_any[box_slot] && before_target_any[target_slot]) continue;
                    if (target_reach_count[target_slot] <= 0) continue;

                    for (int oi = 0;
                         oi < wall_order_count &&
                         (!best.found || has_semantic_dependency);
                         ++oi) {
                        int di = wall_order[oi];
                        const DecisionBombDelta& delta = bomb_table->deltas[di];
                        if (!delta.valid) continue;
                        if (!has_semantic_dependency &&
                            semantic_preid_candidate_rejected(delta.wall, rejected)) {
                            continue;
                        }
                        if (wall_sent_to_verify[di]) continue;
                        bool overlaps_applied = false;
                        point overlap_removed[DECISION_MAX_BLAST_TILES];
                        int overlap_removed_count = 0;
                        auto add_overlap_removed = [&](point p) {
                            for (int oi = 0; oi < overlap_removed_count; ++oi) {
                                if (overlap_removed[oi] == p) return;
                            }
                            if (overlap_removed_count < DECISION_MAX_BLAST_TILES) {
                                overlap_removed[overlap_removed_count++] = p;
                            }
                        };
                        for (int ri = 0; ri < delta.removed_count; ++ri) {
                            add_overlap_removed(delta.removed[ri]);
                        }
                        for (int ai = 0; ai < applied_delta_count; ++ai) {
                            if (decision_delta_overlaps(delta, applied_deltas[ai])) {
                                overlaps_applied = true;
                                for (int ri = 0; ri < applied_deltas[ai].removed_count; ++ri) {
                                    add_overlap_removed(applied_deltas[ai].removed[ri]);
                                }
                            }
                        }
                        if (!overlaps_applied && wall_scored[di]) {
                            if (!wall_accepted[di]) continue;
                            for (int bo = 0; bo < wall_bomb_order_count[di]; ++bo) {
                                int bomb_slot = wall_bomb_order[di][bo];
                                const int* eval_bomb_reach = bomb_reach[bomb_slot];
                                int eval_bomb_reach_count = bomb_reach_count[bomb_slot];
                                if (eval_bomb_reach_count <= 0) continue;
                                if (!decision_delta_pushable_from_reach(delta,
                                                                        eval_bomb_reach,
                                                                        eval_bomb_reach_count)) {
                                    continue;
                                }
                                ++expansion_hits;
                                wall_sent_to_verify[di] = 1;
                                int prep_dist =
                                    heuristic(boxes[physical_before.active_box_indices[box_slot]].pos,
                                              delta.wall);
                                bool pair_prepare =
                                    before.can_reach[box_slot][target_slot] &&
                                    !physical_before.can_reach[box_slot][target_slot] &&
                                    !physical_before.perfect_matching &&
                                    prep_dist <= 4;
                                if (verify_wall_online(delta.wall,
                                                       wall_bomb_order[di],
                                                       wall_bomb_order_count[di],
                                                       wall_score_cache[di],
                                                       pair_prepare
                                                           ? "preid-pair-prepare-cached"
                                                           : "preid-cached-wall",
                                                       pair_prepare,
                                                       pair_prepare ? box_slot : -1,
                                                       pair_prepare ? 1 : 0)) {
                                    break;
                                }
                            }
                            continue;
                        }

                        const DecisionGraph* eval_graph = decision_graph;
                        const DecisionBombDelta* eval_delta = &delta;
                        const DecisionBombDelta* eval_applied = applied_deltas;
                        int eval_applied_count = applied_delta_count;
                        DecisionBombDelta local_delta;
                        memset(&local_delta, 0, sizeof(local_delta));
                        if (overlaps_applied) {
                            if (!build_local_delta_from_removed(*decision_graph,
                                                                delta.wall,
                                                                overlap_removed,
                                                                overlap_removed_count,
                                                                &local_delta)) {
                                continue;
                            }
                            eval_delta = &local_delta;
                        }

                        const int* eval_box_reach = box_reach[box_slot];
                        int eval_box_reach_count = box_reach_count[box_slot];
                        const int* eval_target_reach = target_reach[target_slot];
                        int eval_target_reach_count = target_reach_count[target_slot];

                        if (eval_applied_count == 0) {
                            int cheap_added_box = 0;
                            int cheap_added_target = 0;
                            bool cheap_bridge =
                                decision_delta_bridges(*eval_graph,
                                                       *eval_delta,
                                                       eval_box_reach,
                                                       eval_box_reach_count,
                                                       eval_target_reach,
                                                       eval_target_reach_count,
                                                       &cheap_added_box,
                                                       &cheap_added_target);
                            if (!cheap_bridge) {
                                if (!overlaps_applied) {
                                    wall_scored[di] = 1;
                                    wall_score_cache[di] = 0;
                                    wall_accepted[di] = 0;
                                }
                                continue;
                            }
                        }

                        bool direct_bridge = false;
                        int expansion_score =
                            decision_score_delta_expansion(*eval_graph,
                                                           *eval_delta,
                                                           eval_applied,
                                                           eval_applied_count,
                                                           eval_box_reach,
                                                           eval_box_reach_count,
                                                           eval_target_reach,
                                                           eval_target_reach_count,
                                                           &direct_bridge);
                        bool accepted_bridge = (direct_bridge && expansion_score > 0);
                        if (!overlaps_applied) {
                            wall_scored[di] = 1;
                            wall_score_cache[di] = expansion_score;
                            wall_accepted[di] = accepted_bridge ? 1 : 0;
                        }
                        if (!accepted_bridge) continue;
                        for (int bo = 0; bo < wall_bomb_order_count[di]; ++bo) {
                            int bomb_slot = wall_bomb_order[di][bo];
                            const int* eval_bomb_reach = bomb_reach[bomb_slot];
                            int eval_bomb_reach_count = bomb_reach_count[bomb_slot];
                            if (eval_bomb_reach_count <= 0) continue;
                            if (!decision_delta_pushable_from_reach(*eval_delta,
                                                                    eval_bomb_reach,
                                                                    eval_bomb_reach_count)) {
                                continue;
                            }
                            ++expansion_hits;
                            if (overlaps_applied) ++overlap_hits;
                            if (!overlaps_applied) wall_sent_to_verify[di] = 1;
                            int prep_dist =
                                heuristic(boxes[physical_before.active_box_indices[box_slot]].pos,
                                          eval_delta->wall);
                            bool pair_prepare =
                                before.can_reach[box_slot][target_slot] &&
                                !physical_before.can_reach[box_slot][target_slot] &&
                                !physical_before.perfect_matching &&
                                prep_dist <= 4;
                            if (verify_wall_online(eval_delta->wall,
                                                   wall_bomb_order[di],
                                                   wall_bomb_order_count[di],
                                                   expansion_score,
                                                   pair_prepare
                                                       ? "preid-pair-prepare"
                                                       : (overlaps_applied
                                                           ? "preid-overlap-delta"
                                                           : "preid-direct-bridge"),
                                                   pair_prepare,
                                                   pair_prepare ? box_slot : -1,
                                                   pair_prepare ? 1 : 0)) {
                                break;
                            }
                        }
                    }
                }
            }
            if (wall_order) solver_free(wall_order);
            if (wall_order_score) solver_free(wall_order_score);
            if (wall_bomb_order) solver_free(wall_bomb_order);
            if (wall_bomb_order_count) solver_free(wall_bomb_order_count);
            if (wall_scored) solver_free(wall_scored);
            if (wall_accepted) solver_free(wall_accepted);
            if (wall_score_cache) solver_free(wall_score_cache);
            if (wall_sent_to_verify) solver_free(wall_sent_to_verify);
        }
        if (box_reach) solver_free(box_reach);
        if (target_reach) solver_free(target_reach);
        if (box_reach_count) solver_free(box_reach_count);
        if (target_reach_count) solver_free(target_reach_count);
        if (bomb_reach) solver_free(bomb_reach);
        if (bomb_reach_count) solver_free(bomb_reach_count);
    }

    if ((has_semantic_dependency || !best.found ||
         best.gain_box_any <= 0 || best.gain_target_any <= 0) &&
        bomb_count > 0) {
        struct NearBombWallCand {
            point wall;
            int bomb_order[MAX_BOXES];
            int bomb_order_count;
            uint32_t blast_hash;
            uint8_t blast_count;
            int best_dist;
            int score;
        };
        SimpleVector<NearBombWallCand> near_cands;

        bool near_player_reach[32][32];
        compute_reachable(player, near_player_reach);
        auto near_bomb_has_initial_push_start = [&](int b) -> bool {
            if (b < 0 || b >= bomb_count) return false;
            const int dr4[4] = {-1, 1, 0, 0};
            const int dc4[4] = {0, 0, -1, 1};
            point bp = bombs[b];
            for (int k = 0; k < 4; ++k) {
                point start(bp.x + dr4[k], bp.y + dc4[k]);
                point dest(bp.x - dr4[k], bp.y - dc4[k]);
                if (start.x < 0 || start.x >= rows ||
                    start.y < 0 || start.y >= cols ||
                    dest.x < 0 || dest.x >= rows ||
                    dest.y < 0 || dest.y >= cols) {
                    continue;
                }
                if (!near_player_reach[start.x][start.y]) continue;
                if (is_wall(dest.x, dest.y)) continue;
                bool blocked = false;
                for (int ob = 0; ob < box_count; ++ob) {
                    if (boxes[ob].active && boxes[ob].pos == dest) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;
                for (int ob = 0; ob < bomb_count; ++ob) {
                    if (ob == b) continue;
                    if (bombs[ob] == dest) {
                        blocked = true;
                        break;
                    }
                }
                if (!blocked) return true;
            }
            return false;
        };

        auto blast_signature = [&](const SimpleVector<point>& removed,
                                   uint32_t* out_hash,
                                   uint8_t* out_count) -> void {
            uint32_t h = 2166136261u;
            for (int i = 0; i < removed.size; ++i) {
                h ^= (uint32_t)(uint8_t)removed[i].x;
                h *= 16777619u;
                h ^= (uint32_t)(uint8_t)removed[i].y;
                h *= 16777619u;
            }
            if (out_hash) *out_hash = h;
            if (out_count) {
                *out_count = (removed.size > 255) ? 255 : (uint8_t)removed.size;
            }
        };

        auto add_near_bomb_wall = [&](point wall) {
            if (wall.x <= 0 || wall.x >= rows - 1 ||
                wall.y <= 0 || wall.y >= cols - 1) {
                return;
            }
            if (!is_wall(wall.x, wall.y)) return;
            if (!has_semantic_dependency &&
                semantic_preid_candidate_rejected(wall, rejected)) {
                return;
            }
            for (int i = 0; i < near_cands.size; ++i) {
                if (near_cands[i].wall == wall) return;
            }

            SimpleVector<point> removed;
            collect_blast_tiles(wall, &removed,
                                /*skip_player=*/true,
                                /*skip_boxes=*/true);
            if (removed.empty()) return;
            uint32_t blast_hash = 0;
            uint8_t blast_count = 0;
            blast_signature(removed, &blast_hash, &blast_count);

            int cheap_best_dist = CLASSIC_INF_COST;
            for (int b = 0; b < bomb_count; ++b) {
                if (!near_bomb_has_initial_push_start(b)) continue;
                int d = bomb_wall_order_cost(bombs[b], wall);
                if (d < cheap_best_dist) cheap_best_dist = d;
            }
            if (cheap_best_dist >= CLASSIC_INF_COST) return;

            int order[MAX_BOXES];
            int order_count = 0;
            int best_dist = CLASSIC_INF_COST;
            int duplicate_slot = -1;
            for (int b = 0; b < bomb_count && order_count < MAX_BOXES; ++b) {
                int d = bomb_wall_order_cost(bombs[b], wall);
                if (d < best_dist) best_dist = d;
            }

            int focus_dist = CLASSIC_INF_COST;
            for (int bs = 0; bs < physical_before.active_box_count; ++bs) {
                if (physical_before_box_any[bs]) continue;
                int bi = physical_before.active_box_indices[bs];
                if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
                int d = heuristic(boxes[bi].pos, wall);
                if (d < focus_dist) focus_dist = d;
            }
            for (int ts = 0; ts < physical_before.target_count; ++ts) {
                if (physical_before_target_any[ts]) continue;
                int d = heuristic(targets[ts].pos, wall);
                if (d < focus_dist) focus_dist = d;
            }
            int focus_bonus = (focus_dist < CLASSIC_INF_COST)
                            ? (9000 - focus_dist * 700)
                            : 0;
            if (focus_bonus < 0) focus_bonus = 0;
            int score = 10000 + focus_bonus - cheap_best_dist * 200;

            for (int i = 0; i < near_cands.size; ++i) {
                if (near_cands[i].blast_hash == blast_hash &&
                    near_cands[i].blast_count == blast_count) {
                    duplicate_slot = i;
                    break;
                }
            }
            if (duplicate_slot >= 0 &&
                score <= near_cands[duplicate_slot].score &&
                cheap_best_dist >= near_cands[duplicate_slot].best_dist) {
                return;
            }

            order_count = 0;
            best_dist = CLASSIC_INF_COST;
            for (int b = 0; b < bomb_count && order_count < MAX_BOXES; ++b) {
                if (!near_bomb_has_initial_push_start(b)) continue;
                int d = bomb_wall_order_cost(bombs[b], wall);
                int pos = order_count;
                while (pos > 0 &&
                       bomb_wall_order_cost(bombs[order[pos - 1]], wall) > d) {
                    order[pos] = order[pos - 1];
                    --pos;
                }
                order[pos] = b;
                ++order_count;
                if (d < best_dist) best_dist = d;
            }
            if (order_count <= 0) return;

            score = 10000 + focus_bonus - best_dist * 200;
            NearBombWallCand candidate = {};
            candidate.wall = wall;
            candidate.bomb_order_count = order_count;
            candidate.blast_hash = blast_hash;
            candidate.blast_count = blast_count;
            candidate.best_dist = best_dist;
            candidate.score = score;
            for (int i = 0; i < order_count; ++i) {
                candidate.bomb_order[i] = order[i];
            }

            if (duplicate_slot >= 0) {
                if (score < near_cands[duplicate_slot].score &&
                    best_dist >= near_cands[duplicate_slot].best_dist) {
                    return;
                }
                near_cands[duplicate_slot] = candidate;
            } else {
                near_cands.push_back(candidate);
            }
        };

        for (int b = 0; b < bomb_count; ++b) {
            point bp = bombs[b];
            for (int r = bp.x - SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS;
                 r <= bp.x + SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS;
                 ++r) {
                for (int c = bp.y - SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS;
                     c <= bp.y + SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS;
                     ++c) {
                    point wall(r, c);
                    if (bomb_wall_order_cost(bp, wall) >
                        SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS) {
                        continue;
                    }
                    add_near_bomb_wall(wall);
                }
            }
        }

        for (int a = 0; a < near_cands.size - 1; ++a) {
            for (int b = a + 1; b < near_cands.size; ++b) {
                if (near_cands[b].score > near_cands[a].score) {
                    NearBombWallCand tmp = near_cands[a];
                    near_cands[a] = near_cands[b];
                    near_cands[b] = tmp;
                }
            }
        }

        int near_checks = 0;
        for (int i = 0; i < near_cands.size; ++i) {
            ++near_checks;
            verify_wall_online(near_cands[i].wall,
                               near_cands[i].bomb_order,
                               near_cands[i].bomb_order_count,
                               near_cands[i].score,
                               "preid-near-bomb-wall",
                               false,
                               -1,
                               0);
        }
        if (near_checks > 0) {
            SDBG_LOG("[PREID] near-bomb-wall checks=%d found=%d\n",
                       near_checks,
                       best.found ? 1 : 0);
        }
    }

    bool best_has_strong_progress =
        best.found &&
        best.gain_box_any > 0 &&
        best.gain_target_any > 0;

    if ((!best.found || !best_has_strong_progress) &&
        bomb_count > 0) {
        int chain_checks = 0;
        for (int bs = 0;
             bs < physical_before.active_box_count;
             ++bs) {
            if (initial_physical_box_any[bs]) continue;
            int bi = physical_before.active_box_indices[bs];
            if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;

            int chain_count = 0;
            point chain_walls[3] = {
                point(-1, -1), point(-1, -1), point(-1, -1)
            };
            uint32_t essential_mask = compute_essential_bombs(bi);
            eval_chain_for_box(bi,
                               grid,
                               rows,
                               cols,
                               essential_mask,
                               &chain_count,
                               chain_walls);
            if (chain_count <= 0) continue;

            point wall0 = chain_walls[0];
            if (wall0.x < 0 || !is_wall(wall0.x, wall0.y)) continue;
            SDBG_LOG("[PREID] chain-candidate box=%c slot=%d depth=%d wall0=(%d,%d) wall1=(%d,%d)\n",
                       boxes[bi].id,
                       bs,
                       chain_count,
                       wall0.x, wall0.y,
                       wall0.x + 1, wall0.y + 1);
            ++chain_checks;
            verify_wall_online(wall0,
                               RT_NULL,
                               0,
                               9000 + chain_count * 100,
                               "preid-stuck-chain",
                               true,
                               bs,
                               chain_count);
        }
        if (chain_checks > 0) {
            SDBG_LOG("[PREID] chain checks=%d found=%d\n",
                       chain_checks,
                       best.found ? 1 : 0);
        }
    }

    if (!best.found) {
        int chain_target_checks = 0;
        for (int ts = 0;
             ts < physical_before.target_count && !best.found;
             ++ts) {
            if (physical_before_target_any[ts]) continue;
            if (initial_physical_target_any[ts]) continue;
            for (int bs = 0;
                 bs < physical_before.active_box_count && !best.found;
                 ++bs) {
                int bi = physical_before.active_box_indices[bs];
                if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;

                int chain_count = 0;
                point chain_walls[3] = {
                    point(-1, -1), point(-1, -1), point(-1, -1)
                };
                uint32_t essential_mask = compute_essential_bombs(bi);
                eval_chain_for_box(bi,
                                   grid,
                                   rows,
                                   cols,
                                   essential_mask,
                                   &chain_count,
                                   chain_walls,
                                   targets[ts].pos);
                if (chain_count <= 0) continue;

                point wall0 = chain_walls[0];
                if (wall0.x < 0 || !is_wall(wall0.x, wall0.y)) continue;
                SDBG_LOG("[PREID] chain-target-candidate box=%c slot=%d target_slot=%d depth=%d wall0=(%d,%d) wall1=(%d,%d)\n",
                           boxes[bi].id,
                           bs,
                           ts,
                           chain_count,
                           wall0.x, wall0.y,
                           wall0.x + 1, wall0.y + 1);
                ++chain_target_checks;
                verify_wall_online(wall0,
                                   RT_NULL,
                                   0,
                                   9500 + chain_count * 100,
                                   "preid-stuck-target-chain",
                                   true,
                                   bs,
                                   chain_count);
            }
        }
        if (chain_target_checks > 0) {
            SDBG_LOG("[PREID] chain-target checks=%d found=%d\n",
                       chain_target_checks,
                       best.found ? 1 : 0);
        }
    }

    if (!best.found) {
        int chain_pair_checks = 0;
        int cmp_boxes = before.active_box_count < physical_before.active_box_count
                      ? before.active_box_count : physical_before.active_box_count;
        int cmp_targets = before.target_count < physical_before.target_count
                        ? before.target_count : physical_before.target_count;
        for (int bs = 0; bs < cmp_boxes && !best.found; ++bs) {
            int bi = physical_before.active_box_indices[bs];
            if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
            for (int ts = 0; ts < cmp_targets && !best.found; ++ts) {
                if (!before.can_reach[bs][ts]) continue;
                if (physical_before.can_reach[bs][ts]) continue;

                int chain_count = 0;
                point chain_walls[3] = {
                    point(-1, -1), point(-1, -1), point(-1, -1)
                };
                uint32_t essential_mask = compute_essential_bombs(bi);
                eval_chain_for_box(bi,
                                   grid,
                                   rows,
                                   cols,
                                   essential_mask,
                                   &chain_count,
                                   chain_walls,
                                   targets[ts].pos);
                if (chain_count <= 0) continue;

                point wall0 = chain_walls[0];
                if (wall0.x < 0 || !is_wall(wall0.x, wall0.y)) continue;
                SDBG_LOG("[PREID] chain-pair-candidate box=%c slot=%d target_slot=%d depth=%d wall0=(%d,%d) wall1=(%d,%d)\n",
                           boxes[bi].id,
                           bs,
                           ts,
                           chain_count,
                           wall0.x, wall0.y,
                           wall0.x + 1, wall0.y + 1);
                ++chain_pair_checks;
                verify_wall_online(wall0,
                                   RT_NULL,
                                   0,
                                   9800 + chain_count * 100,
                                   "preid-stuck-pair-chain",
                                   true,
                                   bs,
                                   chain_count);
            }
        }
        if (chain_pair_checks > 0) {
            SDBG_LOG("[PREID] chain-pair checks=%d found=%d\n",
                       chain_pair_checks,
                       best.found ? 1 : 0);
        }
    }

    SDBG_LOG("[PREID] decision nodes=%d bomb_table=%d expansion_hits=%d overlap_hits=%d verified=%d useful=%d bomb_astar=%d push_astar=%d\n",
               decision_nodes, table_count, expansion_hits, overlap_hits,
               verified_count, useful_verified, bomb_astar_trials,
               box_push_astar_trials);

    if (!best.found) return false;
    *out = best;
    return true;
}

bool SemanticSolver::semantic_preid_run_loop(bool* action_taken,
                                             int max_candidate_cost) {
#if !ENABLE_SEMANTIC_PREID_PLANNING
    if (action_taken) *action_taken = false;
    return true;
#else
    if (action_taken) *action_taken = false;
    if (game_mode == GAME_MODE_CLASSIC) return true;
    if (bomb_count <= 0) return true;
    if (box_count <= 0 || target_count <= 0) return true;

    SimpleVector<point> rejected_walls;
    DecisionBombDelta applied_deltas[MAX_BOXES];
    int applied_delta_count = 0;
    int initial_physical_box_any[MAX_BOXES] = {0};
    int initial_physical_target_any[MAX_TARGETS] = {0};
    PreIdReachabilityReport initial_physical =
        semantic_preid_evaluate_physical_reachability();
    for (int bs = 0; bs < initial_physical.active_box_count; ++bs) {
        for (int ts = 0; ts < initial_physical.target_count; ++ts) {
            if (!initial_physical.can_reach[bs][ts]) continue;
            initial_physical_box_any[bs] = 1;
            initial_physical_target_any[ts] = 1;
        }
    }
    int iteration = 0;
    while (true) {
        ++iteration;
        PreIdReachabilityReport before = semantic_preid_evaluate_reachability();
        semantic_preid_log_report(before, "before");
        if (before.perfect_matching) {
            PreIdReachabilityReport physical_before =
                semantic_preid_evaluate_physical_reachability();
            if (physical_before.perfect_matching) {
                solver_log("PreID ready: physical matching already feasible");
                SDBG_LOG("[PREID] ready reason=physical_perfect graph_match=%d/%d graph_reach=%d phys_reach=%d bombs=%d\n",
                           before.matched_count,
                           before.active_box_count,
                           before.reachable_count,
                           physical_before.reachable_count,
                           bomb_count);
                return true;
            }
            SDBG_LOG("[PREID] graph-perfect but physical-missing graph_match=%d/%d phys_match=%d/%d graph_reach=%d phys_reach=%d\n",
                       before.matched_count,
                       before.active_box_count,
                       physical_before.matched_count,
                       physical_before.active_box_count,
                       before.reachable_count,
                       physical_before.reachable_count);
        }
        if (bomb_count <= 0) {
            solver_log("PreID stop: no bombs left before perfect matching");
            SDBG_LOG("[PREID] stop reason=no_bombs before_match=%d/%d reach=%d\n",
                       before.matched_count,
                       before.active_box_count,
                       before.reachable_count);
            return true;
        }

        PreIdBombCandidate candidate;
        candidate.found = false;
        candidate.bomb_index = -1;
        candidate.wall = point(-1, -1);
        candidate.score = -CLASSIC_INF_COST;
        candidate.bomb_cost = CLASSIC_INF_COST;
        candidate.bomb_distance = CLASSIC_INF_COST;
        candidate.dependency_gain = 0;
        if (!semantic_preid_pick_bomb_candidate(before,
                                                rejected_walls,
                                                applied_deltas,
                                                applied_delta_count,
                                                initial_physical_box_any,
                                                initial_physical_target_any,
                                                max_candidate_cost,
                                                &candidate)) {
            if (before.perfect_matching) {
                solver_log("PreID stop: graph-perfect but no useful physical pre-bomb");
                SDBG_LOG("[PREID] stop reason=graph_perfect_no_prebomb graph_match=%d/%d reach=%d bombs=%d\n",
                           before.matched_count,
                           before.active_box_count,
                           before.reachable_count,
                           bomb_count);
            } else {
                solver_log("PreID stop: no executable useful bomb candidate");
                SDBG_LOG("[PREID] stop reason=no_candidate match=%d/%d reach=%d bombs=%d rejected=%d applied=%d\n",
                           before.matched_count,
                           before.active_box_count,
                           before.reachable_count,
                           bomb_count,
                           rejected_walls.size,
                           applied_delta_count);
            }
            return true;
        }

        if (s_preid_dependency_priority && candidate.dependency_gain <= 0) {
            SDBG_LOG("[PREID] yield reason=no-proven-dependency iter=%d wall1=(%d,%d)\n",
                       iteration,
                       candidate.wall.x + 1,
                       candidate.wall.y + 1);
            return true;
        }

        solver_log("PreID plan iter=%d wall=(%d,%d) bomb=%d score=%d cost=%d gain_box=%d gain_tgt=%d gain_reach=%d",
                   iteration,
                   candidate.wall.x + 1,
                   candidate.wall.y + 1,
                   candidate.bomb_index,
                   candidate.score,
                   candidate.bomb_cost,
                   candidate.gain_box_any,
                   candidate.gain_target_any,
                   candidate.gain_reach);
        int candidate_distance = candidate.route.route_distance;
        if (candidate_distance >= max_candidate_cost) {
            SDBG_LOG("[PREID] yield reason=distance_gate iter=%d wall1=(%d,%d) distance=%d max=%d\n",
                       iteration,
                       candidate.wall.x + 1,
                       candidate.wall.y + 1,
                       candidate_distance,
                       max_candidate_cost);
            return true;
        }

        DecisionBombDelta executed_delta;
        memset(&executed_delta, 0, sizeof(executed_delta));
        DecisionGraph* cached_graph = RT_NULL;
        DecisionBombTable* cached_table = RT_NULL;
        if (decision_ensure_cache(&cached_graph,
                                  &cached_table,
                                  applied_delta_count > 0) &&
            cached_table) {
            const DecisionBombDelta* cached_delta =
                decision_find_bomb_delta(*cached_table, candidate.wall);
            if (cached_delta) {
                executed_delta = *cached_delta;
            }
        }
        bool executed_overlaps = false;
        if (executed_delta.valid) {
            for (int ai = 0; ai < applied_delta_count; ++ai) {
                if (decision_delta_overlaps(executed_delta,
                                            applied_deltas[ai])) {
                    executed_overlaps = true;
                    break;
                }
            }
        }
        if (executed_overlaps || !executed_delta.valid) {
            DecisionGraph* current_graph =
                (DecisionGraph*)solver_malloc(sizeof(DecisionGraph));
            if (current_graph) {
                DecisionBombDelta current_delta;
                if (decision_build_graph(current_graph) &&
                    decision_build_bomb_delta(*current_graph,
                                              candidate.wall,
                                              &current_delta)) {
                    executed_delta = current_delta;
                }
                solver_free(current_graph);
            }
        }

        SDBG_LOG("[BOMBEXEC] source=preid iter=%d wall0=(%d,%d) wall1=(%d,%d) bomb=%d score=%d cost=%d\n",
                   iteration,
                   candidate.wall.x, candidate.wall.y,
                   candidate.wall.x + 1, candidate.wall.y + 1,
                   candidate.bomb_index,
                   candidate.score,
                   candidate.bomb_cost);
        bool interrupted_for_observation = false;
        if (execute_bomb_route(candidate.route,
                               true,
                               &interrupted_for_observation)) {
            if (action_taken) *action_taken = true;
            if (interrupted_for_observation) {
                SDBG_LOG("[PREID] yield reason=enroute_observation iter=%d wall1=(%d,%d)\n",
                           iteration,
                           candidate.wall.x + 1,
                           candidate.wall.y + 1);
                return true;
            }
            if (executed_delta.valid && applied_delta_count < MAX_BOXES) {
                applied_deltas[applied_delta_count++] = executed_delta;
            }
            capture_replay_frame();
            print_grid();
            PreIdReachabilityReport after_exec = semantic_preid_evaluate_reachability();
            semantic_preid_log_report(after_exec, "after-exec");
            SDBG_LOG("[PREID] yield reason=one_step iter=%d used=%d left=%d\n",
                       iteration,
                       1,
                       bomb_count);
            return true;
        }

        if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
            strncmp(last_action_status, "Move failed", 11) == 0) {
            solver_log("PreID abort: %s", last_action_status);
            return false;
        }

        solver_log("PreID reject wall=(%d,%d): %s",
                   candidate.wall.x + 1,
                   candidate.wall.y + 1,
                   last_action_status);
        rejected_walls.push_back(candidate.wall);
    }
#endif
}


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

bool SemanticSolver::execute_plan_step_by_step(const SimpleVector<Action>& raw_plan,
                                                float final_offset_x,
                                                float final_offset_y
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                                                , const point* observe_turn_target,
                                                bool* observe_turn_prepared
#endif
                                                ) {
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
    if (observe_turn_prepared) {
        *observe_turn_prepared = false;
    }
#endif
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

#if !DIAGONAL_MOVE_ENABLED
    auto reshape_move_runs_to_low_turns = [&]() -> bool {
        SimpleVector<Action> rebuilt;
        point sim_player = initial_player;
        int sim_car_dir = -1;
        point sim_boxes[MAX_BOXES];
        bool sim_box_active[MAX_BOXES];
        point sim_bombs[MAX_BOXES];
        int sim_bomb_count = bomb_count;

        for (int b = 0; b < MAX_BOXES; ++b) {
            sim_boxes[b] = (b < box_count) ? boxes[b].pos : point(-1, -1);
            sim_box_active[b] = (b < box_count) ? boxes[b].active : false;
            sim_bombs[b] = (b < bomb_count) ? bombs[b] : point(-1, -1);
        }

        auto append_move_to = [&](point p) {
            Action mv;
            mv.type = ActionType::MOVE;
            mv.pos = p;
            mv.box_char = 0;
            mv.player_to = p;
            rebuilt.push_back(mv);
        };

        auto append_original_move_run = [&](int begin, int end) {
            for (int k = begin; k < end; ++k) {
                rebuilt.push_back(plan[k]);
            }
        };

        auto build_walk_obstacles = [&](SimpleVector<point>& obstacles) {
            obstacles.clear();
            for (int b = 0; b < box_count; ++b) {
                if (sim_box_active[b] &&
                    sim_boxes[b].x >= 0 && sim_boxes[b].y >= 0) {
                    obstacles.push_back(sim_boxes[b]);
                }
            }
            for (int b = 0; b < sim_bomb_count; ++b) {
                obstacles.push_back(sim_bombs[b]);
            }
        };

        auto original_move_steps = [&](int begin, int end, point from) -> int {
            int steps = 0;
            point p = from;
            for (int k = begin; k < end; ++k) {
                steps += abs(plan[k].pos.x - p.x) + abs(plan[k].pos.y - p.y);
                p = plan[k].pos;
            }
            return steps;
        };

        auto update_car_dir_from_path = [&](const SimpleVector<point>& path) {
            for (int k = 1; k < path.size; ++k) {
                int d = movement_dir_index(path[k - 1], path[k]);
                if (d >= 0) sim_car_dir = d;
            }
        };

        auto update_car_dir_from_move_run = [&](int begin, int end, point from) {
            point p = from;
            for (int k = begin; k < end; ++k) {
                int d = movement_dir_index(p, plan[k].pos);
                if (d >= 0) sim_car_dir = d;
                p = plan[k].pos;
            }
        };

        auto update_pushed_box = [&](const Action& a, point object_from) -> int {
            for (int b = 0; b < box_count; ++b) {
                if (sim_box_active[b] && sim_boxes[b] == object_from) {
                    sim_boxes[b] = a.pos;
                    return b;
                }
            }
            for (int b = 0; b < box_count; ++b) {
                if (sim_box_active[b] && sim_boxes[b] == a.player_to) {
                    sim_boxes[b] = a.pos;
                    return b;
                }
            }
            return -1;
        };

        auto update_pushed_bomb = [&](const Action& a, point object_from) {
            for (int b = 0; b < sim_bomb_count; ++b) {
                if (sim_bombs[b] == object_from) {
                    sim_bombs[b] = a.pos;
                    return;
                }
            }
            for (int b = 0; b < sim_bomb_count; ++b) {
                if (sim_bombs[b] == a.player_to) {
                    sim_bombs[b] = a.pos;
                    return;
                }
            }
        };

        auto remove_exploded_bomb = [&](point center) {
            for (int b = 0; b < sim_bomb_count; ++b) {
                if (sim_bombs[b] == center) {
                    if (b < sim_bomb_count - 1) sim_bombs[b] = sim_bombs[sim_bomb_count - 1];
                    --sim_bomb_count;
                    return;
                }
            }
            for (int b = 0; b < sim_bomb_count; ++b) {
                if (heuristic(sim_bombs[b], center) <= 1) {
                    if (b < sim_bomb_count - 1) sim_bombs[b] = sim_bombs[sim_bomb_count - 1];
                    --sim_bomb_count;
                    return;
                }
            }
        };

        int i = 0;
        while (i < plan.size) {
            if (plan[i].type == ActionType::MOVE) {
                int run_begin = i;
                int run_end = i;
                point run_target = sim_player;
                while (run_end < plan.size && plan[run_end].type == ActionType::MOVE) {
                    run_target = plan[run_end].pos;
                    ++run_end;
                }

                SimpleVector<point> obstacles;
                build_walk_obstacles(obstacles);
                SimpleVector<point> low_turn_path = bfs_path(sim_player, run_target, obstacles, sim_car_dir);
                int old_steps = original_move_steps(run_begin, run_end, sim_player);
                bool use_low_turn_path = false;
                if (low_turn_path.size > 0 &&
                    low_turn_path[0] == sim_player &&
                    low_turn_path[low_turn_path.size - 1] == run_target &&
                    low_turn_path.size - 1 <= old_steps) {
                    use_low_turn_path = true;
                }

                if (use_low_turn_path) {
                    for (int k = 1; k < low_turn_path.size; ++k) {
                        append_move_to(low_turn_path[k]);
                    }
                    update_car_dir_from_path(low_turn_path);
                } else {
                    append_original_move_run(run_begin, run_end);
                    update_car_dir_from_move_run(run_begin, run_end, sim_player);
                }
                sim_player = run_target;
                i = run_end;
                continue;
            }

            Action a = plan[i];
            rebuilt.push_back(a);
            if (a.type == ActionType::PUSH) {
                int action_dir = movement_dir_index(sim_player, a.player_to);
                if (action_dir >= 0) sim_car_dir = action_dir;
                point push_dir = normalize_axis_step(sim_player, a.player_to);
                point object_from(sim_player.x + push_dir.x, sim_player.y + push_dir.y);
                int box_idx = -1;
                if (a.box_char == '*') {
                    update_pushed_bomb(a, object_from);
                } else {
                    box_idx = update_pushed_box(a, object_from);
                    if (box_idx < 0) {
                        rt_snprintf(last_action_status, sizeof(last_action_status),
                                    "Push object missing at (%d,%d)",
                                    object_from.x + 1, object_from.y + 1);
                        return false;
                    }
                    if (box_idx >= 0 &&
                        box_reached_completion_target(box_idx, a.pos)) {
                        bool pushed_again = false;
                        for (int j = i + 1; j < plan.size; ++j) {
                            if (plan[j].type == ActionType::PUSH &&
                                plan[j].player_to == a.pos) {
                                pushed_again = true;
                                break;
                            }
                        }
                        if (!pushed_again) sim_box_active[box_idx] = false;
                    }
                }
                sim_player = a.player_to;
            } else if (a.type == ActionType::EXPLODE) {
                int action_dir = movement_dir_index(sim_player, a.player_to);
                if (action_dir >= 0) sim_car_dir = action_dir;
                remove_exploded_bomb(a.pos);
                sim_player = a.player_to;
            }
            ++i;
        }

        plan = optimizePathNodes(rebuilt, initial_player);
        return true;
    };
    if (!reshape_move_runs_to_low_turns()) {
        return false;
    }
    if (plan.empty() && (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
        Action stay;
        stay.type = ActionType::MOVE;
        stay.pos = player;
        stay.box_char = 0;
        stay.player_to = player;
        plan.push_back(stay);
    }
#else
    if (plan.empty() && (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
        Action stay;
        stay.type = ActionType::MOVE;
        stay.pos = player;
        stay.box_char = 0;
        stay.player_to = player;
        plan.push_back(stay);
    }
    if (!safe_any_angle_rebuild_move_runs(plan, initial_player,
                                          final_offset_x, final_offset_y)) {
        return false;
    }
#endif

    // The execution plan is final here. Mark straight MOVE -> PUSH joins once
    // so the approach and push run as one physical segment. Observation paths
    // are executed as separate prefix/suffix plans, and the pending-point guard
    // prevents a join at an as-yet unobserved semantic waypoint.
    SimpleVector<uint8_t> final_move_push_merge;
    for (int i = 0; i < plan.size; ++i) {
        final_move_push_merge.push_back(0u);
    }
    auto is_pending_observation_point = [&](point p) -> bool {
        if (game_mode == GAME_MODE_CLASSIC) return false;
        for (int b = 0; b < box_count; ++b) {
            if (boxes[b].active && !boxes[b].verified &&
                heuristic(p, boxes[b].pos) == 1) {
                return true;
            }
        }
        for (int t = 0; t < target_count; ++t) {
            if (!targets[t].verified && heuristic(p, targets[t].pos) == 1) {
                return true;
            }
        }
        return false;
    };
    point final_scan_player = initial_player;
    for (int i = 0; i < plan.size; ++i) {
        const Action& current = plan[i];
        if (current.type == ActionType::MOVE && (i + 1) < plan.size) {
            const Action& next = plan[i + 1];
            if (next.type == ActionType::PUSH &&
#if DIAGONAL_MOVE_ENABLED
                current.box_char != SAFE_ANY_ANGLE_STOP_AFTER &&
#endif
                !is_pending_observation_point(current.pos)) {
                point move_dir = normalize_axis_step(final_scan_player, current.pos);
                point push_dir = normalize_axis_step(current.pos, next.player_to);
                if (point_manhattan_len(move_dir) == 1 &&
                    point_manhattan_len(push_dir) == 1 &&
                    move_dir == push_dir) {
                    final_move_push_merge[i] = 1u;
                }
            }
        }
        if (current.type == ActionType::MOVE) {
            final_scan_player = current.pos;
        } else if (current.type == ActionType::PUSH ||
                   current.type == ActionType::EXPLODE) {
            final_scan_player = current.player_to;
        }
    }

    SimpleVector<int> straight_run_start;
    SimpleVector<int> straight_run_end;
    SimpleVector<point> straight_run_motion_target;
    for (int i = 0; i < plan.size; ++i) {
        straight_run_start.push_back(i);
        straight_run_end.push_back(i);
        straight_run_motion_target.push_back(action_player_target(plan[i]));
    }
#if DIAGONAL_MOVE_ENABLED
    auto exact_segment_direction = [&](point from, point to) -> point {
        int dr = (int)to.x - (int)from.x;
        int dc = (int)to.y - (int)from.y;
        if (dr == 0 && dc == 0) return point(0, 0);
        int a = solver_fast_abs(dr);
        int b = solver_fast_abs(dc);
        while (b != 0) {
            int remainder = a % b;
            a = b;
            b = remainder;
        }
        int divisor = a > 0 ? a : 1;
        return point((int8_t)(dr / divisor), (int8_t)(dc / divisor));
    };
#endif
    point straight_scan_player = initial_player;
    int straight_index = 0;
    while (straight_index < plan.size) {
        int first_unit_end = final_move_push_merge[straight_index]
                           ? straight_index + 1
                           : straight_index;
        point first_target = action_player_target(plan[first_unit_end]);
#if DIAGONAL_MOVE_ENABLED
        point run_dir = exact_segment_direction(straight_scan_player, first_target);
#else
        point run_dir = normalize_axis_step(straight_scan_player, first_target);
#endif
        int last_unit_end = first_unit_end;
        point last_target = first_target;
        int next_index = first_unit_end + 1;

        while ((run_dir.x != 0 || run_dir.y != 0) && next_index < plan.size) {
            if (is_pending_observation_point(last_target)) break;
#if DIAGONAL_MOVE_ENABLED
            if (plan[last_unit_end].type == ActionType::MOVE &&
                plan[last_unit_end].box_char == SAFE_ANY_ANGLE_STOP_AFTER) break;
#endif
            int next_unit_end = final_move_push_merge[next_index]
                              ? next_index + 1
                              : next_index;
            point next_target = action_player_target(plan[next_unit_end]);
#if DIAGONAL_MOVE_ENABLED
            point next_dir = exact_segment_direction(last_target, next_target);
#else
            point next_dir = normalize_axis_step(last_target, next_target);
#endif
            if (next_dir != run_dir) break;
            last_unit_end = next_unit_end;
            last_target = next_target;
            next_index = next_unit_end + 1;
        }

        int unit_index = straight_index;
        while (unit_index <= last_unit_end) {
            straight_run_start[unit_index] = straight_index;
            straight_run_end[unit_index] = last_unit_end;
            straight_run_motion_target[unit_index] = last_target;
            if (final_move_push_merge[unit_index]) {
                straight_run_start[unit_index + 1] = straight_index;
                straight_run_end[unit_index + 1] = last_unit_end;
                straight_run_motion_target[unit_index + 1] = last_target;
                unit_index += 2;
            } else {
                ++unit_index;
            }
        }
        straight_scan_player = last_target;
        straight_index = last_unit_end + 1;
    }

#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
    int observe_move_turn_run_start = -1;
    point observe_move_turn_observe_pos(-1, -1);
    if (observe_turn_target != 0 && !ODOM_ONLY_MOTION_ENABLED && !plan.empty()) {
        observe_move_turn_observe_pos = action_player_target(plan[plan.size - 1]);
        if (semantic_observation_pose_is_valid(observe_move_turn_observe_pos,
                                               *observe_turn_target)) {
            point candidate_player = initial_player;
            int candidate_index = 0;
            int candidate_order = 0;
            int best_dist_sq = -1;

            while (candidate_index < plan.size) {
                int candidate_end = straight_run_end[candidate_index];
                point candidate_target = straight_run_motion_target[candidate_index];
                const Action& candidate_motion = plan[candidate_end];
                int candidate_dx = candidate_target.x - candidate_player.x;
                int candidate_dy = candidate_target.y - candidate_player.y;
                int candidate_manhattan = abs(candidate_dx) + abs(candidate_dy);
                int candidate_dist_sq = candidate_dx * candidate_dx + candidate_dy * candidate_dy;
                bool anchor_proven = (candidate_order == 0 ||
                                      candidate_end == plan.size - 1 ||
                                      candidate_manhattan >= 2);

                if (candidate_motion.type == ActionType::MOVE &&
                    anchor_proven && candidate_dist_sq > best_dist_sq) {
                    observe_move_turn_run_start = candidate_index;
                    best_dist_sq = candidate_dist_sq;
                }
                candidate_player = candidate_target;
                candidate_index = candidate_end + 1;
                ++candidate_order;
            }
            if (observe_move_turn_run_start >= 0) {
                SDBG_LOG("[OBS-MOVE-TURN] select run=%d target=(%d,%d) object=(%d,%d) dist_sq=%d\n",
                         observe_move_turn_run_start,
                         observe_move_turn_observe_pos.x + 1,
                         observe_move_turn_observe_pos.y + 1,
                         observe_turn_target->x + 1,
                         observe_turn_target->y + 1,
                         best_dist_sq);
            }
        }
    }
#endif

    if (!prepare_pending_collision_margin_recenter_for_plan(plan,
                                                            0,
                                                            final_offset_x,
                                                            final_offset_y,
                                                            "step_plan")) {
        return false;
    }

    point straight_run_synced_player(-1, -1);
    int straight_run_synced_end = -1;
    /* 上一 run 是否也是“单格换向 run”（连续绕箱换向链的中段标志）。
     * 只在 run 起点随当前 run 是否为单格换向更新，用于区分“连续单格换向 run 链”
     * 的入口（应判稳+ABS 锚定）与链内后续（走纯 odom）。 */
    bool prev_run_was_single_grid_corner = false;
    for(int i=0; i<plan.size; ++i) {
        if (i > 0 && straight_run_start[i] == i &&
            !prepare_pending_collision_margin_recenter_for_plan(plan,
                                                                i,
                                                                final_offset_x,
                                                                final_offset_y,
                                                                "step_action")) {
            return false;
        }
        Action action = plan[i];
        bool merged_with_push = final_move_push_merge[i] != 0u;
        const Action& effective_action = merged_with_push ? plan[i + 1] : plan[i];
        int unit_end_index = i + (merged_with_push ? 1 : 0);
        int run_start_index = straight_run_start[i];
        int run_end_index = straight_run_end[run_start_index];
        bool is_straight_run_start = i == run_start_index;
        bool is_straight_run_end = unit_end_index == run_end_index;
        bool suppress_intermediate_capture = !is_straight_run_end;
        const Action& motion_action = is_straight_run_start
                                    ? plan[run_end_index]
                                    : effective_action;
        float move_reposition_row_offset_grid = 0.0f;
        float move_reposition_col_offset_grid = 0.0f;
        float push_target_row_offset_grid = 0.0f;
        float push_target_col_offset_grid = 0.0f;
        PushRepositionPathAnalysis move_reposition_analysis = {};
        bool move_reposition_applied = is_straight_run_start &&
            get_move_reposition_margin_offset(plan,
                                              initial_player,
                                              i,
                                              &move_reposition_row_offset_grid,
                                              &move_reposition_col_offset_grid,
                                              &move_reposition_analysis);
        const char* push_target_margin_tag = "push_normal";
        int effective_action_index = is_straight_run_start
                                   ? run_end_index
                                   : unit_end_index;
        bool push_target_margin_applied = is_straight_run_start &&
            get_push_collision_margin_offset(plan,
                                             initial_player,
                                             effective_action_index,
                                             &push_target_row_offset_grid,
                                             &push_target_col_offset_grid,
                                             &push_target_margin_tag);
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
        point state_target_pos = player;
        
        if (action.type == ActionType::MOVE) {
            state_target_pos = merged_with_push ? effective_action.player_to : action.pos;
            if (merged_with_push && debug_stats) {
                SDBG_LOG("[PATH-MERGE] move_to=(%d,%d) push_to=(%d,%d) object_to=(%d,%d)\n",
                         action.pos.x + 1, action.pos.y + 1,
                         effective_action.player_to.x + 1, effective_action.player_to.y + 1,
                         effective_action.pos.x + 1, effective_action.pos.y + 1);
            }
        } else if (action.type == ActionType::PUSH || action.type == ActionType::EXPLODE) {
            state_target_pos = action.player_to;
        }
        point target_pos = is_straight_run_start
                         ? straight_run_motion_target[run_start_index]
                         : state_target_pos;

        if (move_reposition_applied) {
            point offset_dir = margin_offset_dir_from_grid(move_reposition_row_offset_grid,
                                                           move_reposition_col_offset_grid);
            float offset_distance_grid = fabsf(move_reposition_row_offset_grid) +
                                         fabsf(move_reposition_col_offset_grid);
            point next_dir = next_action_step_dir(plan, i, target_pos);
            point approach_dir = normalize_axis_step(player, target_pos);
            if (!collision_margin_offset_is_safe(target_pos,
                                                 offset_dir,
                                                 offset_distance_grid,
                                                 next_dir,
                                                 point(-1, -1),
                                                 "reposition") ||
                !collision_margin_entry_is_safe(target_pos,
                                                offset_dir,
                                                offset_distance_grid,
                                                approach_dir,
                                                point(-1, -1),
                                                "reposition")) {
                move_reposition_applied = false;
                move_reposition_row_offset_grid = 0.0f;
                move_reposition_col_offset_grid = 0.0f;
            }
        }
        if (push_target_margin_applied) {
            point offset_dir = margin_offset_dir_from_grid(push_target_row_offset_grid,
                                                           push_target_col_offset_grid);
            float offset_distance_grid = fabsf(push_target_row_offset_grid) +
                                         fabsf(push_target_col_offset_grid);
            point approach_dir = normalize_axis_step(player, target_pos);
            if (!collision_margin_offset_is_safe(target_pos,
                                                 offset_dir,
                                                 offset_distance_grid,
                                                 point(0, 0),
                                                 motion_action.pos,
                                                 push_target_margin_tag) ||
                !collision_margin_entry_is_safe(target_pos,
                                                offset_dir,
                                                offset_distance_grid,
                                                approach_dir,
                                                motion_action.pos,
                                                push_target_margin_tag)) {
                push_target_margin_applied = false;
                push_target_row_offset_grid = 0.0f;
                push_target_col_offset_grid = 0.0f;
            }
        }
        bool final_offset_applied = (is_straight_run_start &&
                                     motion_action.type == ActionType::MOVE &&
                                     run_end_index == plan.size - 1 &&
                                     (final_offset_x != 0.0f || final_offset_y != 0.0f));
        if (final_offset_applied) {
            point offset_dir = margin_offset_dir_from_grid(final_offset_y / GRID_Y_UNIT,
                                                           final_offset_x / GRID_X_UNIT);
            float offset_distance_grid = fabsf(final_offset_y / GRID_Y_UNIT) +
                                         fabsf(final_offset_x / GRID_X_UNIT);
            point approach_dir = normalize_axis_step(player, target_pos);
            if (!collision_margin_offset_is_safe(target_pos,
                                                 offset_dir,
                                                 offset_distance_grid,
                                                 point(0, 0),
                                                 point(-1, -1),
                                                 "final_offset") ||
                !collision_margin_entry_is_safe(target_pos,
                                                offset_dir,
                                                offset_distance_grid,
                                                approach_dir,
                                                point(-1, -1),
                                                "final_offset")) {
                final_offset_x = 0.0f;
                final_offset_y = 0.0f;
                final_offset_applied = false;
            }
        }
        
        // Construct move string
        char move_str[64];
        memset(move_str, 0, sizeof(move_str));
        
        int dx = target_pos.x - player.x;
        int dy = target_pos.y - player.y;
        float action_sync_offset_x = 0.0f;
        float action_sync_offset_y = 0.0f;
        bool motion_succeeded = false;
        bool move_reposition_executed = false;
        bool push_target_margin_executed = false;
        bool final_offset_executed = false;
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
        bool observe_move_turn_armed = false;
#endif
        bool move_needed = is_straight_run_start &&
                           (dx != 0 || dy != 0 ||
                            move_reposition_applied ||
                            push_target_margin_applied ||
                            final_offset_applied);
        
        if (move_needed) {
            char dir = 0;
            int dist = 0;
            
            if (dx < 0) { dir = 'U'; dist = -dx; }
            else if (dx > 0) { dir = 'D'; dist = dx; }
            else if (dy < 0) { dir = 'L'; dist = -dy; }
            else if (dy > 0) { dir = 'R'; dist = dy; }
            else {
                point offset_dir(0, 0);
                if (push_target_margin_applied) {
                    offset_dir = margin_offset_dir_from_grid(push_target_row_offset_grid,
                                                             push_target_col_offset_grid);
                } else if (final_offset_applied) {
                    offset_dir = margin_offset_dir_from_grid(final_offset_y / GRID_Y_UNIT,
                                                             final_offset_x / GRID_X_UNIT);
                } else if (move_reposition_applied) {
                    offset_dir = margin_offset_dir_from_grid(move_reposition_row_offset_grid,
                                                             move_reposition_col_offset_grid);
                }
                if (offset_dir.x < 0) dir = 'U';
                else if (offset_dir.x > 0) dir = 'D';
                else if (offset_dir.y < 0) dir = 'L';
                else if (offset_dir.y > 0) dir = 'R';
            }
            
            if (dist >= sizeof(move_str)) dist = sizeof(move_str) - 1;
            
            for(int k=0; k<dist; ++k) move_str[k] = dir;
            move_str[dist] = '\0';
#if DIAGONAL_MOVE_ENABLED
            if (dx != 0 && dy != 0) {
                /* 斜向：move_str 仅用于状态/日志显示，拼两个方向字符（首字符作 solver_next_dir）。
                 * 物理移动走下方既有视觉引导路径（先锚定后两轴直走），不经 move_str。 */
                char c1 = 0;
                if (dx < 0) c1 = 'U';
                else if (dx > 0) c1 = 'D';
                char c2 = 0;
                if (dy < 0) c2 = 'L';
                else if (dy > 0) c2 = 'R';
                move_str[0] = c1;
                move_str[1] = c2;
                move_str[2] = '\0';
            }
#endif

            // Optimized Status Update: Do NOT print "Move" to log, only to status header
            rt_snprintf(last_action_status, sizeof(last_action_status), "Move: %s", move_str);
            // PRINT_MSG("Move: %s -> (%d,%d)\n", move_str, target_pos.x + 1, target_pos.y + 1); // Disabled log flood
            if (debug_stats) SDBG_LOG("[MOVE EXEC] path=%s from=(%d,%d) to=(%d,%d) action=%d idx=%d/%d\n",
                       move_str,
                       player.x + 1, player.y + 1,
                       target_pos.x + 1, target_pos.y + 1,
                       (int)action.type, i + 1, plan.size);
            
            if (!dry_run) {
            // Update global target variables for display (1-based)
            solver_current_row = player.x + 1;
            solver_current_col = player.y + 1;
            solver_next_target_row = target_pos.x + 1;
            solver_next_target_col = target_pos.y + 1;
            solver_next_dir = move_str[0] ? move_str[0] : dir;

            MoveSegmentPreview preview = {'\0', 0u, 0u, VIS_GUIDE_SOLVER_ACTION_CLASS_NONE};
            preview.solver_planned_action_steps = (uint8_t)(abs(dx) + abs(dy));
            preview.solver_action_class =
                (motion_action.type == ActionType::MOVE)
                    ? VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE
                    : VIS_GUIDE_SOLVER_ACTION_CLASS_PUSH_EXPLODE;
            int preview_index = run_end_index + 1;
            /* 当前 run 是否为“单格换向 run”（单格 + run 后换向，绕箱逐格拐弯）。 */
            bool cur_is_single_grid_corner = false;
            if (preview_index < plan.size) {
                point preview_target = target_pos;
                Action next_action = plan[preview_index];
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

                cur_is_single_grid_corner =
                    (preview.next_dir != '\0' && preview.next_dir != dir &&
                     (abs(dx) + abs(dy)) == 1);
            }

            /* 只有“连续单格换向 run 链”的后续 run（上一个 run 也是单格换向）
             * 才标记 allow_corner_keep_speed=1 走纯 odom 旁路。
             * 链入口（上一个 run 不是单格换向）不标记：移动前仍走原有判稳等待
             * + ABS 锚定，建立正确基准后再进入纯 odom 链。
             * 多格直线 run 也保持原有 ABS 段前引导，避免直线斜走。
             * 注意：straight run 是一次整体移动，preview 在 run 起点设置，
             * 故此处用 run 总格数（abs(dx)+abs(dy)）判定是否为单格 run。 */
            if (is_straight_run_start) {
                bool mark_corner_skip = false;
#if VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED
                bool cur_is_multi_grid_push_corner =
                    (preview.next_dir != '\0' && preview.next_dir != dir &&
                     (abs(dx) + abs(dy)) >= 2 &&
                     (motion_action.type == ActionType::PUSH ||
                      motion_action.type == ActionType::EXPLODE));
                if (cur_is_multi_grid_push_corner) {
                    /* 孤立旁路段：多格推箱换向 run 也走纯 odom 旁路提速。
                     * 不依赖、也不延续单格换向链；跑完 prev 仍为 false，
                     * 故其后的单格换向 run 仍走主循环（判稳+ABS 锚定）。 */
                    mark_corner_skip = true;
                } else
#endif
                if (cur_is_single_grid_corner && prev_run_was_single_grid_corner) {
                    mark_corner_skip = true;
                }
                if (mark_corner_skip) {
                    preview.allow_corner_keep_speed = 1u;
                }
                /* 记录本 run 是否为单格换向，供下一个 run 判断链连续性。
                 * 多格推箱换向 run 的 cur_is_single_grid_corner=false → prev=false，
                 * 即它是孤立旁路段，不延续链。 */
                prev_run_was_single_grid_corner = cur_is_single_grid_corner;
            }
            move_set_segment_preview(&preview);

#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
            if (i == observe_move_turn_run_start &&
                preview.allow_corner_keep_speed == 0u &&
                motion_action.type == ActionType::MOVE &&
                observe_turn_target != 0) {
                float physical_target_deg = 0.0f;
                float heading_bias_adjust_deg = 0.0f;
                if (prepare_observation_move_turn(observe_move_turn_observe_pos,
                                                  *observe_turn_target,
                                                  &physical_target_deg,
                                                  &heading_bias_adjust_deg) &&
                    motion_observe_move_turn_request(physical_target_deg,
                                                     heading_bias_adjust_deg)) {
                    observe_move_turn_armed = true;
                    SDBG_LOG("[OBS-MOVE-TURN] arm run=%d physical=%d bias_x100=%d\n",
                             i,
                             (int)physical_target_deg,
                             (int)(heading_bias_adjust_deg * 100.0f));
                }
            }
#endif
            
            // 2026-06-13 [bucket-judgment-euclid] ???plan-step ??? ???dx铏?dy铏?閺囧じ鍞?dist==1
            //   鐠囷箒顫?semantic_solver_port.h::SHORT_BUCKET_EUCLID_MAX_GRID_SQ.
            //   瑜版挸澧?solver ???UDLR 閻╃顢? ???1 閺嶈壈顢戞稉娲祩閸欐ê瀵? 閺堫亝娼甸崝鐘虫灘???action 閻╁瓨甯撮悽鐔告櫏.
            /* The shared helper owns both bucket and four-way direction
             * selection. Passing the full segment delta is required for a
             * diagonal segment; axis-only plans retain the same input sign. */
            motion_set_segment_profile(dx, dy,
                (motion_action.type == ActionType::MOVE)
                    ? VIS_GUIDE_SOLVER_ACTION_CLASS_MOVE
                    : VIS_GUIDE_SOLVER_ACTION_CLASS_PUSH_EXPLODE);
            if (dx == 0 && dy == 0) {
                point offset_dir(0, 0);
                if (push_target_margin_applied) {
                    offset_dir = margin_offset_dir_from_grid(push_target_row_offset_grid,
                                                             push_target_col_offset_grid);
                } else if (final_offset_applied) {
                    offset_dir = margin_offset_dir_from_grid(final_offset_y / GRID_Y_UNIT,
                                                             final_offset_x / GRID_X_UNIT);
                } else if (move_reposition_applied) {
                    offset_dir = margin_offset_dir_from_grid(move_reposition_row_offset_grid,
                                                             move_reposition_col_offset_grid);
                }
                g_speed_pid_direction = motion_speed_pid_dir_from_global_dxdy(offset_dir.x,
                                                                              offset_dir.y);
            }
            
            // Call Physical Move
            if (motion_action.type == ActionType::MOVE &&
                ODOM_ONLY_MOTION_ENABLED &&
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
                move_reposition_executed = move_reposition_applied;
                final_offset_executed = final_offset_applied;
                SDBG_LOG("[MOVE-OFFSET] last step tgt=(%d,%d)\n", (int)target_physical_x, (int)target_physical_y);
                MoveResult move_result = move_to_position(target_physical_x, target_physical_y);
                SDBG_LOG("[MOVE-OFFSET] move ret=%d\n", (int)move_result);
                extern void move_stop(void);
                move_stop();
                if (move_result != MOVE_RESULT_REACHED) {
                    solver_log("Move failed: %s target=(%.1f,%.1f)",
                               move_result_name(move_result), target_physical_x, target_physical_y);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    motion_clear_segment_profile();
                    move_clear_segment_preview();
                    return false;
                }
            } else {
                MoveResult move_result;
                if (!ODOM_ONLY_MOTION_ENABLED) {
                    float vis_target_row = (float)(target_pos.x + 1);
                    float vis_target_col = (float)(target_pos.y + 1);
                    if (push_target_margin_applied) {
                        vis_target_row += push_target_row_offset_grid;
                        vis_target_col += push_target_col_offset_grid;
                        action_sync_offset_x += push_target_col_offset_grid * GRID_X_UNIT;
                        action_sync_offset_y += push_target_row_offset_grid * GRID_Y_UNIT;
                        push_target_margin_executed = true;
                        if (debug_stats) {
                            SDBG_LOG("[PUSH-REPOS] exec=step apply=push_target box=(%d,%d) to=(%d,%d)\n",
                                       motion_action.player_to.x + 1, motion_action.player_to.y + 1,
                                       motion_action.pos.x + 1, motion_action.pos.y + 1);
                        }
                    }
                    if (motion_action.type == ActionType::MOVE && move_reposition_applied) {
                        vis_target_row += move_reposition_row_offset_grid;
                        vis_target_col += move_reposition_col_offset_grid;
                        action_sync_offset_x += move_reposition_col_offset_grid * GRID_X_UNIT;
                        action_sync_offset_y += move_reposition_row_offset_grid * GRID_Y_UNIT;
                        move_reposition_executed = true;
                    }
                    if (final_offset_applied) {
                        vis_target_row += final_offset_y / GRID_Y_UNIT;
                        vis_target_col += final_offset_x / GRID_X_UNIT;
                        action_sync_offset_x += final_offset_x;
                        action_sync_offset_y += final_offset_y;
                        final_offset_executed = true;
                    }
                    solver_next_target_row = (int)(vis_target_row + 0.5f);
                    solver_next_target_col = (int)(vis_target_col + 0.5f);
                    bool visual_exec_ok = semantic_execute_visual_guided_float(
                                              vis_target_row,
                                              vis_target_col,
                                              (motion_action.type == ActionType::PUSH ||
                                               motion_action.type == ActionType::EXPLODE) ? 1u : 0u,
                                              &move_result);
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                    if (observe_move_turn_armed) {
                        bool activated = motion_observe_move_turn_finish() != 0;
                        if (observe_turn_prepared && activated) {
                            *observe_turn_prepared = true;
                        }
                        SDBG_LOG("[OBS-MOVE-TURN] finish run=%d activated=%d result=%s\n",
                                 i, activated ? 1 : 0, move_result_name(move_result));
                        observe_move_turn_armed = false;
                    }
#endif
                    if (!visual_exec_ok) {
                        motion_clear_segment_profile();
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
                    motion_clear_segment_profile();
                    move_clear_segment_preview();
                    return false;
                }
            }
            motion_succeeded = true;
            } // end if (!dry_run)

            motion_clear_segment_profile();
            move_clear_segment_preview();
        }
        
        point player_before_action = player;
        // A merged physical segment starts earlier, but the object is still
        // encountered immediately after the original MOVE endpoint.
        point player_before_state = merged_with_push ? action.pos : player_before_action;
        int state_action_index = i + (merged_with_push ? 1 : 0);

        // Update Internal State (Player)
        player = state_target_pos;
        if (is_straight_run_start) {
            straight_run_synced_player = target_pos;
            if (!handle_pose_sync_after_motion(straight_run_synced_player,
                                               target_pos,
                                               "after push/boom",
                                               action_sync_offset_x,
                                               action_sync_offset_y)) {
                return false;
            }
            straight_run_synced_end = run_end_index;
        }
        
        // Update Box/Bomb State
        if (effective_action.type == ActionType::PUSH) {
             rt_snprintf(last_action_status, sizeof(last_action_status), "PUSH %c to (%d,%d)", effective_action.box_char, effective_action.pos.x+1, effective_action.pos.y+1);
             point push_dir = normalize_axis_step(effective_action.player_to, effective_action.pos);
             point pushed_object_from((int8_t)(player_before_state.x + push_dir.x),
                                      (int8_t)(player_before_state.y + push_dir.y));
             
             if (effective_action.box_char == '*') {
                 // Find the bomb at its pre-push position. For merged long pushes,
                 // action.player_to is the final player position, not the original object cell.
                 bool bomb_found = false;
                 for(int b=0; b<bomb_count; ++b) {
                     if (bombs[b] == pushed_object_from) {
                         bombs[b] = effective_action.pos;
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
                         bombs[best_b] = effective_action.pos;
                         bomb_found = true;
                     } else {
                         if (debug_stats) SDBG_LOG("[SOLVER] WARNING: bomb not found at (%d,%d) for push\n",
                                    pushed_object_from.x+1, pushed_object_from.y+1);
                     }
                 }
             } else {
                 // Physical position uniquely identifies the pushed object.
                 bool box_updated = false;
                 int updated_box_index = -1;
                 for (int kb = 0; kb < box_count; ++kb) {
                     if (boxes[kb].active && boxes[kb].pos == pushed_object_from) {
                         boxes[kb].pos = effective_action.pos;
                         box_updated = true;
                         updated_box_index = kb;
                         break;
                     }
                 }
                 if (!box_updated) {
                     for (int kb = 0; kb < box_count; ++kb) {
                         if (boxes[kb].active && boxes[kb].pos == effective_action.player_to) {
                             boxes[kb].pos = effective_action.pos;
                             updated_box_index = kb;
                             box_updated = true;
                             break;
                         }
                     }
                 }
                 if (!box_updated) {
                     rt_snprintf(last_action_status, sizeof(last_action_status),
                                 "Push object missing at (%d,%d)",
                                 pushed_object_from.x + 1,
                                 pushed_object_from.y + 1);
                     return false;
                 }

                 // Position-based "last push" check: a later PUSH from the
                 // same position means the same box is pushed again.
                 // Safe with duplicate box IDs unlike char-based matching.
                 bool is_last_push = true;
                 for (int j = state_action_index + 1; j < plan.size; ++j) {
                     if (plan[j].type != ActionType::PUSH) {
                         continue;
                     }
                     point next_player_before = player_position_before_action(plan, initial_player, j);
                     point next_push_dir = normalize_axis_step(plan[j].player_to, plan[j].pos);
                     point next_object_from((int8_t)(next_player_before.x + next_push_dir.x),
                                            (int8_t)(next_player_before.y + next_push_dir.y));
                     if (next_object_from == effective_action.pos) {
                         is_last_push = false;
                         break;
                     }
                 }
                 if (is_last_push) {
                     if (box_reached_completion_target(updated_box_index, effective_action.pos) &&
                         updated_box_index >= 0 &&
                         boxes[updated_box_index].active &&
                         boxes[updated_box_index].pos == effective_action.pos) {
                         complete_box_at_target(updated_box_index, effective_action.pos);
                     }
                 }
             }
        } else if (effective_action.type == ActionType::EXPLODE) {
            PRINT_MSG("BOOM at (%d,%d)\n", effective_action.pos.x, effective_action.pos.y);
            rt_snprintf(last_action_status, sizeof(last_action_status), "EXPLODE at (%d,%d)", effective_action.pos.x+1, effective_action.pos.y+1);
            
            // 3x3 Explosion Logic
            // 2026-06-14 [bomb-radius] ???collect_blast_tiles / apply_blast_to_grid
            SimpleVector<point> tiles;
            collect_blast_tiles(effective_action.pos, &tiles, /*skip_player=*/true, /*skip_boxes=*/true);
            apply_blast_to_grid(grid, rows, cols, tiles);
            
            // Remove Bomb ???the preceding PUSH already moved the bomb to
            // action.pos (the wall), so search there, not target_pos.
            int bomb_idx = -1;
            for(int b=0; b<bomb_count; ++b) {
                if (bombs[b] == effective_action.pos) {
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
                     if (heuristic(bombs[k], effective_action.pos) <= 1) {
                         if (k < bomb_count - 1) bombs[k] = bombs[bomb_count - 1];
                         bomb_count--;
                         break;
                     }
                 }
            }

            // Player already at action.player_to from the preceding PUSH
            player = effective_action.player_to;
        }

        if (is_straight_run_end && straight_run_synced_end == run_end_index) {
            player = straight_run_synced_player;
        }

        // Visualize
        if (!suppress_intermediate_capture && path_capture) {
            if (path_capture->empty() || (*path_capture)[path_capture->size - 1] != player) {
                path_capture->push_back(player);
            }
        }
        if (is_straight_run_start) {
            committed_grid_distance_total +=
                (uint32_t)(abs(target_pos.x - player_before_action.x) +
                           abs(target_pos.y - player_before_action.y));
        }
        if (!suppress_intermediate_capture) capture_replay_frame();

        if (!suppress_intermediate_capture && g_demo_enabled) {
            print_grid();
            // my_sleep_ms(100); // Reduce delay
        }

        if (!suppress_intermediate_capture && !dry_run &&
            !semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_STEP,
                                               last_action_status)) {
            return false;
        }
        if (motion_succeeded) {
            commit_pending_collision_margin_recenter_merge("step_action");

            float residual_row_grid = 0.0f;
            float residual_col_grid = 0.0f;
            const char* residual_tag = 0;
            if (final_offset_executed) {
                residual_row_grid = final_offset_y / GRID_Y_UNIT;
                residual_col_grid = final_offset_x / GRID_X_UNIT;
                residual_tag = "observe";
            } else if (push_target_margin_executed) {
                residual_row_grid = push_target_row_offset_grid;
                residual_col_grid = push_target_col_offset_grid;
                residual_tag = push_target_margin_tag;
            } else if (move_reposition_executed) {
                residual_row_grid = move_reposition_row_offset_grid;
                residual_col_grid = move_reposition_col_offset_grid;
                residual_tag = "reposition";
            }

            point offset_dir = margin_offset_dir_from_grid(residual_row_grid,
                                                           residual_col_grid);
            if (point_manhattan_len(offset_dir) == 1) {
                point recenter_dir((int8_t)(-offset_dir.x),
                                   (int8_t)(-offset_dir.y));
                if (!defer_collision_margin_recenter(target_pos,
                                                     recenter_dir,
                                                     residual_tag)) {
                    return false;
                }
            }
        }
        if (merged_with_push) {
            ++i;
        }
    }
    
    // Update path_capture final position. Semantic box/target completion has
    // already been committed above; the caller captures the resulting frame.
    if (path_capture) {
        if (path_capture->empty() || (*path_capture)[path_capture->size - 1] != player) {
            path_capture->push_back(player);
        }
    }
    print_grid();
    if (g_demo_enabled && !dry_run) {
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
    uint8_t valid = visual_global_debug_get_status(&rx_seq, &applied_seq, &age_ms);

    if (!buf || buf_size == 0u) {
        return;
    }

    rt_snprintf(buf, buf_size, "abs=%s age=%u rx=%u ap=%u",
                valid ? "valid" : "stale",
                (unsigned int)age_ms,
                (unsigned int)rx_seq,
                (unsigned int)applied_seq);
}

static uint8_t solver_has_fresh_global_measurement(void)
{
    uint32_t rx_seq = 0u;
    uint32_t applied_seq = 0u;
    uint32_t age_ms = 0u;
    return visual_global_debug_get_status(&rx_seq, &applied_seq, &age_ms);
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
        // 閺夆晜鐟╅崳閿嬬瀹ュ棗惟 player 閻庨潧缍婄紞鍫ュ礆閹峰矈娼庢繛鏉戭儏閸╁矂鎯冮崟顏嗙Т缂傚喚鍣槐婵嬪棘闁稓鈹掗柡鍐﹀劚???闁伙絽鐭傚浼村及閸撗佷粵闁活亞鍠庨悿鍕媰閻ｅ苯浠???
        // 濞达絽妫滅换鎴﹀炊?DESYNC 閻犱讲鏅欑粭鍌滀沪閸屾粎褰岄柛妤€鍟挎禒鐘崇▔鐎ｎ亣瀚欓梺鎻掔У閺屽﹪骞掗妷褜鍚€闁挎稑鐭侀埀顒€濂旂粭澶愬及椤栨粍鍩涚紓渚囧幗婢х晫鎮扮仦鐐紜閻犱讲鈧啿鐏???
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


static float normalize_heading_deg_local(float angle_deg) {
    while (angle_deg > 180.0f) angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
static bool prepare_observation_move_turn(point observe_pos,
                                          point target_pos,
                                          float *physical_target_deg,
                                          float *heading_bias_adjust_deg)
{
    int dx = target_pos.x - observe_pos.x;
    int dy = target_pos.y - observe_pos.y;
    float target_angle = 0.0f;
    float physical_target;
    float delta;
    float abs_delta;
    float bias_adjust = 0.0f;

    if (dx > 0) target_angle = 0.0f;
    else if (dx < 0) target_angle = 180.0f;
    else if (dy > 0) target_angle = 90.0f;
    else if (dy < 0) target_angle = -90.0f;

    physical_target = normalize_heading_deg_local(target_angle - g_target_board_offset_deg);
    delta = normalize_heading_deg_local(physical_target - current_angle);
    abs_delta = fabsf(delta);

    if (abs_delta > TURN_ARRIVAL_THRESHOLD_DEG && abs_delta <= 90.0f) {
        bias_adjust = (delta > 0.0f)
                    ? TURN_FACE_BIAS_90_CCW_DEG
                    : -TURN_FACE_BIAS_90_CW_DEG;
    } else if (abs_delta > 90.0f) {
        bias_adjust = (delta > 0.0f)
                    ? TURN_FACE_BIAS_180_CCW_DEG
                    : -TURN_FACE_BIAS_180_CW_DEG;
    }

    if (physical_target_deg) {
        *physical_target_deg = physical_target;
    }
    if (heading_bias_adjust_deg) {
        *heading_bias_adjust_deg = bias_adjust;
    }
    return abs_delta > TURN_ARRIVAL_THRESHOLD_DEG;
}
#endif

struct SolverTurnPidState {
    int runtime_limit_enabled;
    int mode;
};

static SolverTurnPidState solver_turn_pid_enter(void) {
    SolverTurnPidState state;
    state.mode = motion_angle_pid_get_mode();
    state.runtime_limit_enabled = motion_angle_turn_runtime_limit_set(1);
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
    return state;
}

static void solver_turn_pid_leave(const SolverTurnPidState& state) {
    motion_angle_pid_set_mode(state.mode);
    motion_angle_turn_runtime_limit_set(state.runtime_limit_enabled);
}

static bool turn_to_physical_angle(float target_physical_angle) {
    float physical_target = normalize_heading_deg_local(target_physical_angle);
    float initial_err = normalize_heading_deg_local(physical_target - current_angle);
    bool rotated = fabsf(initial_err) >= TURN_ARRIVAL_THRESHOLD_DEG;

    set_position_integration(0);
    SolverTurnPidState turn_pid_state = solver_turn_pid_enter();
    AngleSetpoint = physical_target;

    for (int i = 0; i < 200; ++i) {
        float err = normalize_heading_deg_local(physical_target - current_angle);
        if (fabsf(err) < TURN_ARRIVAL_THRESHOLD_DEG) break;
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }

    move_stop();
    solver_turn_pid_leave(turn_pid_state);
    set_position_integration(1);
    return rotated;
}

static bool turn_to_angle(float target_angle) {
    float initial_err = target_angle - (current_angle + g_target_board_offset_deg);
    while (initial_err > 180.0f) initial_err -= 360.0f;
    while (initial_err < -180.0f) initial_err += 360.0f;
    bool rotated = fabsf(initial_err) >= TURN_ARRIVAL_THRESHOLD_DEG;

    // Use System PID to Turn
    set_position_integration(0); // Pause position integration during rotation
    SolverTurnPidState turn_pid_state = solver_turn_pid_enter();
    float physical_target = target_angle - g_target_board_offset_deg;
    while (physical_target > 180.0f) physical_target -= 360.0f;
    while (physical_target < -180.0f) physical_target += 360.0f;
    AngleSetpoint = physical_target;

    // Wait for completion (Timeout 4s)
    for(int i=0; i<200; ++i) {
        float err = target_angle - (current_angle + g_target_board_offset_deg);
        while(err > 180) err -= 360;
        while(err < -180) err += 360;

        if (abs(err) < TURN_ARRIVAL_THRESHOLD_DEG) break;

        // Ensure no manual velocity interferes
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }
    move_stop();
    solver_turn_pid_leave(turn_pid_state);
    set_position_integration(1); // Resume position integration
    return rotated;
}

#if POSITION_LOOP_EXPERIMENT_ENABLED
extern "C" int solver_turn_to_virtual_angle(float target_angle)
{
    return turn_to_angle(target_angle) ? 1 : 0;
}
#endif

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

//    float target_angle = 0;
//    if (dx > 0) target_angle = 0.0f;      // Down
//    else if (dx < 0) target_angle = 180.0f; // Up
//    else if (dy > 0) target_angle = 90.0f;  // Right
//    else if (dy < 0) target_angle = -90.0f; // Left

//    return turn_to_angle(target_angle);
//}
	//---------------------------------------
    float target_angle = 0;
    if (dx > 0) target_angle = 0.0f;      // Down
    else if (dx < 0) target_angle = 180.0f; // Up
    else if (dy > 0) target_angle = 90.0f;  // Right
    else if (dy < 0) target_angle = -90.0f; // Left

    // 2026-06-05: turn_to_angle 閸撳秶娈?current_angle 闁氨鏁ら崑蹇曠枂.
    //   娴犵粯鍓?current 鐠ч鍋? ???鐎圭偤妾弮瀣祮閺傜懓鎮?+ 鐟欐帒瀹?閸掑棛琚? 4 ???case 閸氬嫯鍤滄稉鈧稉顏勭暞.
    //   閻椻晝鎮婇惄顔界垼 = target_angle - 180 (???turn_to_angle 閸愬懘鍎?physical_target 娑撯偓??? 娑撳秴缍婃稉鈧???.
    //   delta = physical_target - current_angle, 瑜版帊绔撮崠鏍у煂 (-180, 180].
    //   閸掑棛琚? |delta| < 0.5 ???娑撳秷娴? |delta| ???90 ???90鎺?case (閹稿顑侀崣宄板瀻 cw/ccw); 閸氾箑鍨?180鎺?case.
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
    {
        float physical_target_deg = 0.0f;
        float heading_bias_adjust_deg = 0.0f;
        (void)prepare_observation_move_turn(player_pos,
                                            target_pos,
                                            &physical_target_deg,
                                            &heading_bias_adjust_deg);
        current_angle += heading_bias_adjust_deg;
    }
#else
    {
        float physical_target_raw = target_angle - g_target_board_offset_deg;
        float delta = physical_target_raw - current_angle;
        while (delta > 180.0f) delta -= 360.0f;
        while (delta < -180.0f) delta += 360.0f;
        float abs_delta = fabsf(delta);
        if (abs_delta <= TURN_ARRIVAL_THRESHOLD_DEG) {
        } else if (abs_delta <= 90.0f) {
            if (delta > 0.0f) {
                current_angle += TURN_FACE_BIAS_90_CCW_DEG;
            } else {
                current_angle -= TURN_FACE_BIAS_90_CW_DEG;
            }
        } else {
            if (delta > 0.0f) {
                current_angle += TURN_FACE_BIAS_180_CCW_DEG;
            } else {
                current_angle -= TURN_FACE_BIAS_180_CW_DEG;
            }
        }
    }
#endif

    return turn_to_angle(target_angle);
}
extern "C" void solver_test_turn_angle_only(float target_angle)
{
    rt_kprintf("[TURN-ONLY-TEST] === KEY1 #else trigger target=%.1f ===\n",
                (double)target_angle);
    bool rotated = turn_to_angle(target_angle);
    rt_kprintf("[TURN-ONLY-TEST] === done rotated=%d final_heading=%.2f ===\n",
                (int)rotated, (double)current_angle);
}
// ----------------------------------------------------------------------------
// select_nearest_return_target
// Select a configured G0 dock. cur_x/cur_y are used only by the nearest-zone fallback.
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
    // Return to the fixed dock for the side used by this run:
    // 0 = LEFT, 1 = RIGHT. Invalid state falls through to nearest-zone selection.
    if (g_depart_start_zone_is_right == 0 || g_depart_start_zone_is_right == 1) {
        struct {
            int row, col;
            float row_offset, col_offset;
            const char* tag;
        } sw_candidates[2] = {
            { RETURN_TARGET_RIGHT_ROW, RETURN_TARGET_RIGHT_COL,
              RETURN_DOCK_RIGHT_ROW_OFFSET_G0, RETURN_DOCK_RIGHT_COL_OFFSET_G0, "RIGHT" },
            { RETURN_TARGET_LEFT_ROW,  RETURN_TARGET_LEFT_COL,
              RETURN_DOCK_LEFT_ROW_OFFSET_G0,  RETURN_DOCK_LEFT_COL_OFFSET_G0,  "LEFT"  },
        };
        // Candidate order is RIGHT then LEFT.
        int sw_idx = (g_depart_start_zone_is_right == 1) ? 0 : 1;

        target->anchor_row_g0 = sw_candidates[sw_idx].row;
        target->anchor_col_g0 = sw_candidates[sw_idx].col;
        target->row_offset_g0 = sw_candidates[sw_idx].row_offset;
        target->col_offset_g0 = sw_candidates[sw_idx].col_offset;
        target->dock_row_g0   = (float)sw_candidates[sw_idx].row + sw_candidates[sw_idx].row_offset;
        target->dock_col_g0   = (float)sw_candidates[sw_idx].col + sw_candidates[sw_idx].col_offset;
        target->zone_tag      = sw_candidates[sw_idx].tag;
        g_last_return_zone_is_right = (target->zone_tag[0] == 'R') ? 1 : 0;

        char dock_row_buf[12];
        char dock_col_buf[12];
        char row_offset_buf[12];
        char col_offset_buf[12];
        format_return_grid_x100(dock_row_buf, sizeof(dock_row_buf), target->dock_row_g0);
        format_return_grid_x100(dock_col_buf, sizeof(dock_col_buf), target->dock_col_g0);
        format_return_grid_x100(row_offset_buf, sizeof(row_offset_buf), target->row_offset_g0);
        format_return_grid_x100(col_offset_buf, sizeof(col_offset_buf), target->col_offset_g0);
        SDBG_LOG("[P3-RETURN] target=ORIGINAL_ZONE zone=%s (start_zone_is_right=%d, offset_dir=%d) cur_cm=(%d,%d) dock_g0=(%s,%s) offset_g0=(%s,%s)\n",
                   target->zone_tag, g_depart_start_zone_is_right, start_zone_offset_direction,
                   (int)cur_x, (int)cur_y,
                   dock_row_buf, dock_col_buf,
                   row_offset_buf, col_offset_buf);
        return;
    }
    // Invalid side marker: select the nearest configured dock from the current pose.
#endif
    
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
        float yaw_rate_dps = fabsf(motion_gyro_z_dps_get());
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
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RGB565_GREEN, "鏉╂棁鍩呮径宥嗩梾閹存劕濮涢敍灞藉嚒閸ョ偛褰傛潪锕€灏?);
            return_recheck_reset();
            return true;
        }

        if (state == RETURN_RECHECK_GOT_VALID_MAP) {
            MoveResult move_ret;
            if (compensation_count >= RETURN_RECHECK_MAX_COMPENSATIONS) {
                rt_kprintf("[P3-RETURN-RECHECK] compensation limit reached=%d\n",
                           RETURN_RECHECK_MAX_COMPENSATIONS);
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "鏉╂棁鍩呮径宥嗩梾鐞涖儱浼╃搾鍛存");
                return_recheck_reset();
                return false;
            }
            compensation_count++;
            rt_kprintf("[P3-RETURN-RECHECK] valid map detected zone=%s, compensation #%d\n",
                       return_target.zone_tag, compensation_count);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "鏉╂棁鍩呮径宥嗩梾:閺堝婀撮崶鎾呯礉鐞涖儱浼╂稉?);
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
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "鏉╂棁鍩呯悰銉ヤ缉婢惰精瑙?%s", move_result_name(move_ret));
                return false;
            }
            continue;
        }

        rt_kprintf("[P3-RETURN-RECHECK] wait result timeout/idle state=%d zone=%s\n",
                   (int)state, return_target.zone_tag);
        rt_kprintf("[P3-RETURN-RECHECK] wait result timeout\n");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "鏉╂棁鍩呮径宥嗩梾鐡掑懏妞?);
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
    if (game_mode != 1) return true;

    // --- 1. 闁衡偓閸洘鑲犻柟纰樺亾闁哄牆顦靛〒鍓佹啺娴ｇ瓔娼庨悗鐢靛枔濞堟垿鎯勯鐣屽灱 ---
    struct ObsTarget {
        point target_pos;   // 閻炴凹鍋夐～鍥┾偓鐢靛枎椤曨喚鎸掗敍鍕暠濞达絽绉???
        int type;           // 0=box, 1=target
        int index;          // ???boxes[] ???targets[] 濞戞搩鍘惧▓鎴犳閵忕姷绌?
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

    // --- 2. BFS 閻犵儤绻勯‖鍥椽瀹€鍐唴鐎垫澘瀚导鎰板礂?---
    // 闂傚懏绮庨。鏌ユ偋閳轰礁鐏查悗瑙勭啲缁辩増鏅?'#') + 缂佺姴宕悺娆愭媴瀹ュ洨鏋?
    // 闁烩晩鍠楅悥锝夊冀閻撳骸璁茬紒宀冨劵缁诲啴鏁嶇€涚挵ase 0 濞戞挸绉电敮鍦不閸楃偟鎽?

    // 闁告劕鎳???lambda闁挎稒纰嶉ˉ鍛村蓟閵夛妇鍘欓柣鎰潐濡叉悂宕ラ敃鈧ぐ鑼導?
    auto is_walkable = [&](int r, int c) -> bool {
        if (r < 0 || r >= rows || c < 0 || c >= cols) return false;
        if (grid[r][c] == '#') return false;
        for (int b = 0; b < box_count; b++) {
            if (boxes[b].active && boxes[b].pos.x == r && boxes[b].pos.y == c)
                return false;
        }
        return true;
    };

    // BFS 閻犱緤绱曢悾鑽ゆ崉濠靛牜鐎查柨娑樼墔缁楀宕堕悙鏉戝毐閻犱警鍨扮欢鐐烘晬?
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
        return -1; // 濞戞挸绉磋ぐ鍙夋綇?
    };

    // BFS 闁兼儳鍢茶ぐ鍥╂崉椤栨氨绐炴鐐跺煐閻庮垶鏌?Action 閹兼潙绻???
    auto bfs_build_path = [&](point start, point goal, SimpleVector<Action>& actions) {
        if (start == goal) return;
        const int dx[] = {-1, 1, 0, 0};
        const int dy[] = {0, 0, -1, 1};
        const int INF = 9999;
        static int dist[12][16][4];
        static int turns[12][16][4];
        static bool closed[12][16][4];
        static point parent_pos[12][16][4];
        static int parent_dir[12][16][4];

        for (int r = 0; r < 12; ++r) {
            for (int c = 0; c < 16; ++c) {
                for (int d = 0; d < 4; ++d) {
                    dist[r][c][d] = INF;
                    turns[r][c][d] = INF;
                    closed[r][c][d] = false;
                    parent_pos[r][c][d] = point(-1, -1);
                    parent_dir[r][c][d] = -1;
                }
            }
        }

        for (int d = 0; d < 4; ++d) {
            int nr = start.x + dx[d];
            int nc = start.y + dy[d];
            if (!is_walkable(nr, nc)) continue;
            dist[nr][nc][d] = 1;
            turns[nr][nc][d] = 0;
            parent_pos[nr][nc][d] = start;
            parent_dir[nr][nc][d] = -1;
        }

        int goal_dir = -1;
        while (true) {
            int br = -1;
            int bc = -1;
            int bd = -1;
            int best_dist = INF;
            int best_turns = INF;
            for (int r = 0; r < rows && r < 12; ++r) {
                for (int c = 0; c < cols && c < 16; ++c) {
                    for (int d = 0; d < 4; ++d) {
                        if (closed[r][c][d]) continue;
                        if (dist[r][c][d] > best_dist) continue;
                        if (dist[r][c][d] == best_dist && turns[r][c][d] >= best_turns) continue;
                        best_dist = dist[r][c][d];
                        best_turns = turns[r][c][d];
                        br = r;
                        bc = c;
                        bd = d;
                    }
                }
            }
            if (bd < 0 || best_dist >= INF) break;
            closed[br][bc][bd] = true;
            if (br == goal.x && bc == goal.y) {
                goal_dir = bd;
                break;
            }

            for (int nd = 0; nd < 4; ++nd) {
                int nr = br + dx[nd];
                int nc = bc + dy[nd];
                if (!is_walkable(nr, nc)) continue;
                int cand_dist = best_dist + 1;
                int cand_turns = best_turns + ((nd == bd) ? 0 : 1);
                if (cand_dist > dist[nr][nc][nd]) continue;
                if (cand_dist == dist[nr][nc][nd] && cand_turns >= turns[nr][nc][nd]) continue;
                dist[nr][nc][nd] = cand_dist;
                turns[nr][nc][nd] = cand_turns;
                parent_pos[nr][nc][nd] = point(br, bc);
                parent_dir[nr][nc][nd] = bd;
            }
        }

        if (goal_dir < 0) return;
        // 闁搞儳鍋為崙鐣屾崉椤栨氨绐?
        point path_buf[192];
        int path_len = 0;
        point p = goal;
        int dir = goal_dir;
        while (!(p == start)) {
            path_buf[path_len++] = p;
            point prev = parent_pos[p.x][p.y][dir];
            int prev_dir = parent_dir[p.x][p.y][dir];
            p = prev;
            dir = prev_dir;
        }
        // 闁告瑥绉峰ù鍡涚嵁閼哥數鈧垶鏌?Action
        for (int i = path_len - 1; i >= 0; i--) {
            Action act;
            act.type = ActionType::MOVE;
            act.pos = path_buf[i];
            act.box_char = 0;
            act.player_to = path_buf[i];
            actions.push_back(act);
        }
    };

    // --- 3. 閻犳劦浜滅缓楣冨嫉閳ь剚娼婚幋锕€浠搁梺顒€绉???---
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

        // --- 4. 闁哄瀚伴埀顒傚Ь閻儳顕ラ崟顐ュ珯闁圭瑳鍡╂斀 ---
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

void SemanticSolver::solve() {
    solve_impl();

    if (!pending_margin_recenter_valid) {
        return;
    }
    if (pending_margin_recenter_flush_failed) {
        solver_log("Margin recenter exit cleanup already failed; pending retained at (%d,%d)",
                   pending_margin_recenter_center.x + 1,
                   pending_margin_recenter_center.y + 1);
        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL);
        return;
    }
    if (!flush_pending_collision_margin_recenter("solve_exit")) {
        solver_log("Margin recenter exit cleanup failed; pending retained at (%d,%d)",
                   pending_margin_recenter_center.x + 1,
                   pending_margin_recenter_center.y + 1);
        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL);
    }
}

void SemanticSolver::solve_impl() {
    if (!grid) {
        PRINT_MSG("Error: Grid not allocated, cannot solve.\n");
        return;
    }
    /* 缂佹棏鍨伴崺宀€绮╅婵愬悁闁哄啳娉涢悡渚€鎮欓惂鍝ョ???debug_stats 濞戞挸顑囬弫鎾诲极閸剛绀???
     * 闁烩晜鐗???solve() 闁稿繈鍔庨埢濂稿灳閺傝　鍋撻弬鎸庡創 print_grid闁靛棔宸﹖er 闁哄啨鍎辩换鏃堝Υ娑撶攪VE EXEC 闁瑰灚鎸稿畵鍐Υ?
     * execute_plan_step_by_step 缂佹稑顦版晶宥夊嫉?UART 闁告粌鐭侀鍝ョ不濡も偓缁辨垿鏌ㄩ埀顒勬晬鐏炵瓔鍤犻幖瀛樻煣缂嶆﹢骞嶇€ｎ偄娑???
     * 闁活亜顑呴崺宀勬儍?96s/110s 闂侇叏绲奸柌婊堝礌濞差亝锛熼柕鍡楀€风粭鍛枎閳ヨ尙鐟濋柣顫妽婢ф粓骞掑鍫㈢闁烩晛鐡ㄧ敮瀵告嫚?TOTAL elapsed_ms 闁告鍟胯ぐ鏌ュΥ*/
    uint32_t t_solve_start = total_start_tick;
    uint32_t t_stage_start = t_solve_start;
    auto print_dry_run_timing = [&](const char* reason) {
        if (!dry_run || !debug_stats) return;
        uint32_t total_ms = (uint32_t)(rt_tick_get() - t_solve_start);
        PERF_LOG("[SDBG] TOTAL elapsed_ms=%u (%s)\n",
                   (unsigned)total_ms,
                   reason ? reason : "dry_run");
        PERF_LOG("[SDBG]   build_ms=%u core_ms=%u (%s)\n",
                   (unsigned)s_classic_build_ms,
                   (unsigned)s_classic_core_ms,
                   s_classic_core_status);
    };
    auto stage_end = [&](const char* stage, const char* state) {
        uint32_t now = rt_tick_get();
        rt_kprintf("[STAGE] %s %s dt_ms=%u total_ms=%u mode=%d status=%s\n",
                   stage ? stage : "?",
                   state ? state : "done",
                   (unsigned)(now - t_stage_start),
                   (unsigned)(now - t_solve_start),
                   game_mode,
                   last_action_status);
        t_stage_start = now;
    };
    auto stage_done = [&](const char* stage) {
        stage_end(stage, "done");
    };
    auto stage_abort = [&](const char* stage) {
        stage_end(stage, "abort");
    };

    // 闂佹彃绉堕悿鍡欌偓娑欏姍閵嗗秶鎷嬮埄鍐╊槯/閻犱讲鍓濋弳鐔兼儍閸曨剚鐣悗娑櫭埀顒傘€嬬槐婵嬫焼閸喖甯冲☉鎾筹攻椤愮厧鈻撶€ｎ剚娈屾鐐插级婢瑰牓寮甸渚囧仹闁哄牜鍋勯悢顒€效閸ャ劉鍋撶紒妯盒撻柛娑橆焾???
    s_classic_build_ms    = 0;
    s_classic_core_ms     = 0;
    s_classic_core_status = "N/A";

    reset_pose_sync_state();
    if (debug_stats) SDBG_LOG("[SOLVER] solve entered before print_grid. rows=%d cols=%d boxes=%d targets=%d bombs=%d pos=(%d,%d)\n",
               rows, cols, box_count, target_count, bomb_count,
               player.x + 1, player.y + 1);
    print_grid();
    SDBG_LOG("[DIAG-01] print_grid done, entering phase0 logic\n");

    // 闁绘劗顭堥懘濠囨偨?bomb_count>0 闁轰胶澧楀畵浣广仚閸楃偛袟闁挎稑濂旂粭澶屾媼閸撗冾仾缂佹柨顑嗚啯鐎殿喖绻堥埀顑挎櫙lassic / Semantic ???Phase 0 濡絾鐗???ID 閻熸瑥鍊搁惂鍌滅磼閹惧浜柛鎰暱閻ｉ箖濡?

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
    /* SDBG/dry-run must start at the map's '@' cell and must not depend on
     * stale or unavailable physical odometry.  On a real run, never commit
     * output coordinates when projection reports failure. */
    int pose_project_ok = dry_run ? 0 : motion_pose_project_grid(&new_row, &new_col);
    SDBG_LOG("[PHASE0 STARTPOSE] solver_before=(%d,%d) proj_ok=%d obs_proj=(%d,%d)\n",
               player.x + 1, player.y + 1,
               pose_project_ok ? 1 : 0,
               new_row + 1, new_col + 1);
    
    if (pose_project_ok && (new_col != player.y || new_row != player.x)) {
        PRINT_MSG("Correction: (%d,%d)->(%d,%d)\n", player.x, player.y, new_row, new_col);
        player.x = new_row;
        player.y = new_col;
        solver_current_row = player.x + 1;
        solver_current_col = player.y + 1;
    }
    stage_done("init");
    // ------------------------------
    
#if PHASE0_AUTO_MODE_BY_LEVEL
    // dry_run/SDBG has no round-transition semantics, so preserve map-truth
    // mode selection there and use the round counter only for real runs.
    if (dry_run) {
        if (dry_run_mode_override >= GAME_MODE_CLASSIC &&
            dry_run_mode_override <= GAME_MODE_BOMB) {
            game_mode = dry_run_mode_override;
            SDBG_LOG("[PHASE0-SKIP] dry_run forced => mode=%s\n",
                     game_mode_name(game_mode));
            solver_log("Phase 0 SKIPPED (dry_run forced). Mode=%s",
                       game_mode_name(game_mode));
        } else {
            bool has_semantic_id = dry_run_map_has_semantic_truth();
            game_mode = has_semantic_id ? GAME_MODE_SEMANTIC : GAME_MODE_CLASSIC;
            SDBG_LOG("[PHASE0-SKIP] dry_run map truth => mode=%s\n",
                     game_mode_name(game_mode));
            solver_log("Phase 0 SKIPPED (dry_run map truth). Mode=%s",
                       game_mode_name(game_mode));
        }
    } else {
        game_mode = (g_auto_run_count == 0) ? GAME_MODE_CLASSIC : GAME_MODE_SEMANTIC;
        SDBG_LOG("[PHASE0-SKIP] auto_run_count=%d => mode=%s\n",
                 g_auto_run_count, game_mode_name(game_mode));
        solver_log("Phase 0 SKIPPED (by level). Level=%d => %s",
                   g_auto_run_count + 1, game_mode_name(game_mode));
    }
    rt_snprintf(last_action_status, sizeof(last_action_status),
                "Phase0 skip: %s", game_mode_name(game_mode));
    PRINT_MSG("Phase 0 SKIPPED. Mode: %s\n", game_mode_name(game_mode));
    print_grid();
    capture_replay_frame();

    if (g_manual_debug_enabled &&
        g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
        SDBG_LOG("[PHASE0-SKIP] hand over to KEY3 step mode\n");
        if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                        "phase0 skipped, hand over to step mode")) {
            stage_abort("phase0");
            return;
        }
    }
    stage_done("phase0_skip");
#else
    // --- Phase 0: Game Mode Detection ---
    // Classic / Semantic 闁汇垽浜堕々濠氭倷?ID 閻熸瑥鍊搁惂鍌滅磼閹惧浜柛鎰暱閻ｉ箖鏁???J ???Semantic闁挎稑顒????Classic闁挎稑顧€缁辨繈鎮欑粙鑳墾???bomb_count>0 闁轰胶澧楀畵浣广仚閸楃偛袟???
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
            if (boxes[k].pos.x >= 0 && boxes[k].pos.y >= 0) {
                obstacles.push_back(boxes[k].pos);
            }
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
            int candidate_alignment = 0;  // 0=濞戞挸绉烽崗姗€骞? 1=闁告瑯鍨辩敮瑙勬媴閸℃氨绠肩紒鍌濆吹濞蹭即寮? 3=闁告瑯鍨辩敮瑙勭▔閺冨牊娴嗛弶鈺傚灩濞蹭即寮?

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
                    // 闁规亽鍔庨鍫ュ棘閻熺増鍊诲Λ鏉垮閸ㄤ粙鏁嶅顐ょ煠 nb ???box闁挎稑鐬奸鍫⑩偓娑欏姃缁变即宕?box_pos-nb 闁哄倻鎳撻幃婊呯矓鐠囨彃袟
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
                            align = 1;  // 闁告瑯鍨辩敮褰掓晬鐏炵偓绠掗柡浣哥墛鐢湱绮绘潏銊︾厵???
                            for(int t=0; t<target_count; ++t) {
                                int before = abs(box_pos.x - targets[t].pos.x)
                                            + abs(box_pos.y - targets[t].pos.y);
                                int after  = abs(pushed_to.x - targets[t].pos.x)
                                            + abs(pushed_to.y - targets[t].pos.y);
                                if (after < before) { align = 3; break; }  // 闁规亽鍔忕换搴ㄦ儎椤旂晫鍨?
                            }
                        }
                    }
                    // 闁哄牆顦伴弲銉ф崉椤栨氨绐為梻鈧?= 閻庡湱鍋ゅ顖滄崉椤栨氨绐?- 閻庨潧缍婄紞鍫熺附閺嵮冃￠柨娑樼墣閸わ附寰勫顑跨剨???婵縿鍎荤槐婵嬫焼閸喖甯崇紓浣规礉缁绘瑧鎹勯銈囩
                    int align_bonus = (align > 0) ? 1 : 0;
                    int prev_align_bonus = (candidate_alignment > 0) ? 1 : 0;
                    int effective_len = path.size - align_bonus;
                    int prev_effective = candidate_path_len - prev_align_bonus;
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
            if (target_idx >= 0) {
                ObservationPlan phase0_plan;
                phase0_plan.exists = true;
                phase0_plan.reachable = true;
                phase0_plan.type = ObservationTargetType::BOX;
                phase0_plan.index = target_idx;
                phase0_plan.target_pos = nearest_box;
                phase0_plan.observe_pos = best_neighbor;
                phase0_plan.path = best_path;
                phase0_plan.path_cost = best_path.size > 0 ? best_path.size - 1 : 0;

                ObservationPlan enroute_box_plan;
                int enroute_path_index = -1;
                int enroute_near_dist = -1;
                if (semantic_find_enroute_box_observation(phase0_plan,
                                                          &enroute_box_plan,
                                                          &enroute_path_index,
                                                          &enroute_near_dist) &&
                    enroute_box_plan.path_cost < phase0_plan.path_cost) {
                    SDBG_LOG("[PHASE0] enroute-box override idx=%d box=(%d,%d) observe=(%d,%d) original_idx=%d path_idx=%d near=%d\n",
                               enroute_box_plan.index,
                               enroute_box_plan.target_pos.x + 1,
                               enroute_box_plan.target_pos.y + 1,
                               enroute_box_plan.observe_pos.x + 1,
                               enroute_box_plan.observe_pos.y + 1,
                               target_idx,
                               enroute_path_index,
                               enroute_near_dist);
                    target_idx = enroute_box_plan.index;
                    nearest_box = enroute_box_plan.target_pos;
                    best_neighbor = enroute_box_plan.observe_pos;
                    best_path = enroute_box_plan.path;
                    best_path_len = best_path.size;
                    best_box_dist = heuristic(player, nearest_box);
                    best_alignment = 0;
                }
            }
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
                if (OBSERVE_BOX_COLLISION_MARGIN_GRID > 0.0f) {
                    float dir_row = (float)(best_neighbor.x - nearest_box.x);
                    float dir_col = (float)(best_neighbor.y - nearest_box.y);
                    float safe_margin = clamp_observe_margin_for_obstacles(
                                            best_neighbor, nearest_box,
                                            OBSERVE_BOX_COLLISION_MARGIN_GRID);
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
                    SDBG_LOG("[OBS-GUARD] obs=(%d,%d) tgt=(%d,%d) margin=%.2f->%.2f (%s)\n",
                               best_neighbor.x + 1, best_neighbor.y + 1,
                               nearest_box.x + 1, nearest_box.y + 1,
                               OBSERVE_BOX_COLLISION_MARGIN_GRID, safe_margin,
                               safe_margin < OBSERVE_BOX_COLLISION_MARGIN_GRID ? "clamped" : "ok");
#endif
                    final_offset_x = dir_col * safe_margin * GRID_X_UNIT;
                    final_offset_y = dir_row * safe_margin * GRID_Y_UNIT;
                }
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                bool observe_turn_prepared = false;
                if (!execute_plan_step_by_step(move_actions,
                                               final_offset_x,
                                               final_offset_y,
                                               &nearest_box,
                                               &observe_turn_prepared)) {
#else
                if (!execute_plan_step_by_step(move_actions, final_offset_x, final_offset_y)) {
#endif
                    solver_log("Phase 0 aborted: %s", last_action_status);
                    if (g_manual_debug_enabled) {
                        semantic_manual_set_state(semantic_manual_is_denied_state()
                                                      ? SEMANTIC_MANUAL_STATE_DENIED
                                                      : SEMANTIC_MANUAL_STATE_ERROR,
                                                  last_action_status);
                        SDBG_LOG("[MANUAL] Phase0 first move aborted: %s\n", last_action_status);
                    }
                    stage_abort("phase0");
                    return;
                }
                if (!semantic_observation_pose_is_valid(best_neighbor, nearest_box)) {
                    solver_log("Phase 0 invalid observation pose");
                    rt_snprintf(last_action_status, sizeof(last_action_status),
                                "Phase0 invalid obs pose");
                    SDBG_LOG("[OBS-P0] reject invalid pose player=(%d,%d) observe=(%d,%d) object=(%d,%d)\n",
                             player.x + 1, player.y + 1,
                             best_neighbor.x + 1, best_neighbor.y + 1,
                             nearest_box.x + 1, nearest_box.y + 1);
                    stage_abort("phase0");
                    return;
                }
                
                if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
                    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
                    SDBG_LOG("[PHASE0] pause after first observation point. reason=phase0 first point reached\n");
                    SDBG_LOG("[DIAG-07] before manual pause (phase0 first point reached)\n");
                    if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                                    "phase0 first point reached")) {
                        stage_abort("phase0");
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
                if (!execute_observation_turn(nearest_box, "phase0 rotate complete"
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                                              , observe_turn_prepared
#endif
                                              )) {
                    stage_abort("phase0");
                    return;
                }
                SDBG_LOG("[DIAG-06] observation turn done\n");

                // --- 濡絾鐗滈崑锝囨喆閸屾氨妾柨娑欐皑濞插潡骞掗妷褎鏆?REQ:ID闁挎稑鏈啯闁搞劌顑囩划銊╁几濠婂啫闅???Classic/Semantic ---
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
                        }
                    };

                    if (timeout) {
                        solver_log("REQ:ID Timeout! Defaulting to Semantic.");
                        game_mode = 1;
                        rt_kprintf("[PHASE0] REQ:ID timeout, default Semantic\n");
                    } else if (incoming_id >= 'A' && incoming_id <= 'J') {
                        solver_log("REQ:ID -> '%c'. Mode = Semantic", incoming_id);
                        game_mode = 1;
                        if (!mark_semantic_observation_success(true, target_idx,
                                                               incoming_id,
                                                               best_neighbor)) {
                            stage_abort("phase0");
                            return;
                        }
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
                                if (!mark_semantic_observation_success(true, target_idx,
                                                                       sim_id,
                                                                       best_neighbor)) {
                                    stage_abort("phase0");
                                    return;
                                }
                                solver_log("dry_run Phase0: simulated box %c at (%d,%d)", sim_id,
                                           boxes[target_idx].pos.x + 1, boxes[target_idx].pos.y + 1);
                            } else {
                                // Classic mode: mark box as observed (no semantic ID needed)
                                boxes[target_idx].verified = true;
                                boxes[target_idx].show_id = false;
                                boxes[target_idx].obs_failed = false;
                                boxes[target_idx].obs_attempts = 0;
                            }
                        }
                        SDBG_LOG("[PHASE0] dry_run: mode=%s\n", has_semantic_id ? "Semantic" : "Classic");
                        rt_snprintf(last_action_status, sizeof(last_action_status),
                                    "Phase0 mode: %s (dry_run)", has_semantic_id ? "Semantic" : "Classic");
                        print_grid();
                    }
                }
                capture_replay_frame();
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
            stage_abort("phase0");
            return;
        }
    }
    stage_done("phase0");
#endif // PHASE0_AUTO_MODE_BY_LEVEL
    bool phase1_preid_skip_valid = false;
    int phase1_preid_skip_sig = 0;

    auto semantic_preid_state_signature = [&]() -> int {
        int sig = bomb_count * 10007 + player.x * 257 + player.y;
        for (int b = 0; b < bomb_count; ++b) {
            sig = sig * 33 + bombs[b].x * 17 + bombs[b].y;
        }
        for (int b = 0; b < box_count; ++b) {
            if (!boxes[b].active) continue;
            sig = sig * 31 + boxes[b].pos.x * 13 + boxes[b].pos.y;
        }
        for (int t = 0; t < target_count; ++t) {
            sig = sig * 31 + targets[t].pos.x * 13 + targets[t].pos.y;
        }
        return sig;
    };

    // New pre-ID loop: plan a useful wall, verify it through the existing
    // bomb subtask solver, execute it, then re-evaluate before visual IDs.
    if (game_mode != GAME_MODE_CLASSIC) {
        PRINT_MSG("Pre-ID: planning bomb preprocessing...\n");
        bool preid_action_taken = false;
        bool observation_cost_gate = false;
        int initial_preid_cost_gate = CLASSIC_INF_COST;
        ObservationPlan next_obs_before_preid;
        if (plan_next_semantic_observation(&next_obs_before_preid) &&
            next_obs_before_preid.exists &&
            next_obs_before_preid.reachable) {
            observation_cost_gate = true;
            initial_preid_cost_gate = next_obs_before_preid.path_cost;
            SDBG_LOG("[PREID] limit reason=observation-distance type=%s idx=%d obs_cost=%d gate=%d\n",
                       next_obs_before_preid.type == ObservationTargetType::BOX ? "box" : "target",
                       next_obs_before_preid.index,
                       next_obs_before_preid.path_cost,
                       initial_preid_cost_gate);
        }
        if (!semantic_preid_run_loop(&preid_action_taken,
                                     initial_preid_cost_gate)) {
            stage_abort("preid");
            return;
        }
        if (!preid_action_taken && !observation_cost_gate) {
            phase1_preid_skip_valid = true;
            phase1_preid_skip_sig = semantic_preid_state_signature();
        }
    }
    stage_done((game_mode != GAME_MODE_CLASSIC) ? "preid" : "preid_skip");

    // --- Phase 1: Identification ---
    if (game_mode != 0) {  // Semantic 婵☆垪鈧磭纭€闂傚洠鍋???Phase 1 闂侇偅鍔???ID 閻犲洤妫楅崺鍡涙晬鐎涘獥assic 閻犲搫鐤???
        PRINT_MSG("Phase 1: Identification...\n");
        int phase1_observed_count = 0;
        int phase1_closure_recheck_rounds = 0;
        while(true) {
            if (!dry_run && !g_demo_enabled) { SDBG_LOG("[OBS-P1] demo disabled, abort Phase 1\n"); stage_abort("phase1"); return; }

            apply_semantic_closure_inference();
            ObservationPlan plan;
            if (!plan_next_semantic_observation(&plan) || !plan.exists) {
                if (!semantic_verified_counts_closed()) {
                    if (phase1_closure_recheck_rounds >= SEMANTIC_OBSERVE_MAX_RETRIES ||
                        !reopen_semantic_closure_conflicts()) {
                        solver_log("Phase 1 fatal: semantic category counts do not close");
                        rt_snprintf(last_action_status, sizeof(last_action_status),
                                    "P1 closure mismatch");
                        SDBG_LOG("[OBS-CLOSURE] fatal rounds=%d: closure still open, abort phase1\n",
                                 phase1_closure_recheck_rounds);
                        if (!dry_run) buzzer_try_send(3);
                        stage_abort("phase1");
                        return;
                    }
                    ++phase1_closure_recheck_rounds;
                    rt_snprintf(last_action_status, sizeof(last_action_status),
                                "P1 closure recheck %d/%d",
                                phase1_closure_recheck_rounds,
                                SEMANTIC_OBSERVE_MAX_RETRIES);
                    SDBG_LOG("[OBS-CLOSURE] recheck round=%d/%d, keep Phase 1 and forbid pushes\n",
                             phase1_closure_recheck_rounds,
                             SEMANTIC_OBSERVE_MAX_RETRIES);
                    continue;
                }
                PRINT_MSG("All verified!\n");
                SDBG_LOG("[OBS-P1] all verified, exiting Phase 1 loop\n");
                break;
            }

            if (plan.reachable && bomb_count > 0) {
                int current_preid_sig = semantic_preid_state_signature();
                if (semantic_should_defer_bomb_for_observation()) {
                    SDBG_LOG("[ROLL] skip=preid-before-observe reason=local-observation obs_cost=%d\n",
                               plan.path_cost);
                } else if (phase1_preid_skip_valid &&
                    phase1_preid_skip_sig == current_preid_sig) {
                    // Topology has not changed since the last failed pre-ID scan.
                } else {
                    ResidualGainResult residual =
                        semantic_try_scored_residual_bomb_gain(plan.path_cost);
                    if (residual == ResidualGainResult::EXECUTION_FAILED) {
                        solver_log("Phase 1 residual action aborted: %s",
                                   last_action_status);
                        stage_abort("phase1");
                        return;
                    }
                    if (residual == ResidualGainResult::ACTION_TAKEN) {
                        phase1_preid_skip_valid = false;
                        continue;
                    }
                    PreIdReachabilityReport phase1_physical =
                        semantic_preid_evaluate_physical_reachability();
                    if (phase1_physical.perfect_matching) {
                        SDBG_LOG("[ROLL] skip=preid-before-observe reason=physical_perfect obs_cost=%d phys_reach=%d\n",
                                   plan.path_cost,
                                   phase1_physical.reachable_count);
                        phase1_preid_skip_valid = true;
                        phase1_preid_skip_sig = current_preid_sig;
                    } else {
                        int preid_cost_gate = plan.path_cost;
                        bool preid_action_taken = false;
                        if (!semantic_preid_run_loop(&preid_action_taken,
                                                     preid_cost_gate)) {
                            stage_abort("preid");
                            return;
                        }
                        if (preid_action_taken) {
                            SDBG_LOG("[ROLL] action=preid-before-observe obs_cost=%d gate=%d\n",
                                       plan.path_cost,
                                       preid_cost_gate);
                            phase1_preid_skip_valid = false;
                            continue;
                        }
                        phase1_preid_skip_valid = true;
                        phase1_preid_skip_sig = current_preid_sig;
                    }
                }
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
                SDBG_LOG("[OBS-P1] retry exhausted for %s at (%d,%d), abort phase1\n",
                           is_box ? "box" : "target",
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) buzzer_try_send(3);
                stage_abort("phase1");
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
                SDBG_LOG("[OBS-P1] no reachable observation path for %s at (%d,%d), abort phase1\n",
                           is_box ? "box" : "target",
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) buzzer_try_send(3);
                stage_abort("phase1");
                return;
            }

            int plan_walk_cost = plan.path_cost;
            if (plan.path.size > 0) {
                plan_walk_cost = 0;
                for (int pi = 1; pi < plan.path.size; ++pi) {
                    plan_walk_cost += abs(plan.path[pi].x - plan.path[pi - 1].x) +
                                      abs(plan.path[pi].y - plan.path[pi - 1].y);
                }
            }
            if (!semantic_should_defer_bomb_for_observation() &&
                try_observation_bomb_unblock(plan)) {
                SDBG_LOG("[OBS-P1] bomb cost-reduction applied, replanning observation\n");
                phase1_preid_skip_valid = false;
                continue;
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
            float safe_margin = 0.0f;  // 閹绘劕鍩屾径鏍桨, 閸氬酣鈧偓闁插秵鐗庣憰浣烘暏
            const float observe_margin_grid = is_box
                                                ? OBSERVE_BOX_COLLISION_MARGIN_GRID
                                                : OBSERVE_TARGET_COLLISION_MARGIN_GRID;
            if (observe_margin_grid > 0.0f) {
                float dir_row = (float)(plan.observe_pos.x - plan.target_pos.x);
                float dir_col = (float)(plan.observe_pos.y - plan.target_pos.y);
                safe_margin = clamp_observe_margin_for_obstacles(
                                  plan.observe_pos, plan.target_pos,
                                  observe_margin_grid);
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
                SDBG_LOG("[OBS-GUARD] obs=(%d,%d) tgt=(%d,%d) margin=%.2f->%.2f (%s)\n",
                           plan.observe_pos.x + 1, plan.observe_pos.y + 1,
                           plan.target_pos.x + 1, plan.target_pos.y + 1,
                           observe_margin_grid, safe_margin,
                           safe_margin < observe_margin_grid ? "clamped" : "ok");
#endif
                final_offset_x = dir_col * safe_margin * GRID_X_UNIT;
                final_offset_y = dir_row * safe_margin * GRID_Y_UNIT;
            }
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
            bool observe_turn_prepared = false;
            if (!execute_plan_step_by_step(move_actions,
                                           final_offset_x,
                                           final_offset_y,
                                           &target_pos,
                                           &observe_turn_prepared)) {
#else
            if (!execute_plan_step_by_step(move_actions, final_offset_x, final_offset_y)) {
#endif
                solver_log("Phase 1 aborted: %s", last_action_status);
                stage_abort("phase1");
                return;
            }
            if (!semantic_observation_pose_is_valid(plan.observe_pos, target_pos)) {
                solver_log("Phase 1 invalid observation pose for %s at (%d,%d)",
                           is_box ? "box" : "target",
                           target_pos.x + 1, target_pos.y + 1);
                rt_snprintf(last_action_status, sizeof(last_action_status),
                            "P1 invalid obs pose");
                SDBG_LOG("[OBS-P1] reject invalid pose type=%s player=(%d,%d) observe=(%d,%d) object=(%d,%d)\n",
                         observation_plan_type_name(is_box),
                         player.x + 1, player.y + 1,
                         plan.observe_pos.x + 1, plan.observe_pos.y + 1,
                         target_pos.x + 1, target_pos.y + 1);
                stage_abort("phase1");
                return;
            }

            // 4. Turn to Face
            if (!execute_observation_turn(target_pos, "turn to target complete"
#if SEMANTIC_OBSERVE_MOVE_TURN_ENABLED
                                          , observe_turn_prepared
#endif
                                          )) {
                stage_abort("phase1");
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
                              stage_abort("phase1");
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
                if (!mark_semantic_observation_success(is_box, target_idx,
                                                       incoming_id,
                                                       plan.observe_pos)) {
                    solver_log("Rejected ID outside a legal observation pose");
                    rt_snprintf(last_action_status, sizeof(last_action_status),
                                "P1 rejected obs pose");
                    stage_abort("phase1");
                    return;
                }
                apply_semantic_closure_inference();
                ++phase1_observed_count;
                solver_log("ID: %c", incoming_id);
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 ID: %c", incoming_id);
                SDBG_LOG("[OBS-P1] accepted id='%c' for %s at (%d,%d)\n",
                           incoming_id,
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) {
                    buzzer_try_send(1); // Success beep
                }
                semantic_try_interleaved_progress("phase1-id",
                                                  true);
            }
            capture_replay_frame();
            print_grid(); 
        }
    } else {
        PRINT_MSG("Phase 1: Skipped (Classic Mode)\n");
    }
    stage_done((game_mode != 0) ? "phase1" : "phase1_skip");
    
    // --- Phase 2: Pushing ---
    if (game_mode == 0) {
        // Classic mode: independent solve path
        if (!classic_solve_phase2()) {
            stage_abort("phase2_classic");
            print_dry_run_timing("dry_run abort");
            return;
        }
        stage_done("phase2_classic");
    } else {
    SDBG_LOG("[PHASE2] enter: game_mode=%d box_count=%d\n", game_mode, box_count);
    PRINT_MSG("Phase 2: Pushing...\n");
    
    // Re-infer mapping dynamically for Semantic mode (Classic uses infer_mapping() from ctor)
    if (game_mode != 0) {
        if (!semantic_verified_counts_closed()) {
            solver_log("FATAL: semantic category counts are not closed, Phase 2 blocked");
            SDBG_LOG("[PHASE2] FATAL: semantic closure open, Phase 2 blocked\n");
            rt_snprintf(last_action_status, sizeof(last_action_status),
                        "P2 blocked: closure open");
            if (!dry_run) buzzer_try_send(3);
            stage_abort("phase2");
            return;
        }
        rebuild_verified_semantic_mapping(true);
        
        // 缁绢収鍓欐晶鐘电磾椤旇姤钂嬪ù鐘侯啇缁变即骞嶉埀顒勫嫉婢跺銇熼悹鍝勫暟椤斿牏鈧稒鍔曠换鈧銈堫嚙閻ｎ剟骞嬮幇顖滄闁告帩鍋勯懟鐔奉嚈?mapping闁挎稑鑻幆渚€宕氬▎鎰彆缂備焦绻嗙换姗€宕?Phase 2???
        // 濞戞柨顑呮晶鐘虫交濞嗘挸娅???warn-and-continue闁挎稑濂旂槐鎵偓浣冨閸ぱ囧嫉椤忓牆甯抽悗闈涙贡椤斿牏鈧稒鍔楅弳鈧柛锔哄妼濠р偓濞戞挸顭堥埀顑跨濞叉牠寮ㄩ悙顒夊妧閻㈩垰鎽滅划銊╁级閻斿墎绋诲ù鐘侯嚙婵喖寮甸鍕殮闁瑰瓨鍔???
        int active_phase2_boxes = 0;
        for (int ab = 0; ab < box_count; ++ab) {
            if (boxes[ab].active) ++active_phase2_boxes;
        }
        SDBG_LOG("[PHASE2] mapping_count=%d active_box_count=%d box_count=%d\n",
                 mapping_count, active_phase2_boxes, box_count);
        if (mapping_count < active_phase2_boxes) {
            solver_log("FATAL: %d/%d active boxes lack identification, Phase 2 blocked",
                       active_phase2_boxes - mapping_count, active_phase2_boxes);
            SDBG_LOG("[PHASE2] FATAL: %d/%d active boxes lack identification, Phase 2 blocked\n",
                     active_phase2_boxes - mapping_count, active_phase2_boxes);
            PRINT_MSG("#FATAL# Identification incomplete: %d active boxes not identified. Phase 2 aborted.\n",
                      active_phase2_boxes - mapping_count);
            if (!dry_run) {
                char err[64];
                rt_snprintf(err, sizeof(err), "#FATAL#%d boxes not identified",
                            active_phase2_boxes - mapping_count);
                wifi_spi_send_string(err);
                wifi_spi_udp_send_now();
                buzzer_try_send(3);
            }
            stage_abort("phase2");
            return;
        }
    }
    // In Classic Mode, mapping_count is already set by infer_mapping() in constructor based on map file IDs.
    
    SimpleVector<int> pending_tasks;
    for(int i=0; i<mapping_count; ++i) {
        int bi = get_box_index_by_map_idx(i);
        point bp = get_box_pos_by_map_idx(i);
        point tp = get_target_pos_by_map_idx(i);
        if (bi < 0 || bi >= box_count || !boxes[bi].active || bp.x < 0) {
            if (debug_stats) {
                SDBG_LOG("[PHASE2-PENDING] skip map=%d box=%c reason=inactive bi=%d bp=(%d,%d)\n",
                         i,
                         mapping[i].box,
                         bi,
                         bp.x + 1,
                         bp.y + 1);
            }
            continue;
        }
        if (box_reached_completion_target(bi, bp)) {
            if (debug_stats) {
                SDBG_LOG("[PHASE2-PENDING] skip map=%d box=%c reason=done bp=(%d,%d) tp=(%d,%d)\n",
                         i,
                         mapping[i].box,
                         bp.x + 1,
                         bp.y + 1,
                         tp.x + 1,
                         tp.y + 1);
            }
            continue;
        }
        if (debug_stats) {
            SDBG_LOG("[PHASE2-PENDING] add map=%d box=%c target=%c bp=(%d,%d) tp=(%d,%d)\n",
                     i,
                     mapping[i].box,
                     mapping[i].target,
                     bp.x + 1,
                     bp.y + 1,
                     tp.x + 1,
                     tp.y + 1);
        }
        pending_tasks.push_back(i);
    }
    
    bool phase2_stuck = false;
    while (!pending_tasks.empty()) {
        if (!dry_run && !g_demo_enabled) { SDBG_LOG("[PHASE2] demo disabled, abort Phase 2\n"); stage_abort("phase2"); return; }
        solver_log("Planning...");
        bool action_taken = false;

        SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);

        Phase2ReadyAction selected_action;
        if (select_phase2_ready_action(pending_tasks, tasks, &selected_action)) {
            if (selected_action.kind == Phase2ReadyActionKind::BOMB) {
                solver_log("Sel: READY BOMB (%d,%d) distance=%d deps=0x%08x affected=0x%08x",
                           selected_action.bomb_wall.x + 1,
                           selected_action.bomb_wall.y + 1,
                           selected_action.total_vehicle_distance,
                           (unsigned int)selected_action.dependency_mask,
                           (unsigned int)selected_action.affected_mask);
                SDBG_LOG("[PHASE2-READY] kind=bomb wall0=(%d,%d) wall1=(%d,%d) total=%d deps=0x%08x affected=0x%08x\n",
                           selected_action.bomb_wall.x,
                           selected_action.bomb_wall.y,
                           selected_action.bomb_wall.x + 1,
                           selected_action.bomb_wall.y + 1,
                           selected_action.total_vehicle_distance,
                           (unsigned int)selected_action.dependency_mask,
                           (unsigned int)selected_action.affected_mask);
                if (execute_bomb_route(selected_action.bomb_route)) {
                    capture_replay_frame();
                    action_taken = true;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Phase 2 bomb action aborted: %s", last_action_status);
                    stage_abort("phase2");
                    return;
                }
            } else if (selected_action.kind == Phase2ReadyActionKind::BOX) {
                Task t = selected_action.box_task;
                SubtaskResult res = selected_action.box_result;
                solver_log("Sel: READY BOX %c distance=%d",
                           t.id,
                           selected_action.total_vehicle_distance);
                if (!execute_plan_step_by_step(res.path)) {
                    solver_log("Phase 2 aborted: %s", last_action_status);
                    stage_abort("phase2");
                    return;
                }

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
                    for (int k = 0; k < pending_tasks.size; ++k) {
                        if (pending_tasks[k] != t.map_idx) {
                            new_pending.push_back(pending_tasks[k]);
                        }
                    }
                    pending_tasks = new_pending;
                    if (any_changed) capture_replay_frame();
                    print_grid();
                } else {
                    set_box_pos_by_map_idx(t.map_idx, res.new_box_pos);
                }
                player = res.new_player_pos;
                action_taken = true;
                capture_replay_frame();
            }
        }

        /* Legacy type-priority scheduler retained only in repository history.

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
                bool is_chain_bomb = (t.priority >= 5500);
                if (has_selected_box) {
                    // 2026-06-15 [chain-bomb-unlock-v3.1] ???has_selected_box 濮橀晲绠欑仦蹇氭杸
                    // Keep chain-bomb progress independent of whether a box was selected.
                    //   = true ???Box A/C ???chain TASK_BOMB 閸忋劏顫?continue 鐠哄疇绻? 閻╂潙鍩?Box B
                    //   閹恒劌鐣幍宥埿???chain 閸忔粌绨?
                    //   娣囶喖顦? chain bomb (prio>=5500) ???鐎涙ê婀?A* 婢惰精瑙﹂惃鍕劥???box"閺冩湹绗???
                    //   Lower-priority optional bombs yield while box progress exists.
                    if (!is_chain_bomb) {
                        continue;
                    }
                    bool has_deadlocked_box = false;
                    for (int pi = 0; pi < pending_tasks.size; ++pi) {
                        int pm = pending_tasks[pi];
                        if (pm < 0 || pm >= mapping_count) continue;
                        SubtaskResult st =
                            solve_phase2_box_route(mapping[pm].box, pm);
                        if (!st.success) { has_deadlocked_box = true; break; }
                    }
                    if (!has_deadlocked_box) {
                        continue;
                    }
                    // 閺堝顒???box, 閺€鎹愵攽 chain bomb (缁???has_selected_box 鐏炲繗鏂€)
                }
                if (!is_chain_bomb) {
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
                } else {
                    solver_log("Sel: CHAIN BOMB (%d,%d) P:%d (skip unlocks check)",
                               t.target.x + 1, t.target.y + 1, t.priority);
                }
                solver_log("Sel: BOMB (%d,%d) P:%d", t.target.x, t.target.y, t.priority);
                SDBG_LOG("[BOMBEXEC] source=phase2-task kind=%s wall0=(%d,%d) wall1=(%d,%d) priority=%d\n",
                           is_chain_bomb ? "chain" : "normal",
                           t.target.x, t.target.y,
                           t.target.x + 1, t.target.y + 1,
                           t.priority);
                if (execute_bomb_task(t.target)) {
                    capture_replay_frame();  // capture post-bomb state
                    action_taken = true;
                    break;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Phase 2 bomb task aborted: %s", last_action_status);
                    stage_abort("phase2");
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
                SubtaskResult res = has_selected_box
                                  ? selected_box_res
                                  : solve_phase2_box_route(t.id, t.map_idx);
                if (res.success) {
                    if (!execute_plan_step_by_step(res.path)) {
                        solver_log("Phase 2 aborted: %s", last_action_status);
                        stage_abort("phase2");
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
                // res.success=false: ???box task 閹恒劋绗??? 闁插秵鏌婇崗浣筋啅 BOMB 閸掑棙鏁幍褑顢?
                // (閸氾箑鍨?has_selected_box=true 娴兼碍妗堟稊鍛存▎???BOMB, 濮濊鎯???
                // 2026-06-14 [chain-bomb-unlock-v2] ???has_selected_box 濮橀晲绠欓梼缁橆剾 BOMB ???bug
                if (has_selected_box) {
                    has_selected_box = false;
                    // ???break, 缂佈呯敾 for 瀵邦亞骞嗛柆宥呭坊閸撯晙缍?task
                    // (閸撯晙缍?task ???TASK_BOMB @ chain 鐟欙綁鏀???wall, 鎼存棁顕???BOMB 閸掑棙鏁幎鎾冲煂)
                }
            }
        }

        // 2026-06-15 [chain-bomb-unlock-v3.2] chain 娑撹濮╅幍顐ｅ伎:
        */

        // Retry chain unlock whenever the normal task pass made no progress.
        // 濮ｅ繗鐤?action_taken=true, chain 濮樻瓕绻欐稉宥埿??? Box A/C 濮濆鏀ｉ崚鐗堢槷鐠ф稓绮???
        // v3.2 閺€閫涜礋: 閺冪姵娼???(娑撳秳绶???action_taken) 閹殿偅寮垮濠氭敚 box.
        //   閺堝顒???box + ???bomb ???缁斿宓嗛悙绋款暰, 娑撳秶鐡?閸忋劑鍎撮幒銊ょ瑝???閹靛秷袝???
        //   濮ｅ繗鐤嗘稉璇叉儕??? 閸忓牊甯归懗鑺ュ腹???box (action_taken=true), 閸愬秵顥呴弻銉︻劥???box 娑撹濮???
        //   娑撯偓鏉烆喖褰???1 ???(break), 娑撳鐤?continue 闁插秷鐦???
        //   chain 閸欘亜顕?A* 婢惰精瑙???box 鐟欙箑褰? buffer 鐎电鍏橀幒銊ょ稻鐠侯垵顫﹂崡鐘垫畱 box 鐟欙箑褰? 娑撳秴鍟???
        if (!action_taken && bomb_count > 0) {
            for (int pi = 0; pi < pending_tasks.size; ++pi) {
                int m = pending_tasks[pi];
                if (m < 0 || m >= mapping_count) continue;
                char bid = mapping[m].box;
                int b_idx = get_box_index_by_map_idx(m);
                if (b_idx >= 0 && b_idx < box_count && !boxes[b_idx].active) {
                    b_idx = -1;
                }
                if (b_idx < 0) continue;
                // 閸欘亜顕?A* 閹靛彞绗夐崚鏉跨暚閺佺鐭惧鍕畱 box (閻椻晝鎮婇惇鐔割劥??? ???chain
                SubtaskResult st0 = solve_subtask(bid, m);
                if (st0.success) continue;
                if (try_chain_bomb_unlock(b_idx, "phase2-proactive-chain")) {
                    capture_replay_frame();
                    action_taken = true;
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
                    stage_abort("phase2");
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
                // --- 閻犳亽鍔嶈啯鐎殿喖绻愰崢瑙勬償?classic_try_buffer_unblock(婵☆垪鈧磭纭€闁哄啰濮??? ---
                // find_buffer_move ???濞寸姷绮崜鐗堢▔閳ь剟宕ｉ鍥у幋闁规亽鍔庡▓鎴犵不閸楃偟鎽?闁规亽鍔岄崺宀€绮氬ú顏咃紳???
                // 婵絾妫佺欢婵嗏枖?classic_try_buffer_unblock 濞戞挻鎹囧Λ顒勫箥????INF 閻炴稑鐬???
                // stuck box + 闁瑰槑銈囩唴 blocker"闁稿姘ㄧ花璺ㄦ兜?buffer,濠㈣泛瀚???caged 闂佺偓鍎???
                // 闂佸じ鐒﹂鎾Υ閸屾繍鍤斿☉鏂款槹鑶╃€殿喖绻嬬粭鍛鐠佸磭绉块悶姘煎亜瀹曢亶鎯冮崟顓у敻???闂佹彃绉???ID 濞存粍甯￠弨锝夊Υ娴ｅ壊鏆伴梻鍌涙綑椤絿绮?
                // ???濞戞梻鍠曢崗妯兼偖椤愩儳绠规慨婵勫劚椤︹晠鎮堕崱鎰ㄥ亾?
                {
                    // ???pending_tasks ???mapping 缂佷究鍨圭槐鈺傛姜椤掍礁鐏?boxes[] 闁轰焦澹嗙划宥囨閵忕姷绌?
                    int box_indices_buf[MAX_BOXES];
                    int nb_buf = 0;
                    for (int pp = 0; pp < pending_tasks.size; ++pp) {
                        int mi = pending_tasks[pp];
                        int bi = get_box_index_by_map_idx(mi);
                        if (bi >= 0 && bi < box_count && boxes[bi].active) {
                            box_indices_buf[nb_buf++] = bi;
                        }
                    }
                    // classic_compute_raw_cost 闁告劕鎳橀崕鎾矗椤忓棙鏆?targets[] 闁轰焦澹嗙划宥嗙▔鐎ｎ偆鍨?
                    // ???A* 閻犱警鍨???闁圭鍋撳ù鐘劥缁绘牠鏌屽畝鈧ú鍧楀箳閵壯呰埗闁圭鍋撻柡鍫濐槺濞蹭即寮介崶锔剧憮???婵☆垪鈧磭纭€闁哄啰濮??????
                    int tgt_indices_buf[MAX_TARGETS];
                    int nt_buf = 0;
                    for (int ti = 0; ti < target_count; ++ti) {
                        tgt_indices_buf[nt_buf++] = ti;
                    }
                    if (nb_buf > 0 && nt_buf > 0 &&
                        classic_try_buffer_unblock(box_indices_buf, nb_buf,
                                                   tgt_indices_buf, nt_buf)) {
                        solver_log("[PHASE2] classic_try_buffer_unblock rescued the chain");
                        action_taken = true;
                    }
                }

                if (!action_taken) {
                    bool bomb_used = false;
                    for (int i = 0; i < tasks.size; ++i) {
                        Task bt = tasks[i];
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
                        SDBG_LOG("[BOMBEXEC] source=phase2-fallback wall0=(%d,%d) wall1=(%d,%d) priority=%d unlock_score=%d\n",
                                   bt.target.x, bt.target.y,
                                   bt.target.x + 1, bt.target.y + 1,
                                   bt.priority,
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
                        stage_abort("phase2");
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
    }
    if (phase2_stuck || !pending_tasks.empty()) {
        rt_kprintf("[PHASE2] abort: %d pending tasks remain, status=%s\n",
                   pending_tasks.size,
                   last_action_status);
        stage_abort("phase2");
        print_dry_run_timing("dry_run abort");
        return;
    }
    SDBG_LOG("[PHASE2] while loop exited, entering Phase 3\n");
    stage_done("phase2");
    } // end of else (Semantic Phase 2)
    // --- Phase 3: Return to Start (Optional) ---
#if ENABLE_RETURN_OBSTACLE_AVOID
    if (!flush_pending_collision_margin_recenter("phase3")) {
        stage_abort("phase3");
        return;
    }
#endif
    if (dry_run) {
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: skip Phase 3 return\n");
        stage_done("phase3_skip");
        print_dry_run_timing("dry_run end");
        PRINT_MSG("Solver Finished (dry_run).\n");
        return;
    }
    SDBG_LOG("[P3-DIAG-01] Phase3 enter\n");
    PRINT_MSG("Phase 3: Returning to Start...\n");

    // 1. Read the current observer pose.
    {
        const ObserverPose* pose = motion_pose_get();
        float cur_x = pose ? pose->x_cm : 0.0f;
        float cur_y = pose ? pose->y_cm : 0.0f;

        // 2. Select the configured return dock.
        ReturnTargetSelection return_target = {0};
        bool return_reached = false;
        select_nearest_return_target(cur_x, cur_y, &return_target);

        // 3. Execute the active return strategy.
#if ENABLE_RETURN_OBSTACLE_AVOID
        // Optional BFS path to the integer anchor, followed by dock closure.
        SDBG_LOG("[P3-RETURN] exec BFS visual mode anchor_g0=(%d,%d) anchor_g1=(%d,%d)\n",
                   return_target.anchor_row_g0, return_target.anchor_col_g0,
                   return_target.anchor_row_g0 + 1, return_target.anchor_col_g0 + 1);
        {
            point bfs_target(return_target.anchor_row_g0, return_target.anchor_col_g0);
            SimpleVector<point> obstacles;
            for(int k = 0; k < box_count; ++k)
                if (boxes[k].pos.x >= 0 && boxes[k].pos.y >= 0) obstacles.push_back(boxes[k].pos);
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
        if (!consume_pending_collision_margin_recenter_for_absolute_return("phase3_dock")) {
            rt_kprintf("[P3-RETURN] ERROR: pending recenter absorb refused\n");
            stage_abort("phase3");
            return;
        }
        // Default: drive directly to the floating-point dock target.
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
            if (move_ret == MOVE_RESULT_REACHED) {
                SDBG_LOG("[P3-RETURN] dock target reached via direct visual zone=%s\n", return_target.zone_tag);
            } else if (move_ret == MOVE_RESULT_VISUAL_DEGRADED_PASS) {
                SDBG_LOG("[P3-RETURN] dock target accepted without visual confirmation zone=%s\n",
                           return_target.zone_tag);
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
#if ENABLE_RETURN_RECHECK_COMPENSATION
            rt_kprintf("[P3-HANDOFF] dock visual target not reached, switch to return recheck loop\n");
            PRINT_MSG("Return dock target not reached. Switch to return recheck loop.\n");
#else
            LOG_I("[P3-HANDOFF] dock visual target not reached, continue level transition by policy");
            PRINT_MSG("Return dock target not reached. Continue level transition by policy.\n");
#endif
        } else {
            rt_kprintf("[P3-HANDOFF] dock visual target reached, still require NOMAP recheck\n");
        }

#if ENABLE_RETURN_RECHECK_COMPENSATION
        if (!run_return_recheck_loop(return_target)) {
            rt_kprintf("[P3-HANDOFF] return recheck failed, stop post process\n");
            stage_abort("phase3");
            return;
        }

        rt_kprintf("[P3-HANDOFF] return recheck confirmed NOMAP, enter handoff stage\n");
#else
        // One-shot return: any dock result may continue; skip NOMAP compensation.
        rt_kprintf("[P3-HANDOFF] one-shot return (recheck compensation disabled), enter handoff stage\n");
        return_recheck_reset();
#endif
    }
    
    PRINT_MSG("Solver Finished.\n");

    // Advance after Phase 2 completion; one-shot return does not gate on the dock result.
    g_auto_run_count++;

    if (MAX_AUTO_RUN_LIMIT > 0 && g_auto_run_count >= MAX_AUTO_RUN_LIMIT) {
        PRINT_MSG("Reached maximum auto run limit (%d). Halting.\n", MAX_AUTO_RUN_LIMIT);
        second_departure_set_error(SD_ERR_MAX_RUN_REACHED, "auto run limit reached");
        stage_abort("phase3");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "auto run limit reached");
        return; // Final configured level: do not start another departure/map cycle.
    }

    // Successful runs retain the existing direct departure and post-stop map handoff.
    SDBG_LOG("[P3-DIAG-07] post-proc enter\n");
    PRINT_MSG("Level completed. Return dock target reached. Triggering REMAP and yielding to UART thread...\n");
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "level complete, remap");
    
#if !ENABLE_KEEP_HEADING_ON_SECOND_DEPARTURE
    if (g_start_zone_recorded_heading_valid) {
        float recorded_heading = normalize_heading_deg_local(g_start_zone_recorded_heading_deg);
        float heading_err = normalize_heading_deg_local(recorded_heading - current_angle);
        SDBG_LOG("[P3-RETURN] restore physical heading target=%d current=%d err=%d\n",
                   (int)recorded_heading, (int)current_angle, (int)heading_err);
        if (fabsf(heading_err) > 2.0f) {
            PRINT_MSG("Restoring recorded physical heading...\n");
            ipsPhone_show(IPS_X_LEFT, IPS_LINE1, COL_YELLOW, "閹垹顦查崢鐔哄⒖閻炲棙婀為崥?..");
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
#else
    // Keep the current heading for the next departure; apply only the existing bias.
    current_angle += SECOND_DEPARTURE_ANGLE_BIAS_DEG;
#endif
    imu_heading_default_set_deg(current_angle);
    SDBG_LOG("[P3-DIAG-08] head aligned\n");

    // Reset only the MCU-side two-frame map debounce before the next level.
    extern char openmv_last_map[256];
    extern volatile bool openmv_last_valid;
    openmv_last_map[0] = '\0';
    openmv_last_valid = false;

    // Keep the current fast handoff: depart first, then request a new map after stop.
    extern void trigger_leave_start_zone(void);
    trigger_leave_start_zone();
    stage_done("phase3");
}

// 閻庤鐭粻鐔割渶濡鍚囬柛锔芥緲濞存﹢鏁嶉崼鈶┾偓鏍磽閺嶎偆鍨抽柨娑橆檧缁辨繄鈧稒蓱閺備線宕?SDRAM
// Select map from maps.h via sdbg_maps[]: semantic_solve [idx|map_N] (SDBG_ENABLED 门控)

#if SDBG_ENABLED
static void semantic_solve_entry(void* parameter) {
    int map_idx = (int)(rt_uint32_t)parameter - 1;
    if (map_idx < 0 || map_idx >= SDBG_MAP_NUM) {
        map_idx = SDBG_DEFAULT_MAP_IDX;
    }
    if (map_idx < 0 || map_idx >= SDBG_MAP_NUM) {
        map_idx = 0;
    }
    // 濠㈣泛绉撮崺妤呭礆?SDRAM buffer ???
    if (map_buffer == NULL) {
        map_buffer = (char*)rt_memheap_alloc(&sdram_heap, 4096);
        if (map_buffer == NULL) {
            rt_kprintf("Error: Failed to allocate map_buffer in SDRAM!\n");
            return;
        }
    }
    const char* selected_map_str = sdbg_maps[map_idx].data;
    if (selected_map_str == NULL) {
        rt_kprintf("Error: selected sdbg map is NULL! idx=%d\n", map_idx);
        return;
    }
    rt_kprintf("[semantic_solve] map %d: %s\n", map_idx, sdbg_maps[map_idx].name);
    strncpy(map_buffer, selected_map_str, 4096 - 1);
    map_buffer[4096 - 1] = '\0';

    SemanticSolver solver(map_buffer);
    solver.solve();
}

static int semantic_solve_parse_map_arg(const char* arg)
{
    if (arg == NULL || arg[0] == '\0') {
        return SDBG_DEFAULT_MAP_IDX;
    }

    for (int i = 0; i < SDBG_MAP_NUM; ++i) {
        if (strcmp(arg, sdbg_maps[i].name) == 0) {
            return i;
        }
    }

    int idx = 0;
    const char* s = arg;
    while (*s >= '0' && *s <= '9') {
        idx = idx * 10 + (*s - '0');
        ++s;
    }
    if (*s != '\0') {
        return -1;
    }
    if (idx >= 0 && idx < SDBG_MAP_NUM) {
        return idx;
    }
    if (idx >= 1 && idx <= SDBG_MAP_NUM) {
        return idx - 1;
    }
    return -1;
}

extern "C" int semantic_solve(int argc, char** argv) {
    int map_idx = semantic_solve_parse_map_arg((argc >= 2) ? argv[1] : NULL);
    if (map_idx < 0 || map_idx >= SDBG_MAP_NUM) {
        rt_kprintf("Usage: semantic_solve [0-%d|1-%d|map_N]\n",
                   SDBG_MAP_NUM - 1, SDBG_MAP_NUM);
        return -1;
    }

    rt_thread_t existing_tid = rt_thread_find((char*)"solver");
    if (existing_tid != RT_NULL) {
        rt_kprintf("Warning: Old solver thread found, trying to delete...\n");
        // 闁靛棙鍔掗幈銊﹀緞瀹ュ啠鍋撻幋顖滅獥閻庣敻鈧稓鑹鹃梺顐ｄ亢???rt_thread_create 闁告柣鍔嶉埀顑跨閸ㄥ崬顕欓搹瑙勭暠缂佹崘娉曢埢濂告晬鐏炵晫瀹夐悹鍥ュ劙婵炲洭鎮?rt_thread_delete
        // 闁兼澘濂旂粭澶愬及?rt_thread_detach (濞村吋鑹鹃閬嶆嚊?assertion failed 闁硅翰鍎甸弫濠傤潰缂佹ɑ绨?
        rt_thread_delete(existing_tid);
        rt_thread_mdelay(50); // Small delay to let system breathe
    }
    
    // Create a thread with large stack (64KB) to prevent stack overflow
    // and run the solver in it.
    rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry,
                                       (void*)(rt_uint32_t)(map_idx + 1),
                                       64 * 1024,
                                       20, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_kprintf("Error: Failed to create solver thread! (OOM)\n");
        return -1;
    }
    return 0;
}
MSH_CMD_EXPORT(semantic_solve, Run Semantic Sokoban Solver: semantic_solve [idx|map_N]);
#endif /* SDBG_ENABLED */

static void openmv_fill_map_buffer(const char* map_12x16) {
    if (!map_12x16) return;
    if (map_buffer == NULL) {
        map_buffer = (char*)rt_memheap_alloc(&sdram_heap, 4096);
        if (map_buffer == NULL) {
            rt_kprintf("Error: Failed to allocate map_buffer in SDRAM!\n");
            return;
        }
    }

    // 闂侇偅妲掔欢顐ｅ濡搫顕???
    // UART 閻忕偛鍊搁崙锛勪焊閸℃ɑ娈堕柟璇″枟閻楃顕ｈ箛鎾愁嚙???12???* 16闁告帗顨愮槐娆戞暜閿旇棄搴婇悶娑樼灱椤戜線鏁?
    // 婵縿鍊曢ˇ鈺呮儎鐎涙ê澶嶉柟椋庢焿缁€澶屾喆閿濆棛鈧粙鏁嶇仦鑲╃憹闁告劕绉风换妯兼偘鐏炲吋宕插ù锝嗘礃濡棙娼?
    
    int idx = 0;
    const char* p = map_12x16;
    
    for (int r = 0; r < 12; ++r) {
        for (int c = 0; c < 16; ++c) {
            char ch = '-';
            // 閻庣數绮竟妯荤▔鐎ｂ晝顏卞☉鎿冧簼濠€渚€寮崼婵堟憻???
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
        // [DISABLED] openmv_show_path_on_lcd() ???OpenMV 闁革附婢樺ù妯盒ч崒婢帞鎹勯姘辩獮闁挎稑娼祄vpath闁挎稑顦版晶鐣屾偘鐏炶偐鐟愬☉鎾愁儐閺嬪啯绋?
        // 闁烩晛鐡ㄧ敮瀵告嫬閸愵亝鏆?ips200_fill_rect / ips200_show_string 缂佹稑顦花宕囦沪?SPI LCD 闁瑰灝绉崇紞鏃堟晬?
        // ???main 缂佹崘娉曢埢濂稿箰娴ｈ櫣鏁鹃柟绗涘棭鏀???ipsPhone_show 缂侇垵顕ч崹顏嗘嫬閸愵亝鏆忔鐐舵硾瑜板倻鎷嬮崸妤侊紪闁告艾濂???SPI 闁诡剝宕甸崵搴ㄥΥ?
        // 闁汇垹褰夌花顒佺▔閵堝嫭娅犻柛褍娲﹀Λ銈嗙閹烘挻鐏卞ǎ鍥ㄧ箖婵垽鏁嶇€涚澋I 闁哄啳娉涚花顓犳偖椤愩倗澹冮柛褍楠忕槐婵堟喆閿曗偓???HardFault 閻庝絻澹堥崵褏鍖栭懡銈囧煚婵繄绮┃鈧???
        // 閺夆晜鐟ょ粭灞筋潰閵堝懎顤?draw_grid_lcd() 閻炴凹鍋嗛々锕傛偨閵娧勭暠闁哄秶鎳撳ú婊呪偓鐟拌嫰閸欏繑绋夐埀顒勬嚊鏉堝墽绀凷PI 闁诡剝宕甸崵搴ｇ博閻愭壆鎸ㄩ柨娑橆槶???
        //
        // [閻犲洤锕ラ弻鍥┾偓瑙勭煯缂嶅尳 闂侇偅淇???DIAG 閻犲洤锕ラ弻鍥籍閵夈儳绠剁痪顓у枦椤撳鏁嶅顓у姤闁哄牐娅ｈ彊閻庤鑹捐ぐ鍌炴偨閻旈攱韬?
        //   [MOVE EXEC] result=REACHED 濞戞柨顑呴幃妤呭Υ娴ｈ鎷遍柛鎴ｅГ閺嗙喓鎷崘顏呮殢濠㈣泛瀚哥槐姗ULT_BC_OMVPATH_SEND_PATH
        //   闁哄秴娲╅鍥ㄧ▕鐎ｎ亜顤呴柨娑橆檧缁辨繃绋?draw_grid_lcd 婵繄绮┃鈧柣婊勫閽栧嫰宕ョ拠鍙夊€ら柨娑樻湰閻楁挳宕堕悩鎻掔伈闁哄偆鍘虹粩鎾嚊濞ｎ兘鍋?
        //
        // [闁诡厹鍨归ˇ鏌ュ级閳ュ弶顐絔 闁兼眹鍎遍幃妤冪磼椤撱垺浠橀柛锔哄姀椤曟氨鎹勯姘辩獮濞戞搩鍘藉Ο澶岀矆妤﹁法鐔呯€垫澘瀚哥槐婵婄疀閸涙番鈧繐顭ㄩ檱閸愮粯绂掗妷銈囩憮濞戞柨顑勭粩鎾晬?
        //   1. 鐎殿喗娲栭崣鍡涘礂閵娿儳婀?LCD 濞存粍甯楅弸濂告煥娓氬﹦绀夋慨鐟板€借缂佹崘娉曢埢鍏肩▔?main 缂佹崘娉曢埢濂稿锤閸ャ劌鐦梺澶哥閹宕樺鍡樻儥???SPI???
        //   2. 闁衡偓閸︻厽鏆忓☉鎾瑰吹閸ゅ海绮欑€ｂ晛鏁╅柣鐐叉閸╂盯寮悧鍫熺厵婵℃鐗炵槐浼村嫉椤掑倸娈犵紒瀣儏瑜把囧礃濞嗘劗鍨奸煫鍥ㄣ仦???缂傚倹鎸搁崯鍧楀礌閻氬绀?
        //      main 鐎甸偊浜為獮鍡樻姜椤旀鍤勯柛姘捣缁儤绋夐埀顒傛嫬閸愵亝鏆?LCD 闁告帡鏀遍弻濠囨晬鐏炴垝姘﹂幖瀛樻礋娴尖晠宕楀鍫熺《缂佹崘娉???SPI 妤犵偠娉涜ぐ鍌炲Υ?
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
    // 
    // 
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
    // 缂佹崘娉曢埢濂稿冀?64KB闁挎稒鑹???32KB闁挎稑鑻???omvpath闁挎稑鑻妵鍥捶閺夋寧绂堝☉鎾愁儏椤﹁法浠﹂崒婵堟闁活潿鍔岄悺銊╁捶閵婏妇鍨芥繝褋鍨归崵顓燁槹鎼淬劍鐝﹂柨娑樻湰婢ф寧寰勮???64KB???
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

extern "C" void semantic_init_solver_position_from_map(const char* map_data) {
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
                solver_current_row = r + 1;
                solver_current_col = c + 1;
                return;
            }
            c++;
        }
        p++;
    }
}

extern "C" int semantic_reanchor_map_player_from_abs_grid(int row_g0, int col_g0) {
    char* old_player = NULL;
    char* target_cell = NULL;
    int row = 0;
    int col = 0;
    char* p = openmv_map_cache;

    if (openmv_map_cache[0] == '\0' ||
        row_g0 < 0 || row_g0 >= 12 ||
        col_g0 < 0 || col_g0 >= 16) {
        return 0;
    }

    while (*p) {
        if (*p == '\n') {
            row++;
            col = 0;
        } else if (*p != '\r') {
            if (*p == '@') {
                old_player = p;
            }
            if (row == row_g0 && col == col_g0) {
                target_cell = p;
            }
            col++;
        }
        p++;
    }

    if (target_cell == NULL ||
        *target_cell == '#' ||
        *target_cell == '.' ||
        (*target_cell >= '0' && *target_cell <= '9') ||
        (*target_cell >= 'A' && *target_cell <= 'J') ||
        *target_cell == '$' ||
        *target_cell == '*') {
        return 0;
    }

    if (old_player != NULL) {
        *old_player = '-';
    }
    *target_cell = '@';
    semantic_init_solver_position_from_map(openmv_map_cache);
    wifi_spi_send_map(openmv_map_cache);
    SDBG_LOG("[START-HANDOFF] map @ reanchored to ABS derived grid g0=(%d,%d)\n",
             row_g0, col_g0);
    return 1;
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
        SDBG_LOG("Local ABS verify skipped: invalid grid (%d,%d)\n", check_row, check_col);
        return -2;
    }

    SDBG_LOG("Local ABS verify request: (%d,%d)\n", check_row, check_col);
    return verify_position_with_openmv(check_row, check_col);
}
MSH_CMD_EXPORT(semantic_send_check_now, Verify current grid from local ABS snapshot);

extern "C" void solve_now(void) {
    if (strlen(openmv_map_cache) > 0) {
        rt_kprintf("Starting solver with cached map...\n");
        semantic_solve_openmv_path(openmv_map_cache);
    } else {
        rt_kprintf("No map cached! Send map via UART8 first.\n");
        // Optional: Use default map for testing
        // semantic_solve_openmv_path(sdbg_maps[SDBG_DEFAULT_MAP_IDX].data);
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
 * Task1 婵繄绮悧鍝ユ偘閵娧勭ゲ闁稿繐鍟块悿鍕偝閺夊灝鍤掗柛銉у仱閳ь兘鍋撻柛鎺斿█濞呭酣鏁?
 *   - classic_build_dead_square_table()
 *   - classic_is_dead_square()
 * 閻庣數鎳撶花鍙夊緞鐎涙ɑ鐎???semantic_solver_port.h 闁汇劌瀚敍鎰板及鎼存繄鐦嶇€瑰憡褰冮幃鎾愁潰閵夈儱鐏╅梻鍕╁€???
 * ------------------------------------------------------------------ */

// 鐎殿喒鍋撻柡鈧幆褎鍕鹃柛銉﹀劤閹烩晛螞閳ь剟鏁嶅槌栧敻闁愁偅甯炲ú浼村冀?L 闁搞劌顑囧ú璺ㄧ棯婢跺摜鐟愰柡鍐█濞堟壆鍠婂蹇曠???+ 闁稿繑婀圭划顒傜不閹插绀嗛柨娑樼灱濞插潡骞掗妷銊х闁搞儳鍋橀崣濠勭不濡炴儳鏁╁ù鐘插殩???
// 閻犲搫鐤囩换鍐偓鐟版湰???A*闁靛棗鍊界换鎴﹀炊?-1 閻炴稏鍔庨妵姘崇疀椤愶綆姊惧☉鎾崇Т瑜版煡鎮介…鎺旂閻犲鍟伴弫銈夊棘閻熸壆瀹夐柛銉у仱閳ь兘鍋???A*???
// 濞寸媴绲奸悳顖涚▔?classic_compute_real_cost 閻犲浂鍘虹粻鐔哥▔閳ь剟鎳涙潏鍓х獥闁规亽鍔庨鍫濐潰?+ 闁绘壕鏅涢宥咁潰閵夘煈鏀?+ 缂佸矂缂氶摂瀣箚閳哄啰绋?+ 閺夌儐鍓欓幃婊堝箚閳哄啰绋???
int SemanticSolver::classic_try_fast_cost(int box_idx, int target_idx) {
    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    int dr = tgt_pos.x - box_pos.x;
    int dc = tgt_pos.y - box_pos.y;
    int sr = (dr > 0) ? 1 : (dr < 0) ? -1 : 0;
    int sc = (dc > 0) ? 1 : (dc < 0) ? -1 : 0;

    // 閺夊牆鎳庢慨顏堟晬濮橆厼顥囬柟璇茬箳濞茶法鐥?(r1,c1)???r2,c2) 闁哄嫷鍨伴幆渚€寮悩宸毎濞戞挻姊瑰Λ銈夊礂閺堢數閾傛繛鍙夋缁岊剛绮?
    auto line_clear = [&](int r1, int c1, int r2, int c2) -> bool {
        int ls = (r2 > r1) ? 1 : (r2 < r1) ? -1 : 0;
        int lc = (c2 > c1) ? 1 : (c2 < c1) ? -1 : 0;
        for (int r = r1, c = c1; ; r += ls, c += lc) {
            if (r != box_pos.x || c != box_pos.y) {
                if (is_wall(r, c)) return false;
                for (int i = 0; i < box_count; ++i) {
                    if (i == box_idx) continue;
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

    // L 闁搞劌顑勭悮閬嶅级閳ユ枼鍋撳▎鎾亾婢跺海鐔呯€垫澘瀚哥槐浼村礂閸綆鏀介柛姘???/ 闁稿繐鐗嗛崹顏堝触鎼淬値鏀?
    bool row_first = line_clear(box_pos.x, box_pos.y, tgt_pos.x, box_pos.y)
                  && line_clear(tgt_pos.x, box_pos.y, tgt_pos.x, tgt_pos.y);
    bool col_first = line_clear(box_pos.x, box_pos.y, box_pos.x, tgt_pos.y)
                  && line_clear(box_pos.x, tgt_pos.y, tgt_pos.x, tgt_pos.y);

    if (!row_first && !col_first) return -1;

    int pushes = abs(dr) + abs(dc);
    if (dr != 0 && dc != 0) {
        const int dr_local[4] = {-1, 1, 0, 0};
        const int dc_local[4] = {0, 0, -1, 1};

        auto l_route_cost = [&](bool row_axis_first) -> int {
            point sim_box = box_pos;
            point sim_player = player;
            int dirs[64];
            int dir_count = 0;

            auto append_axis = [&](bool row_axis) {
                if (row_axis) {
                    int dx = tgt_pos.x - sim_box.x;
                    int d = (dx < 0) ? 0 : 1;
                    for (int k = 0; k < abs(dx) &&
                                    dir_count < (int)(sizeof(dirs) / sizeof(dirs[0])); ++k) {
                        dirs[dir_count++] = d;
                    }
                    sim_box.x = tgt_pos.x;
                } else {
                    int dy = tgt_pos.y - sim_box.y;
                    int d = (dy < 0) ? 2 : 3;
                    for (int k = 0; k < abs(dy) &&
                                    dir_count < (int)(sizeof(dirs) / sizeof(dirs[0])); ++k) {
                        dirs[dir_count++] = d;
                    }
                    sim_box.y = tgt_pos.y;
                }
            };

            sim_box = box_pos;
            append_axis(row_axis_first);
            append_axis(!row_axis_first);
            sim_box = box_pos;

            int total = 0;
            int initial_walk = -1;
            int push_segments = 0;
            int last_push_dir = -1;
            for (int si = 0; si < dir_count; ++si) {
                int d = dirs[si];
                point next_box(sim_box.x + dr_local[d], sim_box.y + dc_local[d]);
                point push_pos(sim_box.x - dr_local[d], sim_box.y - dc_local[d]);
                if (next_box.x < 0 || next_box.x >= rows ||
                    next_box.y < 0 || next_box.y >= cols ||
                    push_pos.x < 0 || push_pos.x >= rows ||
                    push_pos.y < 0 || push_pos.y >= cols) {
                    return -1;
                }
                if (is_wall(next_box.x, next_box.y) ||
                    is_wall(push_pos.x, push_pos.y)) {
                    return -1;
                }
                for (int i = 0; i < box_count; ++i) {
                    if (i == box_idx) continue;
                    if (boxes[i].pos == next_box || boxes[i].pos == push_pos) return -1;
                }
                for (int i = 0; i < bomb_count; ++i) {
                    if (bombs[i] == next_box || bombs[i] == push_pos) return -1;
                }

                int walk_steps = 0;
                if (last_push_dir < 0 || last_push_dir != d) {
                    SimpleVector<point> obstacles;
                    for (int i = 0; i < box_count; ++i) {
                        if (i == box_idx) continue;
                        obstacles.push_back(boxes[i].pos);
                    }
                    for (int i = 0; i < bomb_count; ++i) {
                        obstacles.push_back(bombs[i]);
                    }
                    obstacles.push_back(sim_box);
                    SimpleVector<point> walk = bfs_path(sim_player, push_pos, obstacles);
                    if (walk.empty()) return -1;
                    walk_steps = walk.size - 1;
                } else if (!(sim_player == push_pos)) {
                    return -1;
                }
                total += walk_steps * PLAN_COST_MOVE_STEP;
                if (initial_walk < 0) initial_walk = walk_steps;
                total += PLAN_COST_PUSH_STEP;
                if (last_push_dir < 0 || last_push_dir != d) {
                    ++push_segments;
                }
                if (last_push_dir >= 0 && last_push_dir != d) {
                    total += PLAN_COST_PUSH_DIR_CHANGE;
                }
                last_push_dir = d;
                sim_player = sim_box;
                sim_box = next_box;
            }
            if (!(sim_box == tgt_pos)) return -1;
            if (initial_walk > 0) {
                total += initial_walk * PLAN_COST_INITIAL_WALK_FACTOR;
            }
            if (PLAN_COST_COMPOUND_PUSH_PENALTY > 0 && push_segments > 1) {
                total += (push_segments - 1) * PLAN_COST_COMPOUND_PUSH_PENALTY;
            }
            return total;
        };

        int best_l = -1;
        if (row_first) best_l = l_route_cost(true);
        if (col_first) {
            int c = l_route_cost(false);
            if (c >= 0 && (best_l < 0 || c < best_l)) best_l = c;
        }
        if (best_l < 0) {
            return -1;
        }
    }

    // 闁绘壕鏅涢宥夊礆閻楀牆鑵圭紒鐘虹簿閹癸絾鎱ㄧ€ｂ晝绉撮柣銊ュ椤掔偟鎮板畝鍐崺缂佸倹鐪归埀顒€鍊风粭澶愭嚄閻ｅ本鏆?Manhattan闁挎稒淇虹化鐘碘偓璇″亜濞存﹢鏌屽畝鍕吘濠⒀勭懃缁躲垻鏁宀婃綄???
    // 濞村吋婢橀惃顒傛嫚閵夈儮鍋撻梻瀵哥獥???Hungarian/lookahead 闂侇偄顦扮€氥劎鈧湱鍋ゅ顖氼嚗閸絿绠奸柣銊ュ椤斿牏鈧稒鍔???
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
            if (i == box_idx) continue;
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

    // 闁哄倻鎳撻幃婊堝礆閸ャ劌搴婇柡鍐ㄥ濞堟垿鎮抽埡渚囧晙闂佹彃绉撮悾鐐媴瀹ュ棭鍔???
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

bool SemanticSolver::classic_decision_pair_allowed(int box_idx,
                                                   int target_idx,
                                                   const DecisionGraph* graph) const {
    if (box_idx < 0 || box_idx >= box_count ||
        target_idx < 0 || target_idx >= target_count ||
        !boxes[box_idx].active) {
        return false;
    }

    DecisionGraph* cached_graph = RT_NULL;
    if (!graph) {
        if (!decision_ensure_cache(&cached_graph, RT_NULL, false)) {
            return true;
        }
        graph = cached_graph;
    }
    if (!graph) return true;

    int box_node = decision_node_for_cell(*graph, boxes[box_idx].pos);
    int target_node = decision_node_for_cell(*graph, targets[target_idx].pos);
    if (box_node < 0 || target_node < 0) return true;
    if (box_node == target_node) return true;

    for (int b = 0; b < box_count; ++b) {
        if (b == box_idx || !boxes[b].active) continue;
        int other_node = decision_node_for_cell(*graph, boxes[b].pos);
        if (other_node == target_node) {
            return false;
        }
    }

    return decision_graph_distance(*graph, box_node, target_node) < CLASSIC_INF_COST;
}

bool SemanticSolver::classic_decision_pair_allowed_with_delta(
    int box_idx,
    int target_idx,
    const DecisionGraph& graph,
    const DecisionBombDelta& delta) const {
    if (box_idx < 0 || box_idx >= box_count ||
        target_idx < 0 || target_idx >= target_count) {
        return false;
    }
    if (!boxes[box_idx].active) return false;

    int box_node = decision_node_for_cell(graph, boxes[box_idx].pos);
    int target_node = decision_node_for_cell(graph, targets[target_idx].pos);
    if (box_node < 0 || target_node < 0) return true;
    if (box_node == target_node) return true;

    for (int b = 0; b < box_count; ++b) {
        if (b == box_idx || !boxes[b].active) continue;
        int other_node = decision_node_for_cell(graph, boxes[b].pos);
        if (other_node == target_node) {
            return false;
        }
    }

    if (decision_graph_distance(graph, box_node, target_node) < CLASSIC_INF_COST) {
        return true;
    }

    int reachable[DECISION_MAX_REACH_NODES];
    int reachable_count = 0;
    decision_collect_reachable_with_deltas(graph,
                                           &box_node,
                                           1,
                                           RT_NULL,
                                           0,
                                           true,
                                           reachable,
                                           &reachable_count,
                                           DECISION_MAX_REACH_NODES,
                                           &delta);
    return decision_node_in_set(reachable, reachable_count, target_node);
}

SemanticSolver::ClassicJointCost SemanticSolver::classic_evaluate_joint_sequence(
    SimpleVector<ClassicJointMemoEntry>& memo) {
    uint16_t active_box_mask = 0;
    uint16_t free_target_mask = 0;
    int active_box_count = 0;
    int free_target_count = 0;

    for (int bi = 0; bi < box_count; ++bi) {
        if (!boxes[bi].active) continue;
        active_box_mask |= (uint16_t)(1u << bi);
        ++active_box_count;
    }
    for (int ti = 0; ti < target_count; ++ti) {
        if (classic_target_occupied[ti]) continue;
        free_target_mask |= (uint16_t)(1u << ti);
        ++free_target_count;
    }

    ClassicJointCost terminal = {};
    terminal.feasible = true;
    terminal.first_box_index = -1;
    terminal.first_target_index = -1;
    if (active_box_count == 0) return terminal;

    ClassicJointCost infeasible = {};
    infeasible.feasible = false;
    infeasible.distance = CLASSIC_INF_COST;
    infeasible.mixed_score = CLASSIC_INF_COST;
    infeasible.first_box_index = -1;
    infeasible.first_target_index = -1;
    infeasible.first_distance = CLASSIC_INF_COST;
    infeasible.first_mixed_score = CLASSIC_INF_COST;
    if (free_target_count < active_box_count) return infeasible;

    for (int mi = 0; mi < memo.size; ++mi) {
        const ClassicJointMemoEntry& entry = memo[mi];
        if (entry.active_box_mask == active_box_mask &&
            entry.free_target_mask == free_target_mask &&
            entry.player_pos == player) {
            return entry.cost;
        }
    }

    ClassicJointCost best = infeasible;
    for (int bi = 0; bi < box_count; ++bi) {
        if (!boxes[bi].active) continue;
        point box_pos = boxes[bi].pos;

        for (int ti = 0; ti < target_count; ++ti) {
            if (classic_target_occupied[ti] ||
                !classic_decision_pair_allowed(bi, ti)) {
                continue;
            }

            point target_pos = targets[ti].pos;
            SubtaskResult res =
                solve_subtask_by_pos_with_inactive_retry(box_pos, target_pos);
            if (!res.success) continue;
            classic_apply_enroute_target_truncate(&res, target_pos);

            bool path_uses_bomb = false;
            for (int ai = 0; ai < res.path.size; ++ai) {
                if (res.path[ai].type == ActionType::EXPLODE) {
                    path_uses_bomb = true;
                    break;
                }
            }
            if (path_uses_bomb) continue;

            int consumed_target = classic_find_free_target_at(res.new_box_pos);
            if (consumed_target < 0) continue;

            int immediate_distance = score_vehicle_grid_distance(res.path);
            int immediate_mixed_score = score_subtask_result(res);

            point saved_player = player;
            point saved_box_pos = boxes[bi].pos;
            bool saved_box_active = boxes[bi].active;
            bool saved_target_occupied =
                classic_target_occupied[consumed_target];

            player = res.new_player_pos;
            boxes[bi].pos = point(-1, -1);
            boxes[bi].active = false;
            classic_target_occupied[consumed_target] = true;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            ClassicJointCost tail = classic_evaluate_joint_sequence(memo);

            classic_target_occupied[consumed_target] = saved_target_occupied;
            boxes[bi].active = saved_box_active;
            boxes[bi].pos = saved_box_pos;
            player = saved_player;
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            if (!tail.feasible) continue;
            int total_distance = immediate_distance + tail.distance;
            int total_mixed_score = immediate_mixed_score + tail.mixed_score;
            if (!best.feasible ||
                route_distance_better(total_distance,
                                      total_mixed_score,
                                      bi,
                                      ti,
                                      best.distance,
                                      best.mixed_score,
                                      best.first_box_index,
                                      best.first_target_index)) {
                best.feasible = true;
                best.distance = total_distance;
                best.mixed_score = total_mixed_score;
                best.first_box_index = bi;
                best.first_target_index = ti;
                best.first_distance = immediate_distance;
                best.first_mixed_score = immediate_mixed_score;
            }
        }
    }

    ClassicJointMemoEntry entry = {};
    entry.active_box_mask = active_box_mask;
    entry.free_target_mask = free_target_mask;
    entry.player_pos = player;
    entry.cost = best;
    memo.push_back(entry);
    return best;
}

bool SemanticSolver::classic_select_joint_route(
    const int* box_indices, int nb,
    const int* target_indices, int nt,
    ClassicJointSearchResult* selected) {
    if (selected == RT_NULL) return false;
    selected->found = false;
    selected->box_slot = -1;
    selected->target_slot = -1;
    selected->immediate_distance = CLASSIC_INF_COST;
    selected->immediate_mixed_score = CLASSIC_INF_COST;
    selected->total_distance = CLASSIC_INF_COST;
    selected->total_mixed_score = CLASSIC_INF_COST;
    if (box_indices == RT_NULL || target_indices == RT_NULL ||
        nb <= 0 || nt < nb) {
        return false;
    }

    SimpleVector<ClassicJointMemoEntry> memo;
    ClassicJointCost choice = classic_evaluate_joint_sequence(memo);
    if (!choice.feasible || choice.first_box_index < 0 ||
        choice.first_target_index < 0) {
        return false;
    }

    for (int b = 0; b < nb; ++b) {
        if (box_indices[b] == choice.first_box_index) {
            selected->box_slot = b;
            break;
        }
    }
    for (int t = 0; t < nt; ++t) {
        if (target_indices[t] == choice.first_target_index) {
            selected->target_slot = t;
            break;
        }
    }
    if (selected->box_slot < 0 || selected->target_slot < 0) return false;

    selected->found = true;
    selected->immediate_distance = choice.first_distance;
    selected->immediate_mixed_score = choice.first_mixed_score;
    selected->total_distance = choice.distance;
    selected->total_mixed_score = choice.mixed_score;
    return true;
}

bool SemanticSolver::classic_extend_straight_execution_plan(
    int first_box_idx,
    const SubtaskResult& first_result,
    SimpleVector<Action>* execution_path,
    int* batched_box_count) {
    if (!execution_path || !batched_box_count ||
        game_mode != GAME_MODE_CLASSIC ||
        first_box_idx < 0 || first_box_idx >= box_count ||
        !first_result.success || first_result.path.empty()) {
        return false;
    }

    *execution_path = first_result.path;
    *batched_box_count = 1;

    point route_player = player;
    point straight_dir(0, 0);
    for (int i = 0; i < first_result.path.size; ++i) {
        const Action& action = first_result.path[i];
        if (action.type == ActionType::EXPLODE) return false;
        point next_player = action_player_target(action);
        point dir = normalize_axis_step(route_player, next_player);
        if (point_manhattan_len(dir) == 1) straight_dir = dir;
        route_player = next_player;
    }
    if (point_manhattan_len(straight_dir) != 1) return false;

    point saved_player = player;
    point saved_box_pos[MAX_BOXES];
    bool saved_box_active[MAX_BOXES];
    bool saved_target_occupied[MAX_TARGETS];
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        saved_box_pos[i] = boxes[i].pos;
        saved_box_active[i] = boxes[i].active;
    }
    for (int i = 0; i < target_count && i < MAX_TARGETS; ++i) {
        saved_target_occupied[i] = classic_target_occupied[i];
    }

    auto restore_state = [&]() {
        player = saved_player;
        for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
            boxes[i].pos = saved_box_pos[i];
            boxes[i].active = saved_box_active[i];
        }
        for (int i = 0; i < target_count && i < MAX_TARGETS; ++i) {
            classic_target_occupied[i] = saved_target_occupied[i];
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
    };

    int first_target = classic_find_free_target_at(first_result.new_box_pos);
    if (first_target < 0) {
        restore_state();
        return false;
    }
    boxes[first_box_idx].pos = first_result.new_box_pos;
    boxes[first_box_idx].active = false;
    classic_target_occupied[first_target] = true;
    player = first_result.new_player_pos;
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif

    for (int round = 1; round < box_count; ++round) {
        int box_indices[MAX_BOXES];
        int target_indices[MAX_TARGETS];
        int nb = 0;
        int nt = 0;
        for (int i = 0; i < box_count; ++i) {
            if (boxes[i].active) box_indices[nb++] = i;
        }
        for (int i = 0; i < target_count; ++i) {
            if (!classic_target_occupied[i]) target_indices[nt++] = i;
        }
        if (nb <= 0 || nt < nb) break;

        ClassicJointSearchResult next_choice = {};
        if (!classic_select_joint_route(box_indices,
                                        nb,
                                        target_indices,
                                        nt,
                                        &next_choice)) {
            break;
        }
        int next_box_idx = box_indices[next_choice.box_slot];
        int next_target_idx = target_indices[next_choice.target_slot];
        SubtaskResult next_result = solve_subtask_by_pos_with_inactive_retry(
            boxes[next_box_idx].pos,
            targets[next_target_idx].pos);
        if (!next_result.success) break;
        classic_apply_enroute_target_truncate(&next_result,
                                              targets[next_target_idx].pos);

        bool has_motion = false;
        bool remains_straight = true;
        point next_route_player = player;
        for (int i = 0; i < next_result.path.size; ++i) {
            const Action& action = next_result.path[i];
            if (action.type == ActionType::EXPLODE) {
                remains_straight = false;
                break;
            }
            point next_player = action_player_target(action);
            point dir = normalize_axis_step(next_route_player, next_player);
            if (point_manhattan_len(dir) == 1) {
                has_motion = true;
                if (dir != straight_dir) {
                    remains_straight = false;
                    break;
                }
            }
            next_route_player = next_player;
        }
        if (!has_motion || !remains_straight) break;

        int completed_target = classic_find_free_target_at(next_result.new_box_pos);
        if (completed_target < 0) break;
        for (int i = 0; i < next_result.path.size; ++i) {
            execution_path->push_back(next_result.path[i]);
        }
        boxes[next_box_idx].pos = next_result.new_box_pos;
        boxes[next_box_idx].active = false;
        classic_target_occupied[completed_target] = true;
        player = next_result.new_player_pos;
        ++(*batched_box_count);
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
    }

    restore_state();
    return *batched_box_count > 1;
}

int SemanticSolver::classic_compute_real_cost(int box_idx, int target_idx) {
    if (!boxes[box_idx].active) return CLASSIC_INF_COST;
    if (!classic_decision_pair_allowed(box_idx, target_idx)) return CLASSIC_INF_COST;

    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    // 闁搞儳鍋ら埀顑藉亾闁告帗婢橀悾顒勫极?A*闁挎稑鐗愰浼存偐閼哥鍋撴笟濠勭濞戞挸绉抽幈銊╁绩閻у摜绀?
    SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);

    if (!res.success) return CLASSIC_INF_COST;
    return score_vehicle_grid_distance(res.path);
}

int SemanticSolver::classic_compute_raw_cost(int box_idx, int target_idx) {
    if (!boxes[box_idx].active) return CLASSIC_INF_COST;
    if (!classic_decision_pair_allowed(box_idx, target_idx)) return CLASSIC_INF_COST;

    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);

    if (!res.success) return CLASSIC_INF_COST;

    return score_vehicle_grid_distance(res.path);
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

bool SemanticSolver::classic_assignment_has_finite_solution_with_delta(
    const int* box_indices, int nb,
    const int* target_indices, int nt,
    const DecisionGraph& graph,
    const DecisionBombDelta& delta,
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
            int bi = box_indices[b];
            int ti = target_indices[t];
            if (!classic_decision_pair_allowed_with_delta(bi, ti, graph, delta)) {
                continue;
            }
            if (!boxes[bi].active) continue;
            point box_pos = boxes[bi].pos;
            point tgt_pos = targets[ti].pos;
            if (box_pos == tgt_pos) {
                cost[b * n + t] = 0;
                continue;
            }
            SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);
            if (!res.success) continue;
            cost[b * n + t] = score_vehicle_grid_distance(res.path);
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

    BombRouteSelection best_route;
    int best_wall_order = CLASSIC_INF_COST;
    int wall_order = 0;

    for (int b = 0; b < nb; ++b) {
        point box_pos = boxes[box_indices[b]].pos;

        for (int t = 0; t < nt; ++t) {
            point tgt_pos = targets[target_indices[t]].pos;
            SimpleVector<point> through_path = astar_path_through_walls(box_pos, tgt_pos);
            SimpleVector<point> walls = get_walls_in_path(through_path);

            for (int w = 0; w < walls.size; ++w) {
                BombRouteSelection route;
                int candidate_order = wall_order++;
                if (!select_distance_first_bomb_route(walls[w], false, &route)) {
                    continue;
                }
                if (!best_route.found ||
                    route_distance_better(route.route_distance,
                                          route.route_score,
                                          route.route_cost,
                                          candidate_order,
                                          best_route.route_distance,
                                          best_route.route_score,
                                          best_route.route_cost,
                                          best_wall_order)) {
                    best_route = route;
                    best_wall_order = candidate_order;
                }
            }
        }
    }

    if (!best_route.found) return false;
    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BOMB] path-unblock reason=%s wall=(%d,%d) distance=%d\n",
                 reason ? reason : "unknown",
                 best_route.actual_wall.x + 1,
                 best_route.actual_wall.y + 1,
                 best_route.route_distance);
    }
    SDBG_LOG("[BOMBEXEC] source=classic-path-unblock reason=%s wall0=(%d,%d) wall1=(%d,%d) distance=%d\n",
             reason ? reason : "unknown",
             best_route.actual_wall.x,
             best_route.actual_wall.y,
             best_route.actual_wall.x + 1,
             best_route.actual_wall.y + 1,
             best_route.route_distance);
    if (!execute_bomb_route(best_route)) return false;
    capture_replay_frame();
    print_grid();
    return true;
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
    bool is_plain_gain = (reason && strcmp(reason, "gain") == 0);
    if (is_plain_gain &&
        base_feasible &&
        base_total < CLASSIC_BOMB_GAIN_MIN_BASE_TOTAL) {
        return false;
    }

    struct BombWallCandidate {
        point wall;
        int priority;
    };
    SimpleVector<BombWallCandidate> cand;

    auto add_candidate = [&](point w, int priority) {
        if (w.x <= 0 || w.x >= rows - 1 || w.y <= 0 || w.y >= cols - 1) return;
        if (!is_wall(w.x, w.y)) return;
        for (int i = 0; i < cand.size; ++i) {
            if (cand[i].wall == w) {
                if (priority > cand[i].priority) cand[i].priority = priority;
                return;
            }
        }
        cand.push_back({w, priority});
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

    for (int a = 0; a < cand.size - 1; ++a) {
        for (int b = a + 1; b < cand.size; ++b) {
            if (cand[b].priority > cand[a].priority) {
                BombWallCandidate tmp = cand[a];
                cand[a] = cand[b];
                cand[b] = tmp;
            }
        }
    }

    int eval_limit = cand.size;
    int best_gain = -CLASSIC_INF_COST;
    int best_after_total = CLASSIC_INF_COST;
    int best_total_vehicle_distance = CLASSIC_INF_COST;
    int best_removed_count = 0;
    int best_candidate_order = CLASSIC_INF_COST;
    point saved_bombs[MAX_BOXES];
    bool best_after_feasible = false;
    BombRouteSelection best_route;
    DecisionGraph* base_graph = RT_NULL;
    DecisionBombTable* base_table = RT_NULL;
    bool have_decision_delta =
        decision_ensure_cache(&base_graph, &base_table, false) &&
        base_graph && base_table;

    for (int ci = 0; ci < eval_limit; ++ci) {
        point wall = cand[ci].wall;

        BombRouteSelection route;
        if (!select_distance_first_bomb_route(wall, false, &route)) continue;

        SimpleVector<point> removed;
        collect_blast_tiles(route.actual_wall, &removed,
                            /*skip_player=*/true,
                            /*skip_boxes=*/true);
        if (removed.size == 0) continue;

        DecisionBombDelta local_delta;
        const DecisionBombDelta* eval_delta = RT_NULL;
        if (have_decision_delta) {
            eval_delta = decision_find_bomb_delta(*base_table, route.actual_wall);
            if (!eval_delta) {
                memset(&local_delta, 0, sizeof(local_delta));
                if (decision_build_bomb_delta(*base_graph,
                                              route.actual_wall,
                                              &local_delta)) {
                    eval_delta = &local_delta;
                }
            }
            if (!eval_delta || !eval_delta->valid || eval_delta->edge_count <= 0) {
                continue;
            }
        }

        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }
        if (route.bomb_index >= 0 && route.bomb_index < bomb_count) {
            bombs[route.bomb_index] = bombs[bomb_count - 1];
            bomb_count--;
        }
        if (route.result.new_player_pos.x >= 0) {
            player = route.result.new_player_pos;
        }

        apply_blast_to_grid(grid, rows, cols, removed);

#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
        int after_total = CLASSIC_INF_COST;
        bool after_feasible = false;
        if (have_decision_delta && eval_delta) {
            after_feasible = classic_assignment_has_finite_solution_with_delta(
                box_indices, nb,
                target_indices, nt,
                *base_graph,
                *eval_delta,
                &after_total);
        } else {
            after_feasible = classic_assignment_has_finite_solution(box_indices, nb,
                                                                   target_indices, nt,
                                                                   &after_total);
        }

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

        int total_vehicle_distance = route.route_distance + after_total;
        int gain = base_feasible
                 ? base_total - total_vehicle_distance
                 : CLASSIC_BOMB_FEASIBILITY_BONUS - total_vehicle_distance;
        int dependency_gain = (!base_feasible && after_feasible) ? 1 : 0;
        int best_dependency_gain =
            (!base_feasible && best_after_feasible) ? 1 : 0;
        bool better = !best_route.found ||
                      dependency_gain > best_dependency_gain ||
                      (dependency_gain == best_dependency_gain &&
                       route_distance_better(total_vehicle_distance,
                                             -removed.size,
                                             route.route_score,
                                             ci,
                                             best_total_vehicle_distance,
                                             -best_removed_count,
                                             best_route.route_score,
                                             best_candidate_order));
        if (better) {
            best_gain = gain;
            best_after_total = after_total;
            best_total_vehicle_distance = total_vehicle_distance;
            best_removed_count = removed.size;
            best_candidate_order = ci;
            best_after_feasible = after_feasible;
            best_route = route;
        }
    }

    bool should_execute = best_route.found &&
                          (best_gain >= CLASSIC_BOMB_GAIN_MIN_SCORE ||
                           (!base_feasible && best_after_feasible));
    if (!should_execute) {
        if (debug_stats) {
            SDBG_LOG("[CLASSIC-BOMB] gain-skip reason=%s cand=%d eval=%d base=%d feasible=%d best_score=%d\n",
                     reason ? reason : "unknown",
                     cand.size, eval_limit, base_total, base_feasible ? 1 : 0,
                     best_gain);
        }
        return false;
    }

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BOMB] gain-use reason=%s wall=(%d,%d) score=%d base=%d after=%d bomb=%d removed=%d\n",
                 reason ? reason : "unknown",
                 best_route.actual_wall.x + 1,
                 best_route.actual_wall.y + 1,
                 best_gain,
                 base_feasible ? base_total : CLASSIC_INF_COST,
                 best_after_total,
                 best_route.route_distance,
                 best_removed_count);
    }
    solver_log("Classic: bomb gain -> wall (%d,%d) score=%d after=%d",
               best_route.actual_wall.x + 1,
               best_route.actual_wall.y + 1,
               best_gain, best_after_total);

    SDBG_LOG("[BOMBEXEC] source=classic-gain reason=%s wall0=(%d,%d) wall1=(%d,%d) gain=%d total_distance=%d after=%d\n",
               reason ? reason : "unknown",
               best_route.actual_wall.x,
               best_route.actual_wall.y,
               best_route.actual_wall.x + 1,
               best_route.actual_wall.y + 1,
               best_gain,
               best_total_vehicle_distance,
               best_after_total);
    if (!execute_bomb_route(best_route)) return false;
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

    int best = CLASSIC_INF_COST;
    int best_removed_count = 0;
    int best_route_score = CLASSIC_INF_COST;
    int best_order = CLASSIC_INF_COST;
    point saved_bombs[MAX_BOXES];

    int eval_count = cand_walls.size;
    for (int w = 0; w < eval_count; ++w) {
        point wall = cand_walls[w];

        BombRouteSelection route;
        if (!select_distance_first_bomb_route(wall, false, &route)) continue;

        SimpleVector<point> removed;
        collect_blast_tiles(route.actual_wall, &removed,
                            /*skip_player=*/true,
                            /*skip_boxes=*/true);
        if (removed.empty()) continue;

        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }
        if (route.bomb_index >= 0 && route.bomb_index < bomb_count) {
            bombs[route.bomb_index] = bombs[bomb_count - 1];
            bomb_count--;
        }
        if (route.result.new_player_pos.x >= 0) {
            player = route.result.new_player_pos;
        }
        apply_blast_to_grid(grid, rows, cols, removed);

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

        int estimate = route.route_distance + after_total;
        if (route_distance_better(estimate,
                                  -removed.size,
                                  route.route_score,
                                  w,
                                  best,
                                  -best_removed_count,
                                  best_route_score,
                                  best_order)) {
            best = estimate;
            best_removed_count = removed.size;
            best_route_score = route.route_score;
            best_order = w;
        }
    }

    if (best >= CLASSIC_INF_COST) return false;
    if (estimated_cost) *estimated_cost = best;
    return true;
}

// -----------------------------------------------------------------------------
// classic_try_buffer_unblock ??????bomb 闁稿繑绮???濠㈣泛瀚???caged box 闂佺偓鍎崇槐锟犳煥娴ｈ鍔?
//
// 閻熸瑱绠戣ぐ鍌炲捶閻戞ɑ鐝? 1-step lookahead 閻庝絻顫夋晶宥夊嫉婢跺ň鍋撳▎鎾亾婢舵劕鍘???"infeasible remainder"
//   (闁告挴鏅欑紞鎴犵不閸楃偟鎽嶉梺鎻掓湰???2+ 濞戞搩浜???INF ???stuck box),???bomb_count==0???
//   1 婵縿鍎辨晶鐘绘儔閼姐倖绠欏☉鎾崇Т???"闁稿繐鐗???A 闂傚倸鐡ㄧ敮瀵告喆閿濆棙鏉?B" 闁汇劌瀚伴幗鐓庮嚕韫囧海璐???濞达絽妫涢崙鐣屾嫻椤忓嫮濡囬弶鈺婂幒???
//   闂佹彃绉???cost 闁活厸鏅犲Ο鈧悘蹇氱簿閸忔﹢鎳涢鍡楀Ё閻熸瑱绲界槐鎴﹀灳閺傝　鍋撻弮鈧﹢浼村礄閼恒儲娈堕悘蹇氶哺濡插摜鎮伴妷銊х濞戞挴鍋撻柟闈涱儍???
//
// 缂佹稒鐗???
//   1) 闂佹彃绉???cost 闁活厸鏅犲Ο鈧????bomb 闁哄啫澧庡ú鍧楀箳閵夈劎娈?classic_compute_raw_cost)
//   2) 闁瑰灚鍎???INF ??????stuck box
//   3) ???stuck box ???4 闂侇叀顕???閻炴凹鍋勮ぐ鐔哥▔閳ь剟宕ｉ鍛仧閻犲搫鍟伴鍫⑩偓娑欏姇瀹曚即鎯冮崟顐ｇ殤???blocker
//   4) ???blocker 闁归潧褰炵粩瀛樼▔椤忓牊濮滃褎鐟ｉ埀顑跨窔濞碱亪宕楅張鐢甸搨缂佺姳绌堕埀顑跨窔濞碱亪鎯勯鐣屽灱闁靛棔绶氬顏勵潰閺勫繐鍔栭柛姘灱???buffer_pos
//      (濞村吋锚閸樻盯鏌呮径宀婄€?stuck box 闂侇叀顕ч惇鎶藉嫉閳ь剚娼婚幋鐘崇暠???閺夆晜鐟﹂悧閬嶅箳閵娿劎绠栭柛妯款嚙???stuck box 閻熸瑱缍侀弨锝夊矗濡ゅ啯鎶勯柡鍫氬亾???
//   5) solve_subtask_by_pos 濡ょ姴鐭???A* 闁活亞鍠曢崗姗€骞?
//   6) execute + set_box_pos + 闁哄洤鐡???player / last_buffer,return true
//      閻犱讲鏅欑€靛苯顕ラ鍡楃畾 continue 闂佹彃绉???cost 闁活厸鏅犲Ο鈧?
//   7) last_buffer_id / last_buffer_from 闁硅埖顨呭ú鏍偝?
//
// 濠㈣泛绉靛鍛償? 婵絽绻戦鑲╂嫬閸愵亝鏆?O(nb*nt + stuck * 4 * 4) ???A* 閻犲洦娲???閺夆晜绮堢紞鍡樼?
//   1-step lookahead 闂佹彃绉???Hungarian 闁汇劌瀚崹姘跺嫉椤戦敮鍋撻崒姘ヤ杭閻犳劑鍎抽悵娑㈠础鐎圭姷绠???false,
//   濞戞挸绉存總鏍传瀹ュ嫬鐦滈悹渚灠缁剁偤濡?
// -----------------------------------------------------------------------------
bool SemanticSolver::classic_try_buffer_unblock(const int* box_indices, int nb,
                                                const int* target_indices, int nt) {
    if (nb <= 0 || nt <= 0) return false;

    // --- Step 1: 闁规鍋傜粩鎾焼瀹ュ棗鐏囬柡鍫墰閻撯晠姊?闁瑰灚鍎???INF ???stuck ???-----------------
    int stuck_local_idx[MAX_BOXES];
    int stuck_count = 0;
    for (int b = 0; b < nb && stuck_count < MAX_BOXES; ++b) {
        bool all_inf = true;
        for (int t = 0; t < nt; ++t) {
            if (classic_compute_raw_cost(box_indices[b], target_indices[t]) <
                CLASSIC_INF_COST) {
                all_inf = false;
                break;
            }
        }
        if (all_inf) {
            stuck_local_idx[stuck_count++] = b;
        }
    }
    if (stuck_count == 0) {
        return false;  // 婵炲备鍓???stuck box,buffer 闁规亽鍔屾惔婊勭▔瀹ュ嫮鐟???
    }

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BUF] %d stuck box(es) detected, trying buffer move\n",
                 stuck_count);
    }

    const int bdr[4] = {-1, 1, 0, 0};
    const int bdc[4] = {0, 0, -1, 1};

    // --- Step 2-6: 闂侇偅鍔???stuck box 闁瑰灚鍎宠ぐ鏌ユ偨?buffer ???-------------------
    for (int s = 0; s < stuck_count; ++s) {
        int sb = stuck_local_idx[s];
        int sbi = box_indices[sb];
        if (sbi < 0 || sbi >= box_count) continue;
        point sbox = boxes[sbi].pos;
        if (sbox.x < 0) continue;

        // ???stuck box ???4 闂侇叀顕ч惇鎶藉箥?blocker
        for (int d = 0; d < 4; ++d) {
            point nb_pos(sbox.x + bdr[d], sbox.y + bdc[d]);
            if (nb_pos.x < 0 || nb_pos.x >= rows ||
                nb_pos.y < 0 || nb_pos.y >= cols) continue;
            if (is_wall(nb_pos.x, nb_pos.y)) continue;

            // 闁瑰灚鍎抽幗銏ゅ矗椤忓懏銇熼悹鍝勫暟椤斿牏鈧稒鍔曞畷鐗堢?nb_pos(blocker)
            int blocker_idx = -1;
            for (int b2 = 0; b2 < box_count; ++b2) {
                if (!boxes[b2].active) continue;
                if (boxes[b2].pos == nb_pos) {
                    blocker_idx = b2;
                    break;
                }
            }
            if (blocker_idx < 0) continue;

            // 闁硅埖顨呭ú鏍偝?闁告艾濂旂粩瀵哥不閸楃偟鎽嶅☉鎾崇Х閸忔﹢宕ｅ鍜佹Щ buffer 闁告帗婢橀幃鎾寸▔閳ь剟寮?
            if (boxes[blocker_idx].id == last_buffer_id &&
                boxes[blocker_idx].pos == last_buffer_from) {
                continue;
            }

            // ???blocker ???buffer 闁规亽鍔??????blocker ???4 闂侇叀顕???
            point best_buf(-1, -1);
            int best_dist = 9999;
            for (int d2 = 0; d2 < 4; ++d2) {
                point cand(boxes[blocker_idx].pos.x + bdr[d2],
                           boxes[blocker_idx].pos.y + bdc[d2]);
                if (cand.x < 0 || cand.x >= rows ||
                    cand.y < 0 || cand.y >= cols) continue;
                if (is_wall(cand.x, cand.y)) continue;
                if (cand == boxes[blocker_idx].pos) continue;
                if (is_occupied(cand)) continue;
                if (is_dead_end(cand)) continue;
                if (cand == last_buffer_from &&
                    boxes[blocker_idx].id == last_buffer_id) continue;

                int dist = abs(cand.x - nb_pos.x) + abs(cand.y - nb_pos.y);
                if (dist < best_dist) {
                    best_dist = dist;
                    best_buf = cand;
                }
            }
            if (best_buf.x < 0) continue;

            // ???A* 濡ょ姴鐭侀惁澶愭嚄閽樺鍎婇柣顏嗗枑鐢娼婚崶褍绠?
            // solve_subtask_by_pos 闁告劕鎳橀崕瀛樺濮橆剛鍞ㄥù婊冮缂嶅宕?boxes 闁绘鍩栭埀顑胯兌鐎氼厾绮╃€ｎ収鍚€???
            // other_boxes,閺夆晜鐟╅崳鐑芥儎鐎涙ê澶嶉悹瀣暙瀹撳棝宕ｉ妯峰亾?
            SubtaskResult try_move =
                solve_subtask_by_pos_with_inactive_retry(boxes[blocker_idx].pos, best_buf);
            if (!try_move.success) continue;

            if (debug_stats) {
                SDBG_LOG("[CLASSIC-BUF] pushing blocker %c (%d,%d) -> buffer (%d,%d) "
                         "to free stuck box (%d,%d)\n",
                         boxes[blocker_idx].id,
                         boxes[blocker_idx].pos.x + 1, boxes[blocker_idx].pos.y + 1,
                         best_buf.x + 1, best_buf.y + 1,
                         sbox.x + 1, sbox.y + 1);
            }

            // 闁活亞鍠愰婊堝箳閵娿劎绠???
            if (!execute_plan_step_by_step(try_move.path)) {
                solver_log("Classic buffer move exec failed: %s", last_action_status);
                return false;
            }
            point old_buffer_pos = boxes[blocker_idx].pos;
            boxes[blocker_idx].pos = best_buf;
            player = try_move.new_player_pos;
            last_buffer_id = boxes[blocker_idx].id;
            last_buffer_from = old_buffer_pos;

            capture_replay_frame();
            return true;  // 濞戞捁顕ч幆濠囨偝?continue 闂佹彃绉???cost 闁活厸鏅犲Ο鈧?
        }
    }

    // An all-INF box may need to leave its own current position before any
    // complete box-to-target route becomes available.
    for (int s = 0; s < stuck_count; ++s) {
        int sb = stuck_local_idx[s];
        int sbi = box_indices[sb];
        if (sbi < 0 || sbi >= box_count || !boxes[sbi].active) continue;
        point from = boxes[sbi].pos;

        for (int d = 0; d < 4; ++d) {
            point cand(from.x + bdr[d], from.y + bdc[d]);
            if (cand.x <= 0 || cand.x >= rows - 1 ||
                cand.y <= 0 || cand.y >= cols - 1) continue;
            if (is_wall(cand.x, cand.y) || is_occupied(cand)) continue;
            if (is_dead_end(cand)) continue;
            if (boxes[sbi].id == last_buffer_id && cand == last_buffer_from) continue;
            if (classic_find_free_target_at(cand) >= 0) continue;

            SubtaskResult try_move = solve_subtask_by_pos_with_inactive_retry(from, cand);
            if (!try_move.success) continue;

            if (!execute_plan_step_by_step(try_move.path)) {
                solver_log("Classic self-buffer move exec failed: %s", last_action_status);
                return false;
            }
            boxes[sbi].pos = cand;
            player = try_move.new_player_pos;
            last_buffer_id = boxes[sbi].id;
            last_buffer_from = from;
            capture_replay_frame();
            return true;
        }
    }

    return false;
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

    int best_total_vehicle_distance = CLASSIC_INF_COST;
    int best_total = CLASSIC_INF_COST;
    int best_removed_count = 0;
    int best_candidate_order = CLASSIC_INF_COST;
    BombRouteSelection best_route;

    int eval_count = cand_walls.size;
    for (int w = 0; w < eval_count; ++w) {
        point wall = cand_walls[w];

        BombRouteSelection route;
        if (!select_distance_first_bomb_route(wall, false, &route)) continue;

        SimpleVector<point> removed;
        collect_blast_tiles(route.actual_wall, &removed,
                            /*skip_player=*/true,
                            /*skip_boxes=*/true);
        if (removed.empty()) continue;

        int total = CLASSIC_INF_COST;
        point saved_bombs[MAX_BOXES];
        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) {
            saved_bombs[bi] = bombs[bi];
        }
        if (route.bomb_index >= 0 && route.bomb_index < bomb_count) {
            bombs[route.bomb_index] = bombs[bomb_count - 1];
            bomb_count--;
        }
        if (route.result.new_player_pos.x >= 0) {
            player = route.result.new_player_pos;
        }
        apply_blast_to_grid(grid, rows, cols, removed);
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

        int total_vehicle_distance = route.route_distance + total;
        if (!best_route.found ||
            route_distance_better(total_vehicle_distance,
                                  -removed.size,
                                  route.route_score,
                                  w,
                                  best_total_vehicle_distance,
                                  -best_removed_count,
                                  best_route.route_score,
                                  best_candidate_order)) {
            best_total_vehicle_distance = total_vehicle_distance;
            best_total = total;
            best_removed_count = removed.size;
            best_candidate_order = w;
            best_route = route;
        }
    }

    if (!best_route.found) {
        if (debug_stats) {
            SDBG_LOG("[CLASSIC-BOMB] no unblock wall found reason=%s cand=%d\n",
                     reason ? reason : "unknown", cand_walls.size);
        }
        return false;
    }

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BOMB] unblock reason=%s wall=(%d,%d) sim_total=%d removed=%d\n",
                 reason ? reason : "unknown",
                 best_route.actual_wall.x + 1,
                 best_route.actual_wall.y + 1,
                 best_total, best_removed_count);
    }

    SDBG_LOG("[BOMBEXEC] source=classic-unblock reason=%s wall0=(%d,%d) wall1=(%d,%d) total_distance=%d after=%d removed=%d\n",
               reason ? reason : "unknown",
               best_route.actual_wall.x,
               best_route.actual_wall.y,
               best_route.actual_wall.x + 1,
               best_route.actual_wall.y + 1,
               best_total_vehicle_distance,
               best_total,
               best_removed_count);
    if (!execute_bomb_route(best_route)) {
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
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
    classic_exec_diag_clear();
#endif
    bool plain_gain_cooldown = false;
    bool post_push_gain_pending = false;
    bool initial_route_gain_checked = false;

    auto try_post_push_route_bomb_gain =
        [&](const int* cur_box_indices, int cur_nb,
            const int* cur_tgt_indices, int cur_nt,
            const int* cur_cost, int cur_n,
            const char* reason_tag,
            bool initial_route) -> bool {
        if (bomb_count <= 0 || cur_nb <= 0 || cur_nt <= 0 ||
            cur_cost == RT_NULL || cur_n <= 0) {
            return false;
        }

        struct RoutePair {
            int bi;
            int ti;
            int before_score;
        };
        RoutePair pairs[MAX_BOXES];
        int pair_count = 0;
        int base_total = 0;
        bool base_feasible = true;

        int assignment[MAX_BOXES];
        for (int i = 0; i < cur_n; ++i) assignment[i] = -1;
        classic_hungarian(cur_cost, cur_n, assignment);
        for (int b = 0; b < cur_nb; ++b) {
            int t = assignment[b];
            if (t < 0 || t >= cur_nt) {
                base_feasible = false;
                break;
            }
            int base = cur_cost[b * cur_n + t];
            if (base >= CLASSIC_INF_COST) {
                base_feasible = false;
                break;
            }
            base_total += base;
            if (pair_count < MAX_BOXES) {
                int pos = pair_count;
                while (pos > 0 && pairs[pos - 1].before_score < base) {
                    pairs[pos] = pairs[pos - 1];
                    --pos;
                }
                pairs[pos] = {cur_box_indices[b], cur_tgt_indices[t], base};
                ++pair_count;
            }
        }
        if (!base_feasible || pair_count <= 0) return false;

        struct BombWallCandidate {
            point wall;
            int priority;
            int pair_hint;
        };
        SimpleVector<BombWallCandidate> cand;
        auto add_candidate = [&](point w, int priority, int pair_hint) {
            if (w.x <= 0 || w.x >= rows - 1 || w.y <= 0 || w.y >= cols - 1) return;
            if (!is_wall(w.x, w.y)) return;
            bool near_bomb = false;
            int best_dist = CLASSIC_INF_COST;
            for (int bi = 0; bi < bomb_count; ++bi) {
                int d = heuristic(bombs[bi], w);
                if (d < best_dist) best_dist = d;
                if (d <= 4) near_bomb = true;
            }
            if (!near_bomb) return;
            priority -= best_dist * 20;
            for (int i = 0; i < cand.size; ++i) {
                if (cand[i].wall == w) {
                    if (priority > cand[i].priority) {
                        cand[i].priority = priority;
                        cand[i].pair_hint = pair_hint;
                    }
                    return;
                }
            }
            cand.push_back({w, priority, pair_hint});
        };

        for (int pi = 0; pi < pair_count; ++pi) {
            SimpleVector<point> through =
                astar_path_through_walls(boxes[pairs[pi].bi].pos,
                                         targets[pairs[pi].ti].pos);
            SimpleVector<point> walls = get_walls_in_path(through);
            for (int wi = 0; wi < walls.size; ++wi) {
                add_candidate(walls[wi], 1100 - pi * 180 - wi * 10, pi);
            }
        }
        for (int bi = 0; bi < bomb_count; ++bi) {
            point bp = bombs[bi];
            for (int r = bp.x - 2; r <= bp.x + 2; ++r) {
                for (int c = bp.y - 2; c <= bp.y + 2; ++c) {
                    add_candidate(point(r, c),
                                  CLASSIC_POST_PUSH_BOMB_NEAR_PRI -
                                      heuristic(bp, point(r, c)) * 20,
                                  -1);
                }
            }
        }
        if (cand.empty()) return false;

        for (int a = 0; a < cand.size - 1; ++a) {
            for (int b = a + 1; b < cand.size; ++b) {
                if (cand[b].priority > cand[a].priority) {
                    BombWallCandidate tmp = cand[a];
                    cand[a] = cand[b];
                    cand[b] = tmp;
                }
            }
        }

        point saved_bombs[MAX_BOXES];
        int best_gain = 0;
        int best_before = base_total;
        int best_after = CLASSIC_INF_COST;
        int best_total_vehicle_distance = CLASSIC_INF_COST;
        int best_removed_count = 0;
        int best_order = CLASSIC_INF_COST;
        BombRouteSelection best_route;
        int eval_limit = cand.size;
        for (int ci = 0; ci < eval_limit; ++ci) {
            point wall = cand[ci].wall;
            BombRouteSelection route;
            if (!select_distance_first_bomb_route(wall, false, &route)) continue;

            SimpleVector<point> removed;
            collect_blast_tiles(route.actual_wall, &removed,
                                /*skip_player=*/true,
                                /*skip_boxes=*/true);
            if (removed.empty()) continue;

            int saved_bomb_count = bomb_count;
            point saved_player = player;
            for (int bi = 0; bi < saved_bomb_count; ++bi) {
                saved_bombs[bi] = bombs[bi];
            }
            bombs[route.bomb_index] = bombs[bomb_count - 1];
            bomb_count--;
            player = route.result.new_player_pos;
            apply_blast_to_grid(grid, rows, cols, removed);
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            int after_total = CLASSIC_INF_COST;
            bool after_feasible = classic_assignment_has_finite_solution(
                cur_box_indices,
                cur_nb,
                cur_tgt_indices,
                cur_nt,
                &after_total);

            player = saved_player;
            bomb_count = saved_bomb_count;
            for (int bi = 0; bi < saved_bomb_count; ++bi) {
                bombs[bi] = saved_bombs[bi];
            }
            for (int ri = 0; ri < removed.size; ++ri) {
                grid[removed[ri].x][removed[ri].y] = '#';
            }
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            if (!after_feasible) continue;
            int total_vehicle_distance = route.route_distance + after_total;
            if (!best_route.found ||
                route_distance_better(total_vehicle_distance,
                                      -removed.size,
                                      route.route_score,
                                      ci,
                                      best_total_vehicle_distance,
                                      -best_removed_count,
                                      best_route.route_score,
                                      best_order)) {
                best_gain = base_total - total_vehicle_distance;
                best_after = after_total;
                best_total_vehicle_distance = total_vehicle_distance;
                best_removed_count = removed.size;
                best_order = ci;
                best_route = route;
            }
        }

        int required_gain = CLASSIC_POST_PUSH_BOMB_MIN_GAIN;
        if (best_route.found) {
            int gain_num = initial_route
                         ? CLASSIC_INITIAL_ROUTE_BOMB_GAIN_NUM
                         : CLASSIC_POST_PUSH_BOMB_GAIN_NUM;
            int gain_den = initial_route
                         ? CLASSIC_INITIAL_ROUTE_BOMB_GAIN_DEN
                         : CLASSIC_POST_PUSH_BOMB_GAIN_DEN;
            int cost_gate =
                (best_route.route_distance * gain_num + gain_den - 1) / gain_den;
            if (cost_gate > required_gain) required_gain = cost_gate;
        }
        if (!best_route.found || best_gain < required_gain) {
            return false;
        }

        SDBG_LOG("[BOMBEXEC] source=%s wall0=(%d,%d) wall1=(%d,%d) gain=%d before=%d after=%d bomb_distance=%d total_distance=%d\n",
                 reason_tag ? reason_tag : "classic-route-gain",
                 best_route.actual_wall.x,
                 best_route.actual_wall.y,
                 best_route.actual_wall.x + 1,
                 best_route.actual_wall.y + 1,
                 best_gain,
                 best_before,
                 best_after,
                 best_route.route_distance,
                 best_total_vehicle_distance);
        if (!execute_bomb_route(best_route)) return false;
        capture_replay_frame();
        print_grid();
        return true;
    };

    while (true) {
        // No forced BFS cache invalidation here: the hit-check at 4816-4837
        // compares s_cached_goal_target AND the full wall_grid before reuse, so
        // a bomb EXPLODE (which changes wall_grid) naturally flips
        // goal_environment_matches=false and forces a rebuild. Keeping the cache
        // across iterations is strictly a hit-win when (target, wall) are unchanged.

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
        int deadlock_pair_count = 0;
        point deadlock_box(-1, -1);
        point deadlock_target(-1, -1);
        
        solver_log("Classic: cost matrix %dx%d (nb=%d nt=%d)", n, n, nb, nt);
        for (int b = 0; b < nb; ++b) {
            for (int t = 0; t < nt; ++t) {
                cost[b * n + t] = classic_compute_real_cost(box_indices[b], tgt_indices[t]);
                if (cost[b * n + t] >= CLASSIC_INF_COST &&
                    last_subtask_deadlock_prunes > 0) {
                    ++deadlock_pair_count;
                    deadlock_box = last_subtask_deadlock_box;
                    deadlock_target = last_subtask_deadlock_target;
                }
            }
        }
        bool prefer_plain_complete_over_gain = false;

        // Bomb-assisted unblocking: if walls make any box unreachable,
        // use bombs to clear walls before Hungarian assignment.
        // This MUST run before step 3 to prevent the greedy solver from
        // making bad intermediate choices that exhaust free targets while
        // a stuck box remains blocked.
        if (bomb_count > 0 && !initial_route_gain_checked &&
            !post_push_gain_pending && !plain_gain_cooldown) {
            initial_route_gain_checked = true;
            if (try_post_push_route_bomb_gain(box_indices, nb,
                                              tgt_indices, nt,
                                              cost, n,
                                              "classic-initial-route-gain",
                                              true)) {
                plain_gain_cooldown = true;
                continue;
            }
        }

        if (bomb_count > 0 && post_push_gain_pending && !plain_gain_cooldown) {
            post_push_gain_pending = false;
            if (try_post_push_route_bomb_gain(box_indices, nb,
                                              tgt_indices, nt,
                                              cost, n,
                                              "classic-post-push-gain",
                                              false)) {
                plain_gain_cooldown = true;
                continue;
            }
        } else {
            post_push_gain_pending = false;
        }

        if (bomb_count > 0) {
            auto try_target_column_bomb_unblock = [&]() -> bool {
                int best_total_vehicle_distance = CLASSIC_INF_COST;
                int best_after = CLASSIC_INF_COST;
                int best_removed = 0;
                int best_order = CLASSIC_INF_COST;
                int candidate_order = 0;
                point saved_bombs[MAX_BOXES];
                BombRouteSelection best_route;

                for (int t = 0; t < nt; ++t) {
                    bool target_all_inf = true;
                    for (int b = 0; b < nb; ++b) {
                        if (cost[b * n + t] < CLASSIC_INF_COST) {
                            target_all_inf = false;
                            break;
                        }
                    }
                    if (!target_all_inf) continue;

                    point tp = targets[tgt_indices[t]].pos;
                    for (int r = tp.x - 4; r <= tp.x + 4; ++r) {
                        for (int c = tp.y - 4; c <= tp.y + 4; ++c) {
                            point wall(r, c);
                            if (heuristic(tp, wall) > 4) continue;
                            if (wall.x <= 0 || wall.x >= rows - 1 ||
                                wall.y <= 0 || wall.y >= cols - 1 ||
                                !is_wall(wall.x, wall.y)) {
                                continue;
                            }

                            int route_order = candidate_order++;
                            BombRouteSelection route;
                            if (!select_distance_first_bomb_route(wall,
                                                                  false,
                                                                  &route)) {
                                continue;
                            }

                            SimpleVector<point> removed;
                            collect_blast_tiles(route.actual_wall, &removed,
                                                /*skip_player=*/true,
                                                /*skip_boxes=*/true);
                            if (removed.empty()) continue;

                            int saved_bomb_count = bomb_count;
                            point saved_player = player;
                            for (int bi = 0; bi < saved_bomb_count; ++bi) {
                                saved_bombs[bi] = bombs[bi];
                            }
                            bombs[route.bomb_index] = bombs[bomb_count - 1];
                            bomb_count--;
                            player = route.result.new_player_pos;
                            apply_blast_to_grid(grid, rows, cols, removed);
#ifdef CLASSIC_BFS_CACHE
                            s_cached_goal_target = {-1, -1};
#endif

                            int after_for_target = CLASSIC_INF_COST;
                            for (int b = 0; b < nb; ++b) {
                                int after = classic_compute_raw_cost(box_indices[b],
                                                                    tgt_indices[t]);
                                if (after < after_for_target) after_for_target = after;
                            }

                            player = saved_player;
                            bomb_count = saved_bomb_count;
                            for (int bi = 0; bi < saved_bomb_count; ++bi) {
                                bombs[bi] = saved_bombs[bi];
                            }
                            for (int ri = 0; ri < removed.size; ++ri) {
                                grid[removed[ri].x][removed[ri].y] = '#';
                            }
#ifdef CLASSIC_BFS_CACHE
                            s_cached_goal_target = {-1, -1};
#endif

                            if (after_for_target >= CLASSIC_INF_COST) continue;
                            int total_vehicle_distance =
                                route.route_distance + after_for_target;
                            if (!best_route.found ||
                                route_distance_better(total_vehicle_distance,
                                                      -removed.size,
                                                      route.route_score,
                                                      route_order,
                                                      best_total_vehicle_distance,
                                                      -best_removed,
                                                      best_route.route_score,
                                                      best_order)) {
                                best_total_vehicle_distance = total_vehicle_distance;
                                best_after = after_for_target;
                                best_removed = removed.size;
                                best_order = route_order;
                                best_route = route;
                            }
                        }
                    }
                }

                if (!best_route.found) return false;
                SDBG_LOG("[BOMBEXEC] source=classic-target-column wall0=(%d,%d) wall1=(%d,%d) total_distance=%d after=%d removed=%d\n",
                         best_route.actual_wall.x,
                         best_route.actual_wall.y,
                         best_route.actual_wall.x + 1,
                         best_route.actual_wall.y + 1,
                         best_total_vehicle_distance,
                         best_after,
                         best_removed);
                if (!execute_bomb_route(best_route)) return false;
                capture_replay_frame();
                print_grid();
                return true;
            };

            if (try_target_column_bomb_unblock()) {
                plain_gain_cooldown = true;
                continue;
            }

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

            bool deadlock_blocks_assignment = false;
            if (!any_stuck && deadlock_pair_count > 0) {
                int probe_assignment[MAX_BOXES];
                for (int i = 0; i < n; ++i) probe_assignment[i] = -1;
                classic_hungarian(cost, n, probe_assignment);
                for (int b = 0; b < nb; ++b) {
                    int t = probe_assignment[b];
                    if (t < 0 || t >= nt || cost[b * n + t] >= CLASSIC_INF_COST) {
                        deadlock_blocks_assignment = true;
                        break;
                    }
                }
            }

            if (any_stuck || deadlock_blocks_assignment) {
                if (deadlock_pair_count > 0) {
                    solver_log("Classic: deadlock-pruned pair detected (%d,%d)->(%d,%d), trying bomb unblock",
                               deadlock_box.x + 1, deadlock_box.y + 1,
                               deadlock_target.x + 1, deadlock_target.y + 1);
                } else {
                    solver_log("Classic: stuck box detected, trying bomb unblock");
                }
                if (classic_try_bomb_unblock_assignment(box_indices, nb, tgt_indices, nt,
                                                        any_stuck ? "stuck-assignment"
                                                                  : "deadlock-assignment")) {
                    continue; // Grid changed, restart loop to rebuild cost matrix
                }
                if (classic_try_path_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                  any_stuck ? "stuck-path"
                                                            : "deadlock-path")) {
                    continue;
                }
                // 2026-06-15 [chain-bomb-unlock-v3] depth=1 ???fail -> depth=2 chain
                // An all-INF box may require a multi-step wall chain; execute one step and replan.
                // 娑撹鎯???continue 闁插秷鐦??? 娑撳鐤?depth=1 閸楀啿褰茬憴锝囶儑 2 ???
                if (classic_try_chain_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                    any_stuck ? "stuck-chain"
                                                              : "deadlock-chain")) {
                    continue;
                }
                // No bomb could help; fall through to Hungarian/lookahead.
            } else if (deadlock_pair_count > 0) {
                solver_log("Classic: deadlock-pruned alternatives detected, defer bomb to lookahead");
#if ENABLE_CLASSIC_OPTIONAL_BOMB_GAIN
                if (!plain_gain_cooldown &&
                    classic_try_bomb_gain_unblock(box_indices, nb, tgt_indices, nt,
                                                  cost, n, "deadlock-gain")) {
                    plain_gain_cooldown = true;
                    continue;
                }
#endif
            } else {
#if ENABLE_CLASSIC_OPTIONAL_BOMB_GAIN
                if (!plain_gain_cooldown) {
                    for (int b = 0; b < nb && !prefer_plain_complete_over_gain; ++b) {
                        point box_pos = boxes[box_indices[b]].pos;
                        for (int t = 0; t < nt; ++t) {
                            point tgt_pos = targets[tgt_indices[t]].pos;
                            SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);
                            if (!res.success) continue;
                            classic_apply_enroute_target_truncate(&res, tgt_pos);

                            bool path_uses_bomb = false;
                            for (int ai = 0; ai < res.path.size; ++ai) {
                                if (res.path[ai].type == ActionType::EXPLODE) {
                                    path_uses_bomb = true;
                                    break;
                                }
                            }
                            if (path_uses_bomb) continue;
                            if (classic_find_free_target_at(res.new_box_pos) >= 0) {
                                prefer_plain_complete_over_gain = true;
                                break;
                            }
                        }
                    }
                }
                if (!plain_gain_cooldown &&
                    !prefer_plain_complete_over_gain &&
                    classic_try_bomb_gain_unblock(box_indices, nb, tgt_indices, nt,
                                                  cost, n, "gain")) {
                    plain_gain_cooldown = true;
                    continue;
                }
#endif
            }
        }

        // 3. Hungarian fallback assignment
        int assignment[MAX_BOXES];
        for (int i = 0; i < n; ++i) assignment[i] = -1;
        classic_hungarian(cost, n, assignment);
        
        int best_b = -1;
        int best_cost = CLASSIC_INF_COST;
        int best_mixed_score = CLASSIC_INF_COST;
        int best_t = -1;
        int best_total = CLASSIC_INF_COST;
        bool best_uses_bomb_after = false;
        bool safe_prefix_found = false;
        int safe_prefix_box_idx = -1;
        int safe_prefix_distance = CLASSIC_INF_COST;
        int safe_prefix_score = CLASSIC_INF_COST;
        point safe_prefix_box_pos(-1, -1);
        point safe_prefix_player(-1, -1);
        SimpleVector<Action> safe_prefix;

        ClassicJointSearchResult joint_choice = {};
        bool joint_plan_found = false;
        if (nb <= CLASSIC_JOINT_EXACT_MAX_ACTIVE) {
            joint_plan_found =
                classic_select_joint_route(box_indices, nb,
                                           tgt_indices, nt,
                                           &joint_choice);
        }
        if (joint_plan_found) {
            best_b = joint_choice.box_slot;
            best_t = joint_choice.target_slot;
            best_cost = joint_choice.immediate_distance;
            best_mixed_score = joint_choice.immediate_mixed_score;
            best_total = joint_choice.total_distance;
            solver_log("Classic: joint route box=%d target=%d now=%d total=%d",
                       box_indices[best_b], tgt_indices[best_t],
                       best_cost, joint_choice.total_distance);
        }

#ifndef CLASSIC_USE_FULL_LOOKAHEAD
        // 4. Pure greedy: sort Hungarian-assigned boxes by cost_now
        //    (path + travel penalty), pick the cheapest.  No deadlock
        //    safety check required ???boxes disappear on targets, and
        //    each target is assigned only once, so an occupied target
        //    never blocks another box's destination.
        struct {
            int b, bi, t, ti, distance_now, mixed_score;
        } cands[MAX_BOXES * MAX_TARGETS + MAX_BOXES];
        int nc = 0;

        for (int b = 0; b < nb; ++b) {
            int t_assigned = assignment[b];
            if (t_assigned < 0 || t_assigned >= nt) continue;

            int bi = box_indices[b];
            int ti = tgt_indices[t_assigned];
            point box_pos = boxes[bi].pos;
            point tgt_pos = targets[ti].pos;

            SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);
            if (!res.success) continue;
            classic_apply_enroute_target_truncate(&res, tgt_pos);

            int distance_now = score_vehicle_grid_distance(res.path);
            int mixed_score = score_subtask_result(res);

            int pos = nc;
            while (pos > 0 &&
                   route_distance_better(distance_now,
                                         mixed_score,
                                         bi,
                                         ti,
                                         cands[pos - 1].distance_now,
                                         cands[pos - 1].mixed_score,
                                         cands[pos - 1].bi,
                                         cands[pos - 1].ti)) {
                cands[pos] = cands[pos - 1];
                pos--;
            }
            cands[pos].b = b;
            cands[pos].bi = bi;
            cands[pos].t = t_assigned;
            cands[pos].ti = ti;
            cands[pos].distance_now = distance_now;
            cands[pos].mixed_score = mixed_score;
            nc++;
        }

        if (prefer_plain_complete_over_gain) {
            for (int b = 0; b < nb; ++b) {
                int bi = box_indices[b];
                point box_pos = boxes[bi].pos;
                for (int t = 0; t < nt; ++t) {
                    int ti = tgt_indices[t];
                    point tgt_pos = targets[ti].pos;

                    SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);
                    if (!res.success) continue;
                    classic_apply_enroute_target_truncate(&res, tgt_pos);

                    bool path_uses_bomb = false;
                    for (int ai = 0; ai < res.path.size; ++ai) {
                        if (res.path[ai].type == ActionType::EXPLODE) {
                            path_uses_bomb = true;
                            break;
                        }
                    }
                    if (path_uses_bomb) continue;
                    if (classic_find_free_target_at(res.new_box_pos) < 0) continue;

                    int distance_now = score_vehicle_grid_distance(res.path);
                    int mixed_score = score_subtask_result(res);
                    int pos = nc;
                    while (pos > 0 &&
                           route_distance_better(distance_now,
                                                 mixed_score,
                                                 bi,
                                                 ti,
                                                 cands[pos - 1].distance_now,
                                                 cands[pos - 1].mixed_score,
                                                 cands[pos - 1].bi,
                                                 cands[pos - 1].ti)) {
                        cands[pos] = cands[pos - 1];
                        pos--;
                    }
                    cands[pos].b = b;
                    cands[pos].bi = bi;
                    cands[pos].t = t;
                    cands[pos].ti = ti;
                    cands[pos].distance_now = distance_now;
                    cands[pos].mixed_score = mixed_score;
                    nc++;
                }
            }
        }

        bool use_fallback = (!joint_plan_found && nc == 0);

        if (!joint_plan_found && nc > 0) {
            // A delivered box disappears. Preserve the existing greedy order,
            // but only commit a completion when the remaining boxes still have
            // a finite assignment after removing both that box and its actual
            // intercepted target.
            for (int ci = 0; ci < nc; ++ci) {
                int cand_b = cands[ci].b;
                int cand_bi = cands[ci].bi;
                int cand_t = cands[ci].t;
                point cand_box_pos = boxes[cand_bi].pos;
                point cand_target_pos = targets[cands[ci].ti].pos;

                SubtaskResult cand_res =
                    solve_subtask_by_pos_with_inactive_retry(cand_box_pos, cand_target_pos);
                if (!cand_res.success) continue;
                classic_apply_enroute_target_truncate(&cand_res, cand_target_pos);

                int consumed_target = classic_find_free_target_at(cand_res.new_box_pos);
                if (consumed_target < 0 || nb <= 1) {
                    best_b = cand_b;
                    best_cost = cands[ci].distance_now;
                    best_mixed_score = cands[ci].mixed_score;
                    best_t = cand_t;
                    best_total = cands[ci].distance_now;
                    break;
                }

                point saved_player = player;
                point saved_box_pos = boxes[cand_bi].pos;
                bool saved_box_active = boxes[cand_bi].active;
                player = cand_res.new_player_pos;
                boxes[cand_bi].pos = cand_res.new_box_pos;
                boxes[cand_bi].active = false;

                int rem_box_indices[MAX_BOXES];
                int rem_nb = 0;
                for (int b = 0; b < nb; ++b) {
                    if (b != cand_b) rem_box_indices[rem_nb++] = box_indices[b];
                }
                int rem_tgt_indices[MAX_TARGETS];
                int rem_nt = 0;
                for (int t = 0; t < nt; ++t) {
                    if (tgt_indices[t] != consumed_target) {
                        rem_tgt_indices[rem_nt++] = tgt_indices[t];
                    }
                }

                boxes[cand_bi].pos = point(-1, -1);
                bool remainder_feasible_without_box =
                    classic_assignment_has_finite_solution(rem_box_indices, rem_nb,
                                                           rem_tgt_indices, rem_nt,
                                                           RT_NULL);
                bool remainder_rescuable_by_bomb =
                    !remainder_feasible_without_box && bomb_count > 0;

                boxes[cand_bi].active = saved_box_active;
                boxes[cand_bi].pos = saved_box_pos;
                player = saved_player;

                if (remainder_feasible_without_box || remainder_rescuable_by_bomb) {
                    best_b = cand_b;
                    best_cost = cands[ci].distance_now;
                    best_mixed_score = cands[ci].mixed_score;
                    best_t = cand_t;
                    best_total = cands[ci].distance_now;
                    break;
                }

                SimpleVector<Action> prefix;
                point prefix_box(-1, -1);
                point prefix_player(-1, -1);
                if (truncate_to_first_push_segment(cand_res.path,
                                                   &prefix,
                                                   &prefix_box,
                                                   &prefix_player) &&
                    !(prefix_box == cand_box_pos) &&
                    classic_find_free_target_at(prefix_box) < 0 &&
                    !(boxes[cand_bi].id == last_buffer_id &&
                      prefix_box == last_buffer_from)) {
                    int prefix_distance = score_vehicle_grid_distance(prefix);
                    int prefix_score = score_plan_actions(prefix);
                    if (!safe_prefix_found ||
                        route_distance_better(prefix_distance,
                                              prefix_score,
                                              cand_bi,
                                              cands[ci].ti,
                                              safe_prefix_distance,
                                              safe_prefix_score,
                                              safe_prefix_box_idx,
                                              cands[ci].ti)) {
                        safe_prefix_found = true;
                        safe_prefix_box_idx = cand_bi;
                        safe_prefix_distance = prefix_distance;
                        safe_prefix_score = prefix_score;
                        safe_prefix_box_pos = prefix_box;
                        safe_prefix_player = prefix_player;
                        safe_prefix = prefix;
                    }
                }
            }
        }
#else
        // 4. Full 1-step lookahead (CLASSIC_USE_FULL_LOOKAHEAD enabled).
        //    Skip the greedy fast path; use the complete lookahead with
        //    raw-cost reduced matrix for every iteration.
        bool use_fallback = !joint_plan_found;
#endif

        if (best_b == -1 && safe_prefix_found && safe_prefix_box_idx >= 0) {
            point prefix_from = boxes[safe_prefix_box_idx].pos;
            if (!execute_plan_step_by_step(safe_prefix)) {
                solver_log("Classic safe-prefix exec failed: %s", last_action_status);
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                classic_exec_diag_write(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                        move_debug_get_last_result(),
                                        safe_prefix_box_pos.x + 1,
                                        safe_prefix_box_pos.y + 1, 0, 0);
#endif
                g_classic_error_code = CLS_ERR_EXEC_FAIL;
                return false;
            }
            boxes[safe_prefix_box_idx].pos = safe_prefix_box_pos;
            player = safe_prefix_player;
            last_buffer_id = boxes[safe_prefix_box_idx].id;
            last_buffer_from = prefix_from;
            capture_replay_frame();
            continue;
        }

        // 4b. Legacy full 1-step lookahead ???used as fallback when
        //     nc == 0 (greedy mode), or as primary path when the
        //     CLASSIC_USE_FULL_LOOKAHEAD macro is defined.
        bool need_bomb_before_push = false;
        // --- Patch B: 1-step ???infeasible 闁哄啫澧庡▓鎴犵棯椤栨繃銇???fallback 閺夆晛鈧喖鍤?---
        // Preserve an executable fallback when complete assignment lookahead is infeasible.
        //  鐟滅増鎸绘晶宥夊嫉婢跺ň鍋撳▎鎾亾婢跺本鐣?total=INF ???闂侇偀鍋撻柤鏉挎湰閻即宕楅懜娈垮仹???cost_now 闁哄牃鍋撻悘蹇撶箳濞堟垶绋夐埀???
        //  闁烩晛鐡ㄧ敮鎾箳?濞戞捁顕ч幆濠囨偝椤栨瑧鐟撳☉鎾亾閺夌儐鍣ｉ崳绋款嚈?cost 闁活厸鏅犲Ο鈧?闂侇偅鑹鹃悥鍫曟煣閹呯闂佸じ鐒﹂鎾嚊椤忓嫬袟閻熸瑱绲界槐鎴﹀Υ?
        int fallback_b         = -1;
        int fallback_t         = -1;
        int fallback_cost_now  = CLASSIC_INF_COST;
        int fallback_mixed_score = CLASSIC_INF_COST;
        // --- end Patch B ---
        if (use_fallback) {
            solver_log("Classic: entering fallback lookahead (nb=%d nt=%d)", nb, nt);
            for (int b = 0; b < nb; ++b) {
                int t_assigned = assignment[b];
                if (t_assigned < 0 || t_assigned >= nt) continue;

                int bi = box_indices[b];
                int ti = tgt_indices[t_assigned];
                point box_pos = boxes[bi].pos;
                point tgt_pos = targets[ti].pos;

                SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);
                if (!res.success) continue;
                classic_apply_enroute_target_truncate(&res, tgt_pos);
                int cost_now = score_vehicle_grid_distance(res.path);
                int mixed_now = score_subtask_result(res);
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
                // Preserve the cheapest executable candidate for the fallback path.
                if (route_distance_better(cost_now,
                                          mixed_now,
                                          b,
                                          t_assigned,
                                          fallback_cost_now,
                                          fallback_mixed_score,
                                          fallback_b,
                                          fallback_t)) {
                    fallback_cost_now = cost_now;
                    fallback_mixed_score = mixed_now;
                    fallback_b = b;
                    fallback_t = t_assigned;
                }
                // --- end Patch B ---
                int total = cost_now;
                bool cand_uses_bomb_after = false;
                int cand_bomb_after_cost = CLASSIC_INF_COST;

                if (nb > 1) {
#ifdef CLASSIC_LOOKAHEAD_PRUNE
                    // 濞戞挸顑囬弲顐﹀礈椤忓懐浜伴柨娑欐皑???Manhattan 濞村吋澹嗛悾濠氬礈閳衡偓缂嶆垶绂掗敐鍕箚闁靛棗鍊界€氥垺绋夌€ｎ剚娅??????best_total???
                    // 闁告帗鐟ㄩ悜锔芥交閸ャ劍顫呴悹鎰暩???Hungarian+A* 闂佹彃绉堕悾濠氭晬閸х湕ue_total ???lb ???best_total闁挎稑顦???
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
                        total = cost_now + lb_remaining;  // 閻犲搫鐤囩换鍐╊殗濡櫣纾婚梺搴撳亾闂佹彃绉???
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
                                if (cost2[rb * n2 + rt] >= CLASSIC_INF_COST &&
                                    last_subtask_deadlock_prunes > 0) {
                                    need_bomb_before_push = true;
                                }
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
                    (total == best_total &&
                     route_distance_better(cost_now,
                                           mixed_now,
                                           b,
                                           t_assigned,
                                           best_cost,
                                           best_mixed_score,
                                           best_b,
                                           best_t))) {
                    best_total = total;
                    best_cost = cost_now;
                    best_mixed_score = mixed_now;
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
            if (classic_try_bomb_unblock_assignment(box_indices, nb, tgt_indices, nt,
                                                    "lookahead-assignment-fallback")) {
                continue;
            }
            if (classic_try_path_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                              "lookahead-path-fallback")) {
                continue;
            }
            // 2026-06-15 [chain-bomb-unlock-v3] depth=2 chain fallback
            if (classic_try_chain_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                "lookahead-chain-fallback")) {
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
                if (classic_try_bomb_unblock_assignment(box_indices, nb, tgt_indices, nt,
                                                        "safety-assignment-fallback")) {
                    continue;
                }
                if (classic_try_path_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                  "safety-path-fallback")) {
                    continue; // Restart loop with updated grid and cost matrix
                }
                // 2026-06-15 [chain-bomb-unlock-v3] depth=2 chain fallback (閺堚偓閸氬骸鍘???
                if (classic_try_chain_bomb_unblock(box_indices, nb, tgt_indices, nt,
                                                    "safety-chain-fallback")) {
                    continue;
                }
            }

            // --- Patch B: 1-step ???infeasible ???闂侇偀鍋撻柛鎺撳閸戠晫鎷归鍕 cost_now 闁哄牃鍋撻悘蹇撶箰???---
            // A locally executable candidate remains eligible as the generic fallback.
            // 闂侇偀鍋撻柤鏉挎湰閻即宕楅懜娈垮仹: 闁烩晛鐡ㄧ敮鎾焻?cost_now 闁哄牃鍋撻悘蹇撶箳濞堟垶绋夐埀顒傗偓浣冾潐鐢娼婚崶褍绠?濞戞捁顕ч幆濠囨偝椤栨瑧鐟撳☉鎾亾???
            // 闂佹彃绉???cost 闁活厸鏅犲Ο鈧?閻炴凹鍋勫畷閬嶆儍閸曨収鍞搁悗娑欏姇閵囧洤顫楅崒婊冭姵闁煎浜滄慨鈺冩喆閿濆鏁???
            if (fallback_b >= 0 && fallback_t >= 0 && fallback_cost_now < CLASSIC_INF_COST) {
                int fbi = box_indices[fallback_b];
                int fti = tgt_indices[fallback_t];
                point fbox_pos = boxes[fbi].pos;
                point ftgt_pos = targets[fti].pos;
                solver_log("Classic: 1-step all infeasible, fall back to greedy push "
                           "box=(%d,%d)->(%d,%d) cost=%d",
                           fbox_pos.x + 1, fbox_pos.y + 1,
                           ftgt_pos.x + 1, ftgt_pos.y + 1,
                           fallback_cost_now);
                if (debug_stats) {
                    SDBG_LOG("[CLASSIC-LA-FALLBACK] all 1-step infeasible, greedy push "
                             "box=(%d,%d)->(%d,%d) cost=%d\n",
                             fbox_pos.x + 1, fbox_pos.y + 1,
                             ftgt_pos.x + 1, ftgt_pos.y + 1,
                             fallback_cost_now);
                }
                best_b = fallback_b;
                best_t = fallback_t;
                best_cost = fallback_cost_now;
                best_mixed_score = fallback_mixed_score;
                best_total = fallback_cost_now;
                // ???return,缂備綀鍛暰閻犙勬緲閸╁本绋夌€ｎ喗妗ㄩ柣銊ュ婢х晫鎮板畝鍐唴???
            }
            // --- end Patch B ---

            // --- Patch A: 闂佺偓鍎崇槐锟犳煥娴ｈ鍔ラ柡鍥х摠缁讳線鎯冮崟顒€鍓??????buffer 闁规亽鍔岄崢瑙勬償?-----------
            // 闁告鍘???Patch B 闂侇偀鍋撻柛鎺撳濡炲€熺疀閸愌呯槏闁轰焦鍨崇粭澶嬬?婵絾鏌ㄩ々褏绮璺伇婵縿鍎卞銊╁及椤栨稒浠樺〒姘仢閻や線鎯冮崟顏嗙ɑ???
            // 闁哄牜鍓濋棅鈺傜▕閻斿憡笑 INF),閺夆晜鐟╅崳鐑藉及閹呯???stuck box,???blocker ???buffer
            // 閻熸瑱绲???caged box,濞戞捁顕ч幆濠囨偝椤栫偛娅???cost 闁活厸鏅犲Ο鈧???
            if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
                if (classic_try_buffer_unblock(box_indices, nb, tgt_indices, nt)) {
                    continue;  // 鐎圭寮剁敮瑙勭▔閳ь剚绋?buffer,濞戞捁顕ч幆濠囨偝椤栫偛娅???cost 闁活厸鏅犲Ο鈧?
                }
            }
            // --- end Patch A ---

            if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
                solver_log("Classic Greedy: no feasible assignment");
                g_classic_error_code = CLS_ERR_NO_ASSIGNMENT;
                return false;
            }
        }

        // 5. Execute the chosen subtask
        int bi = box_indices[best_b];
        int ti = tgt_indices[best_t];
        point box_pos = boxes[bi].pos;
        point tgt_pos = targets[ti].pos;
        
        solver_log("Classic: push Box %c (%d,%d)->(%d,%d) cost=%d",
                   boxes[bi].id, box_pos.x + 1, box_pos.y + 1,
                   tgt_pos.x + 1, tgt_pos.y + 1, best_cost);
        
        bool saved_direct_l_rewrite = s_enable_subtask_direct_l_rewrite;
        s_enable_subtask_direct_l_rewrite = true;
        SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);
        s_enable_subtask_direct_l_rewrite = saved_direct_l_rewrite;
        if (!res.success) {
            solver_log("Classic: subtask failed Box %c", boxes[bi].id);
            g_classic_error_code = CLS_ERR_SUBTASK_FAIL;
            return false;
        }
        
        // 6. En-route target intercept: truncate path if box passes through a free target
        classic_apply_enroute_target_truncate(&res, tgt_pos);

        SimpleVector<Action> execution_path = res.path;
        int batched_box_count = 1;
        if (joint_plan_found &&
            classic_extend_straight_execution_plan(bi,
                                                   res,
                                                   &execution_path,
                                                   &batched_box_count)) {
            solver_log("Classic: straight batch boxes=%d actions=%d",
                       batched_box_count,
                       execution_path.size);
        }
        
        // 7. Execute path.  A box subtask may opportunistically route through
        // multiple optional bombs; stop after the first explosion so boxes and
        // remaining bombs are scored together on the updated map.
        int first_explode = -1;
        for (int ai = 0; ai < execution_path.size; ++ai) {
            if (execution_path[ai].type == ActionType::EXPLODE) {
                first_explode = ai;
                break;
            }
        }
        if (first_explode >= 0) {
            SimpleVector<Action> prefix(0);
            for (int ai = 0; ai <= first_explode; ++ai) {
                prefix.push_back(execution_path[ai]);
            }
            if (!execute_plan_step_by_step(prefix)) {
                solver_log("Classic: exec failed: %s", last_action_status);
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                classic_exec_diag_write(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                        move_debug_get_last_result(),
                                        execution_path[first_explode].player_to.x + 1,
                                        execution_path[first_explode].player_to.y + 1, 0, 0);
#endif
                g_classic_error_code = CLS_ERR_EXEC_FAIL;
                return false;
            }
            player = execution_path[first_explode].player_to;
            plain_gain_cooldown = true;
            continue;
        }

        if (!execute_plan_step_by_step(execution_path)) {
            solver_log("Classic: exec failed: %s", last_action_status);
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
            classic_exec_diag_write(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                    move_debug_get_last_result(),
                                    tgt_pos.x + 1, tgt_pos.y + 1, 0, 0);
#endif
            g_classic_error_code = CLS_ERR_EXEC_FAIL;
            return false;
        }
        
        // 8. Check if box reached a free target
        point final_box_pos = res.new_box_pos;
        int matched_target = classic_find_free_target_at(final_box_pos);
        bool completed_target = false;
        
        if (matched_target >= 0) {
            PRINT_MSG("Classic: Box %c done (%d,%d)->T%d\n",
                      boxes[bi].id, final_box_pos.x + 1, final_box_pos.y + 1, matched_target);
            // [B闁哄倽顫夐、宄?execute_plan_step_by_step 闁告劕鎳橀崕鎾焻濮橆剛鍩楃€瑰憡褰冮悾顒勫箣閹邦兙浜???capture???
            // 婵縿鍊曢ˇ鈺呯嵁閸屾粎鎼奸柛蹇旂矊缁ㄦ娊鏁嶅☉妤冪煂闁革负鍔庢慨鎼佸箑娴ｈ　鈧鈧湱鍋涜ぐ澶愬礌閺嶃劍顦ч柟闈涚Х钘?capture闁挎稑鐭傛导鈺呭礂瀹ュ懎鏅冲ù锝嗙懇閸ｅ憡寰勫鍛???
            bool any_changed = false;
            if (boxes[bi].active) {
                boxes[bi].active = false;
                any_changed = true;
            }
            classic_target_occupied[matched_target] = true;
            completed_target = true;
            if (any_changed) {
                capture_replay_frame();
            }
            print_grid();
        } else {
            boxes[bi].pos = final_box_pos;
        }

        if (batched_box_count > 1) {
            for (int t = 0; t < target_count; ++t) {
                for (int b = 0; b < box_count; ++b) {
                    if (!boxes[b].active && boxes[b].pos == targets[t].pos) {
                        classic_target_occupied[t] = true;
                        break;
                    }
                }
            }
        }
        
        post_push_gain_pending =
            (completed_target && bomb_count > 0);
        plain_gain_cooldown = false;
        
        // Loop back to rebuild cost matrix and re-plan
    }
}


// =========================================================================
// Classic Phase 2 dispatcher
// =========================================================================
bool SemanticSolver::classic_solve_phase2() {
    PRINT_MSG("Phase 2: Classic Pushing...\n");
    solver_log("Classic Phase 2 enter");
    
    // Count active boxes
    int active_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) active_count++;
    }
    
    solver_log("Classic: %d active boxes, %d targets", active_count, target_count);

    // Debug-only map topology summary; it does not change solver dispatch.
    if (debug_stats) {
        int cells_total   = rows * cols;
        int cells_free    = 0;
        int cells_wall    = 0;
        int cells_corr    = 0;  // Free cell with exactly two free neighbors.
        int cells_dead    = 0;  // Free cell with exactly one free neighbor.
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
        const char* hint = "open";
        if (corr_pct >= 40 || wall_pct >= 40) hint = "maze";
        else if (dead_pct >= 20) hint = "deadend-heavy";
        SDBG_LOG("[SDBG] MAP hint=%s (dispatch unchanged for now)\n", hint);
    }
    
    if (active_count == 0) {
        solver_log("Classic: no boxes to push");
        return true;
    }
    
    bool solved = false;
    
    solver_log("Classic: using greedy assignment (N=%d)", active_count);
    uint32_t t_core_start = debug_stats ? rt_tick_get() : 0;
    solved = classic_solve_greedy();
    int remaining_active = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++remaining_active;
    }
    if (solved && remaining_active != 0) {
        solved = false;
        g_classic_error_code = CLS_ERR_INCOMPLETE;
        rt_snprintf(last_action_status, sizeof(last_action_status),
                    "Classic incomplete: %d active", remaining_active);
    }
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
    return solved;
}

#include "semantic_solver_port.h"
#include "buzzer.h"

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
    extern uint8 SysAnglePID_flag;  // From motion_model.c
    extern void set_position_integration(uint8_t enable); // From motion_model.c
    extern void calibrate_position_with_openart(int target_row, int target_col);
    
    // OpenART Communication
    extern void openmv_switch_to_object_model(void);
    extern void openmv_switch_to_digit_model(void);
    extern void openmv_request_identification(void);
    extern volatile uint8_t switch_model_confirmed;
    extern volatile uint8_t req_id_target;
    
    extern void openmv_send_remap(void);
    extern void openmv_request_map(void);
    extern volatile bool openmv_map_ready;
    extern char openmv_map_buf[];
    extern void trigger_leave_start_zone(void);
}

// LCD Colors (RGB565)
const uint16_t COL_BLACK   = RGB565_BLACK;
const uint16_t COL_GRAY    = RGB565_GRAY;
const uint16_t COL_YELLOW  = RGB565_YELLOW;
const uint16_t COL_RED     = RGB565_RED;
const uint16_t COL_CYAN    = RGB565_CYAN;
const uint16_t COL_PURPLE  = RGB565_PURPLE;
const uint16_t COL_WHITE   = RGB565_WHITE;
const uint16_t COL_PINK    = RGB565_PINK;

// --- Debugging Flags ---
volatile bool g_phase0_pause = ENABLE_PHASE0_PAUSE; // Set to true via debugger to pause after Phase 0 calibration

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

// ----------------------------------------------------------------------------
// Solver Implementation
// ----------------------------------------------------------------------------

// Redirect PRINT_MSG to solver_log to prevent screen flicker
// Note: This macro expects to be used inside SemanticSolver methods where 'this' is available.
// For static functions, we must use rt_kprintf directly.
#define PRINT_MSG(...) solver_log(__VA_ARGS__)

static void clear_screen() {
    // Just move cursor home, do NOT clear screen (avoid flicker/wipe)
    rt_kprintf("\033[1;1H");
}

static void my_sleep_ms(int ms) {
    rt_thread_mdelay(ms);
}

// 将地图数据放在 SDRAM 中
// AT_SDRAM_SECTION(static char map_buffer[4096]); 
static char* map_buffer = NULL;
static volatile bool openmv_path_busy = false;
static char openmv_map_cache[256];
static void openmv_show_path_on_lcd(const SimpleVector<point>& path);
static volatile int g_demo_enabled = 1;
static int g_game_mode = 1; // 0=Classic, 1=Semantic (Default)
static int g_home_row = -1; // -1 = Auto-detect from map '@'
static int g_home_col = -1;

static void set_move_failure_status(char *status_buf, size_t status_buf_size, MoveResult result)
{
    rt_snprintf(status_buf, status_buf_size, "Move failed: %s", move_result_name(result));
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
    SEMANTIC_MANUAL_STATE_ERROR
} SemanticManualState;

typedef enum {
    SEMANTIC_MANUAL_PAUSE_NONE = 0,
    SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE,
    SEMANTIC_MANUAL_PAUSE_STEPWISE
} SemanticManualPauseMode;

static volatile int g_manual_debug_enabled = ENABLE_BUTTON_STEP_DEBUG;
static volatile SemanticManualState g_manual_debug_state = SEMANTIC_MANUAL_STATE_IDLE;
static volatile SemanticManualPauseMode g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
static rt_sem_t g_manual_solver_sem = RT_NULL;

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
    case SEMANTIC_MANUAL_STATE_ERROR: return "ERROR";
    default: return "UNKNOWN";
    }
}

static void semantic_manual_set_state(SemanticManualState state, const char* reason)
{
    g_manual_debug_state = state;
    if (reason && reason[0] != '\0') {
        rt_kprintf("[MANUAL] State -> %s (%s)\n",
                   semantic_manual_state_name_from_value(state), reason);
    } else {
        rt_kprintf("[MANUAL] State -> %s\n", semantic_manual_state_name_from_value(state));
    }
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
    return semantic_manual_pause_here(pause_state, reason);
}

extern "C" int solver_next_target_row = -1;
extern "C" int solver_next_target_col = -1;
extern "C" char solver_next_dir = ' ';

// New variables for current solver position
extern "C" int solver_current_row = 0;
extern "C" int solver_current_col = 0;

extern "C" int semantic_manual_is_enabled(void) {
    return g_manual_debug_enabled ? 1 : 0;
}

extern "C" void semantic_manual_on_wait_map(void) {
    if (!g_manual_debug_enabled) {
        return;
    }
    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_WAIT_MAP, "leave start zone, wait valid map");
}

extern "C" void semantic_manual_on_map_ready(void) {
    if (!g_manual_debug_enabled) {
        return;
    }
    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_MAP_READY, "map cached, wait key4");
}

extern "C" int semantic_manual_phase0_start(void) {
    if (!g_manual_debug_enabled) {
        return -1;
    }
    if (strlen(openmv_map_cache) == 0) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "no cached map");
        return -2;
    }
    if (openmv_path_busy) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "solver busy");
        return -3;
    }
    if (semantic_manual_ensure_sem() != 0) {
        return -4;
    }

    semantic_manual_drain_sem();
    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE;
    semantic_manual_set_state(SEMANTIC_MANUAL_STATE_RUNNING, "phase0 start");

    current_angle_start_flag = 0;
    SysAnglePID_flag = 0;
    rt_thread_delay(100);
    ekf_start_angle_integration(current_angle * 0.0174532925f); // DEGREE_TO_RAD
    current_angle_start_flag = 1;
    SysAnglePID_flag = 1;

    semantic_solve_openmv_path(openmv_map_cache);
    return 0;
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

extern "C" void semantic_set_demo_enabled(int enabled) {
    g_demo_enabled = enabled ? 1 : 0;
}

extern "C" void semantic_set_mode(int argc, char** argv) {
    if (argc >= 2) {
        int mode = atoi(argv[1]);
        g_game_mode = mode;
        rt_kprintf("Game Mode set to: %s\n", mode == 1 ? "Semantic" : "Classic");
    } else {
        rt_kprintf("Usage: semantic_set_mode <0|1>\n");
        rt_kprintf("Current: %s\n", g_game_mode == 1 ? "Semantic" : "Classic");
    }
}
MSH_CMD_EXPORT(semantic_set_mode, Set Solver Mode 0=Classic 1=Semantic);

extern "C" void semantic_set_home(int argc, char** argv) {
    if (argc >= 3) {
        int r = atoi(argv[1]);
        int c = atoi(argv[2]);
        // Allow -1 -1 to reset to auto
        g_home_row = r;
        g_home_col = c;
        if (r < 0 || c < 0) {
            rt_kprintf("Home position set to AUTO (Map Start)\n");
        } else {
            rt_kprintf("Home position set to (%d, %d)\n", r, c);
        }
    } else {
        rt_kprintf("Usage: semantic_set_home <row> <col> (-1 -1 for Auto)\n");
        if (g_home_row < 0) rt_kprintf("Current: AUTO\n");
        else rt_kprintf("Current: (%d, %d)\n", g_home_row, g_home_col);
    }
}
MSH_CMD_EXPORT(semantic_set_home, Set manual return home coordinate);


// Visited array for solve_subtask (4MB), placed in SDRAM via dynamic allocation
// AT_SDRAM_SECTION(static bool subtask_visited[45][45][45][45]);
static bool* subtask_visited_data_global = NULL;
typedef bool VisitedArray[45][45][45][45];

static SemanticSolver* g_solver_instance = NULL;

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
    grid_drawn = false;

    parse_map(map_str);
    infer_mapping();
    
    // Init log
    for(int i=0; i<LOG_HISTORY; ++i) memset(log_buffer[i], 0, LOG_WIDTH);
    log_head = 0;
    
    // Init status
    memset(last_action_status, 0, sizeof(last_action_status));
    rt_snprintf(last_action_status, sizeof(last_action_status), "Ready");
    reset_pose_sync_state();
    
    game_mode = g_game_mode;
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
    // Basic validation: 'A'-'J' for boxes, '0'-'9' for targets, 'N' for negative sample (background)
    if ((id >= 'A' && id <= 'J') || (id >= '0' && id <= '9') || id == 'N') {
        incoming_id = id;
        waiting_for_id = false;
        solver_log("Received ID: %c", id);
    } else {
        solver_log("Ignored Invalid ID: %c", id);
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
                            boxes[box_count++] = {ch, pos, true, true, false, 0};
                        }
                    } else if (ch >= '0' && ch <= '9') {
                        if (target_count < MAX_TARGETS) {
                            targets[target_count++] = {ch, pos, true, false, 0};
                        }
                    } else if (ch == '@') {
                        player = pos;
                        set_current_position_from_grid(r, c);
                    } else if (ch == '.') {
                        char next_digit = '0' + target_count;
                        if (target_count < MAX_TARGETS && next_digit <= '9') {
                            targets[target_count++] = {next_digit, pos, false, false, 0};
                        }
                    } else if (ch == '$') {
                        char next_char = 'A' + box_count;
                        if (box_count < MAX_BOXES && next_char <= 'J') {
                            boxes[box_count++] = {next_char, pos, true, false, false, 0};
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
    // Update LCD
    draw_grid_lcd();

    if (!grid) return;

    clear_screen(); // Move to Home
    
    // --- Optimized Terminal Output ---
    // Header with status (Clear Line \033[K)
    rt_kprintf("Solver Status: Running | Pos: (%d,%d) | %s\033[K\n", 
               player.x + 1, player.y + 1, last_action_status);
    rt_kprintf("-----------------------+----------------------------------\033[K\n");
    
    int max_r = (rows > LOG_HISTORY) ? rows : LOG_HISTORY;
    char line_buf[256];
    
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

int SemanticSolver::count_pushable_moves_for_box(char box_id) {
    point box_pos = get_box_pos(box_id);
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

SimpleVector<SemanticSolver::Task> SemanticSolver::evaluate_tasks(const SimpleVector<char>& pending_tasks) {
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
        char id = pending_tasks[i];
        point box_pos = get_box_pos(id);
        point target_pos;
        
        for(int m=0; m<mapping_count; ++m) {
            if (mapping[m].box == id) {
                for(int t=0; t<target_count; ++t) {
                    if (targets[t].id == mapping[m].target) {
                        target_pos = targets[t].pos;
                        break;
                    }
                }
                break;
            }
        }
        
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
        tasks.push_back({TaskType::TASK_BOX, id, target_pos, prio, 0, 0});
        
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
                    tasks.push_back({TaskType::TASK_BOMB, '*', wall_pos, bomb_prio, min_bomb_dist, benefit});
                }
            }
            
            // B. Mobility-based Candidate Walls (from 0215Project)
            if (candidate_walls.size > 0) {
                int before_mobility = count_pushable_moves_for_box(id);
                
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
                        int after_mobility = count_pushable_moves_for_box(id);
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
                             tasks.push_back({TaskType::TASK_BOMB, '*', wp, bomb_prio, min_dist, benefit});
                             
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
    
    // Hash for set
    // For small maps, we can encode state in int?
    // 32x32 map -> 5 bits for x, 5 bits for y.
    // Box (10 bits) + Player (10 bits) = 20 bits. Fits in int.
    int hash() const {
        return (b_pos.x << 15) | (b_pos.y << 10) | (p_pos.x << 5) | p_pos.y;
    }
};

SemanticSolver::SubtaskResult SemanticSolver::solve_subtask(char box_id, point target_pos_override) {
    point box_pos = get_box_pos(box_id);
    point target_pos;
    bool target_found = false;
    
    if (target_pos_override.x != -1) {
        target_pos = target_pos_override;
        target_found = true;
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
    
    if (!target_found) return {false, 0, point(), SimpleVector<Action>(0), point()};
    
    PRINT_MSG("Solving Subtask: %c at (%d,%d) -> (%d,%d)\n", box_id, box_pos.x, box_pos.y, target_pos.x, target_pos.y);
    
    return solve_subtask_by_pos(box_pos, target_pos);
}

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
    
    SimpleVector<StateNode> open_list;
    SimpleVector<Action> initial_path;
    int h_val = heuristic(box_pos, target_pos);
    open_list.push_back({h_val, 0, h_val, box_pos, player, initial_path});
    
    int max_open_size = 0;

    // Use the same visited array logic
    typedef bool VisitedArray[32][32][32][32];
    static bool* subtask_visited_data = NULL;

    if (subtask_visited_data == NULL) {
        subtask_visited_data = (bool*)rt_memheap_alloc(&sdram_heap, 32*32*32*32 * sizeof(bool));
        if (subtask_visited_data == NULL) {
            PRINT_MSG("Error: Failed to allocate subtask_visited in SDRAM!\n");
            return {false, 0, point(), SimpleVector<Action>(0), point()};
        }
    }
    
    VisitedArray& subtask_visited = *reinterpret_cast<VisitedArray*>(subtask_visited_data);
    
    #define SAFE_VISITED(bx, by, px, py) \
        if ((bx) >= 0 && (bx) < 32 && (by) >= 0 && (by) < 32 && \
            (px) >= 0 && (px) < 32 && (py) >= 0 && (py) < 32) \
            subtask_visited[bx][by][px][py]

    // Clear memory (cache coherency important for SDRAM)
    memset(subtask_visited_data, 0, 32*32*32*32 * sizeof(bool));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)subtask_visited_data, 32*32*32*32 * sizeof(bool));
    
    SAFE_VISITED(box_pos.x, box_pos.y, player.x, player.y) = true;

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
            return {true, box_char, curr.b_pos, curr.path, curr.p_pos};
        }
        
        // Expand Pushes
        int dr[] = {-1, 1, 0, 0};
        int dc[] = {0, 0, -1, 1};
        
        for(int i=0; i<4; ++i) {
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
            
            // Check Visited
            bool visited_state = false;
            if (next_box.x >= 0 && next_box.x < 32 && next_box.y >= 0 && next_box.y < 32 &&
                curr.b_pos.x >= 0 && curr.b_pos.x < 32 && curr.b_pos.y >= 0 && curr.b_pos.y < 32) {
                visited_state = subtask_visited[next_box.x][next_box.y][curr.b_pos.x][curr.b_pos.y];
            } else {
                visited_state = true; // Out of bounds treated as visited/invalid
            }
            
            if (visited_state) continue;
            
            // Check Player Reachability (Can player go from curr.p_pos to push_pos?)
            // Obstacles for player: Walls + Other Boxes + CURRENT BOX (curr.b_pos)
            SimpleVector<point> player_obs = other_boxes;
            player_obs.push_back(curr.b_pos);
            
            SimpleVector<point> p_path = bfs_path(curr.p_pos, push_pos, player_obs);
            
            if (!p_path.empty() || curr.p_pos == push_pos) {
                // Valid Push
                StateNode next_node;
                next_node.g = curr.g + 1;
                next_node.h = heuristic(next_box, target_pos);
                next_node.f = next_node.g + next_node.h;
                next_node.b_pos = next_box;
                next_node.p_pos = curr.b_pos; // Player moves to where box was
                next_node.path = curr.path;
                
                // Add Player Moves
                for(int k=1; k<p_path.size; ++k) { // Skip start pos (index 0)
                    // MOVE actions
                     next_node.path.push_back({ActionType::MOVE, p_path[k], 0, point()});
                }
                
                // Add Push Action
                Action push_action;
                push_action.type = ActionType::PUSH;
                push_action.pos = next_box; // Box moves to here
                push_action.box_char = box_char;
                push_action.player_to = curr.b_pos; // Player ends up here
                
                // Special case: Bomb Explosion
                if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                    push_action.type = ActionType::EXPLODE;
                    push_action.pos = target_pos;
                    push_action.player_to = curr.b_pos;
                }
                
                next_node.path.push_back(push_action);
                
                // Mark Visited
                SAFE_VISITED(next_box.x, next_box.y, curr.b_pos.x, curr.b_pos.y) = true;
                
                open_list.push_back(next_node);
                
                // Optimization: if this is a bomb task and we just pushed into wall, we are done!
                if (push_action.type == ActionType::EXPLODE) {
                     return {true, box_char, next_box, next_node.path, next_node.p_pos};
                }
            }
        }
    }
    
    return {false, 0, point(), SimpleVector<Action>(0), point()};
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
            return reversed_path;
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

int SemanticSolver::heuristic(point a, point b) {
    return abs(a.x - b.x) + abs(a.y - b.y);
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
        
        // Anti-Loop Check: Don't move BACK to where we just came from
        if (boxes[i].id == last_buffer_id && boxes[i].pos == last_buffer_from) {
             // Skip if we are at the position we just moved FROM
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
                 
                 return {true, boxes[i].id, buffer_pos, try_move.path, try_move.new_player_pos};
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
                 
                 return {true, '*', buffer_pos, try_move.path, try_move.new_player_pos};
             }
        }
    }
    
    return {false, 0, point(), SimpleVector<Action>(0), point()};
}

bool SemanticSolver::execute_bomb_task(point target_wall_in) {
    if (bomb_count == 0) return false;
    PRINT_MSG("Trying Bomb Planning...\n");

    // Identify target wall from top priority task
    // Now we use the passed target_wall if valid
    point target_wall = target_wall_in;
    
    if (target_wall.x == -1) {
        // Fallback to old logic: find wall from top task
        SimpleVector<char> pending_tasks;
        for(int i=0; i<mapping_count; ++i) {
            bool done = false;
            point b_pos = get_box_pos(mapping[i].box);
             for(int t=0; t<target_count; ++t) {
                if (targets[t].id == mapping[i].target && targets[t].pos == b_pos) {
                    done = true; break;
                }
            }
            if (!done && b_pos.x != -1) pending_tasks.push_back(mapping[i].box);
        }
        
        SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);
        if (tasks.empty()) return false;
        
        Task top_task = tasks[0];
        point box_pos = get_box_pos(top_task.id);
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

// Optimized Path Node function
SimpleVector<PathPoint> SemanticSolver::generate_smoothed_path(const SimpleVector<point>& grid_path) {
    SimpleVector<PathPoint> smooth_path;
    if (grid_path.size == 0) return smooth_path;
    
    SimpleVector<PathPoint> phys_path;
    for (int i = 0; i < grid_path.size; i++) {
        PathPoint p;
        p.x = (grid_path[i].y + 1) * GRID_X_UNIT; // y is col
        p.y = (grid_path[i].x + 1) * GRID_Y_UNIT; // x is row
        phys_path.push_back(p);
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
            
            // Smooth and execute
            SimpleVector<PathPoint> smooth_path = generate_smoothed_path(move_path);
            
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
                // 大于 1 格的偏差不再静默吞掉，而是立刻让求解器中止，避免后续继续按错位状态规划。
                if (!handle_pose_sync_after_motion(player, final_pos, "after move")) {
                    return false;
                }
            }
            
            i = j;
        } else {
            // It's a PUSH or EXPLODE action. Execute it directly.
            Action action = plan[i];
            
            point target_pos = action.player_to;
            char move_str[64];
            memset(move_str, 0, sizeof(move_str));
            
            int dx = target_pos.x - player.x;
            int dy = target_pos.y - player.y;
            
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
                
                MoveResult move_result = move_by_string(move_str);
                g_is_long_push = 0;
                if (move_result != MOVE_RESULT_REACHED) {
                    solver_log("Move failed before action: %s target=(%d,%d)",
                               move_result_name(move_result), target_pos.x + 1, target_pos.y + 1);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    return false;
                }
            }
            
            player = target_pos;
            if (!handle_pose_sync_after_motion(player, target_pos, "before action")) {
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
                     set_box_pos(action.box_char, action.pos);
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
                    
                    if (grid[nx][ny] == '#') {
                        grid[nx][ny] = ' ';
                    }
                    
                    for(int b=0; b<box_count; ++b) {
                        if (boxes[b].active && boxes[b].pos.x == nx && boxes[b].pos.y == ny) {
                            boxes[b].active = false;
                        }
                    }
                }
                
                for(int b=0; b<bomb_count; ++b) {
                    if (bombs[b].x == target_pos.x && bombs[b].y == target_pos.y) {
                        bombs[b].x = -1;
                        bombs[b].y = -1;
                        break;
                    }
                }
            }
            
            if (!semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_STEP, last_action_status)) {
                return false;
            }

            i++;
        }
    }
    return true;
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

bool SemanticSolver::execute_plan_step_by_step(const SimpleVector<Action>& raw_plan, float final_offset_x, float final_offset_y) {
    if (current_motion_mode == MOTION_MODE_PURE_PURSUIT) {
        return execute_pure_pursuit_plan(raw_plan, final_offset_x, final_offset_y);
    }

    // Optimize the path to reduce motor commands
    SimpleVector<Action> plan = optimizePathNodes(raw_plan, player);

    for(int i=0; i<plan.size; ++i) {
        Action action = plan[i];
        
        // --- New: Move String & Physical Move ---
        point target_pos = player;
        
        if (action.type == ActionType::MOVE) {
            target_pos = action.pos;
        } else if (action.type == ActionType::PUSH || action.type == ActionType::EXPLODE) {
            target_pos = action.player_to;
        }
        
        // Construct move string
        char move_str[64];
        memset(move_str, 0, sizeof(move_str));
        
        int dx = target_pos.x - player.x;
        int dy = target_pos.y - player.y;
        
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
            
            // Update global target variables for display (1-based)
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
            
            // Call Physical Move
            if (i == plan.size - 1 && action.type == ActionType::MOVE && (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
                // Last move with offset
                float target_physical_x = (float)(target_pos.y + 1) * GRID_X_UNIT + final_offset_x;
                float target_physical_y = (float)(target_pos.x + 1) * GRID_Y_UNIT + final_offset_y;
                MoveResult move_result = move_to_position(target_physical_x, target_physical_y);
                extern void move_stop(void);
                move_stop();
                if (move_result != MOVE_RESULT_REACHED) {
                    solver_log("Move failed: %s target=(%.1f,%.1f)",
                               move_result_name(move_result), target_physical_x, target_physical_y);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    g_is_long_push = 0;
                    return false;
                }
            } else {
                MoveResult move_result = move_by_string(move_str);
                if (move_result != MOVE_RESULT_REACHED) {
                    solver_log("Move failed: %s target=(%d,%d) path=%s",
                               move_result_name(move_result), target_pos.x + 1, target_pos.y + 1, move_str);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    g_is_long_push = 0;
                    return false;
                }
            }
            
            g_is_long_push = 0;
        }
        
        // Update Internal State (Player)
        player = target_pos;
        if (!handle_pose_sync_after_motion(player, target_pos, "after push/boom")) {
            return false;
        }
        
        // Update Box/Bomb State
        if (action.type == ActionType::PUSH) {
             rt_snprintf(last_action_status, sizeof(last_action_status), "PUSH %c to (%d,%d)", action.box_char, action.pos.x+1, action.pos.y+1);
             
             if (action.box_char == '*') {
                 // Find the bomb that was at 'player_to' (where player is now)
                 for(int b=0; b<bomb_count; ++b) {
                     if (bombs[b] == target_pos) { // target_pos IS player_to
                         bombs[b] = action.pos;
                         break;
                     }
                 }
             } else {
                 set_box_pos(action.box_char, action.pos);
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
            
            // Remove Bomb
            int bomb_idx = -1;
            for(int b=0; b<bomb_count; ++b) {
                if (bombs[b] == target_pos) { // Bomb was at player_to
                    bomb_idx = b;
                    break;
                }
            }
            if (bomb_idx != -1) {
                // Remove from array
                if (bomb_idx < bomb_count - 1) bombs[bomb_idx] = bombs[bomb_count - 1];
                bomb_count--;
            } else {
                 // Fallback
                 for(int k=0; k<bomb_count; ++k) {
                     if (heuristic(bombs[k], target_pos) <= 1) {
                         if (k < bomb_count - 1) bombs[k] = bombs[bomb_count - 1];
                         bomb_count--;
                         break;
                     }
                 }
            }
            
            // IMPORTANT: Update player position to where the bomb was!
            player = action.player_to;
        }
        
        // Visualize
        if (path_capture) {
            if (path_capture->empty() || (*path_capture)[path_capture->size - 1] != player) {
                path_capture->push_back(player);
            }
        }
        if (g_demo_enabled) {
            print_grid();
            // my_sleep_ms(100); // Reduce delay
        }

        if (!semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_STEP, last_action_status)) {
            return false;
        }
    }
    
    // Ensure final state is recorded in capture
    if (path_capture) {
        if (path_capture->empty() || (*path_capture)[path_capture->size - 1] != player) {
            path_capture->push_back(player);
        }
    }
    if (g_demo_enabled) {
        if (path_capture) {
            openmv_show_path_on_lcd(*path_capture);
        }
        print_grid();
        my_sleep_ms(100);
    }
    if (!g_demo_enabled) {
        if (path_capture) {
            openmv_show_path_on_lcd(*path_capture);
        }
        print_grid();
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

bool SemanticSolver::handle_pose_sync_after_motion(point& player_pos, point expected_pos, const char* stage_tag)
{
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
    return false;
}

static bool turn_to_angle(float target_angle) {
    float initial_err = target_angle - current_angle;
    while (initial_err > 180.0f) initial_err -= 360.0f;
    while (initial_err < -180.0f) initial_err += 360.0f;
    bool rotated = fabsf(initial_err) >= 2.0f;

    // Use System PID to Turn
    set_position_integration(0); // Pause position integration during rotation
    SysAPID_MaxO = 7/2; // Reduce max output for smooth rotation
    AngleSetpoint = target_angle;
    
    // Wait for completion (Timeout 4s)
    for(int i=0; i<200; ++i) { 
        float err = target_angle - current_angle;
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

void SemanticSolver::solve() {
    if (!grid) {
        PRINT_MSG("Error: Grid not allocated, cannot solve.\n");
        return;
    }
    reset_pose_sync_state();
    print_grid();

    // --- Initial Position Check ---
    PRINT_MSG("Checking Initial Position...\n");
    verify_position_with_openmv(player.x, player.y);
    
    // Update player position if correction happened
    int new_row = player.x;
    int new_col = player.y;
    motion_pose_project_grid(&new_row, &new_col);
    
    if (new_col != player.y || new_row != player.x) {
        PRINT_MSG("Correction: (%d,%d)->(%d,%d)\n", player.x, player.y, new_row, new_col);
        player.x = new_row;
        player.y = new_col;
        solver_current_row = player.x + 1;
        solver_current_col = player.y + 1;
    }
    // ------------------------------
    
    // --- Phase 0: Game Mode Detection ---
    PRINT_MSG("Phase 0: Game Mode Detection...\n");
    if (g_demo_enabled && box_count > 0) {
        // Find the nearest reachable box by evaluating the shortest path
        // to any free adjacent observation cell around each active box.
        point nearest_box(-1, -1);
        point best_neighbor(-1, -1);
        SimpleVector<point> best_path;
        int best_path_len = 9999;
        int best_box_dist = 9999;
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
                    if (path.size < candidate_path_len) {
                        candidate_path_len = path.size;
                        candidate_path = path;
                        candidate_neighbor = nb;
                    }
                }
            }

            // If this box has no reachable observation cell, automatically try the next one.
            if (candidate_neighbor.x == -1) continue;

            int box_dist = heuristic(player, box_pos);
            if (candidate_path_len < best_path_len ||
                (candidate_path_len == best_path_len && box_dist < best_box_dist)) {
                best_path_len = candidate_path_len;
                best_box_dist = box_dist;
                best_path = candidate_path;
                best_neighbor = candidate_neighbor;
                nearest_box = box_pos;
                target_idx = i;
            }
        }

        if (nearest_box.x != -1) {
            solver_log("Detect Mode at Box (%d,%d)", nearest_box.x+1, nearest_box.y+1);
            if (best_neighbor.x != -1) {
                // Move there
                SimpleVector<Action> move_actions;
                for(int k=1; k<best_path.size; ++k) {
                     Action act; act.type = ActionType::MOVE; act.pos = best_path[k];
                     move_actions.push_back(act);
                }
                if (!execute_plan_step_by_step(move_actions)) {
                    solver_log("Phase 0 aborted: %s", last_action_status);
                    if (g_manual_debug_enabled) {
                        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, last_action_status);
                        rt_kprintf("[MANUAL] Phase0 first move aborted: %s\n", last_action_status);
                    }
                    return;
                }
                
                if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
                    g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
                    if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                                    "phase0 first point reached")) {
                        return;
                    }
                }

                // --- Phase 0 Position Calibration via OpenART ---
#if ENABLE_PHASE0_CALIBRATION
                const ObserverPose* pose_before_cal = get_solver_pose();
                solver_log("Pre-Calibration Pos: %.1f, %.1f", pose_before_cal->x_cm, pose_before_cal->y_cm);
                
                // Call calibration function
                calibrate_position_with_openart(best_neighbor.x, best_neighbor.y);
                
                const ObserverPose* pose_after_cal = get_solver_pose();
                solver_log("Post-Calibration Pos: %.1f, %.1f", pose_after_cal->x_cm, pose_after_cal->y_cm);
                
                // Debugging pause mechanism
                if (g_phase0_pause) {
                    solver_log("Phase 0 Paused for Debugging.");
                    while (g_phase0_pause) {
                        rt_thread_mdelay(100);
                        if (!g_demo_enabled) return;
                    }
                    solver_log("Phase 0 Resumed.");
                }
#else
                const ObserverPose* pose_skip_cal = get_solver_pose();
                solver_log("Phase 0 Calibration SKIPPED. Pos: %.1f, %.1f", pose_skip_cal->x_cm, pose_skip_cal->y_cm);
#endif
                
                // Turn to Face
                bool phase0_rotated = turn_to_face_static(player, nearest_box);
                if (phase0_rotated &&
                    !semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_TURN,
                                                       "phase0 rotate complete")) {
                    return;
                }
                
                // --- Switch to Object Model ---
                solver_log("Switching to Object Model...");
                openmv_switch_to_object_model();
                uint32_t switch_start = rt_tick_get();
                while (!switch_model_confirmed) {
                    rt_thread_mdelay(50);
                    if (!g_demo_enabled) return;
                    if (rt_tick_get() - switch_start > 3000) {
                        solver_log("Model Switch Timeout!");
                        break;
                    }
                }
                
                // Request ID
                waiting_for_id = true;
                incoming_id = 0;
                openmv_request_identification();
                
                solver_log("Waiting Mode ID...");
                uint32_t req_start = rt_tick_get();
                bool timeout = false;
                while(waiting_for_id) {
                     rt_thread_mdelay(100);
                     if (!g_demo_enabled) {
                         req_id_target = 0;
                         return;
                     }
                     if (rt_tick_get() - req_start > 10000) { // 10s timeout
                         timeout = true;
                         req_id_target = 0; // Stop requesting
                         break;
                     }
                }
                
                if (timeout) {
                    solver_log("Mode ID Timeout! Defaulting to Semantic.");
                    game_mode = 1;
                } else {
                    if (incoming_id == 'N') {
                        solver_log("Received 'N'. Mode = Classic");
                        game_mode = 0;
                        // Mark this box as verified so Phase 1 skips it
                        boxes[target_idx].verified = true;
                        boxes[target_idx].show_id = false;
                    } else if (incoming_id >= 'A' && incoming_id <= 'J') {
                        solver_log("Received '%c'. Mode = Semantic", incoming_id);
                        game_mode = 1;
                        // Save the recognized ID for Phase 1
                        boxes[target_idx].real_id = incoming_id;
                        boxes[target_idx].verified = true;
                        boxes[target_idx].show_id = true;
                    } else {
                        solver_log("Unknown ID '%c'. Defaulting to Semantic.", incoming_id);
                        game_mode = 1;
                    }
                    buzzer_try_send(1);
                }
                print_grid();
            }
        } else {
            solver_log("No reachable box for Mode Detect!");
        }
    }

    if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
        if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                        "phase0 skipped, hand over to step mode")) {
            return;
        }
    }
    
    // --- Phase 1: Identification ---
    if (game_mode == 1) {
        PRINT_MSG("Phase 1: Identification...\n");
        
        while(true) {
            if (!g_demo_enabled) return;
            
            // 1. Find nearest unverified Box or Target
            point target_pos(-1, -1);
            bool is_box = false;
            int min_dist = 9999;
            int target_idx = -1;
            
            // Check Boxes
            for(int i=0; i<box_count; ++i) {
                if (!boxes[i].verified && boxes[i].active) {
                    int d = heuristic(player, boxes[i].pos);
                    if (d < min_dist) {
                        min_dist = d;
                        target_pos = boxes[i].pos;
                        is_box = true;
                        target_idx = i;
                    }
                }
            }
            
            // Check Targets
            for(int i=0; i<target_count; ++i) {
                if (!targets[i].verified) {
                    int d = heuristic(player, targets[i].pos);
                    if (d < min_dist) {
                        min_dist = d;
                        target_pos = targets[i].pos;
                        is_box = false;
                        target_idx = i;
                    }
                }
            }
            
            if (target_pos.x == -1) {
                PRINT_MSG("All verified!\n");
                break; 
            }
            
            solver_log("Verify %s (%d,%d)", is_box ? "Box" : "Tgt", target_pos.x+1, target_pos.y+1);
            
            // 2. Find path to adjacent cell
            SimpleVector<point> neighbors = get_neighbors(target_pos);
            SimpleVector<point> best_path;
            point best_neighbor(-1, -1);
            int best_len = 9999;
            
            // Build obstacles list (Walls + ALL Boxes + Bombs)
            // We want to avoid walking ON any object, BUT Targets are traversable.
            SimpleVector<point> obstacles;
            for(int k=0; k<box_count; ++k) if(boxes[k].active) obstacles.push_back(boxes[k].pos);
            for(int k=0; k<bomb_count; ++k) obstacles.push_back(bombs[k]);
            
            // User Requirement: "Destination location ... robot can pass through, not an obstacle"
            // So we do NOT add targets to obstacles list during Identification phase.
            
            for(int n=0; n<neighbors.size; ++n) {
                point nb = neighbors[n];
                // Check if neighbor itself is occupied by ANOTHER object
                bool blocked = false;
                for(int k=0; k<obstacles.size; ++k) {
                    if (obstacles[k] == nb) { blocked = true; break; }
                }
                if (blocked) continue;
                
                SimpleVector<point> path = bfs_path(player, nb, obstacles);
                if (!path.empty() || player == nb) {
                    if (path.size < best_len) {
                        best_len = path.size;
                        best_path = path;
                        best_neighbor = nb;
                    }
                }
            }
            
            if (best_neighbor.x == -1) {
                solver_log("Unreachable!");
                // Mark verified to skip
                if (is_box) boxes[target_idx].verified = true; 
                else targets[target_idx].verified = true;
                continue;
            }
            
            // 3. Move there
            SimpleVector<Action> move_actions;
            for(int k=1; k<best_path.size; ++k) {
                 Action act; act.type = ActionType::MOVE; act.pos = best_path[k];
                 move_actions.push_back(act);
            }
            if (!execute_plan_step_by_step(move_actions)) {
                solver_log("Phase 1 aborted: %s", last_action_status);
                return;
            }
            
            // 4. Turn to Face
            bool turned_to_target = turn_to_face_static(player, target_pos);
            if (turned_to_target &&
                !semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_TURN,
                                                   "turn to target complete")) {
                return;
            }
            
            // --- Switch Model based on Target Type ---
            solver_log("Switching to %s Model...", is_box ? "Object" : "Digit");
            if (is_box) {
                openmv_switch_to_object_model();
            } else {
                openmv_switch_to_digit_model();
            }
            
            uint32_t switch_start = rt_tick_get();
            while (!switch_model_confirmed) {
                rt_thread_mdelay(50);
                if (!g_demo_enabled) return;
                if (rt_tick_get() - switch_start > 3000) {
                    solver_log("Model Switch Timeout!");
                    break;
                }
            }
            
            // 5. Request ID
            waiting_for_id = true;
            incoming_id = 0;
            openmv_request_identification();
            
            solver_log("Waiting for ID...");
            uint32_t req_start = rt_tick_get();
            bool timeout = false;
            while(waiting_for_id) {
                 rt_thread_mdelay(100);
                 if (!g_demo_enabled) {
                     req_id_target = 0;
                     return;
                 }
                 if (rt_tick_get() - req_start > 10000) { // 10s timeout
                     timeout = true;
                     req_id_target = 0; // Stop requesting
                     break;
                 }
            }
            
            // 6. Update ID
            if (timeout) {
                solver_log("ID Timeout! Skipping.");
                buzzer_try_send(2); // Double beep for warning
                if (is_box) boxes[target_idx].verified = true; // Skip this one
                else targets[target_idx].verified = true;
            } else {
                if (is_box) {
                    boxes[target_idx].real_id = incoming_id;
                    boxes[target_idx].verified = true;
                    boxes[target_idx].show_id = true;
                } else {
                    targets[target_idx].real_id = incoming_id;
                    targets[target_idx].verified = true;
                    targets[target_idx].show_id = true;
                }
                solver_log("ID: %c", incoming_id);
                buzzer_try_send(1); // Success beep
            }
            print_grid(); 
        }
    } else {
        PRINT_MSG("Phase 1: Skipped (Classic Mode)\n");
    }
    
    // --- Phase 2: Pushing ---
    PRINT_MSG("Phase 2: Pushing...\n");
    
    // Re-infer mapping dynamically ONLY in Semantic Mode
    if (game_mode == 1) {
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
                buzzer_try_send(2);
            }
        }
        
        // Final sanity check
        if (mapping_count < box_count) {
            char warn[64];
            rt_snprintf(warn, sizeof(warn), "#WARN#Task mismatch: %d boxes vs %d mapping", box_count, mapping_count);
            wifi_spi_send_string(warn);
            wifi_spi_udp_send_now();
            solver_log("Warning: %d tasks unmapped", box_count - mapping_count);
        }
    }
    // In Classic Mode, mapping_count is already set by infer_mapping() in constructor based on map file IDs.
    
    SimpleVector<char> pending_tasks;
    for(int i=0; i<mapping_count; ++i) {
        pending_tasks.push_back(mapping[i].box);
    }
    
    while (!pending_tasks.empty()) {
        if (!g_demo_enabled) return;
        solver_log("Planning...");
        SimpleVector<Task> tasks = evaluate_tasks(pending_tasks);
        bool action_taken = false;
        
        for(int i=0; i<tasks.size; ++i) {
            Task t = tasks[i];
            
            if (t.type == TaskType::TASK_BOMB) {
                solver_log("Sel: BOMB (%d,%d) P:%d", t.target.x, t.target.y, t.priority);
                if (execute_bomb_task(t.target)) {
                    action_taken = true;
                    break;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Phase 2 bomb task aborted: %s", last_action_status);
                    return;
                }
            } else {
                solver_log("Sel: BOX %c P:%d", t.id, t.priority);
                SubtaskResult res = solve_subtask(t.id);
                if (res.success) {
                    if (!execute_plan_step_by_step(res.path)) {
                        solver_log("Phase 2 aborted: %s", last_action_status);
                        return;
                    }
                    
                    if (res.new_box_pos == t.target) {
                        PRINT_MSG("Task %c Done!\n", t.id);
                        for(int k=0; k<box_count; ++k) {
                            if (boxes[k].id == t.id) {
                                boxes[k].active = false;
                                break;
                            }
                        }
                        SimpleVector<char> new_pending;
                        for(int k=0; k<pending_tasks.size; ++k) {
                            if (pending_tasks[k] != t.id) new_pending.push_back(pending_tasks[k]);
                        }
                        pending_tasks = new_pending;
                        print_grid();
                    } else {
                        set_box_pos(t.id, res.new_box_pos);
                    }
                    player = res.new_player_pos;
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
                    return;
                }
                set_box_pos(buf_res.box_char, buf_res.target_pos);
                player = buf_res.new_player_pos;
                action_taken = true;
            } else {
                if (execute_bomb_task(point(-1, -1))) {
                    action_taken = true;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Fallback bomb task aborted: %s", last_action_status);
                    return;
                } else {
                    PRINT_MSG("Stuck! Check obstacles.\n");
                    wifi_spi_send_string("#STUCK#Path blocked by obstacles");
                    wifi_spi_udp_send_now();
                    buzzer_try_send(3);
                    break;
                }
            }

        }
    }
    // --- Phase 3: Return to Start (Optional) ---
    PRINT_MSG("Phase 3: Returning to Start...\n");
    
    // Find initial position from map (where '@' was) or Manual override
    point start_pos(-1, -1);
    
    if (g_home_row >= 0 && g_home_col >= 0) {
        start_pos = point(g_home_row, g_home_col);
        PRINT_MSG("Using Manual Home: (%d, %d)\n", g_home_row, g_home_col);
    } else {
        const char* p_map = map_buffer; // Renamed to avoid shadowing
        int r = 0, c = 0;
        while (*p_map) {
            if (*p_map == '\n') { r++; c = 0; }
            else if (*p_map == '\r') {}
            else {
                if (*p_map == '@') {
                    start_pos = point(r, c);
                    break;
                }
                c++;
            }
            p_map++;
        }
        if (start_pos.x != -1) {
            PRINT_MSG("Using Map Home: (%d, %d)\n", start_pos.x, start_pos.y);
        }
    }
    
    if (start_pos.x != -1) {
        // Build obstacles list for return trip
        SimpleVector<point> obstacles;
        for(int k=0; k<box_count; ++k) if(boxes[k].active) obstacles.push_back(boxes[k].pos);
        for(int k=0; k<bomb_count; ++k) obstacles.push_back(bombs[k]);
        
        // Calculate offset before executing path
        extern volatile int start_zone_offset_direction;
        
        float d_X_global = 0.0f;
        float d_Y_global = 0.0f;
        
        // 只有方向标志不为0才说明当初有发车偏移
        if (start_zone_offset_direction != 0) {
            PRINT_MSG("Applying Start Zone Offset Compensation directly to path...\n");
            ipsPhone_show(IPS_X_LEFT, IPS_LINE1, COL_YELLOW, "返回发车区(带偏移补偿)");
            
            float distance_abs = fabsf((float)START_ZONE_DISTANCE_CM);
            if (start_zone_offset_direction == 1) {
                // 如果当初是向左发车（+X方向），返回时需要向右补偿（-X方向）
                d_X_global = distance_abs; 
            } else if (start_zone_offset_direction == 2) {
                // 如果当初是向右发车（-X方向），返回时需要向左补偿（+X方向）
                d_X_global = -distance_abs;  
            }
            
            // 补偿应用后，重置方向标志位，因为我们将它直接合入最后一步
            start_zone_offset_direction = 0;
        }

        SimpleVector<point> return_path = bfs_path(player, start_pos, obstacles);
        if (!return_path.empty()) {
             SimpleVector<Action> move_actions;
             for(int k=1; k<return_path.size; ++k) {
                  Action act; act.type = ActionType::MOVE; act.pos = return_path[k];
                  move_actions.push_back(act);
             }
             if (!execute_plan_step_by_step(move_actions, d_X_global, d_Y_global)) {
                 solver_log("Return phase aborted: %s", last_action_status);
                 return;
             }
        } else {
             PRINT_MSG("Return path blocked!\n");
        }
    } else {
         PRINT_MSG("Start pos not found in map!\n");
    }

    PRINT_MSG("Solver Finished.\n");
    
    // --- 关卡结束逻辑 ---
    // N 次发车限制，0 为无限次，大于 0 为限制发车次数
    #define MAX_AUTO_RUN_LIMIT 0
    static int current_auto_run_count = 0;
    current_auto_run_count++;
    
    if (MAX_AUTO_RUN_LIMIT > 0 && current_auto_run_count >= MAX_AUTO_RUN_LIMIT) {
        PRINT_MSG("Reached maximum auto run limit (%d). Halting.\n", MAX_AUTO_RUN_LIMIT);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "已达最大发车次数 停止运行");
        return; // 达到次数限制，不再下发 $REMAP$ 和请求地图，直接挂起线程
    }

    // 任务完成后回到发车区，清理状态，等待视觉端重扫并由串口线程接管发车
    PRINT_MSG("Level completed. Triggering REMAP and yielding to UART thread...\n");
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "关卡完成 准备重扫");
    
    // 【修改】：在发车区彻底将车身朝向归零 (对齐场地绝对北向/0度)
    // 这样在二次发车以及后续解题走格子时，车身的坐标系能与绝对地图网格完美重合！
    extern float current_angle;
    if (abs((int)current_angle) > 2) {
        PRINT_MSG("Auto-aligning robot to 0 degrees...\n");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE1, COL_YELLOW, "自动回正车头...");
        // 调用底层的角度旋转控制，目标 0.0f
        turn_to_angle(0.0f);
        // 等待车身完全停止并稳定
        rt_thread_mdelay(1000); 
    } else {
        rt_thread_mdelay(1000); // 如果已经很正了，稍微稳定一下车身
    }
    
    // 强制重置发车状态标志位，确保串口线程收到 NOMAP 时能正常拉起发车线程
    extern volatile int start_zone_offset_time_ms;
    extern volatile int start_zone_offset_direction;
    // 【修复】：这里的 time_ms 绝对不能清 0，否则后续即使收到 NOMAP，
    // 小车也会因为 time_ms == 0 而陷入“以为自己还没触发”的死循环（只有按键能打破）
    // 只有第一次开机时，才需要按键。从第一关返回后，应该自动流转！
    // 但是这里需要和串口那边的 NOMAP 判断做解耦，我们要让小车认为自己回到了“准备触发”状态
    start_zone_offset_time_ms = 0; 
    start_zone_offset_direction = 0;
    
    // 【修复】：必须同时清空串口的 last_map 缓存。
    // 否则第三次发车时，如果视觉端发来的 NOMAP 和第二次发车前的 NOMAP 一模一样，
    // 防抖逻辑 (strcmp(local_buf, openmv_last_map) == 0) 会一直成立，或者一直不成立，导致无法触发
    extern char openmv_last_map[256];
    extern volatile bool openmv_last_valid;
    openmv_last_map[0] = '\0';
    openmv_last_valid = false;
    
    // 发送重扫指令，这会导致视觉端进入寻找边框状态并大概率发送 NOMAP
    openmv_send_remap();
    rt_thread_mdelay(200); // 等待视觉端处理重置指令
    
    // 【关键修复】：开启重新请求地图标志位。
    // 如果不调用此函数，小车不会发送 REQ:MAP，OpenART 端也不会回复 NOMAP
    openmv_request_map();
    
    // 当前求解器线程光荣退休，让出 CPU 给 serial_uart.c 的串口接收线程。
    // 当串口线程收到稳定的 NOMAP 时，它会负责拉起 trigger_leave_start_zone()。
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
    
    // Create a thread with large stack (32KB) to prevent stack overflow
    // and run the solver in it.
    rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry, RT_NULL, 
                                       32 * 1024, 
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
        openmv_path_busy = false;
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
    openmv_path_busy = false;
}

static void openmv_path_thread_entry(void* parameter) {
    openmv_fill_map_buffer(openmv_map_cache);
    if (!map_buffer) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "map buffer null");
        openmv_path_busy = false;
        return;
    }
    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (mem) {
        SemanticSolver* solver = new (mem) SemanticSolver(map_buffer);
        SimpleVector<point> path(256);
        solver->set_path_capture(&path);
        solver->solve();
        openmv_show_path_on_lcd(path);
        openmv_send_path(path, solver->rows);
        solver->~SemanticSolver();
        solver_free(solver);
        if (g_manual_debug_enabled) {
            semantic_manual_set_state(SEMANTIC_MANUAL_STATE_FINISHED, "solver returned");
            g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
        }
    } else if (g_manual_debug_enabled) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "solver alloc failed");
    }
    openmv_path_busy = false;
}

extern "C" void semantic_solve_openmv_path(const char* map_16x12) {
    if (!map_16x12) return;
    
    // Safety check for thread name collision (prevent RT-Thread object manager crash)
    rt_thread_t existing_tid = rt_thread_find((char*)"omvpath");
    if (existing_tid != RT_NULL) {
        rt_kprintf("Warning: Old omvpath thread found, deleting...\n");
        rt_thread_delete(existing_tid); // 动态创建的线程必须用 delete
        rt_thread_mdelay(50);
        openmv_path_busy = false; // Force reset flag if thread was dead
    }
    
    if (openmv_path_busy) {
        rt_kprintf("Warning: openmv_path_busy is true, solver is currently running.\n");
        return;
    }
    openmv_path_busy = true;
    if (g_manual_debug_enabled) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_RUNNING, "solver thread start");
    }
    strncpy(openmv_map_cache, map_16x12, sizeof(openmv_map_cache) - 1);
    openmv_map_cache[sizeof(openmv_map_cache) - 1] = '\0';
    rt_thread_t tid = rt_thread_create("omvpath", openmv_path_thread_entry, RT_NULL, 32 * 1024, 18, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        openmv_path_busy = false;
    }
}

extern "C" void semantic_solve_openmv_path_wifi(const char* map_16x12) {
    if (!map_16x12) return;
    if (openmv_path_busy) return;
    openmv_path_busy = true;
    strncpy(openmv_map_cache, map_16x12, sizeof(openmv_map_cache) - 1);
    openmv_map_cache[sizeof(openmv_map_cache) - 1] = '\0';
    rt_thread_t tid = rt_thread_create("omvpathw", openmv_path_wifi_thread_entry, RT_NULL, 32 * 1024, 18, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        openmv_path_busy = false;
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
    rt_kprintf("Map cached (%d bytes)\n", strlen(openmv_map_cache));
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
        rt_kprintf("Manual CHECK skipped: invalid grid (%d,%d)\n", check_row, check_col);
        return -2;
    }

    rt_kprintf("Manual CHECK request: (%d,%d)\n", check_row, check_col);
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

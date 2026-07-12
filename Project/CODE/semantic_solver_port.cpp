#include "semantic_solver_port.h"
#include "semantic_manual_bridge.h"
#include "buzzer.h"
#include "fault_monitor.h"
#include "serial_uart.h"
//0616 18:16
// 角度环就位阈值(度): 旋转完成后, 角度误差 < 此值就算"到位";
// 也用于判定"初始误差 < 此值则跳过旋转"。
// 原值 2.0f 字面量, 2026-06-03 改为宏便于统一调参。
// 与漂移补偿的 TURN_DRIFT_RETURN_THRESHOLD_DEG (语义不同) 各自独立。
#define TURN_ARRIVAL_THRESHOLD_DEG  (0.2f)

// 二次发车前 current_angle 漂移补偿(度): 第一关推完后陀螺仪会有累计漂移,
// 二次发车前在 current_angle 上手动加一个 bias, 让新航向更接近"物理真值"。
// 正值 = 往 - 方向(顺时针)补; 负值 = 往+ 方向(逆时针)补。
// 2026-06-03 暂定 +3.0° (关一推完后目测车头偏左约 3°, 现场随时改)。
// 范围建议 [-5.0, +5.0], 超过 ±5° 风险较大; 设为 0.0f 即关闭补偿。
//#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (3.2f)
//------------------------------------------------
#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (0.0f)

// 2026-06-05: turn_to_face_static 通用偏置 (按"实际旋转方向 + 角度"分类).
//   目的: 在调 turn_to_angle 之前, 对 current_angle 手动偏置, 补偿陀螺仪积分漂移
//         导致的"目标转 N° 实际转 N° ± drift"问题.
//   触发: turn_to_face_static 算出 physical_target 后, 计算 delta 并按方向+角度分类.
//   覆盖: 任意 current_angle 起点 + 任意 4 个基本 target (0, ±90, 180) 组合.
//   范围建议 [-5.0, +5.0]; 设为 0.0f 即关闭该 case 补偿.
//   只在任务执行链路生效 (turn_to_face_static 路径);
//   不影响 solver_test_turn_angle_only 测试入口, 后者直接调 turn_to_angle.
//   不转 (|delta| < 0.5°): 不补偿.
#define TURN_FACE_BIAS_90_CW_DEG     (0.0f)  // 顺时针 90° 旋转前, current_angle -= 此值
#define TURN_FACE_BIAS_90_CCW_DEG    (0.0f)   // 逆时针 90° 旋转前, current_angle += 此值
#define TURN_FACE_BIAS_180_CW_DEG    (0.0f)   // 顺时针 180° 旋转前, current_angle -= 此值
#define TURN_FACE_BIAS_180_CCW_DEG   (0.0f)   // 逆时针 180° 旋转前, current_angle += 此值
//------------------------------------------------

extern "C" {
    #include "zf_gpio.h"
}

#include "My_all_headfile.h" // 替代 common.h, rtthread.h 等头文件
#include "maps.h" // 预定义地图
#include "WIFI_SPI.h"

// extern "C" void set_current_position_from_grid(int row, int col); // 函数定义在 motion_model.h，已用 extern "C" 声明
extern "C" void wifi_spi_send_map(const char* map_data);
extern "C" void duct_fan_off(void);  // duct_fan_control.c: 所有关卡完成后关涵道风扇

extern "C" {
    extern float AngleSetpoint;     // 来自 motion_model.c
    extern float current_angle;     // 当前航向角（度），来自 motion_model.c 
    extern float g_target_board_offset_deg; // 标识牌安装偏移角度（度），来自 motion_model.c
    extern uint8 SysAnglePID_flag;  // 来自 motion_model.c
    extern void set_position_integration(uint8_t enable); // 来自 motion_model.c
    extern volatile float g_start_zone_recorded_heading_deg;
	extern volatile uint8_t g_start_zone_recorded_heading_valid;
	extern volatile int   start_zone_offset_direction;  // [fix-2026-06-05] SWITCH3 派生, 选返航区
	// 2026-06-12 [fix-return-zone-original-up-down] 发车区 LEFT/RIGHT 标志 (跟移出方向解耦)
	//   跟 start_zone_offset_direction 区别:
	//     start_zone_offset_direction: 移出方向 (1=LEFT, 2=RIGHT, 3=UP, 4=DOWN), 仅日志用
	//     g_depart_start_zone_is_right: 发车区在哪边 (0=LEFT, 1=RIGHT), 返航选区用
	//   KEY1/3 路径: start_zone_offset_direction=3/4 不在返航判断范围, 必须用这个新变量
	extern volatile int   g_depart_start_zone_is_right;
	
    extern volatile uint8_t g_start_zone_recorded_heading_valid;
    // 2026-06-01: 三元桶 + 信任度调度 (adaptive-trust-profile)
    extern int g_motion_profile_bucket;
    extern int g_is_long_push; // 向后兼容别名，等价于 (bucket == MOTION_BUCKET_LONG)
    #ifndef MOTION_BUCKET_NORMAL
    #define MOTION_BUCKET_NORMAL (0)
    #define MOTION_BUCKET_LONG   (1)
    #define MOTION_BUCKET_SHORT  (2)
    #endif
    // 信任度调度 (运行期 API)
    extern void  motion_set_follower_trust_pct(int pct);
    extern int   motion_get_follower_trust_pct(void);
    extern const char* motion_trust_pct_name(int pct);
    extern int   motion_trust_pct_for_segment(int bucket, int is_inherited_angle_segment);
    extern int   motion_get_inherited_angle_segments_remaining(void);
    extern void  motion_consume_inherited_angle_protection(void);
    extern void calibrate_position_with_openart(int target_row, int target_col);
    extern void imu_heading_default_set_deg(float heading_deg);
    
    // OpenART 通信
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

// LCD 颜色 (RGB565)
const uint16_t COL_BLACK   = RGB565_BLACK;
const uint16_t COL_GRAY    = RGB565_GRAY;
const uint16_t COL_YELLOW  = RGB565_YELLOW;
const uint16_t COL_RED     = RGB565_RED;
const uint16_t COL_CYAN    = RGB565_CYAN;
const uint16_t COL_PURPLE  = RGB565_PURPLE;
const uint16_t COL_WHITE   = RGB565_WHITE;
const uint16_t COL_PINK    = RGB565_PINK;
// ----------------------------------------------------------------------------
// SDRAM 堆初始化
// ----------------------------------------------------------------------------
extern int Image$$ER_m_ram_text$$ZI$$Limit;
/* stage1-fixed-heap-base: sdram_heap 基址由"镜像 ZI 末尾(随布局浮动)"改为"固定绝对地址"。
 * 动机: 求解器工作数据(TT / dead_tbl / 搜索数组)从 sdram_heap 分配; 旧基址 = ZI$$Limit
 *       会随代码/rodata 大小移动 -> 工作数据整体平移 -> D-cache 映射变 -> solve 计时随
 *       无关改动漂移 (与 [[sdbg-solve-time-layout-sensitive]] 同源)。固定基址使工作数据
 *       地址与镜像布局解耦, D-cache 稳定。
 * 取值: 0x80800000 = SDRAM 内 8MB 处, 远高于当前 ZI 末尾(~0x80160000), 距 ncache
 *       (0x81E00000) 仍留 ~22MB 堆 (求解器实际用 <4MB), 不降低功能/性能。
 * 安全: sdram_heap_init 入口有运行时护栏, 校验固定基址 >= 实际 ZI 末尾, 防镜像增长后重叠。
 * 回退: 把 SDRAM_HEAP_BEGIN 改回 SDRAM_HEAP_ZI_LIMIT 即恢复原行为。 */
#define SDRAM_HEAP_ZI_LIMIT (&Image$$ER_m_ram_text$$ZI$$Limit) // 镜像 ZI 末尾, 仅用于安全校验
#define SDRAM_HEAP_BEGIN    (0x80800000u)                      // 固定绝对基址 (布局无关)
#define SDRAM_HEAP_END      (0x81E00000u) // NonCacheable 段起始地址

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
    // stage1-fixed-heap-base: 基址改为固定绝对地址 SDRAM_HEAP_BEGIN(0x80800000),
    // 使工作数据地址与镜像布局解耦 (D-cache 稳定)。SDRAM_HEAP_END=0x81E00000(ncache 起点)。
    // 安全护栏: 固定基址必须 >= 实际镜像 ZI 末尾, 否则与代码/ZI 重叠 -> 报错, 不静默损坏。

    rt_uint32_t begin_addr = (rt_uint32_t)SDRAM_HEAP_BEGIN;
    rt_uint32_t end_addr = (rt_uint32_t)SDRAM_HEAP_END;
    rt_uint32_t zi_limit = (rt_uint32_t)SDRAM_HEAP_ZI_LIMIT; // 镜像 ZI 末尾 (随布局浮动)

    // 护栏: 固定基址若低于镜像 ZI 末尾, 说明镜像已增长到与堆重叠 -> 拒绝初始化
    if (begin_addr < zi_limit) {
        LOG_I("Error: SDRAM_HEAP_BEGIN 0x%08X below image ZI end 0x%08X (overlap)\n",
                   begin_addr, zi_limit);
        return -1;
    }

    // 将 begin_addr 对齐到 4 字节
    begin_addr = (begin_addr + 3) & ~3;

    // 检查范围是否合法
    if (begin_addr >= end_addr) {
        LOG_I("Error: SDRAM Heap empty or invalid range: 0x%08X - 0x%08X\n", begin_addr, end_addr);
        return -1;
    }
    
    // 检查 end_addr 是否与 NonCacheable 段 (0x81E00000) 重叠
    // 实际上 SDRAM_HEAP_END 定义为 0x81E00000，即 NonCacheable 起始地址。
    // 因此只要 NonCacheable 起点 ≥ 0x81E00000，[begin, end) 就是安全的。
    
    // 校验 rt_memheap 对齐要求
    // rt_memheap 使用 struct rt_memheap_item，含 4 个指针和 1 个 uint32。
    // 通常按 4 或 8 字节对齐。
    // 这里保证 begin_addr 按 RT_ALIGN_SIZE (通常为 4 或 8) 对齐
    #define RT_ALIGN_SIZE 4
    begin_addr = (begin_addr + RT_ALIGN_SIZE - 1) & ~(RT_ALIGN_SIZE - 1);
    
    // 同时保证 size 也已对齐，否则 rt_memheap_init 中的 available_size 计算会偏，
    // 或导致尾部块过小/未对齐。
    rt_uint32_t size = end_addr - begin_addr;
    size = size & ~(RT_ALIGN_SIZE - 1);
    
    rt_memheap_init(&sdram_heap, "sdram", (void*)begin_addr, size);
    LOG_I("SDRAM Heap Initialized: 0x%08X - 0x%08X (Size: %d)\n", begin_addr, begin_addr + size, size);
    return 0;
}
INIT_APP_EXPORT(sdram_heap_init);

// 将地图数据存放在 SDRAM 中
// AT_SDRAM_SECTION(static char map_buffer[4096]); 
static char* map_buffer = NULL;
// 保护 openmv_path_busy 和 openmv_map_cache 等 main 线程与解析线程间共享变量，防止竞争条件
static rt_mutex_t openmv_path_mutex = RT_NULL;

static int openmv_path_mutex_init(void)
{
    openmv_path_mutex = rt_mutex_create("omv_path", RT_IPC_FLAG_PRIO);
    if (openmv_path_mutex == RT_NULL) {
        LOG_I("[openmv] ERROR: failed to create openmv_path_mutex\n");
    }
    return 0;
}
INIT_APP_EXPORT(openmv_path_mutex_init);

// ----------------------------------------------------------------------------
// 求解器实现
// ----------------------------------------------------------------------------

// 将 PRINT_MSG 重定向到 solver_log，避免屏幕闪烁
// 注意：本宏仅可在 SemanticSolver 成员方法（'this' 可用）中使用。
// 静态函数必须直接用 LOG_I。
#define PRINT_MSG(...) solver_log(__VA_ARGS__)
#if SDBG_VERBOSE
#define SDBG_LOG(...) LOG_I(__VA_ARGS__)    /* 全 trace (仍受 RTT_LOG 门控) */
#else
#define SDBG_LOG(...) ((void)0)             /* 精简(默认): 关 sdbg 高频 trace */
#endif
#if SDBG_PERF_ALWAYS
#define PERF_LOG(...) rt_kprintf(__VA_ARGS__)  /* 性能指标恒输出, 不受 RTT_LOG 影响 */
#else
#define PERF_LOG(...) LOG_I(__VA_ARGS__)       /* 性能指标受 RTT_LOG 门控 (默认) */
#endif



static void clear_screen() {
    // 仅将光标移回原点，不清屏（避免闪烁/抹屏）
    LOG_I("\033[1;1H");
}

static void my_sleep_ms(int ms) {
    rt_thread_mdelay(ms);
}
static volatile bool openmv_path_busy = false;
/* 标记 execute_plan_step_by_step 是否在本次 solve() 内中途失败上抛。
 * 由失败返回点置 true, omvpath_thread_entry 启动时清零, 用来防止"码 41 响完后又来一个成功双响"。
 * volatile 是因为 solve thread 写、omvpath_thread_entry 读 (同一线程内但跨函数, 保守起见)。 */
static volatile bool g_omv_solver_exec_failed = false;
static char openmv_map_cache[256];
static void openmv_show_path_on_lcd(const SimpleVector<point>& path);
static volatile int g_demo_enabled = 1;
static int g_game_mode = 1; // 0=Classic, 1=Semantic, 2=Bomb(基于 Semantic，炸弹数据额外驱动)。默认 Semantic，Phase 0 观察全覆盖
extern "C" int g_classic_error_code = 0;  // Classic 模式错误码（CLS_ERR_*），main.c LINE14 显示

#if CLASSIC_EXEC_IPS_DIAG_ENABLED
static volatile ClassicExecDiagSnapshot g_classic_exec_diag = {0, 0, -1, -1, -1, -1, -1};

static void classic_exec_diag_reset(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    g_classic_exec_diag.valid = 0;
    g_classic_exec_diag.stage = CLASSIC_EXEC_DIAG_NONE;
    g_classic_exec_diag.move_result = -1;
    g_classic_exec_diag.target_row = -1;
    g_classic_exec_diag.target_col = -1;
    g_classic_exec_diag.observed_row = -1;
    g_classic_exec_diag.observed_col = -1;
    rt_hw_interrupt_enable(level);
}

static void classic_exec_diag_latch(ClassicExecDiagStage stage,
                                    int move_result,
                                    point target,
                                    point observed)
{
    int target_row = (target.x >= 0) ? target.x + 1 : -1;
    int target_col = (target.y >= 0) ? target.y + 1 : -1;
    int observed_row = (observed.x >= 0) ? observed.x + 1 : -1;
    int observed_col = (observed.y >= 0) ? observed.y + 1 : -1;
    rt_base_t level = rt_hw_interrupt_disable();
    g_classic_exec_diag.stage = stage;
    g_classic_exec_diag.move_result = move_result;
    g_classic_exec_diag.target_row = target_row;
    g_classic_exec_diag.target_col = target_col;
    g_classic_exec_diag.observed_row = observed_row;
    g_classic_exec_diag.observed_col = observed_col;
    g_classic_exec_diag.valid = 1;
    rt_hw_interrupt_enable(level);
}

static void classic_exec_diag_latch_if_empty(ClassicExecDiagStage stage,
                                             int move_result,
                                             point target)
{
    rt_base_t level = rt_hw_interrupt_disable();
    int already_valid = g_classic_exec_diag.valid;
    rt_hw_interrupt_enable(level);
    if (!already_valid) {
        classic_exec_diag_latch(stage, move_result, target, point(-1, -1));
    }
}

extern "C" int classic_exec_diag_snapshot_read(ClassicExecDiagSnapshot* out)
{
    int valid;
    rt_base_t level;
    if (out == RT_NULL) {
        return 0;
    }

    level = rt_hw_interrupt_disable();
    out->valid = g_classic_exec_diag.valid;
    out->stage = g_classic_exec_diag.stage;
    out->move_result = g_classic_exec_diag.move_result;
    out->target_row = g_classic_exec_diag.target_row;
    out->target_col = g_classic_exec_diag.target_col;
    out->observed_row = g_classic_exec_diag.observed_row;
    out->observed_col = g_classic_exec_diag.observed_col;
    valid = out->valid;
    rt_hw_interrupt_enable(level);
    return valid;
}

extern "C" const char* classic_exec_diag_stage_label(int stage)
{
    switch (stage) {
    case CLASSIC_EXEC_DIAG_RECENTER:       return "RC";
    case CLASSIC_EXEC_DIAG_MOVE_CALL:      return "CALL";
    case CLASSIC_EXEC_DIAG_MOVE_RESULT:    return "MOVE";
    case CLASSIC_EXEC_DIAG_RECENTER_QUEUE: return "RCQ";
    case CLASSIC_EXEC_DIAG_POSE_SYNC:      return "POSE";
    case CLASSIC_EXEC_DIAG_MANUAL_PAUSE:   return "STEP";
    case CLASSIC_EXEC_DIAG_PLAN_FALLBACK:  return "PLAN";
    default:                               return "--";
    }
}

extern "C" const char* classic_exec_diag_result_label(int move_result)
{
    switch ((MoveResult)move_result) {
    case MOVE_RESULT_REACHED:                    return "OK";
    case MOVE_RESULT_TIMEOUT:                    return "TMO";
    case MOVE_RESULT_STUCK:                      return "STK";
    case MOVE_RESULT_ABORTED:                    return "ABT";
    case MOVE_RESULT_CANCELED:                   return "CAN";
    case MOVE_RESULT_INVALID_TARGET:             return "INV";
    case MOVE_RESULT_VISUAL_GUIDE_TIMEOUT:       return "VTO";
    case MOVE_RESULT_VISUAL_SEGMENT_LIMIT:       return "VLM";
    case MOVE_RESULT_VISUAL_SEGMENT_STALE_ABS:   return "VST";
    case MOVE_RESULT_VISUAL_SEGMENT_DENIED:      return "VDN";
    case MOVE_RESULT_VISUAL_SEGMENT_FORCED_PASS: return "VFP";
    default:                                     return "--";
    }
}
#else
#define classic_exec_diag_reset() ((void)0)
#define classic_exec_diag_latch(stage, move_result, target, observed) ((void)0)
#define classic_exec_diag_latch_if_empty(stage, move_result, target) ((void)0)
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

static point next_action_step_dir(const SimpleVector<Action>& plan, int action_index, point current_target)
{
    if (action_index + 1 >= plan.size) {
        return point(0, 0);
    }
    point next_target = action_player_target(plan[action_index + 1]);
    return normalize_axis_step(current_target, next_target);
}

static point margin_offset_dir_from_grid(float row_offset_grid, float col_offset_grid)
{
    if (row_offset_grid > 0.0f) return point(1, 0);
    if (row_offset_grid < 0.0f) return point(-1, 0);
    if (col_offset_grid > 0.0f) return point(0, 1);
    if (col_offset_grid < 0.0f) return point(0, -1);
    return point(0, 0);
}

static bool axis_steps_are_orthogonal(point a, point b)
{
    if (point_manhattan_len(a) != 1 || point_manhattan_len(b) != 1) {
        return false;
    }
    return (a.x * b.x + a.y * b.y) == 0;
}

static point path_final_step_dir(const SimpleVector<point>& path)
{
    if (path.size < 2) {
        return point(0, 0);
    }
    return normalize_axis_step(path[path.size - 2], path[path.size - 1]);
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
    // (observe - target) 必须落在 1 个 axis step 上, 否则不是观察场景直接放行
    int dr = observe_pos.x - target_pos.x;
    int dc = observe_pos.y - target_pos.y;
    if ((dr == 0 && (dc == 1 || dc == -1)) ||
        (dc == 0 && (dr == 1 || dr == -1))) {
        point past(observe_pos.x + dr, observe_pos.y + dc);

        // 越界 = 当墙处理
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
        // 注意 (2026-06-04 修订): target(目的地) 不算障碍 — target 在物理属性上
        //   相当于空地, 可以经过; 只有"观察 target"时需保持
        //   1+OBSERVE_COLLISION_MARGIN_GRID 距(那是观察 target 的约束,
        //   不是 margin 方向的障碍约束)。此前的 target 循环已删除。
    }
#endif
    return proposed_margin_grid;
}

float SemanticSolver::clamp_observe_margin_for_motion(point observe_pos,
                                                      point target_pos,
                                                      float proposed_margin_grid,
                                                      point approach_dir,
                                                      const char* tag) const
{
    float safe_margin = clamp_observe_margin_for_obstacles(observe_pos,
                                                           target_pos,
                                                           proposed_margin_grid);
    if (safe_margin <= 0.0f) {
        return 0.0f;
    }

    point offset_dir = normalize_axis_step(target_pos, observe_pos);
    if (point_manhattan_len(offset_dir) != 1) {
        return safe_margin;
    }
    if (!collision_margin_offset_is_safe(observe_pos,
                                         offset_dir,
                                         safe_margin,
                                         point(0, 0),
                                         point(-1, -1),
                                         tag)) {
        return 0.0f;
    }
    if (!collision_margin_entry_is_safe(observe_pos,
                                        offset_dir,
                                        safe_margin,
                                        approach_dir,
                                        point(-1, -1),
                                        tag)) {
        return 0.0f;
    }
    return safe_margin;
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
// 手动 KEY4 进入 Phase0 时，允许仅首轮跳过 solve() 开头的位置校验，避免在第一步动作前卡住。
// one-shot 标志，solve() 消费后立刻清零，不影响自动流程和后续位姿同步/校验。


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
            rt_snprintf(buf, buf_size, "Visual review OK, continue");
        } else {
            rt_snprintf(buf, buf_size, "Visual review STOP, state bad");
        }
        return;
    }

    if (!status->valid) {
        if (allow_continue && status->can_continue &&
            status->review_state == VISUAL_GUIDE_REVIEW_WAIT_NEW_FRAME) {
            rt_snprintf(buf, buf_size, "seg%d no fresh ABS, continue",
                        (int)status->completed_segments);
        } else {
            rt_snprintf(buf, buf_size, "seg%d review waiting new frame timeout",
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
            rt_snprintf(buf, buf_size, "seg%d review stale ABS, waiting update dr%s dc%s",
                        (int)status->completed_segments,
                        dr_buf,
                        dc_buf);
        } else if (allow_continue) {
            rt_snprintf(buf, buf_size, "seg%d review OK continue seg%d dr%s dc%s",
                        (int)status->completed_segments,
                        (int)status->next_segment_index,
                        dr_buf,
                        dc_buf);
        } else {
            rt_snprintf(buf, buf_size, "seg%d review STOP dr%s dc%s",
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

#if ODOM_ONLY_MOTION_ENABLED
static uint8_t s_odom_first_move_visual_guided_pending = 0u;

static void semantic_first_move_visual_guided_arm(void)
{
    s_odom_first_move_visual_guided_pending = 1u;
}

static void semantic_first_move_visual_guided_disarm(void)
{
    s_odom_first_move_visual_guided_pending = 0u;
}

static uint8_t semantic_first_move_visual_guided_consume(uint8_t is_move_action)
{
    if (!is_move_action || !s_odom_first_move_visual_guided_pending) {
        return 0u;
    }
    s_odom_first_move_visual_guided_pending = 0u;
    return 1u;
}
#else
#define semantic_first_move_visual_guided_arm() ((void)0)
#define semantic_first_move_visual_guided_disarm() ((void)0)
#define semantic_first_move_visual_guided_consume(is_move_action) (0u)
#endif

// 比赛求解器固定使用 1 基浮点绝对目标，不再保留相对目标跟踪旁路。

static bool semantic_axis_log_enabled(void);
static bool semantic_manual_consume_visual_segment_limits(int target_row, int target_col, MoveResult *result);
static bool semantic_manual_consume_visual_segment_limits_float(float target_row_1based,
                                                                float target_col_1based,
                                                                MoveResult *result);

#if ODOM_ONLY_MOTION_ENABLED
#define semantic_execute_target_float(target_row_1based, target_col_1based, axis_lock_enable, force_visual_guided_enable, odom_polyline_enable, result) \
    semantic_execute_visual_guided_float((target_row_1based), (target_col_1based), (axis_lock_enable), (force_visual_guided_enable), (odom_polyline_enable), (result))
static bool semantic_execute_visual_guided_float(float target_row_1based,
                                                 float target_col_1based,
                                                 uint8_t axis_lock_enable,
                                                 uint8_t force_visual_guided_enable,
                                                 uint8_t odom_polyline_enable,
                                                 MoveResult *result)
#else
#define semantic_execute_target_float(target_row_1based, target_col_1based, axis_lock_enable, force_visual_guided_enable, odom_polyline_enable, result) \
    semantic_execute_visual_guided_float((target_row_1based), (target_col_1based), (axis_lock_enable), (result))
static bool semantic_execute_visual_guided_float(float target_row_1based,
                                                 float target_col_1based,
                                                 uint8_t axis_lock_enable,
                                                 MoveResult *result)
#endif
{
    if (result == RT_NULL) {
        return false;
    }
#if ODOM_ONLY_MOTION_ENABLED
    if (!force_visual_guided_enable) {
        if (semantic_axis_log_enabled()) {
            SDBG_LOG("[ODOM_ONLY] target=(%.2f,%.2f) mode=%s\n",
                       (double)target_row_1based,
                       (double)target_col_1based,
                       odom_polyline_enable ? "polyline" : "direct");
        }
        visual_guide_set_axis_lock_enabled(0u);
        *result = odom_polyline_enable
            ? move_to_grid_odom_only_polyline_float(target_row_1based, target_col_1based)
            : move_to_grid_odom_only_float(target_row_1based, target_col_1based);
        if (semantic_axis_log_enabled()) {
            SDBG_LOG("[ODOM_ONLY] done target=(%.2f,%.2f) mode=%s result=%s\n",
                       (double)target_row_1based,
                       (double)target_col_1based,
                       odom_polyline_enable ? "polyline" : "direct",
                       move_result_name(*result));
        }
        return true;
    }
#else
#endif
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

bool SemanticSolver::execute_collision_margin_recenter(point center_pos,
                                                       point recenter_dir,
                                                       const char* tag)
{
#if PUSH_COLLISION_MARGIN_RECENTER_ENABLED || OBSERVE_MARGIN_RECENTER_AFTER_ID_ENABLED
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
        g_motion_profile_bucket = MOTION_BUCKET_SHORT;
        g_is_long_push = 0;
        g_speed_pid_direction = motion_speed_pid_dir_from_global_dxdy(recenter_dir.x, recenter_dir.y);
    }

    if (!semantic_execute_target_float(target_row,
                                       target_col,
                                       0u,
                                       0u,
                                       1u,
                                       &move_result)) {
        g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
        g_is_long_push = 0;
        g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
        motion_consume_inherited_angle_protection();
        move_clear_segment_preview();
        return false;
    }
    if (!semantic_move_result_allows_progress(move_result)) {
        solver_log("Margin recenter failed: %s center=(%d,%d)",
                   move_result_name(move_result),
                   center_pos.x + 1,
                   center_pos.y + 1);
        set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
        g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
        g_is_long_push = 0;
        g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
        motion_consume_inherited_angle_protection();
        move_clear_segment_preview();
        return false;
    }
    g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
    g_is_long_push = 0;
    g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
    motion_consume_inherited_angle_protection();
    move_clear_segment_preview();
#else
    (void)center_pos;
    (void)recenter_dir;
    (void)tag;
#endif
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
        next_dir.x == pending_margin_recenter_dir.x &&
        next_dir.y == pending_margin_recenter_dir.y) {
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

bool SemanticSolver::execute_observe_margin_recenter(point observe_pos,
                                                     point target_pos,
                                                     float applied_margin_grid)
{
#if OBSERVE_MARGIN_RECENTER_AFTER_ID_ENABLED
    if (dry_run || applied_margin_grid <= 0.0f) {
        return true;
    }

    int dr = observe_pos.x - target_pos.x;
    int dc = observe_pos.y - target_pos.y;
    if (!((dr == 0 && (dc == 1 || dc == -1)) ||
          (dc == 0 && (dr == 1 || dr == -1)))) {
        SDBG_LOG("[OBS-RECENTER] obs=(%d,%d) tgt=(%d,%d) skipped not 1-axis-step\n",
                 observe_pos.x + 1, observe_pos.y + 1,
                 target_pos.x + 1, target_pos.y + 1);
        return true;
    }

    point recenter_dir((int8_t)(-dr), (int8_t)(-dc));

    SDBG_LOG("[OBS-RECENTER] obs=(%d,%d) tgt=(%d,%d) margin=%.2f dir=(%d,%d)\n",
             observe_pos.x + 1, observe_pos.y + 1,
             target_pos.x + 1, target_pos.y + 1,
             applied_margin_grid,
             recenter_dir.x, recenter_dir.y);

    if (!defer_collision_margin_recenter(observe_pos, recenter_dir, "observe")) {
        return false;
    }
#else
    (void)observe_pos;
    (void)target_pos;
    (void)applied_margin_grid;
#endif
    return true;
}

static bool semantic_manual_consume_visual_segment_limits(int target_row, int target_col, MoveResult *result)
{
    if (result == RT_NULL) {
        return false;
    }

    /* 码 7 (VISUAL_RETRY_LOOP): 视觉段限自循环重试上限。原版无上限 → 套娃, 撞码 5 才退。
     * 8 次后跳出, 让上层 execute_plan 看到 VISUAL_SEGMENT_LIMIT 走 false 退出 (码 4),
     * 同时码 7 持续播报告知"是视觉段重试卡了, 不是底层运动 stuck"。 */
    int retry_count = 0;
    const int max_retries = 8;

    while (1) {
        if (*result == MOVE_RESULT_VISUAL_SEGMENT_LIMIT) {
            if (++retry_count > max_retries) {
                buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_RETRY_LOOP);
                SDBG_LOG("[VIS_GUIDE] segment retry loop >%d at target=(%d,%d), abort, code 7\n",
                           max_retries, target_row, target_col);
                return false;
            }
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review can press KEY3/KEY4 to continue seg%d target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, can press KEY3/KEY4 to continue seg%d, but review got no new ABS target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review bias too large, STOP continue seg%d target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, review got no new ABS, enter manual takeover target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review stale, press KEY3/KEY4 to re-review/continue target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review stale, press KEY3/KEY4 to re-review/continue target=(%d,%d) seq=%u->%u\n",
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

    /* 码 7 (VISUAL_RETRY_LOOP): float 版段限套娃, 同 int 版 8 次上限 */
    int retry_count = 0;
    const int max_retries = 8;

    while (1) {
        if (*result == MOVE_RESULT_VISUAL_SEGMENT_LIMIT) {
            if (++retry_count > max_retries) {
                buzzer_set_persistent_error(BUZZ_DIGIT_VISUAL_RETRY_LOOP);
                SDBG_LOG("[VIS_GUIDE] float segment retry loop >%d at target=(%.2f,%.2f), abort, code 7\n",
                           max_retries, (double)target_row_1based, (double)target_col_1based);
                return false;
            }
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review press KEY3/KEY4 to continue seg%d target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, can press KEY3/KEY4 to continue seg%d, but review got no new ABS target=(%d,%d) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review stale, press KEY3/KEY4 to re-review/continue target=(%d,%d) abs=(%s,%s) remain=(%s,%s) seq=%u->%u\n",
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
                SDBG_LOG("[VIS_GUIDE] seg%d done, after review stale, press KEY3/KEY4 to re-review/continue target=(%d,%d) seq=%u->%u\n",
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

// 求解器当前位置相关变量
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
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_HOLD);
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
            LOG_I("Invalid mode %d. Use 0=Classic, 1=Semantic, 2=Bomb\n", mode);
            return;
        }
        g_game_mode = mode;
        LOG_I("Game Mode set to: %s (%d)\n", game_mode_name(mode), mode);
    } else {
        LOG_I("Usage: semantic_set_mode <0|1|2>\n");
        SDBG_LOG("  0 = Classic\n  1 = Semantic\n  2 = Bomb\n");
        SDBG_LOG("Current: %s (%d)\n", game_mode_name(g_game_mode), g_game_mode);
    }
}
MSH_CMD_EXPORT(semantic_set_mode, Set Solver Mode 0=Classic 1=Semantic 2=Bomb(based on Semantic));

extern "C" void semantic_debug_cycle_game_mode(void) {
    g_game_mode = (g_game_mode + 1) % 3;
    SDBG_LOG("[DEBUG] game_mode => %s (%d)\n", game_mode_name(g_game_mode), g_game_mode);
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, YELLOW, "Mode:%s", game_mode_name(g_game_mode));
    buzzer_try_send(1);
}

// solve_subtask 访问标记数组（理论 4MB），改用动态分配放入 SDRAM
// 原写法（注释保留）：AT_SDRAM_SECTION(static bool subtask_visited[45][45][45][45]);
static bool* subtask_visited_data_global = NULL;
typedef bool VisitedArray[45][45][45][45];

static SemanticSolver* g_solver_instance = NULL;

static bool semantic_axis_log_enabled(void)
{
    return (g_solver_instance != NULL && g_solver_instance->debug_stats) ? true : false;
}

/* ------------------------------------------------------------------
 * Classic 性能调优（2026-05 Task1 P0）—— 已放弃
 *   经 map_2 实测：即便将 dead_tbl 移至 DTCM + 删除冗余循环，
 *   开关 1 仍比开关 0 慢约 11s。原因是死格分支改变 DFS 分支
 *   搜索顺序，导致 TT 命中率分布、启动函数路径执行。算法层问题，
 *   非实现问题。任务 Task1 全部放弃，仅保留诊断锚点。 */

/* 计时暂存：build 与 IDA* 各自算完只写入这里，solve() 末尾再和 TOTAL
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

    // 初始化计数器
    box_count = 0;
    target_count = 0;
    bomb_count = 0;
    mapping_count = 0;
    grid = NULL;
    rows = 0;
    cols = 0;
    replay_capture_fn = NULL;
    replay_capture_ctx = NULL;
#if ENABLE_DECISION_GRAPH
    decision_graph_cache = NULL;
    decision_bomb_table_cache = NULL;
    decision_cache_hash = 0;
    decision_cache_valid = false;
#endif
    planning_state_epoch = 1;
    grid_drawn = false;

    // 日志系统必须先初始化：infer_mapping() 会通过 PRINT_MSG -> solver_log() 写日志
    for(int i=0; i<LOG_HISTORY; ++i) memset(log_buffer[i], 0, LOG_WIDTH);
    log_head = 0;

    parse_map(map_str);
    infer_mapping();

    // 初始化状态
    memset(last_action_status, 0, sizeof(last_action_status));
    rt_snprintf(last_action_status, sizeof(last_action_status), "Ready");
    reset_pose_sync_state();
    clear_pending_collision_margin_recenter();
    
    game_mode = g_game_mode;
    phase0_observed_box_idx = -1;
    phase0_observe_pos = point(-1, -1);
    phase1_recent_box_idx = -1;
    dry_run = false;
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
#if ENABLE_DECISION_GRAPH
    if (decision_graph_cache) {
        solver_free(decision_graph_cache);
        decision_graph_cache = NULL;
    }
    if (decision_bomb_table_cache) {
        solver_free(decision_bomb_table_cache);
        decision_bomb_table_cache = NULL;
    }
#endif
    if (grid) {
        for(int i=0; i<rows; ++i) {
            if (grid[i]) solver_free(grid[i]);
        }
        solver_free(grid);
        grid = NULL; // 防止二次释放
    }
}

void SemanticSolver::notify_id(char id) {

    if (dry_run) return;
    // 'N' = Classic 负样本（背景）
    // 字母模型仅应返回 A-J / N，数字模型仅应返回 0-9 / N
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
        // 不要清 waiting_for_id，让它超时或等待正确 ID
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


    // 附加计划路径指标，供 sdbg_info 使用
    frame.player_moves = last_plan_player_moves;
    frame.player_turns = last_plan_player_turns;
    frame.push_count = last_plan_push_count;
    frame.push_dir_changes = last_plan_push_dir_changes;
    replay_capture_fn(&frame, replay_capture_ctx);
}

void SemanticSolver::parse_map(const char* map_str) {
    if (!map_str) return;

    // 第一遍：确定地图行列数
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

    // 分配 grid 内存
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
            // 资源释放由析构函数兜底，
            // 但应停止解析并标记为无效。
            // 析构函数遍历 0..rows；已 memset 为 0，因此是安全的。
            return;
        }
        memset(grid[i], ' ', cols);
    }

    // 第二遍：填充数据
    p = map_str;
    int r = 0;
    int c = 0;
    
    while (*p) {
        if (*p == '\n') {
            r++;
            c = 0;
        } else if (*p == '\r') {
            // 跳过
        } else {
            if (r < rows && c < cols) {
                char ch = *p;
                point pos(r, c);
                
                if (ch == '#') {
                    grid[r][c] = '#'; // 墙写入 grid
                } else {
                    grid[r][c] = '-'; // 默认为地板
                    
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

// 字符简单比较函数（qsort 用）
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

    // 项目硬不变量：box_count == target_count 且一一对应。
    // 濡傛灉瑙ｆ瀽缁撴灉涓嶇瓑锛屽繀鐒舵槸鍦板浘鐢熸垚鍣?/ 涓婁紶鏁版嵁鍙戠敓鏁版嵁鐮村潖锛?
    // 用 LOG_I 高亮告警，便于一眼定位（不受 debug_stats 屏蔽）。
    if (box_count != target_count) {
        LOG_I("[SOLVER][INVARIANT] box/target count mismatch: %d/%d\n",
                   box_count, target_count);
    }
    // min() 浣滀负瀹夊叏杈圭晫淇濈暀锛氫笉鍙橀噺涓嬬瓑浠蜂簬 box_count/target_count锛?
    // 用 min() 作为安全边界保留：即便不变量被破坏也避免越界访问 target_chars[] / box_chars[]。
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

// 炸弹爆炸统一入口。所有执行、候选模拟和 decision delta 都从这里
// 取得实际可移除内墙，BOMB_BLAST_RADIUS 是唯一半径来源。
void SemanticSolver::collect_blast_tiles(point centre,
                                         SimpleVector<point>* tiles,
                                         bool skip_player,
                                         bool skip_boxes) const {
    if (!tiles) return;
    for (int dr = -BOMB_BLAST_RADIUS; dr <= BOMB_BLAST_RADIUS; ++dr) {
        for (int dc = -BOMB_BLAST_RADIUS; dc <= BOMB_BLAST_RADIUS; ++dc) {
            int r = centre.x + dr;
            int c = centre.y + dc;
            // 越界
            if (r < 0 || r >= rows || c < 0 || c >= cols) continue;
            // 外圈边界墙不能炸
            if (r == 0 || r == rows - 1 || c == 0 || c == cols - 1) continue;
            // 玩家站立位置不能炸
            if (skip_player && player.x == r && player.y == c) continue;
            // 活动 box 占的格不能炸（评估/执行通用约定）
            if (skip_boxes) {
                bool occ = false;
                for (int b = 0; b < box_count; ++b) {
                    if (boxes[b].active && boxes[b].pos.x == r && boxes[b].pos.y == c) {
                        occ = true; break;
                    }
                }
                if (occ) continue;
            }
            // 爆炸只改变墙；普通地面/TNT/目标等非墙状态保持不变。
            if (grid[r][c] == '#') {
                tiles->push_back(point(r, c));
            }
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

// 2026-06-18 [bomb-restore-fix] 修复 3×3 模式 "墙体莫名出现" bug.
// 旧 collect_blast_tiles 返回的 tiles 含非墙格 (空地/box/bomb), restore 循环
// grid[removed[k]]='#' 会把这些非墙格设回墙. 本函数: 收集候选 → 过滤出"原本是墙"
// → apply_blast_to_grid 翻墙 → 返回实际被炸的墙列表 (供调用方 restore 用).
SimpleVector<point> SemanticSolver::simulate_blast_inplace(point centre) {
    SimpleVector<point> walls;
    collect_blast_tiles(centre, &walls, /*skip_player=*/true, /*skip_boxes=*/true);
    apply_blast_to_grid(grid, rows, cols, walls);
    invalidate_planning_caches_after_state_change();
    return walls;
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

    // Phase2 之前或遗留路径的兜底，此时 real_id 尚未填充。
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
            if (!(boxes[i].pos == p)) {
                boxes[i].pos = p;
                invalidate_planning_caches_after_state_change();
            }
            return;
        }
    }
}

// --- 基于 mapping 索引的访问器，用于重复 ID 的安全区分 ---
// occurrence = 在 mapping 表中，与当前条目 .box 字符相同的前序条目数。
// 这样例如 3 个 'A' 箱子可以按 occurrence 0/1/2 区分。

int SemanticSolver::get_box_index_by_map_idx(int map_idx) const {
    if (map_idx < 0 || map_idx >= mapping_count) return -1;
    char id = mapping[map_idx].box;
    int occurrence = 0;
    for (int i = 0; i < map_idx; ++i) {
        if (mapping[i].box == id) ++occurrence;
    }
    // 统计全部 box（含已停用的）以保证 mapping 索引 ↔ 数组索引的稳定，
    // 即使部分 box 停用后仍然成立。是否 active 由调用方再判断。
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
    if (bi >= 0 && bi < box_count && boxes[bi].active && !(boxes[bi].pos == p)) {
        boxes[bi].pos = p;
        invalidate_planning_caches_after_state_change();
    }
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
    invalidate_planning_caches_after_state_change();
    return true;
}

int SemanticSolver::get_map_idx_for_box_index(int box_idx) const {
    if (box_idx < 0 || box_idx >= box_count) return -1;
    if (!boxes[box_idx].active) return -1;
    char id = boxes[box_idx].id;
    // 统计所有相同 id 的先前箱子（不只是 active），以保证 mapping-index 稳定，
    // 与 get_box_index_by_map_idx 保持一致。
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
    // 头指针前进（环形缓冲区）
    log_head = (log_head + 1) % LOG_HISTORY;
    
    // 格式化消息
    va_list args;
    va_start(args, fmt);
    rt_vsnprintf(log_buffer[log_head], LOG_WIDTH, fmt, args);
    va_end(args);
    
    // 保险起见，确保以 \0 结尾
    log_buffer[log_head][LOG_WIDTH-1] = '\0';
    
    // 若末尾有换行符则去掉（让日志列显示更整洁）
    int len = strlen(log_buffer[log_head]);
    if (len > 0 && log_buffer[log_head][len-1] == '\n') {
        log_buffer[log_head][len-1] = '\0';
    }
}

void SemanticSolver::draw_grid_lcd() const {
    // 屏幕尺寸（IPS200 竖屏）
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

    // 清屏（理论上只清背景即可，但简单全清更稳妥）
    // ips200_clear(); // 已移除，避免闪烁。地图区域反正会被覆盖。

    for(int r=0; r<rows; ++r) {
        for(int c=0; c<cols; ++c) {
            uint16_t color = COL_BLACK;
            char show_ch = 0;
            point p(r, c);
            
            if (grid[r][c] == '#') {
                color = COL_GRAY;
            } else if (player == p) {
                color = COL_CYAN;
                // show_ch = '@'; // 按用户要求移除（玩家只用字母/数字表示箱子/靶子）
            } else {
                bool drawn = false;
                // 箱子
                for(int i=0; i<box_count; ++i) {
                    if (boxes[i].active && boxes[i].pos == p) {
                        color = COL_YELLOW;
                        if (boxes[i].verified) show_ch = boxes[i].real_id;
                        else if (boxes[i].show_id) show_ch = boxes[i].id;
                        drawn = true; break;
                    }
                }
                if (!drawn) { // 炸弹
                    for(int i=0; i<bomb_count; ++i) {
                        if (bombs[i] == p) {
                            color = COL_RED;
                            show_ch = '*';
                            drawn = true; break;
                        }
                    }
                }
                if (!drawn) { // 靶子
                    for(int i=0; i<target_count; ++i) {
                        if (targets[i].pos == p) {
                             // 只有该位置没有 active 箱子时才画靶子（已在上层判断过）
                             // 再检查是否有非 active 箱子（已完成），若有则视为地板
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
                
                // 根据 tile_size 选字体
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
                    // 字符居中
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
    
    // 恢复默认颜色（白字黑底），避免影响其他界面
    ips200_set_color(COL_WHITE, COL_BLACK);
}

void SemanticSolver::print_grid() const {
    // [DIAG-MUTE] 网格字符输出永久屏蔽：原 LCD 子线程刷屏与 main 线程 ipsPhone_show
    // 并发访问同一 SPI 总线，无互斥保护会触发 HardFault。屏幕显示由 main 线程
    // ipsPhone_show 统一承担，本函数保留为空 stub 以维持调用点接口稳定。
    return;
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
        
        point neighbors[4];
        int neighbors_count;
        get_neighbors(curr, neighbors, neighbors_count);
        for(int i=0; i<neighbors_count; ++i) {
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

// A* 节点包装，供手写最小堆使用
struct AStarNode {
    point p;
    int g;
    int f;
    point parent;
};

SimpleVector<point> SemanticSolver::astar_path_through_walls(point start, point end) {
    // 寻找空旷路径，主要目的是识别障碍墙
    // 忽略其他格子的阻挡（视为可推动障碍，代价较高但非无限）
    // 墙炸视为可穿越障碍，代价高
    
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
        in_open_list[current.p.x][current.p.y] = false; // 虽然已不在 open_list 中，但 g_score 仍记录
        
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
            
            // 璁＄畻浠ｄ环
            int step_cost = 10;
            
            // 墙炸代价高
            if (is_wall(next.x, next.y)) step_cost += 1000;
            
            // 其他格子代价中等（假设可以推开）
            bool is_box = false;
            for(int k=0; k<box_count; ++k) {
                if (boxes[k].active && boxes[k].pos == next && next != end) {
                    is_box = true; break;
                }
            }
            if (is_box) step_cost += 500;
            
            // 炸弹视为普通物体，若它是目标或其他炸弹则同样计入
            bool is_bomb_obs = false;
            for(int k=0; k<bomb_count; ++k) {
                if (bombs[k] == next) { is_bomb_obs = true; break; }
            }
            if (is_bomb_obs) step_cost += 500;
            
            int tentative_g = current.g + step_cost;
            
            if (tentative_g < g_score[next.x][next.y]) {
                parent_map[next.x][next.y] = current.p;
                g_score[next.x][next.y] = tentative_g;
                
                // 这里做了一点简化：总是加入新节点，依 g_score 过滤旧的劣质路径；
                // 严格按教科书做法可避免 open_list 臃肿，但我们总是取最小 f，重复项自然被淘汰。
                // 不过若 g 更新后 f 变小，需要重新排序；这里简化处理：总是加入。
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
    // 妯℃嫙鐐稿脊鍦?bomb_target_pos 鐖嗙偢鍚庣殑鏀剁泭
    // 1. 绉婚櫎 3x3 鑼冨洿鍐呯殑澧?
    // 2. 计算 box_pos 到 box_target 的新路径代价
    // 3. 收益 = 旧代价 - 新代价
    
    int old_cost = get_path_cost(box_pos, box_target);
    if (old_cost >= 999999) old_cost = 20000; // 设为一个较大的有限值，表示不可达但不是无穷
    
    // 临时修改 grid
    // 2026-06-18 [bomb-restore-fix] 改走 simulate_blast_inplace (返回"实际被炸的墙"
    //   列表, restore 不会误设非墙格为墙). 旧 collect_blast_tiles 在 3×3 模式
    //   会把空地/box/bomb 也 push 进 removed, restore 时设回墙 = 墙体莫名出现.
    SimpleVector<point> removed = simulate_blast_inplace(bomb_target_pos);

    // 如果没有炸掉任何墙，收益为 0（除非是为了清除炸弹本身，但本函数中只计算路径收益）
    if (removed.size == 0) return 0;

    int new_cost = get_path_cost(box_pos, box_target);
    
    // 恢复 grid
    for(int i=0; i<removed.size; ++i) {
        grid[removed[i].x][removed[i].y] = '#';
    }
    
    int benefit = old_cost - new_cost;
    // 加上炸掉墙本身的固定收益（鼓励炸墙）
    benefit += removed.size * BOMB_BENEFIT_PER_WALL;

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
        
        point neighbors[4];
        int neighbors_count;
        get_neighbors(curr, neighbors, neighbors_count);
        for(int i=0; i<neighbors_count; ++i) {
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

// 2026-06-14 [chain-bomb-unlock-v2] 物理正确的链式炸评估:
// 迭代模拟"依次炸多个 wall"看 box 是否变得可解.
// 每次模拟: 临时改 grid (apply_blast_to_grid 模拟墙变空地)
//         + 临时从 bombs[] 移除 1 颗 bomb (模拟 bomb 撞墙消失)
//         + 用 count_pushable_moves_for_box 评估 box 邻域
// 退出: box count_pushable_moves > 0, 返回 wall 序列
// 注意: 不算 player 可达性 (宽松判定), 物理可达性由 execute_bomb_task 内部
//        solve_subtask (A* 推 bomb) 验证.
// map_2 box C 真实解 = 2 颗 bomb 链式炸 (7,12) + (9,12):
//   step1: bomb 2 推 (7,10)->(7,11)->(7,12) 撞墙炸 (7,12) [solve_subtask 算路径]
//   step2: bomb 3 推 (8,12)->(9,12) 撞墙炸 (9,12) [(7,12) 现在空 player 可站]
//   step3: (8,12) 和 (9,12) 空 -> box C 推右解锁.
struct ChainUnlockResult {
    bool solvable;
    int bomb_count;
    point walls[3];  // 最多 3 颗 bomb (map_2 box C 用 2 颗, 余量 1)
};

// 2026-06-15 [chain-bomb-unlock-v3.5] essential bomb 概念
//   essential = "某些 bomb 是某 box 死锁墙唯一能撞的来源, 不应消耗给 chain (除非是 box 自己死锁墙)"
//   compute_essential_bombs(exclude_box_idx): 对每个 active box (排除 exclude_box_idx),
//     跑链式 chain 评估, 找 box 死锁墙撞源, 唯一撞源 -> essential.
//   map_2 验证: box A 死锁墙 (5,2) 0-based 1-based (6,3) 唯一撞源 bomb 0 (7,2) 0-based
//     (距离 2 步最短, bomb 1 距 10 步, bomb 2 距 7 步, 绕路可达但 eval_chain 算的是
//     eval_subtask 物理正确, 只有 bomb 0 实际能 2 步推 (5,2) 0-based), 所以 bomb 0 essential.
//   实际: 算 essential 时用本 solver 自己的 solve_subtask_by_pos 严格物理 A*.
//   排除 exclude_box_idx: box 自己跑 chain 时, 自己的死锁墙撞源不算 essential
//     (box 自己需要 essential bomb 撞自己死锁墙, 不能跳过).
uint32_t SemanticSolver::compute_essential_bombs(int exclude_box_idx) {
    if (bomb_count == 0) return 0;
    uint32_t essential_mask = 0;
    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active) continue;
        if (b == exclude_box_idx) continue;  // 排除自己
        int chain_count = 0;
        point chain_walls[3] = {point(-1, -1), point(-1, -1), point(-1, -1)};
        // 不传 essential (essential=0, 全 bomb 可用), 避免循环依赖
        eval_chain_for_box(b, grid, rows, cols, 0, &chain_count, chain_walls);
        // 收集 chain 评估找到的 "必须撞的 wall", 对每个 wall 算哪颗 bomb 能撞
        for (int i = 0; i < chain_count; ++i) {
            point wall = chain_walls[i];
            if (wall.x < 0 || !is_wall(wall.x, wall.y)) continue;
            // 找能撞这个 wall 的 bomb 数量
            int reach_count = 0;
            int last_reach_bomb = -1;
            for (int bb = 0; bb < bomb_count; ++bb) {
                SubtaskResult br = solve_subtask_by_pos(bombs[bb], wall);
                if (br.success) { reach_count++; last_reach_bomb = bb; }
            }
            // 唯一撞源 -> 该 bomb essential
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
                                        int* out_bomb_count, point* out_walls) {
    *out_bomb_count = 0;
    for (int i = 0; i < 3; ++i) out_walls[i] = point(-1, -1);

    if (box_idx < 0 || box_idx >= box_count) return;
    if (bomb_count == 0) return;

    point box_pos = boxes[box_idx].pos;
    if (box_pos.x < 0) return;

    // 收集 box 邻 1-5 步的 inner_wall 候选
    // 2026-06-14 [chain-bomb-unlock-v2.1] 邻 5 步覆盖 box A 死锁 wall (5,2) 距离 4 + 余量
    SimpleVector<point> wall_cands;
    bool seen[32][32] = {};
    int dr4[] = {-1, 1, 0, 0};
    int dc4[] = {0, 0, -1, 1};
    point neighbors[64];  // 邻 N 步 (上限 ~12+16+20+24+28 = 100)
    int nn = 0;
    // box 4 邻
    for (int k = 0; k < 4; ++k) {
        point n(box_pos.x + dr4[k], box_pos.y + dc4[k]);
        if (n.x >= 0 && n.x < rows && n.y >= 0 && n.y < cols) {
            if (!seen[n.x][n.y]) { seen[n.x][n.y] = true; neighbors[nn++] = n; }
        }
    }
    // BFS 扩到 5 步
    int nn_prev = 0;
    for (int step = 1; step <= 5; ++step) {
        int nn_curr = nn;
        for (int i = nn_prev; i < nn_curr; ++i) {
            for (int k = 0; k < 4; ++k) {
                point nn_p(neighbors[i].x + dr4[k], neighbors[i].y + dc4[k]);
                if (nn_p.x >= 0 && nn_p.x < rows && nn_p.y >= 0 && nn_p.y < cols) {
                    if (!seen[nn_p.x][nn_p.y]) { seen[nn_p.x][nn_p.y] = true; neighbors[nn++] = nn_p; }
                }
            }
        }
        nn_prev = nn_curr;
    }
    // 收集所有邻 1-5 步的 inner_wall
    for (int i = 0; i < nn; ++i) {
        point p = neighbors[i];
        if (p.x == 0 || p.x == rows - 1 || p.y == 0 || p.y == cols - 1) continue;
        if (is_wall(p.x, p.y)) wall_cands.push_back(p);
    }

    // 2026-06-16 [chain-bomb-opt-B] 扩展 wall 候选集 (两新来源)
    //   动机: map_3 (6,10) 不在任何 box 5步 BFS 邻域 (player passage wall),
    //         (1,10) 不在任何 stuck box 邻域 (远距离 path wall). 旧 wall_cands 漏掉它们.
    //   来源 1: 每颗 bomb 的 3 步邻域墙 (捕获 player passage wall, 如 (6,10) 是 bomb (6,11) 1 步邻域)
    //   来源 2: 每个 active target 的 box→target A* 穿墙路径墙 (捕获远距离 path wall, 如 (1,10))
    //   去重: 复用 seen[][], wall 收集排除外圈边界 (跟 box BFS 来源一致).
    //   零退化: 旧候选全保留, 新增只是补充; wall_cands 增长 ~5-10 → ~15-25.
    //   复杂度: 来源1 ≤4 bomb × ~25 cell × is_wall ~0.1ms; 来源2 ≤3 target × 1 A* ~0.5ms.

    // [chain-bomb-opt-B] 来源 1: bomb 邻域 BFS 3 步墙
    const int BOMB_NEIGHBOR_RADIUS = 3;
    for (int b = 0; b < bomb_count; ++b) {
        point bp = bombs[b];
        for (int r = bp.x - BOMB_NEIGHBOR_RADIUS; r <= bp.x + BOMB_NEIGHBOR_RADIUS; ++r) {
            for (int c = bp.y - BOMB_NEIGHBOR_RADIUS; c <= bp.y + BOMB_NEIGHBOR_RADIUS; ++c) {
                if (r < 0 || r >= rows || c < 0 || c >= cols) continue;
                if (r == 0 || r == rows - 1 || c == 0 || c == cols - 1) continue;  // 排除外圈边界
                int md = abs(r - bp.x) + abs(c - bp.y);
                if (md > BOMB_NEIGHBOR_RADIUS) continue;  // 曼哈顿距离 ≤ 3
                if (seen[r][c]) continue;
                seen[r][c] = true;
                if (is_wall(r, c)) wall_cands.push_back(point(r, c));
            }
        }
    }

    // [chain-bomb-opt-B] 来源 2: box→active-target A* 穿墙路径墙
    //   "active target" = 未被 box 推到的 target (即 classic_target_occupied[t] == false).
    //   注意: TargetEntry 结构没有 active 字段, 这里用 classic_target_occupied 数组等价判断.
    //   方案文档里写的 targets[t].active 是伪字段, 编译错修复用此替换.
    for (int t = 0; t < target_count; ++t) {
        if (classic_target_occupied[t]) continue;
        point tgt_pos = targets[t].pos;
        SimpleVector<point> through_path = astar_path_through_walls(box_pos, tgt_pos);
        SimpleVector<point> path_walls = get_walls_in_path(through_path);
        for (int i = 0; i < path_walls.size; ++i) {
            point p = path_walls[i];
            if (p.x < 0 || p.x >= rows || p.y < 0 || p.y >= cols) continue;
            if (p.x == 0 || p.x == rows - 1 || p.y == 0 || p.y == cols - 1) continue;
            if (seen[p.x][p.y]) continue;
            seen[p.x][p.y] = true;
            if (is_wall(p.x, p.y)) wall_cands.push_back(p);
        }
    }

    if (wall_cands.size == 0) return;

    // 保存 grid 当前状态
    char** grid_save = (char**)solver_malloc(sizeof(char*) * rows);
    for (int r = 0; r < rows; ++r) {
        grid_save[r] = (char*)solver_malloc(sizeof(char) * cols);
        for (int c = 0; c < cols; ++c) grid_save[r][c] = grid[r][c];
    }
    // 保存 bombs[] 状态
    point bombs_save[16];
    int bomb_count_save = bomb_count;
    for (int b = 0; b < bomb_count; ++b) bombs_save[b] = bombs[b];

    // depth=1: 单颗 bomb 评估
    // 对每个 wall 候选, 模拟"炸这个 wall (改 grid + 移除最近 1 颗 bomb)"
    // 之后跑 count_pushable_moves_for_box 看 box 邻域
    // 找最少 bomb 数解 (depth 1 优先, 不行再 depth 2, 再 depth 3)
    int best_depth = 0;  // 0 = 未找到
    point best_walls[3];

    auto try_walls = [&](int depth, const point* walls_list) -> bool {
        // 模拟炸 depth 颗 bomb
        // 保存 wall 改之前 char, restore 时还原
        char wall_orig[3];
        point wall_used[3];
        int wall_used_n = 0;
        // 保存被移除 bomb 的位置 (restore 时改回 grid '*')
        point removed_bombs[3];
        for (int d = 0; d < depth; ++d) {
            point wall = walls_list[d];
            if (wall.x < 0) continue;
            // 改 grid
            if (wall.x > 0 && wall.x < rows - 1 && wall.y > 0 && wall.y < cols - 1) {
                if (grid[wall.x][wall.y] == '#') {
                    wall_orig[wall_used_n] = '#';
                    wall_used[wall_used_n] = wall;
                    wall_used_n++;
                    grid[wall.x][wall.y] = '-';
                }
            }
            // 移除 1 颗 bomb (找距离 wall 最近的 bomb)
            int nearest = -1;
            int nearest_dist = 999;
            for (int b = 0; b < bomb_count; ++b) {
                int d2 = abs(bombs[b].x - wall.x) + abs(bombs[b].y - wall.y);
                if (d2 < nearest_dist) { nearest_dist = d2; nearest = b; }
            }
            if (nearest >= 0) {
                // 记录被移除 bomb 位置, restore 时 grid 该位置改回 '*' (如果当前是 '-')
                removed_bombs[d] = bombs[nearest];
                // 改 grid 该位置从 '*' (bomb 字符) -> '-' (模拟 bomb 消失)
                if (grid[bombs[nearest].x][bombs[nearest].y] == '*') {
                    grid[bombs[nearest].x][bombs[nearest].y] = '-';
                }
                // 从 bombs[] 移除 (swap with last)
                if (nearest < bomb_count - 1) {
                    bombs[nearest] = bombs[bomb_count - 1];
                }
                bomb_count--;
            }
        }
        // 评估 box 可解 (统一用 solve_subtask A* 物理正确)
        // 2026-06-15 [chain-bomb-unlock-v3] depth>=2 也改用 solve_subtask 物理验证,
        //   消除 v2.1 "depth>=2 乐观 count_pushable 错选" 隐患.
        //   计算量可控: wall_cands 限 ≤3 (line 2757), C(3,2)*2 = 6 组合,
        //   每组 1 次 solve_subtask (~几千 iters), 总 ~30K 步, 与 depth=1 同量级.
        //   v2.1 担心的 "20*19=380 次" 是 wall_cands 未限制的假设;
        //   实际 wall_cands BFS 邻 5 步但 depth=2 前已 clamp 到 ≤3, 不会爆炸.
        SubtaskResult st_res = solve_subtask(boxes[box_idx].id, -1);
        int pushable = st_res.success ? 1 : 0;
        // 还原 grid 上的 wall
        for (int i = 0; i < wall_used_n; ++i) {
            grid[wall_used[i].x][wall_used[i].y] = wall_orig[i];
        }
        // restore grid removed bomb 位置
        for (int d = 0; d < depth; ++d) {
            if (removed_bombs[d].x >= 0 && grid[removed_bombs[d].x][removed_bombs[d].y] == '-') {
                grid[removed_bombs[d].x][removed_bombs[d].y] = '*';
            }
        }
        bomb_count = bomb_count_save;
        for (int b = 0; b < bomb_count; ++b) bombs[b] = bombs_save[b];
        return pushable > 0;
    };

    // 2026-06-15 [chain-bomb-unlock-v3.4] 物理可达性早退 (depth=1 + depth=2 共享)
    //   v3 之前 depth=1 贪心接受 try_walls(1, ws) 为 true 的 wall, 没检查 bomb 物理可达.
    //   后果: map_2 box C eval_chain 选 wall0=(9,11) 0-based (chain=1, 物理推不到,
    //   bomb 3 (8,12) 被 box C 阻, bomb 1 距 11 步, bomb 2 距 3 步但被 box C 阻),
    //   execute_bomb_task 报 Subtask OK(bomb) 但实际 box C 仍死锁, 主循环反复 chain 死循环.
    //   修: depth=1 / depth=2 评估 wall 前先调 bomb_can_reach_wall 物理可达性检查.
    //   depth=2 排序也用同一个 lambda (跟 v3.3 同款, 但移到外层共享).
    //
    // 2026-06-15 [chain-bomb-unlock-v3.5] essential_bomb_mask：关键 bomb 掩码，
    //   v3.4 引入新副作用 — chain 评估贪心消耗 box A 死锁唯一需要的 bomb 0.
    //   后果: box C chain wall0=(6,11) 0-based execute_bomb_task 选 bomb 0 撞 (距 10 步绕路),
    //   bomb 0 消耗后 box A 死锁墙 (5,2) 0-based 1-based (6,3) 无 bomb 可撞, box A 死锁到比赛结束.
    //   修: essential_bomb_mask bitmask 标识 "哪些 bomb 是某些 box 死锁墙唯一能撞的来源".
    //         bomb_can_reach_wall 只考虑 non-essential bomb (essential 留给 box 死锁墙).
    //         chain 评估 box C 选 wall0 时, 跳过那些只能由 essential bomb 撞的 wall.
    //         配合 execute_bomb_task 选 bomb 时 essential 排最后 (在 v3.5.4 实现).
    //   对 map_2: essential = bomb 0 (box A 死锁墙 (5,2) 0-based 唯一撞源).
    //             box C chain wall0 候选 (6,11)/(7,12)/(9,12) 0-based bomb 0/1/2 都能撞,
    //             bomb 0 essential 跳过, 只用 bomb 1/2. box A chain 后续用 bomb 0 解 (5,2) 0-based.
    auto bomb_can_reach_wall = [&](point wall_target, uint32_t skip_mask) -> bool {
        if (!is_wall(wall_target.x, wall_target.y)) return false;
        for (int b = 0; b < bomb_count; ++b) {
            if (skip_mask & (1u << b)) continue;  // v3.5 跳过 essential bomb
            SubtaskResult br = solve_subtask_by_pos(bombs[b], wall_target);
            if (br.success) return true;
        }
        return false;
    };

    // 2026-06-16 [chain-bomb-opt-C/D] sequential 评估辅助 lambda (全量快照版)
    //   动机: 旧 depth=2 用 try_walls(2,[w1,w2]) "同时炸两面, 初始 state 检查可达",
    //         不支持"先炸 w1 后 w2 才 reachable"的链式依赖 (见 §3). depth=3 同理.
    //   方案: 每层 blast 前全量快照 grid+bombs, blast 改 grid+移除 bomb,
    //         bomb_can_reach_wall 在 post-blast state 检查可达 (链式解锁关键).
    //         独立快照结构 ChainSnap, 跟 try_walls 的局部 save/restore 互不干扰.
    //   零退化: sequential check 包含 simultaneous 的所有成功路径 (第一步不改变 w2 可达性).
    //   复杂度: 由 MAX_SEQ_COMBOS 截断; 典型可达性过滤后 < 30 组合.
    struct ChainSnap {
        char g[32][32];
        point b[16];
        int n;
        point p;  // player position (post-blast 追踪)
    };
    auto seq_snapshot_save = [&](ChainSnap& s) {
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                s.g[r][c] = grid[r][c];
        for (int bb = 0; bb < bomb_count; ++bb) s.b[bb] = bombs[bb];
        s.n = bomb_count;
        s.p = player;  // save player
    };
    auto seq_snapshot_restore = [&](const ChainSnap& s) {
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                grid[r][c] = s.g[r][c];
        for (int bb = 0; bb < s.n; ++bb) bombs[bb] = s.b[bb];
        bomb_count = s.n;
        player = s.p;  // restore player
    };
    // seq_apply_blast_inplace: 模拟炸 wall (BOMB_BLAST_RADIUS 半径 + 移除最近 1 颗 bomb)
    //   消耗语义跟 try_walls / execute_bomb_task 一致.
    //   炸后 player 近似更新为被消耗 bomb 的原位置 (推 bomb 后 player 站在 bomb 原位).
    //   虽然 exact push_from 位置需要 solve_subtask_by_pos, 但 bomb 原位是合理近似 —
    //   bomb_can_reach_wall 用 player 位置找推路径, grid 已被修改 (wall 炸开),
    //   player 在 bomb 附近就能穿过新通道.
    auto seq_apply_blast_inplace = [&](point wall) {
        simulate_blast_inplace(wall);
        if (bomb_count > 0) {
            int nearest = -1, nearest_dist = 999;
            for (int bb = 0; bb < bomb_count; ++bb) {
                int d2 = abs(bombs[bb].x - wall.x) + abs(bombs[bb].y - wall.y);
                if (d2 < nearest_dist) { nearest_dist = d2; nearest = bb; }
            }
            if (nearest >= 0) {
                point bomb_pos = bombs[nearest];  // 记下 bomb 原位, player 推完后站在这里
                if (grid[bombs[nearest].x][bombs[nearest].y] == '*')
                    grid[bombs[nearest].x][bombs[nearest].y] = '-';
                if (nearest < bomb_count - 1)
                    bombs[nearest] = bombs[bomb_count - 1];
                bomb_count--;
                player = bomb_pos;  // player 近似: 推 bomb 后站在 bomb 原位
            }
        }
    };
    // seq_box_solvable: 当前 (post-blast) grid/bombs 状态下 box_idx 是否可解
    //   跟 try_walls 内部判定一致 (solve_subtask A* 物理验证).
    auto seq_box_solvable = [&]() -> bool {
        SubtaskResult st_res = solve_subtask(boxes[box_idx].id, -1);
        return st_res.success;
    };

    // depth=1：单颗 bomb 评估
    for (int w = 0; w < wall_cands.size; ++w) {
        if (!bomb_can_reach_wall(wall_cands[w], essential_bomb_mask)) continue;  // v3.4 物理可达性早退 + v3.5 essential 跳过
        point ws[1] = { wall_cands[w] };
        if (try_walls(1, ws)) {
            best_depth = 1;
            best_walls[0] = wall_cands[w];
            break;
        }
    }

    // depth=2 (if depth=1 未找到)
    // 2026-06-14 [chain-bomb-unlock-v2.1] wall_cands 限 ≤ 3 = C(3,2)*2=6 组合
    // 2026-06-15 [chain-bomb-unlock-v3] depth=2 也用 solve_subtask 物理正确
    // 2026-06-15 [chain-bomb-unlock-v3.4] depth=2 评估 wall 前也调 bomb_can_reach_wall
    //   共享 lambda (上方定义), 跟 depth=1 同款早退
    // 2026-06-16 [chain-bomb-opt-C] depth=2 改 sequential 评估 + d2_max 解限
    //   旧: try_walls(2,[w1,w2]) "同时炸两面, 初始 state 双检查可达", 不支持链式依赖.
    //   新: 外层 w1 初始可达 → 快照 → blast w1; 内层 w2 在 post-w1 state 检查可达 →
    //       快照 → blast w2 → 检查 box 可解. 支持"先炸 w1 后 w2 才 reachable".
    //   d2_max = wall_cands.size (解限), 靠 bomb_can_reach_wall 自然过滤 + MAX_SEQ_COMBOS_D2 防爆炸.
    //   零退化: sequential 包含 simultaneous 所有成功路径 (第一步不改变 w2 可达性).
    if (best_depth == 0) {
        const int MAX_SEQ_COMBOS_D2 = 200;  // 结构性组合上限 (非调参数)
        int combo_count = 0;
        bool found_d2 = false;
        for (int w1 = 0; w1 < wall_cands.size && !found_d2 && combo_count < MAX_SEQ_COMBOS_D2; ++w1) {
            if (!bomb_can_reach_wall(wall_cands[w1], essential_bomb_mask)) continue;  // 初始 state 可达性早退
            ChainSnap snap1;
            seq_snapshot_save(snap1);
            seq_apply_blast_inplace(wall_cands[w1]);
            for (int w2 = 0; w2 < wall_cands.size && !found_d2; ++w2) {
                if (w1 == w2) continue;
                // [chain-bomb-opt-C] 关键: w2 在 post-w1 state 检查可达 (支持链式解锁)
                if (!bomb_can_reach_wall(wall_cands[w2], essential_bomb_mask)) continue;
                if (combo_count >= MAX_SEQ_COMBOS_D2) break;
                combo_count++;
                ChainSnap snap2;
                seq_snapshot_save(snap2);
                seq_apply_blast_inplace(wall_cands[w2]);
                if (seq_box_solvable()) {
                    best_depth = 2;
                    best_walls[0] = wall_cands[w1];
                    best_walls[1] = wall_cands[w2];
                    found_d2 = true;
                }
                seq_snapshot_restore(snap2);  // 还原到 post-w1, 试下一个 w2 (或 found 时还原后退出)
            }
            seq_snapshot_restore(snap1);  // 还原到初始, 试下一个 w1 (或 found 时还原后退出)
        }
    }

    // 2026-06-16 [chain-bomb-opt-D] depth=3 sequential 评估 (仅在 depth=1/2 全 fail 后)
    //   动机: map_3 box C 需 (6,10)+(4,2)+(1,10) 三面 critical wall → depth=3.
    //         旧代码此处直接 return false → map_3 永久 ABORT.
    //   方案 §4: 三层 sequential, 每层快照+blast, 下层在 post-blast state 检查可达.
    //   截断策略 (控制 worst case): wall_cands.size ≤ D3_WALL_CAP(8) 且 bomb_count >= 3 才启用.
    //   复杂度: 最差 d3_max=8 → 8×7×6=336 组合, 但截断 + 可达性过滤后典型 ~60 组合 ~15ms;
    //           大多数地图不触发 (depth=1/2 已解) → ~0ms.
    //   零退化: depth=3 只在 depth≤2 全失败后执行. 旧算法此处 ABORT, 新算法尝试 → 可能找到解或继续 ABORT.
    if (best_depth == 0) {
        const int D3_WALL_CAP = 8;          // 结构性截断上限 (非调参数)
        const int MAX_SEQ_COMBOS_D3 = 300;  // 结构性组合上限 (非调参数)
        if (wall_cands.size <= D3_WALL_CAP && bomb_count >= 3) {
            int combo_count = 0;
            bool found_d3 = false;
            for (int w1 = 0; w1 < wall_cands.size && !found_d3 && combo_count < MAX_SEQ_COMBOS_D3; ++w1) {
                if (!bomb_can_reach_wall(wall_cands[w1], essential_bomb_mask)) continue;  // 初始 state 可达
                ChainSnap snap1;
                seq_snapshot_save(snap1);
                seq_apply_blast_inplace(wall_cands[w1]);
                for (int w2 = 0; w2 < wall_cands.size && !found_d3; ++w2) {
                    if (w1 == w2) continue;
                    if (!bomb_can_reach_wall(wall_cands[w2], essential_bomb_mask)) continue;  // post-w1 可达
                    ChainSnap snap2;
                    seq_snapshot_save(snap2);
                    seq_apply_blast_inplace(wall_cands[w2]);
                    for (int w3 = 0; w3 < wall_cands.size && !found_d3; ++w3) {
                        if (w1 == w3 || w2 == w3) continue;
                        if (!bomb_can_reach_wall(wall_cands[w3], essential_bomb_mask)) continue;  // post-w2 可达
                        combo_count++;
                        ChainSnap snap3;
                        seq_snapshot_save(snap3);
                        seq_apply_blast_inplace(wall_cands[w3]);
                        if (seq_box_solvable()) {
                            best_depth = 3;
                            best_walls[0] = wall_cands[w1];
                            best_walls[1] = wall_cands[w2];
                            best_walls[2] = wall_cands[w3];
                            found_d3 = true;
                        }
                        seq_snapshot_restore(snap3);  // 还原到 post-w2, 试下一个 w3
                    }
                    seq_snapshot_restore(snap2);  // 还原到 post-w1, 试下一个 w2
                }
                seq_snapshot_restore(snap1);  // 还原到初始, 试下一个 w1
            }
        }
    }

    // restore grid (虽然 try_walls 已 restore, 但保险)
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) grid[r][c] = grid_save[r][c];
    }
    bomb_count = bomb_count_save;
    for (int b = 0; b < bomb_count; ++b) bombs[b] = bombs_save[b];

    // 2026-06-15 [chain-bomb-unlock-v3] wall 序列按物理依赖排序
    //   v2.1 best_walls 顺序由 BFS 邻域遍历决定 (dr4={-1,1,0,0}),
    //   不保证物理解锁依赖. map_2 box C 恰好 [(7,12),(9,12)] 对,
    //   换图可能错序 -> 第 1 颗推不到 -> STUCK.
    //   排序规则: 第 1 颗必须是"当前原始 grid 有 bomb 能物理推到"的 wall.
    //   depth=2 时试两种排列, 选 bomb 能推到第 1 颗的; 都推不到保持原序
    //   (execute_bomb_task 执行时会再验, 失败由主循环下轮重评估兜底).
    // 2026-06-15 [chain-bomb-unlock-v3.3] 加强: 两颗 wall 都没有 bomb 能
    //   物理推到时, 直接放弃 chain (best_depth=0), 避免 execute 白跑一轮.
    //   之前的"保持原序"会浪费一轮主循环去尝试注定失败的 execute_bomb_task.
    if (best_depth == 2) {
        // 2026-06-15 [chain-bomb-unlock-v3.4] bomb_can_reach_wall 已在函数顶部
        //   提为共享 lambda (depth=1 + depth=2 + 排序都用同一份), 这里直接引用
        // 2026-06-15 [chain-bomb-unlock-v3.5] 排序也传 essential_bomb_mask (跳过 essential)
        point wa = best_walls[0], wb = best_walls[1];
        bool a_first_ok = bomb_can_reach_wall(wa, essential_bomb_mask);
        bool b_first_ok = bomb_can_reach_wall(wb, essential_bomb_mask);
        // 若 a 推不到但 b 推得到, 交换 (b 先炸, a 后炸)
        if (!a_first_ok && b_first_ok) {
            best_walls[0] = wb;
            best_walls[1] = wa;
        }
        // v3.3: 若排序后 wall0 仍无 bomb 能推到, 放弃 chain
        //   (两颗都推不到 → execute 必失败 → 白跑一轮主循环)
        if (!bomb_can_reach_wall(best_walls[0], essential_bomb_mask)) {
            best_depth = 0;
        }
    }

    // 2026-06-16 [chain-bomb-opt-D-fix] depth=3 wall 排序
    //   seq 评估输出 best_walls 顺序 = (w1, w2, w3) 即 sequential loop 的外→内层.
    //   w1 在 initial state 通过了 bomb_can_reach_wall 早退 → 通常直接可执行.
    //   但若 wall_cands 某候选在 essential_mask 过滤后不可达 (e.g. bomb 被另 box 独占),
    //   需要和其他位置交换. 试 w1→w2→w3 三种候选作为 chain[0], 选第一个可达的.
    if (best_depth == 3) {
        point bw[3] = { best_walls[0], best_walls[1], best_walls[2] };
        // 找第一个 bomb_can_reach_wall 通过的 wall 作为 chain[0]
        int first_ok = -1;
        for (int i = 0; i < 3; ++i) {
            if (bomb_can_reach_wall(bw[i], essential_bomb_mask)) {
                first_ok = i; break;
            }
        }
        if (first_ok < 0) {
            // 三颗都推不到 → 放弃 chain
            best_depth = 0;
        } else if (first_ok != 0) {
            // 交换: 把 first_ok 位置的 wall 换到 [0]
            point tmp = bw[0];
            bw[0] = bw[first_ok];
            bw[first_ok] = tmp;
            best_walls[0] = bw[0];
            best_walls[1] = bw[1];
            best_walls[2] = bw[2];
        }
    }

    // 释放 grid_save
    for (int r = 0; r < rows; ++r) solver_free(grid_save[r]);
    solver_free(grid_save);

    if (best_depth > 0) {
        // 过滤: 输出 wall 必须是当前 grid 仍是 '#' (已被炸过的 wall 不再生成任务)
        // 2026-06-14 [chain-bomb-unlock-v2.1] 防"重 evaluate 时炸过的 wall 误入任务"
        int real_depth = 0;
        for (int i = 0; i < best_depth; ++i) {
            if (is_wall(best_walls[i].x, best_walls[i].y)) {
                out_walls[real_depth++] = best_walls[i];
            }
        }
        *out_bomb_count = real_depth;
    }
}

// 2026-06-15 [chain-bomb-unlock-v3] eval_chain_for_box 调用点:
//   1. evaluate_tasks (semantic Phase2, line ~2963) - 生成 chain TASK_BOMB
//   2. try_chain_bomb_unlock (下方独立函数) - classic/semantic 通用兜底
//   depth 统一用 solve_subtask A* 物理验证, wall 序列按 bomb 可达性排序.

// 2026-06-15 [chain-bomb-unlock-v3] try_chain_bomb_unlock —— mode-agnostic 链式兜底
//   mode-agnostic 兜底: 对单个 stuck box 找 chain wall 序列,
//   执行第 1 颗 bomb (execute_bomb_task), 成功返回 true (grid 已变).
//   主循环 continue 滚动重评估, 下轮 grid 变后 depth=1 即可解第 2 颗.
//   classic / semantic 两路通用. reason 仅用于日志.
bool SemanticSolver::try_chain_bomb_unlock(int box_idx, const char* reason) {
    if (box_idx < 0 || box_idx >= box_count) return false;
    if (!boxes[box_idx].active) return false;
    if (bomb_count == 0) return false;

    int chain_count = 0;
    point chain_walls[3] = {point(-1,-1), point(-1,-1), point(-1,-1)};
    // 2026-06-15 [chain-bomb-unlock-v3.5] 算 essential bomb 避免 chain 消耗
    //   box 死锁墙唯一能撞的 bomb. 算每个 box 死锁墙的撞源, 唯一撞源 essential.
    //   排除 box_idx 自己 (自己跑 chain 时, 自己的死锁墙撞源不算 essential,
    //   否则自己 chain 会跳过自己需要的 bomb).
    uint32_t essential_mask = compute_essential_bombs(box_idx);
    eval_chain_for_box(box_idx, grid, rows, cols, essential_mask, &chain_count, chain_walls);
    if (chain_count == 0) return false;

    // 执行第 1 颗 (chain_walls[0] 已按 bomb 可达性排序)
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

    if (!execute_bomb_task(wall0)) {
        solver_log("Chain bomb step 1 failed (execute_bomb_task): %s", last_action_status);
        return false;
    }
    // 成功: grid 已变 (wall0 炸空, bomb 消耗), 主循环 continue 下轮重评估
    return true;
}

// 2026-06-15 [chain-bomb-unlock-v3] classic wrapper —— classic 模式批量包装
//   对 all-inf box (对所有 target cost=INF) 批量调 try_chain_bomb_unlock.
//   只对真死锁 box 触发, map_3/4 无 all-inf 不受影响.
bool SemanticSolver::classic_try_chain_bomb_unblock(const int* box_indices, int nb,
                                                    const int* target_indices, int nt,
                                                    const char* reason) {
    if (bomb_count <= 0 || nb <= 0 || nt <= 0) return false;

    for (int b = 0; b < nb; ++b) {
        // 判 all-inf: 对所有 target cost=INF (复用 classic_compute_real_cost)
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
            return true;  // grid 已变, 主循环 continue 重建 cost 矩阵
        }
    }
    return false;
}

SimpleVector<SemanticSolver::Task> SemanticSolver::evaluate_tasks(const SimpleVector<int>& pending_tasks) {
    SimpleVector<Task> tasks;
    
    // 1. 收集候选墙（距任一 bomb 4 步以内）—— 逻辑来自 0215Project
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
    
    // 1. 为每个 pending box 生成 TASK_BOX 任务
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
             // 如果完全没有路径(被墙阻挡),阻塞值设为 999 (高墙阻)
             blocking_count = 999; 
        }

        int dist = heuristic(box_pos, target_pos);
        int prio = 10000 - (blocking_count * 1000) - dist;
        tasks.push_back({TaskType::TASK_BOX, id, m, target_pos, prio, 0, 0});
        
        // 2. 如果有 bomb,评估爆破任务
        if (bomb_count > 0) {
            // A. 基于路径的墙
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
                    
                    int bomb_prio = BOMB_TASK_BASE_PRIO + benefit - (min_bomb_dist * BOMB_TASK_DIST_PENALTY);
                    tasks.push_back({TaskType::TASK_BOMB, '*', -1, wall_pos, bomb_prio, min_bomb_dist, benefit});
                }
            }
            
            // B. 基于移动度的候选墙 (来自 0215Project)
            // 2026-06-14 [chain-bomb-unlock-v2.1] 用 solve_subtask 替代 count_pushable_moves:
            //   count_pushable 评估"1 步可推"不反映 A* 物理可达, 例: 推 1 步 OK 但
            //   player 走不到 push_from 物理阻 (e.g. (5,2) 炸后 A* 找得到路径但
            //   count_pushable 评估 before=after=gain=0 漏判). solve_subtask A* 完整物理
            if (candidate_walls.size > 0) {
                SubtaskResult st_before = solve_subtask(id, m);
                bool before_ok = st_before.success;

                for(int w=0; w<candidate_walls.size; ++w) {
                    point wp = candidate_walls[w];

                    // 已添加则跳过
                    bool already_added = false;
                    for(int t=0; t<tasks.size; ++t) {
                         if (tasks[t].type == TaskType::TASK_BOMB && tasks[t].target == wp) {
                             already_added = true; break;
                         }
                    }
                    if (already_added) continue;

                    // 模拟爆破
                    // 2026-06-18 [bomb-restore-fix] 改走 simulate_blast_inplace
                    //   (返回实际被炸的墙, restore 不会误设非墙格为墙)
                    SimpleVector<point> removed = simulate_blast_inplace(wp);

                    if (removed.size > 0) {
                        // 物理 A* 评估 (替代 count_pushable)
                        SubtaskResult st_after = solve_subtask(id, m);
                        bool after_ok = st_after.success;
                        // gain: 0 (炸前死锁) -> 1 (炸后解)
                        int gain = (after_ok && !before_ok) ? 1 : 0;
                        
                        // 收益: 解锁增益(死锁 0→1) × BOMB_BENEFIT_UNLOCK_MULT + 移除墙数 × BOMB_BENEFIT_PER_WALL
                        //   物理 A* 评估下, gain=1 表示"炸这个 wall 让 box 可解" (死锁 0->1)
                        int benefit = gain * BOMB_BENEFIT_UNLOCK_MULT + removed.size * BOMB_BENEFIT_PER_WALL;

                        if (benefit > 0) {
                             int min_dist = 999;
                             for(int b=0; b<bomb_count; ++b) {
                                 int d = heuristic(bombs[b], wp);
                                 if (d < min_dist) min_dist = d;
                             }

                             int bomb_prio = BOMB_TASK_BASE_PRIO + benefit - (min_dist * BOMB_TASK_DIST_PENALTY);
                             tasks.push_back({TaskType::TASK_BOMB, '*', -1, wp, bomb_prio, min_dist, benefit});

                             solver_log("[Plan] Bomb (%d,%d) A* %d->%d G:%d Ben:%d",
                                       wp.x, wp.y, before_ok, after_ok, gain, benefit);
                        }

                        // 恢复
                        for(int r=0; r<removed.size; ++r) {
                            grid[removed[r].x][removed[r].y] = '#';
                        }
                    }
                }
            }
        }
    }

    // 2026-06-15 [chain-bomb-unlock-v3] chain 评估已从 evaluate_tasks 移出,
    // 改由 Phase2 主循环兜底调 try_chain_bomb_unlock (独立函数, 物理正确执行).
    // 理由: evaluate_tasks 职责是"评估单步任务", chain 是"多步序列", 混在内部导致
    //       priority 排序复杂 + is_chain_bomb (prio>=5500) 跳过 unlocks check 脆弱.
    //       抽到兜底处更清晰, 且与 classic 路径对称 (classic_try_chain_bomb_unblock).

    // 按优先级降序排序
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
// 子任务求解器 (BFS/A*)
// -----------------------------------------------------------------------------

struct StateNode {
    int f, g, h;
    point b_pos; // 箱子位置
    point p_pos; // 玩家位置
    int8_t last_push_dir;
    int16_t push_turns;
#ifdef SUBTASK_G_ALIGN_SCORE
    int8_t push_segments;  // 已产生的独立 PUSH 段数 (g 对齐 score 时累加复合推罚用)
#endif
    // path 重构: 不再内嵌 SimpleVector<Action>(每次拷贝走深拷 + malloc/free,
    // 是搜索热点)。改为记录"父节点下标 + 本步动作段在 action_pool 中的切片",
    // 终点回溯重建完整 path。StateNode 由此变成纯 POD,open_list 拷贝退化为
    // memcpy 小结构。
    int parent;     // 父节点在 node_pool 中的下标, -1 表示根
    int seg_start;  // 本步新增动作在 action_pool 中的起始下标
    int seg_len;    // 本步新增动作数量

    // 用于 set 的哈希值
    // 小地图可把状态编码进 int?
    // 32x32 地图 -> x 占 5 位, y 占 5 位。
    // 箱子 (10 位) + 玩家 (10 位) = 20 位。int 可容纳。
    int hash() const {
        return (b_pos.x << 15) | (b_pos.y << 10) | (p_pos.x << 5) | p_pos.y;
    }
};

// open_list 条目: 内联排序键 (f / push_turns / h) + 节点下标。
// 把键内联可让 pop 的线性扫描顺序访问连续内存(cache 友好),
// 不必再 deref node_pool[idx] 取键(散列 gather,cache miss)。
struct OpenEntry {
    int f;
    int16_t push_turns;
    int16_t h;
    int node_idx; // 指向 node_pool
};

/* ── P2: solve_subtask_by_pos 三个核心池静态化 (2026-06-25) ──────────────────
 *   原入口 SimpleVector(1024)/(1024)/(4096) 每次调用 malloc + 92KB SDRAM
 *   memset; 每 level ~100 次调用 → ~9MB SDRAM memset, 是 OTHER 段最大头。
 *   改为 file-static AT_SDRAM_SECTION 数组 + size 计数器, 零 malloc/memset。
 *   solve_subtask_by_pos 不递归调用自身 (单线程 + 调用图无环), 与 reduce_scratch
 *   / box_bomb_obs_grid / player_obs_grid / subtask_seen_table 同一假设。
 *   cap 定义在 semantic_solver_port.h:SUBTASK_*_CAP。
 */
AT_SDRAM_SECTION(static StateNode g_subtask_node_pool[SUBTASK_NODE_POOL_CAP]);
AT_SDRAM_SECTION(static OpenEntry g_subtask_open_list[SUBTASK_OPEN_LIST_CAP]);
AT_SDRAM_SECTION(static Action    g_subtask_action_pool[SUBTASK_ACTION_POOL_CAP]);
static int g_subtask_node_pool_size = 0;
static int g_subtask_open_list_size = 0;
static int g_subtask_action_pool_size = 0;
static bool s_enable_subtask_direct_l_rewrite = false;
static bool s_compare_box_route_costs = true;
static bool s_use_vehicle_box_route_cost = false;

/* ── E1: EXPAND di-loop 内 p_path / reversed 静态化 (2026-06-26) ─────────────
 *   原 SimpleVector<point> p_path / reversed 每 di-iteration ctor + 至少 1
 *   malloc + 至少 1 free, 23K pop × ~2 dir × 2 容器 ≈ 94K SDRAM heap op/level。
 *   改为 file-static 双 buffer + size 计数器, 零 malloc/free。
 *   容量上界 = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS + 8 = 200,
 *   取 256 对齐 (与 cpp 内 reversed guard 和 reduce_scratch 同公式)。
 *   与 P2 三池同假设: solve_subtask_by_pos 不递归调用自身 (单线程 + 调用图无环);
 *   每 di-iteration 头部 size = 0 → 顺序写顺序读 [0,size), 无残值污染。
 *
 *   A9b (2026-06-26): 从 SDRAM_CACHE 迁 DTCM (1-cycle 直连), 1 KB 占用,
 *   通过消除 ~200K-1M 次 SDRAM cache miss / level 提升 REDUCE/EXPAND
 *   段访存吞吐。命门: DTCM/SDRAM 都是字节寻址 RAM, 移位后字节级等价。
 *   DTCM 当前充裕 (best_g 当前走 OCRAM, REKEY=0; +1KB 不会溢)。
 */
AT_DTCM_SECTION(static point g_subtask_p_path_buf[256]);
AT_DTCM_SECTION(static point g_subtask_reversed_buf[256]);
static int g_subtask_p_path_size = 0;
static int g_subtask_reversed_size = 0;

// 从 node_pool 中沿 parent 链回溯, 按 根->叶 顺序拼接各步动作段,
// 重建一条完整的 path。与旧实现"每个节点保存整条 path"等价:
// 旧 next.path = parent.path + 本步段, 这里展开为父链段的顺序拼接。
// P2: node_pool/action_pool 签名改为裸指针 (来自 file-static 池), 语义不变。
static SimpleVector<Action> reconstruct_path(const StateNode* node_pool,
                                             const Action* action_pool,
                                             int leaf_idx) {
    SimpleVector<int> chain; // 节点下标: 叶 -> 根
    int p = leaf_idx;
    while (p >= 0) {
        chain.push_back(p);
        p = node_pool[p].parent;
    }
    SimpleVector<Action> out;
    for (int ci = chain.size - 1; ci >= 0; --ci) { // 反向 => 根 -> 叶
        const StateNode& nd = node_pool[chain[ci]];
        for (int k = 0; k < nd.seg_len; ++k) {
            out.push_back(action_pool[nd.seg_start + k]);
        }
    }
    return out;
}

// BFS distance cache is shared by the normal and inactive-box retry routes.
static point   s_cached_goal_target = {-1, -1};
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
    SubtaskResult result = solve_subtask(box_id, map_idx, target_pos_override);
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        boxes[i].pos = saved_inactive_pos[i];
    }
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    return result;
}

SemanticSolver::SubtaskResult
SemanticSolver::solve_subtask_by_pos_with_inactive_retry(point start_pos,
                                                         point target_pos) {
    SubtaskResult result = solve_subtask_by_pos(start_pos, target_pos);
    if (result.success) return result;

    point saved_inactive_pos[MAX_BOXES];
    bool removed_inactive = false;
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        saved_inactive_pos[i] = boxes[i].pos;
        if (!boxes[i].active && boxes[i].pos.x >= 0 && boxes[i].pos.y >= 0) {
            boxes[i].pos = point(-1, -1);
            removed_inactive = true;
        }
    }
    if (!removed_inactive) return result;

#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    result = solve_subtask_by_pos(start_pos, target_pos);
    for (int i = 0; i < box_count && i < MAX_BOXES; ++i) {
        boxes[i].pos = saved_inactive_pos[i];
    }
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
    return result;
}
// BFS 距离表缓存 —— 按 target_pos 索引,纯墙(与 box 位置无关)
// classic_solve_greedy 在每轮开始时使缓存失效

/* ── 子任务 A* 分段计时 profiling (默认关闭, 见 .h 的 SOLVER_PROFILE_SEGMENTS) ──
 *   关闭时: 下面 PROF_* 全部展开为 ((void)0), 零指令零影响。
 *   开启时: 用 DWT->CYCCNT 累计各段周期。需要 CMSIS core_cm7.h(DWT/CoreDebug),
 *           由 My_all_headfile.h -> SDK 设备头引入。                            */
#if SOLVER_PROFILE_SEGMENTS
extern "C" {
volatile uint32_t g_solver_prof_cyc[PROF_N] = {0};
volatile uint32_t g_solver_prof_cnt[PROF_N] = {0};
uint32_t solver_prof_now(void) { return DWT->CYCCNT; }
void solver_prof_reset(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* 使能 DWT */
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;        /* 使能周期计数 */
    DWT->CYCCNT       = 0;
    for (int i = 0; i < PROF_N; ++i) { g_solver_prof_cyc[i] = 0; g_solver_prof_cnt[i] = 0; }
}
}
    #define PROF_SCRATCH   uint32_t _pt = 0, _pr = 0
    #define PROF_BEG(v)    do { (v) = DWT->CYCCNT; } while (0)
    #define PROF_END(id,v) do { g_solver_prof_cyc[id] += (uint32_t)(DWT->CYCCNT - (v)); \
                                g_solver_prof_cnt[id]++; } while (0)
    /* RAII 作用域计时: 包整段函数体也不怕多 return 漏 END */
    struct ProfScope {
        int id_; uint32_t t0_;
        ProfScope(int id) : id_(id), t0_(DWT->CYCCNT) {}
        ~ProfScope() { g_solver_prof_cyc[id_] += (uint32_t)(DWT->CYCCNT - t0_);
                       g_solver_prof_cnt[id_]++; }
    };
    #define PROF_SCOPE(id) ProfScope _prof_scope_obj_##id(id)

    /* solve 外层 exclusive profiling: 用一个可暂停/恢复的 outer 作用域, 避免
     * MATRIX/LOOKAHEAD/BOMB 等外层段把 solve_subtask_by_pos 时间重复计入。
     * solve_subtask_by_pos 入口 PROF_PAUSE_OUTER(), return 时 RAII 自动恢复。 */
    static int      g_prof_outer_id = -1;
    static uint32_t g_prof_outer_t0 = 0;
    struct ProfOuterScope {
        int id_; int saved_id_; uint32_t saved_t0_;
        ProfOuterScope(int id) : id_(id), saved_id_(g_prof_outer_id), saved_t0_(g_prof_outer_t0) {
            if (saved_id_ >= 0) {
                g_solver_prof_cyc[saved_id_] += (uint32_t)(DWT->CYCCNT - saved_t0_);
                g_solver_prof_cnt[saved_id_]++;
            }
            g_prof_outer_id = id_;
            g_prof_outer_t0 = DWT->CYCCNT;
        }
        ~ProfOuterScope() {
            if (g_prof_outer_id == id_) {
                g_solver_prof_cyc[id_] += (uint32_t)(DWT->CYCCNT - g_prof_outer_t0);
                g_solver_prof_cnt[id_]++;
            }
            g_prof_outer_id = saved_id_;
            if (saved_id_ >= 0) g_prof_outer_t0 = DWT->CYCCNT;
        }
    };
    struct ProfOuterPauseScope {
        int saved_id_;
        ProfOuterPauseScope() : saved_id_(g_prof_outer_id) {
            if (saved_id_ >= 0) {
                g_solver_prof_cyc[saved_id_] += (uint32_t)(DWT->CYCCNT - g_prof_outer_t0);
                g_solver_prof_cnt[saved_id_]++;
                g_prof_outer_id = -1;
            }
        }
        ~ProfOuterPauseScope() {
            if (saved_id_ >= 0) {
                g_prof_outer_id = saved_id_;
                g_prof_outer_t0 = DWT->CYCCNT;
            }
        }
    };
    #define PROF_OUT_SCOPE(id) ProfOuterScope _prof_outer_scope_obj_##id(id)
    #define PROF_PAUSE_OUTER() ProfOuterPauseScope _prof_outer_pause_scope_obj
    #define PROF_OUT_EXPR(id, expr) ([&]() -> decltype(expr) { PROF_OUT_SCOPE(id); return (expr); }())
    #define PROF_OUT_DO(id, stmt) do { PROF_OUT_SCOPE(id); stmt; } while (0)
#else
    #define PROF_SCRATCH      ((void)0)
    #define PROF_BEG(v)       ((void)0)
    #define PROF_END(id,v)    ((void)0)
    #define PROF_SCOPE(id)    ((void)0)
    #define PROF_OUT_SCOPE(id) ((void)0)
    #define PROF_PAUSE_OUTER() ((void)0)
    #define PROF_OUT_EXPR(id, expr) (expr)
    #define PROF_OUT_DO(id, stmt) do { stmt; } while (0)
#endif

SemanticSolver::SubtaskResult SemanticSolver::solve_subtask_by_pos(point start_pos, point target_pos) {
    PROF_PAUSE_OUTER();
    PROF_SCOPE(PROF_SUBTASK);   /* 聚合: 整个子任务函数体(含 3 个 return, RAII 不漏) */
    point box_pos = start_pos;
    char box_char = '?'; // 未知或不相关

    // 识别字符用于日志或 bomb 检查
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
    
    // 准备障碍物
    SimpleVector<point> other_boxes;
    for(int i=0; i<box_count; ++i) {
        if (boxes[i].pos.x >= 0 && boxes[i].pos.y >= 0 &&
            boxes[i].pos != start_pos) {
            other_boxes.push_back(boxes[i].pos);
        }
    }
    for(int i=0; i<bomb_count; ++i) {
        if (bombs[i] != start_pos) other_boxes.push_back(bombs[i]);
    }

    /* B4+B5 (2026-06-26) wall_grid LUT: 替代 hot path 上所有 is_wall(r,c) 函数调用。
     * is_wall 内含函数调用开销 + bound check + grid[r][c]=='#'; 改 O(1) bool 查表。
     * 等价性命门: solve_subtask_by_pos 调用期内 grid[][] 绝不变化 (所有 blast/restore
     * 都在外层串行, subtask 内部子例程仅读 grid)。函数级 static, 入口必重烙, 跨调用
     * 自动反映最新 grid (与 player_obs_grid / box_bomb_obs_grid 同模式)。
     * 默认 memset(1)=true 让越界/MAX 之外格保持 'wall' 语义 (与 is_wall OOB 返 true 一致),
     * 仅 [0, rows) × [0, cols) 区间写入实际值。rows<=12, cols<=16 项目硬约束。 */
    static bool wall_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    memset(wall_grid, 1, sizeof(wall_grid));
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            wall_grid[r][c] = (grid[r][c] == '#');
        }
    }

    bool is_bomb_task = wall_grid[target_pos.x][target_pos.y];
    bool use_vehicle_route_cost = !is_bomb_task && s_use_vehicle_box_route_cost;
    int active_box_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) ++active_box_count;
    }

    // code_fiiiiinal3: when only one box remains, compare the legacy box-route
    // score against actual vehicle travel. Re-entry happens before the shared
    // A* pools are populated, and both modes run serially.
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
            const Action& action = vehicle.path[i];
            if (action.type != ActionType::PUSH) continue;
            int before = heuristic(simulated_box, target_pos);
            int after = heuristic(action.pos, target_pos);
            int push_dir = -1;
            int dr = action.pos.x - action.player_to.x;
            int dc = action.pos.y - action.player_to.y;
            if (dr < 0) push_dir = 0;
            else if (dr > 0) push_dir = 1;
            else if (dc < 0) push_dir = 2;
            else if (dc > 0) push_dir = 3;
            if (after > before ||
                (last_push_dir >= 0 && push_dir == (last_push_dir ^ 1))) {
                nonmonotone = true;
            }
            simulated_box = action.pos;
            if (push_dir >= 0) last_push_dir = push_dir;
        }
        if (nonmonotone && vehicle_distance < legacy_distance) return vehicle;

        last_subtask_deadlock_prunes = legacy_deadlock_prunes;
        last_subtask_deadlock_box = legacy_deadlock_box;
        last_subtask_deadlock_target = legacy_deadlock_target;
        return legacy;
    }

    struct SubtaskCacheEntry {
        bool valid;
        uint32_t env_hash;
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

    static SubtaskCacheEntry s_subtask_cache[512];
    static int s_subtask_cache_next = 0;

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
            mix_u32((uint32_t)(uint8_t)grid[r][c]);
        }
    }
    mix_u32((uint32_t)box_count);
    for (int i = 0; i < box_count; ++i) {
        mix_u32((uint32_t)(uint8_t)boxes[i].id);
        mix_u32(boxes[i].active ? 1u : 0u);
        mix_point(boxes[i].pos);
    }
    mix_u32((uint32_t)bomb_count);
    for (int i = 0; i < bomb_count; ++i) {
        mix_point(bombs[i]);
    }

    for (int i = 0; i < (int)(sizeof(s_subtask_cache) / sizeof(s_subtask_cache[0])); ++i) {
        SubtaskCacheEntry& e = s_subtask_cache[i];
        if (!e.valid) continue;
        if (e.env_hash == env_hash &&
            e.start_pos == start_pos &&
            e.target_pos == target_pos &&
            e.player_pos == player &&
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
            return {e.success, e.box_char, e.map_idx, e.new_box_pos, e.path, e.new_player_pos};
        }
    }

    auto store_subtask_cache = [&](const SubtaskResult& result) {
        SubtaskCacheEntry& e = s_subtask_cache[s_subtask_cache_next];
        s_subtask_cache_next =
            (s_subtask_cache_next + 1) %
            (int)(sizeof(s_subtask_cache) / sizeof(s_subtask_cache[0]));
        e.valid = true;
        e.env_hash = env_hash;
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
    };

    /* E8 (2026-06-26) dl_for_target LUT: 入口一次性烙制 192-cell deadlock 表,
     * 替代 EXPAND 段 hot path (cpp:4235) 上的 is_box_deadlocked_for_target 函数调用。
     *
     * 等价性 (调研已证):
     *   - is_box_deadlocked_for_target (cpp:5812-5858) 是纯函数, 只依赖
     *     (grid, target_pos, box_pos), 内部仅 4×is_wall + 象限判断, 无副作用。
     *   - grid 在 subtask 期内绝不变 (B4+B5 已证)。
     *   - target_pos 是 solve_subtask_by_pos 入参, 期内不变 (无内部赋值)。
     *   - hot path cpp:4235 的 next_box 在 cpp:4215 已被 [0,rows)×[0,cols) bound
     *     check, 落在表覆盖区间内, 字节级等价。
     *
     * 频次: 每 pop 4 dir = 4 次调用, 23K pop = ~100K+ 次/solve。
     * 入口烙制 ~10-30 μs, 打平点 < 200 次, 是确定净赚。
     *
     * bomb_task (is_bomb_task=true) 路径下 cpp:4235 由 !is_bomb_task 短路,
     * 实际不查表; 烙制成本仍付一次, 是可接受的小浪费 (10-30 μs / subtask)。
     * 若想极致, 用 if (!is_bomb_task) 包烙制循环 — 此处保持简单不优化。 */
    static bool dl_for_target[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    memset(dl_for_target, 0, sizeof(dl_for_target));  // OOB 默认 false 安全 (hot path 已 bound)
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            dl_for_target[r][c] = is_box_deadlocked_for_target(point(r, c), target_pos);
        }
    }

    /* ============================================================
     * L-path validation 前缀和 (优化 3.1 v2: 段位图 -> 2D 前缀和)
     *   原 (v1, commit 8ab8408): 3D 段位图 clear_h_seg[R][C][C] + clear_v_seg[C][R][R],
     *      预计算 O(R·C² + C·R²) ≈ 5400 ops ≈ 30 μs, 内存 5.5 KB.
     *      实测 map_5 -20%, 但 map_3 +4% (短 A* 调用频次高, 预计算摊销不开).
     *   现 (v2): 2D "阻塞前缀和", 任意闭区间 [c1, c2] 全 walkable 由两个前缀差查 O(1),
     *      预计算 O(R·C + C·R) ≈ 400 ops ≈ 2 μs, 内存 ~0.6 KB.
     *      数学严格等价: prefix[c2+1] - prefix[c1] = 区间内阻塞计数, 0 即全清.
     *
     *   ws_static[r][c]       : (r,c) 不是 wall 且不在 other_boxes 中
     *   prefix_blk_h[r][c+1]  : 行 r 区间 [0..c] 内的阻塞格数 (sentinel prefix[r][0]=0)
     *   prefix_blk_v[c][r+1]  : 列 c 区间 [0..r] 内的阻塞格数 (sentinel prefix[c][0]=0)
     *
     *   查询接口:
     *     row r 列段 [c1, c2] 全 walkable  iff  prefix_blk_h[r][c2+1] == prefix_blk_h[r][c1]
     *     col c 行段 [r1, r2] 全 walkable  iff  prefix_blk_v[c][r2+1] == prefix_blk_v[c][r1]
     * ============================================================ */
    static bool    ws_static[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    static uint8_t prefix_blk_h[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS + 1];
    static uint8_t prefix_blk_v[SOLVER_REPLAY_MAX_COLS][SOLVER_REPLAY_MAX_ROWS + 1];

    /* Step 1: ws_static (含 wall + other_boxes 检查), O(R·C·obs) ≤ 12·16·5 ≈ 1000 ops */
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            if (wall_grid[r][c]) { ws_static[r][c] = false; continue; }  // B4+B5
            bool blocked = false;
            for (int k = 0; k < other_boxes.size; ++k) {
                if (other_boxes[k].x == r && other_boxes[k].y == c) { blocked = true; break; }
            }
            ws_static[r][c] = !blocked;
        }
    }

    /* Step 2: prefix_blk_h 行方向阻塞前缀和, O(R·C) ≈ 200 ops */
    for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        prefix_blk_h[r][0] = 0;
        for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            prefix_blk_h[r][c + 1] = (uint8_t)(prefix_blk_h[r][c] + (ws_static[r][c] ? 0 : 1));
        }
    }

    /* Step 3: prefix_blk_v 列方向阻塞前缀和, O(C·R) ≈ 200 ops */
    for (int c = 0; c < cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
        prefix_blk_v[c][0] = 0;
        for (int r = 0; r < rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
            prefix_blk_v[c][r + 1] = (uint8_t)(prefix_blk_v[c][r] + (ws_static[r][c] ? 0 : 1));
        }
    }

    /* 严格等价 validate_L_path 前缀和版: 与成员函数 validate_L_path 输入输出一致,
     * 仅把 "is_wall(p) + obstacles 线性扫" 整段替换为前缀差查询 + curr_box 单点判定.
     *
     *   row_first  : true => 先走列 from.y (变 x), 再走行 to.x (变 y)
     *                false => 先走行 from.x (变 y), 再走列 to.y (变 x)
     *   段闭区间 [r1, r2] / [c1, c2] 包含 from 端点, 因 from 必 walkable, 不会假阴性.
     */
    auto validate_L_bitmap = [&](point from, point to, bool row_first, point cb) -> bool {
        if (from.x == to.x && from.y == to.y) return true;
        int r1 = from.x < to.x ? from.x : to.x;
        int r2 = from.x > to.x ? from.x : to.x;
        int c1 = from.y < to.y ? from.y : to.y;
        int c2 = from.y > to.y ? from.y : to.y;
        if (row_first) {
            if (prefix_blk_v[from.y][r2 + 1] != prefix_blk_v[from.y][r1]) return false;
            if (prefix_blk_h[to.x][c2 + 1]   != prefix_blk_h[to.x][c1])   return false;
            if (cb.y == from.y && cb.x >= r1 && cb.x <= r2) return false;
            if (cb.x == to.x   && cb.y >= c1 && cb.y <= c2) return false;
        } else {
            if (prefix_blk_h[from.x][c2 + 1] != prefix_blk_h[from.x][c1]) return false;
            if (prefix_blk_v[to.y][r2 + 1]   != prefix_blk_v[to.y][r1])   return false;
            if (cb.x == from.x && cb.y >= c1 && cb.y <= c2) return false;
            if (cb.y == to.y   && cb.x >= r1 && cb.x <= r2) return false;
        }
        return true;
    };

    /* 严格等价 reduce_path_turns bitmap 版: 算法与成员函数 reduce_path_turns 完全一致,
     * 仅 validate_L_path 调用换成 validate_L_bitmap, obstacles 参数替换成 curr.b_pos 单点.
     * A* 热路径 (cpp:4003) 改调本 lambda; bfs_path 等冷路径继续用原成员函数 (留兜底).
     *
     * 候选 B: in-place 去 heap。原版每次调用至少 2 malloc + 2 free (result 构造 +
     * 调用点 operator= 深拷贝)。改造: 入参 path 快照到函数静态 reduce_scratch,
     * 清空 path (POD clear 保留 capacity → 0 realloc), push_back 回 path 自身。
     * 算法 1:1 等价 (读 reduce_scratch, 写 path), validate_L_bitmap 不动。
     *
     * E1 (2026-06-26): 签名改 (point* path_buf, int& path_size, int path_cap, point cb),
     * 配合调用点 EXPAND di-loop 内的 file-static g_subtask_p_path_buf。算法逻辑零改动,
     * 所有 path.size / path[i] / path.data[i] / path.push_back(x) / path.clear() 一一映射:
     *   path.size       → path_size
     *   path[i] / .data → path_buf[i]
     *   path.push_back  → path_buf[path_size++] = x
     *   path.clear()    → path_size = 0
     * path_cap 用于将来防御性 (现仅 EXPAND 调用一处, 上限 200 由调用方 guard 保证)。
     */
    static point reduce_scratch[SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS + 8];
    auto reduce_path_turns_bitmap = [&](point* path_buf, int& path_size, int path_cap, point cb) -> void {
        (void)path_cap; // 现仅 EXPAND 一处调用, 上限由调用方 g_subtask_p_path_buf[256] 保证
        if (path_size <= 2) return;
        int in_size = path_size;
        if (in_size > (int)(sizeof(reduce_scratch) / sizeof(reduce_scratch[0]))) {
            // 防御性: 路径超长 (理论不可能, BFS 在 ROWS*COLS 网格内不重复), 放弃 reduce
            // 等价于"未找到任何可缩短点", path 保持原样
            return;
        }
        for (int k = 0; k < in_size; ++k) reduce_scratch[k] = path_buf[k];

        // 清空 path: POD point, 原 clear() 不释放 data, capacity 保留, 后续 push_back 不 realloc
        path_size = 0;
        path_buf[path_size++] = reduce_scratch[0];
        int i = 0;
        while (i < in_size - 1) {
            int best_j = -1;
            bool best_row_first = true;
            bool prefer_row_first = true;
            if (path_size >= 2) {
                point prev = path_buf[path_size - 2];
                point curr_pt = path_buf[path_size - 1];
                prefer_row_first = (curr_pt.x != prev.x);
            }
            for (int j = in_size - 1; j >= i + 2; --j) {
                if (validate_L_bitmap(reduce_scratch[i], reduce_scratch[j], prefer_row_first, cb)) {
                    best_j = j;
                    best_row_first = prefer_row_first;
                    break;
                }
                if (validate_L_bitmap(reduce_scratch[i], reduce_scratch[j], !prefer_row_first, cb)) {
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
                    for (int r = 0; r < abs(dr); ++r) { p.x += step_r; path_buf[path_size++] = p; }
                    for (int c = 0; c < abs(dc); ++c) { p.y += step_c; path_buf[path_size++] = p; }
                } else {
                    for (int c = 0; c < abs(dc); ++c) { p.y += step_c; path_buf[path_size++] = p; }
                    for (int r = 0; r < abs(dr); ++r) { p.x += step_r; path_buf[path_size++] = p; }
                }
                i = best_j;
            } else {
                i++;
                path_buf[path_size++] = reduce_scratch[i];
            }
        }
    };

    /* ============================================================ */

    /* ------------------------------------------------------------------
     * C-2: 启发函数升级 —— target 反向 BFS 距离表 (覆盖 box 距离表)
     *   原实现: heuristic() = Manhattan,对有墙 + 有 box 的地图偏低,扩张量大
     *   新实现: 入口做 1 次 BFS —— 起点 target_pos,邻避绕开 wall +
     *         other_boxes (subtask 内其他 box 不动),填 dist 表;
     *         每次扩展 O(1) 查表,仍 admissible(下界)
     *   特殊: bomb task 中 target 本身是 wall,仔细以 target 为 dist=0 起点
     *         即可,邻避扩展时仍检查 is_wall,只有起点 wall 不检查
     *   不可达 fallback: 表中为 -1 时退回 Manhattan(避免错误无穷大)
     *   优化: 按 target_pos 缓存裸 BFS 表,Hungarian 阶段同一目标标记重用;
     *         BFS N 次,缓存后仅首次 BFS,后续 O(rows×cols) 拷贝。
     * ------------------------------------------------------------------ */
    auto count_grid_path_turns = [&](const point* path_buf, int path_size) -> int {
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
            if (last_dir >= 0 && dir >= 0 && dir != last_dir) {
                ++turns;
            }
            if (dir >= 0) last_dir = dir;
        }
        return turns;
    };

    // 规划候选和 A* 方向评分共用的箱/TNT 障碍位图。
    static bool box_bomb_obs_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    for (int ri = 0; ri < SOLVER_REPLAY_MAX_ROWS; ++ri)
        for (int ci = 0; ci < SOLVER_REPLAY_MAX_COLS; ++ci)
            box_bomb_obs_grid[ri][ci] = false;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active &&
            boxes[i].pos.x >= 0 && boxes[i].pos.x < SOLVER_REPLAY_MAX_ROWS &&
            boxes[i].pos.y >= 0 && boxes[i].pos.y < SOLVER_REPLAY_MAX_COLS) {
            box_bomb_obs_grid[boxes[i].pos.x][boxes[i].pos.y] = true;
        }
    }
    for (int i = 0; i < bomb_count; ++i) {
        if (bombs[i].x >= 0 && bombs[i].x < SOLVER_REPLAY_MAX_ROWS &&
            bombs[i].y >= 0 && bombs[i].y < SOLVER_REPLAY_MAX_COLS) {
            box_bomb_obs_grid[bombs[i].x][bombs[i].y] = true;
        }
    }

    auto build_direct_axis_candidate = [&](SubtaskResult* out) -> bool {
        if (!out || is_bomb_task) return false;
        if (start_pos == target_pos) return false;

        int dir = -1;
        int steps = 0;
        if (start_pos.x == target_pos.x) {
            dir = (target_pos.y < start_pos.y) ? 2 : 3;
            steps = abs(target_pos.y - start_pos.y);
        } else if (start_pos.y == target_pos.y) {
            dir = (target_pos.x < start_pos.x) ? 0 : 1;
            steps = abs(target_pos.x - start_pos.x);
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
                for (int k = 0; k < abs(dx) && dir_count < (int)(sizeof(dirs) / sizeof(dirs[0])); ++k) {
                    dirs[dir_count++] = d;
                }
                sim_box.x = target_pos.x;
            } else {
                int dy = target_pos.y - sim_box.y;
                int d = (dy < 0) ? 2 : 3;
                for (int k = 0; k < abs(dy) && dir_count < (int)(sizeof(dirs) / sizeof(dirs[0])); ++k) {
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

    static int16_t goal_dist_tbl[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];

    { PROF_SCOPE(PROF_GOAL);   /* 计 goal-dist BFS(每子任务一次, while 之前) */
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
                    if (wall_grid[np.x][np.y]) continue;  // B4+B5
#ifdef CLASSIC_BFS_CACHE
                    // CLASSIC_BFS_CACHE 模式:裸 BFS,不绕避 box,使缓存与 box 位置无关。
                    // §2 不变量 (2026-06-25): 矩阵构建的 outer-t/inner-b 循环序复用
                    // 同 target 下的缓存表 → 跨 box 复用; 若此处改回\"避箱 BFS\"会破坏
                    // 该不变量, 矩阵构建必须同步退回 outer-b/inner-t。修改前查 cpp:11860
                    // / 12745 / 13012 三处循环序。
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
    }  /* end PROF_GOAL scope */
    #define GOAL_H(bp)  \
        (((bp).x >= 0 && (bp).x < SOLVER_REPLAY_MAX_ROWS && \
          (bp).y >= 0 && (bp).y < SOLVER_REPLAY_MAX_COLS && \
          goal_dist_tbl[(bp).x][(bp).y] >= 0) \
            ? (int)goal_dist_tbl[(bp).x][(bp).y] \
            : (abs((bp).x - target_pos.x) + abs((bp).y - target_pos.y)))

    /* h 紧度提升: 在 GOAL_H * PUSH_STEP 之上, 当 box 与 target 不在同一行/列且尚未到达时
     * 加一个换向罚下界 (因为推到目标必须经过 ≥1 次方向切换). 与 g 端换向罚口径对齐:
     *   SUBTASK_G_ALIGN_SCORE 开 -> 用 PLAN_COST_PUSH_DIR_CHANGE (=2)
     *   SUBTASK_G_ALIGN_SCORE 关 -> 用 CLASSIC_TURN_PENALTY (=1)
     * Admissible 性质保持: 此下界只在确实需换向时加, 不会高估 true cost. */
#ifdef SUBTASK_G_ALIGN_SCORE
    #define SUBTASK_H_TURN_PENALTY  PLAN_COST_PUSH_DIR_CHANGE
#else
    #define SUBTASK_H_TURN_PENALTY  CLASSIC_TURN_PENALTY
#endif
    #define GOAL_H_COST(bp)  \
        (use_vehicle_route_cost ? GOAL_H(bp) : \
         (GOAL_H(bp) * PLAN_COST_PUSH_STEP + \
          (((bp).x != target_pos.x && (bp).y != target_pos.y && GOAL_H(bp) > 0) \
             ? SUBTASK_H_TURN_PENALTY : 0)))

    // node_pool: append-only, 永不重排 -> 下标稳定, 可作 parent 引用。
    // open_list: 存 OpenEntry{内联排序键 + node_pool 下标}, 扫描连续 cache 友好。
    // action_pool: 扁平存放各节点本步新增的动作段, 终点回溯时按 parent 链拼接。
    // P2 (2026-06-25): 三个池静态化, 入口 size=0 即"清空", 零 malloc/memset。
    // 别名局部裸指针 + size 引用, 保持调用风格接近原 SimpleVector。
    StateNode* const node_pool = g_subtask_node_pool;
    OpenEntry* const open_list = g_subtask_open_list;
    Action*    const action_pool = g_subtask_action_pool;
    int& node_pool_size   = g_subtask_node_pool_size;
    int& open_list_size   = g_subtask_open_list_size;
    int& action_pool_size = g_subtask_action_pool_size;
    node_pool_size = 0;
    open_list_size = 0;
    action_pool_size = 0;
    bool pool_overflow_logged = false;  // 仅本次 solve_subtask 内的 once-flag, 防止溢出日志洪水

    int h_val = GOAL_H(box_pos);
    int h_cost = GOAL_H_COST(box_pos);
    last_subtask_deadlock_prunes = 0;
    last_subtask_deadlock_box = point(-1, -1);
    last_subtask_deadlock_target = target_pos;

    // 根节点: parent=-1, 动作段为空。Cap 远大于 1, 直接写入无需检查。
    node_pool[node_pool_size++] = {h_cost, 0,
                         h_cost,
                         box_pos, player, (int8_t)-1, (int16_t)0,
#ifdef SUBTASK_G_ALIGN_SCORE
                         /*push_segments*/(int8_t)0,
#endif
                         /*parent*/-1, /*seg_start*/0, /*seg_len*/0};
    open_list[open_list_size++] = {h_cost, (int16_t)0,
                         (int16_t)h_cost, 0};

    int max_open_size = open_list_size;
    int best_goal_idx = -1;
    int best_goal_g = CLASSIC_INF_COST;
    int16_t best_goal_turns = 32767;

    /* ------------------------------------------------------------------
     * A* 子任务 best-g 去重表 —— 2026-05(A-1+A-2), 2026-06-21 重新键控 + 存储区开关
     *   状态: 子任务期间 other_boxes 恒定, 真实状态 = (箱位, 玩家位)。
     *   推箱后玩家恒落箱后 → 玩家位 = 箱位 - 推动方向, 故 (箱位,玩家位) 与
     *   (箱位,dir∈0..3) 一一对应; 据此把表 [12][16][12][16](144KB) 重新键控为
     *   [12][16][4](3KB), dedup 行为逐位等价(同状态同槽, 不丢解, 不改剪枝)。
     *   键控/存储区由 semantic_solver_port.h 两个开关控制 (硬件实测 A/B):
     *     SOLVER_BESTG_REKEY   : 1=新[12][16][4]键(箱,方向) / 0=旧[12][16][12][16]键(箱,玩家,144KB 基线)
     *     SOLVER_BESTG_USE_DTCM: (仅 REKEY=1) 1=DTCM(恒 1cy,无cache) / 0=OCRAM(走 cache,miss~30-50cy)
     *   清空: version 戳(uint16_t), 每次 ++ver; 回滚到 0 时 memset 全表。
     *   注: best-g 用内部 step_cost, 与 score_plan_actions 口径可能不一致
     *       (SUBTASK_G_ALIGN_SCORE 控制), 与本表维度无关。
     * ------------------------------------------------------------------ */
    #define SUBTASK_VIS_R SOLVER_REPLAY_MAX_ROWS  /* 12 */
    #define SUBTASK_VIS_C SOLVER_REPLAY_MAX_COLS  /* 16 */
#if SOLVER_BESTG_REKEY && SOLVER_BESTG_USE_DTCM
    #define SUBTASK_BESTG_SECTION(decl) AT_DTCM_SECTION(decl)   /* 3KB 放 DTCM,1-cycle */
#else
    #define SUBTASK_BESTG_SECTION(decl) AT_OCRAM_SECTION(decl)  /* OCRAM,走 cache */
#endif

#if SOLVER_BESTG_REKEY
    /* 新: 键 = (箱位, 推动方向 dir∈0..3) —— 2*1536B ≈ 3KB */
    #define SUBTASK_VIS_D 4
    SUBTASK_BESTG_SECTION(static uint16_t subtask_seen_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C][SUBTASK_VIS_D]);
    SUBTASK_BESTG_SECTION(static uint16_t subtask_best_g_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C][SUBTASK_VIS_D]);
#else
    /* 旧基线: 键 = (箱位, 玩家位) —— 2*73728B ≈ 144KB, 只能放 OCRAM */
    AT_OCRAM_SECTION(static uint16_t subtask_seen_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]);
    AT_OCRAM_SECTION(static uint16_t subtask_best_g_table
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]
                        [SUBTASK_VIS_R][SUBTASK_VIS_C]);
#endif
    static uint16_t subtask_visited_version = 0;

    /* 推进版本号;若回滚到 0,则做一次全清空,避免把历史 0 误判为已访问 */
    ++subtask_visited_version;
    if (subtask_visited_version == 0) {
        memset(subtask_seen_table, 0, sizeof(subtask_seen_table));
        subtask_visited_version = 1;
    }
    const uint16_t cur_ver = subtask_visited_version;

    /* GET/SET/IN_BOUND 统一签名 (bx,by,px,py,dir): 两套键控各取所需下标,
     * 调用点保持一致, 不随开关变化。同一状态只在总代价更低时重新入队。 */
#if SOLVER_BESTG_REKEY
    #define VIS_IN_BOUND(bx, by, px, py, dir) \
        ((bx) >= 0 && (bx) < SUBTASK_VIS_R && (by) >= 0 && (by) < SUBTASK_VIS_C && \
         (dir) >= 0 && (dir) < SUBTASK_VIS_D)
    #define VIS_GET_G(bx, by, px, py, dir) \
        (VIS_IN_BOUND(bx, by, px, py, dir) && \
         subtask_seen_table[bx][by][dir] == cur_ver ? \
            (int)subtask_best_g_table[bx][by][dir] : CLASSIC_INF_COST)
    #define VIS_SET_G(bx, by, px, py, dir, gv) \
        do { if (VIS_IN_BOUND(bx, by, px, py, dir)) { \
                subtask_seen_table[bx][by][dir] = cur_ver; \
                subtask_best_g_table[bx][by][dir] = \
                    (uint16_t)(((gv) > 65534) ? 65534 : (gv)); \
             } } while (0)
#else
    #define VIS_IN_BOUND(bx, by, px, py, dir) \
        ((bx) >= 0 && (bx) < SUBTASK_VIS_R && (by) >= 0 && (by) < SUBTASK_VIS_C && \
         (px) >= 0 && (px) < SUBTASK_VIS_R && (py) >= 0 && (py) < SUBTASK_VIS_C)
    #define VIS_GET_G(bx, by, px, py, dir) \
        (VIS_IN_BOUND(bx, by, px, py, dir) && \
         subtask_seen_table[bx][by][px][py] == cur_ver ? \
            (int)subtask_best_g_table[bx][by][px][py] : CLASSIC_INF_COST)
    #define VIS_SET_G(bx, by, px, py, dir, gv) \
        do { if (VIS_IN_BOUND(bx, by, px, py, dir)) { \
                subtask_seen_table[bx][by][px][py] = cur_ver; \
                subtask_best_g_table[bx][by][px][py] = \
                    (uint16_t)(((gv) > 65534) ? 65534 : (gv)); \
             } } while (0)
#endif

    /* 根态: last_push_dir = -1, 玩家位 = 初始位置(未必贴箱)。
     *   新键控: 仅当玩家正贴箱后(玩家位 = 箱位 - 单位方向)时落在某 dir 槽并标 g=0;
     *           否则无后继能命中该 (箱位,玩家位) 状态(后继玩家恒贴箱), 无需记录,
     *           与旧实现剪枝行为完全等价。方向约定: 0=(-1,0) 1=(1,0) 2=(0,-1) 3=(0,1)。
     *   旧键控: 直接按 (箱位, 玩家位) 标 g=0 (dir 参数被忽略)。 */
#if SOLVER_BESTG_REKEY
    {
        int rdr = box_pos.x - player.x;
        int rdc = box_pos.y - player.y;
        int rdir = -1;
        if      (rdr == -1 && rdc ==  0) rdir = 0;
        else if (rdr ==  1 && rdc ==  0) rdir = 1;
        else if (rdr ==  0 && rdc == -1) rdir = 2;
        else if (rdr ==  0 && rdc ==  1) rdir = 3;
        if (rdir >= 0) VIS_SET_G(box_pos.x, box_pos.y, player.x, player.y, rdir, 0);
    }
#else
    VIS_SET_G(box_pos.x, box_pos.y, player.x, player.y, /*dir*/0, 0);
#endif

    /* 玩家障碍网格: other_boxes 整个 solve 期间不变, 入口烙一次。
     * 每轮 BFS 的障碍判定由此查表 O(1), 替代原来"每轮拷贝 other_boxes +
     * 每个邻居线性扫描"。curr.b_pos 每轮单独比较, 不进表。 */
    static bool player_obs_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    for (int ri = 0; ri < SOLVER_REPLAY_MAX_ROWS; ++ri)
        for (int ci = 0; ci < SOLVER_REPLAY_MAX_COLS; ++ci)
            player_obs_grid[ri][ci] = false;
    for (int k = 0; k < other_boxes.size; ++k) {
        const point& ob = other_boxes[k];
        if (ob.x >= 0 && ob.x < SOLVER_REPLAY_MAX_ROWS &&
            ob.y >= 0 && ob.y < SOLVER_REPLAY_MAX_COLS)
            player_obs_grid[ob.x][ob.y] = true;
    }

    auto build_segment_push_candidate = [&](const int* seg_dirs,
                                            const int* seg_lens,
                                            int seg_count,
                                            SubtaskResult* out) -> bool {
        if (!out || is_bomb_task || seg_count <= 0) return false;

        point sim_box = start_pos;
        point sim_player = player;
        SimpleVector<Action> actions;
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
        }

        if (!(sim_box == target_pos)) return false;
        *out = {true, box_char, -1, sim_box, actions, sim_player};
        return true;
    };

    auto choose_monotone_three_segment_candidate = [&]() -> SubtaskResult {
        SubtaskResult best = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        int best_score = CLASSIC_INF_COST;
        int best_turns = CLASSIC_INF_COST;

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
            int lens[3] = {abs(d0), abs(d1), abs(d2)};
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
            int lens[3] = {abs(d0), abs(d1), abs(d2)};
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

    int iterations = 0;
    auto make_subtask_success = [&](int leaf_idx) -> SubtaskResult {
        if (debug_stats) SDBG_LOG("[SDBG] Subtask OK: iters=%d, max_open=%d\n", iterations, max_open_size);
        const StateNode& leaf = node_pool[leaf_idx];
        SimpleVector<Action> full = reconstruct_path(node_pool, action_pool, leaf_idx);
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
            SubtaskResult monotone3 = choose_monotone_three_segment_candidate();
            if (monotone3.success) {
                int monotone_score = use_vehicle_route_cost
                                   ? score_vehicle_grid_distance(monotone3.path)
                                   : score_box_subtask_result(monotone3, start_pos, target_pos);
                int result_score = use_vehicle_route_cost
                                 ? score_vehicle_grid_distance(result.path)
                                 : score_box_subtask_result(result, start_pos, target_pos);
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
        if (iterations > 10000) { // 提高后的迭代上限
            PRINT_MSG("Subtask Timeout! Iterations > 10000\n");
             break;
        }
        PROF_SCRATCH;

        // 弹出最小 F 值 (线性扫描; open_list 内联排序键, 连续访问 cache 友好)
        PROF_BEG(_pt);
        int min_idx = 0;
        int min_f = open_list[0].f;
        for(int i=1; i<open_list_size; ++i) {
            const OpenEntry& ni = open_list[i];
            const OpenEntry& nm = open_list[min_idx];
            bool better = false;
            if (ni.f < min_f) {
                better = true;
            } else if (ni.f == min_f) {
                if (ni.push_turns < nm.push_turns) {
                    better = true;
                } else if (ni.push_turns == nm.push_turns &&
                           ni.h < nm.h) {
                    better = true;
                }
            }
            if (better) {
                min_f = ni.f;
                min_idx = i;
            }
        }
        PROF_END(PROF_SCAN, _pt);

        int curr_idx = open_list[min_idx].node_idx;
        StateNode curr = node_pool[curr_idx]; // POD 拷贝, 廉价
        // 移除
        open_list[min_idx] = open_list[open_list_size - 1];
        --open_list_size;

        if (best_goal_idx >= 0 &&
            (curr.f > best_goal_g ||
             (curr.f == best_goal_g && curr.push_turns >= best_goal_turns))) {
            return make_subtask_success(best_goal_idx);
        }

        // 检查是否到达目标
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
         * 预算玩家可达距离图 (B-2 优化)
         *   原实现: 4 个推动方向每个都调 bfs_path(curr.p_pos, push_pos, obs)
         *              → 同一 curr 中 4 次独立全图 BFS,大量重复
         *   新实现: 每个 curr pop 后做一次 multi-source 开 BFS,填满全图
         *              dist + parent 表;4 个方向 O(1) 查表 + O(path) 重建
         *   效果: BFS 调用减少 3/4;player_obs 仅构建一次
         *   存储: static 局部数组,维度对齐 SOLVER_REPLAY_MAX_*
         * ------------------------------------------------------------------ */
        static int16_t player_dist[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        static point   player_parent[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        /* B0 (2026-06-26) version-stamp 去 BFS 入口固定税:
         * 原入口对 player_dist 全表重置 -1, 每 pop 192 次 int16 写 ≈ 2500 cyc 固定成本。
         * 改: 每 BFS 入口 ++cur_ver, 读取时 ver[r][c] == cur_ver 才视为"已访问/dist 有效"。
         * uint16_t ver: 65535 个版本号容量, wrap 时一次 memset(384B) ≈ 50 cyc, 摊到 65535 次 ≈ 忽略。
         * static (函数体内, 同 player_dist scope), 全程序唯一实例, 单线程不递归。
         * player_parent 不需要 ver: chain 走只在 ver[push_pos]==cur_ver 时启动, 链上每节点
         * 的 parent 都在本轮 BFS expansion 写入, 路径回溯天然有效。 */
        static uint16_t player_dist_ver[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
        static uint16_t s_player_dist_cur_ver = 0;  // 0 = "never visited" sentinel, 真实 ver 从 1 起

        PROF_BEG(_pt);
        /* B0: 推进版本号替代全表 memset(-1)。++ver, 若 wrap 到 0 则做一次 384B
         * memset 把 ver 表清零, 然后取 1 作为新起点 (0 保留为"never visited" 哨兵)。
         * 摊销: 65535 BFS 一次 memset ≈ 50 cyc / 65535 = 忽略不计。 */
        ++s_player_dist_cur_ver;
        if (s_player_dist_cur_ver == 0) {
            memset(player_dist_ver, 0, sizeof(player_dist_ver));
            s_player_dist_cur_ver = 1;
        }

        /* 玩家障碍 BFS 用 player_obs_grid (入口烙) + curr.b_pos 单点比较;
         * L-path 后处理用 reduce_path_turns_bitmap (上方 lambda, 拿 curr.b_pos 单独检查).
         * 不再构造 SimpleVector<point> player_obs_cached, 省 A* 每轮一次 heap 分配 + 拷贝.
         */

        {
            /* 玩家可达 BFS (本函数最大堆分配热点, 已去分配):
             *   - 内联 4 邻居: 原 get_neighbors 每出队格子 malloc 一个 SimpleVector
             *     并按值返回再拷一次 -> 每轮上百次锁定 SDRAM 堆操作。改就地 4 方向, 零分配。
             *   - 障碍判定查 player_obs_grid (入口烙) + curr.b_pos 单点比较,
             *     替代原来对 player_obs_cached 的逐邻居线性扫描。
             *   - 队列改 static 定长缓冲: 每格至多入队一次, 容量 ROWS*COLS 足够,
             *     去掉 SimpleQueue 每轮的 malloc + 扩容。
             *   邻居展开顺序 {上,下,左,右} 与 FIFO 均与原实现一致 => parent 指针逐位等价。
             */
            static point bfs_buf[SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS];
            int q_head = 0, q_tail = 0;
            const int g_dr[4] = {-1, 1, 0, 0};
            const int g_dc[4] = {0, 0, -1, 1};
#if SOLVER_BFS_EARLY_EXIT
            /* 早停: 只需发现 curr.b_pos 的 ≤4 个候选推位(= di-loop 的 push_pos)。
             * 标记这些目标格, 全部被发现即停。BFS 先发现即最短(FIFO), 目标及其
             * 父链在发现时已定 -> 路径重建/可达判定逐位不变。push_target_grid 用后
             * 即清(只清自己标的 ≤4 格), 故无需全图重置。 */
            static bool push_target_grid[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
            point et_cells[4];
            int   targets_needed = 0, targets_found = 0;
            for (int d = 0; d < 4; ++d) {
                point pp(curr.b_pos.x - g_dr[d], curr.b_pos.y - g_dc[d]);
                if (pp.x < 0 || pp.x >= SOLVER_REPLAY_MAX_ROWS ||
                    pp.y < 0 || pp.y >= SOLVER_REPLAY_MAX_COLS) continue;
                if (wall_grid[pp.x][pp.y]) continue;  // B4+B5
                if (player_obs_grid[pp.x][pp.y]) continue;   // other_boxes 挡住, BFS 不会到
                if (push_target_grid[pp.x][pp.y]) continue;  // 去重保险
                push_target_grid[pp.x][pp.y] = true;
                et_cells[targets_needed++] = pp;
            }
#endif
            if (curr.p_pos.x >= 0 && curr.p_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                curr.p_pos.y >= 0 && curr.p_pos.y < SOLVER_REPLAY_MAX_COLS) {
                player_dist[curr.p_pos.x][curr.p_pos.y] = 0;
                player_parent[curr.p_pos.x][curr.p_pos.y] = point(-1, -1);
                player_dist_ver[curr.p_pos.x][curr.p_pos.y] = s_player_dist_cur_ver;  // B0
                bfs_buf[q_tail++] = curr.p_pos;
#if SOLVER_BFS_EARLY_EXIT
                if (push_target_grid[curr.p_pos.x][curr.p_pos.y]) ++targets_found;
#endif
            }
            while (q_head < q_tail) {
                point cur_pt = bfs_buf[q_head++];
                for (int d = 0; d < 4; ++d) {
                    point nx(cur_pt.x + g_dr[d], cur_pt.y + g_dc[d]);
                    // B4+B5: OOB check 重排到 wall 查表之前 (原 is_wall 内含 OOB→true 短路;
                    // 直接索引 wall_grid 必须先确保 [0, MAX) 范围内, 否则数组越界)。
                    if (nx.x < 0 || nx.x >= SOLVER_REPLAY_MAX_ROWS ||
                        nx.y < 0 || nx.y >= SOLVER_REPLAY_MAX_COLS) continue;
                    if (wall_grid[nx.x][nx.y]) continue;  // wall (含 [rows,MAX) 区域 memset 留 true)
                    if (player_dist_ver[nx.x][nx.y] == s_player_dist_cur_ver) continue;  // B0: 本轮已访问
                    if (player_obs_grid[nx.x][nx.y]) continue; // other_boxes
                    if (nx == curr.b_pos) continue;            // 当前箱子
                    player_dist[nx.x][nx.y]   = player_dist[cur_pt.x][cur_pt.y] + 1;
                    player_parent[nx.x][nx.y] = cur_pt;
                    player_dist_ver[nx.x][nx.y] = s_player_dist_cur_ver;  // B0: 本轮戳
                    bfs_buf[q_tail++] = nx;
#if SOLVER_BFS_EARLY_EXIT
                    if (push_target_grid[nx.x][nx.y]) ++targets_found;
#endif
                }
#if SOLVER_BFS_EARLY_EXIT
                if (targets_needed && targets_found >= targets_needed) break;
#endif
            }
#if SOLVER_BFS_EARLY_EXIT
            for (int d = 0; d < targets_needed; ++d)
                push_target_grid[et_cells[d].x][et_cells[d].y] = false;  // 清自己标的格
#endif
        }
        PROF_END(PROF_BFS, _pt);

        // 扩展推 box 动作
        int dr[] = {-1, 1, 0, 0};
        int dc[] = {0, 0, -1, 1};

        // 统一方向评分:h_after(距目标距离)为主,mobility(二步前向自由度)为辅
        // 连续性加权缓冲后小幅推导,保持方向以减少来回震荡
        PROF_BEG(_pt);
        int mobility[4] = {0, 0, 0, 0};
        int h_after[4] = {9999, 9999, 9999, 9999};
        for (int d = 0; d < 4; ++d) {
            point nb(curr.b_pos.x + dr[d], curr.b_pos.y + dc[d]);
            point pp(curr.b_pos.x - dr[d], curr.b_pos.y - dc[d]);
            if (nb.x < 0 || nb.x >= rows || nb.y < 0 || nb.y >= cols) continue;
            if (wall_grid[nb.x][nb.y]) continue;  // B4+B5
            if (pp.x < 0 || pp.x >= rows || pp.y < 0 || pp.y >= cols) continue;
            if (wall_grid[pp.x][pp.y]) continue;  // B4+B5

            {
                int h_val = GOAL_H(nb);
                int aligned = (abs(nb.x - target_pos.x) == 0 || abs(nb.y - target_pos.y) == 0) ? 0 : 1;
                h_after[d] = h_val * SUBTASK_DIR_H_WEIGHT + aligned;
            }

            // mob_at: 统计 `pos` 位置的箱子下一步可推的方向数。
            // 把墙 + 其他箱子 + bomb 都视为硬障碍 (箱子不能
            // 越过另一个箱子或 bomb — 这些会阻挡玩家
            // 到达推动位置)。之前只检查墙,
            // 导致含 bomb/箱子邻接的地图移动度被高估。
            auto mob_at = [&](point pos, int rev) -> int {
                int cnt = 0;
                for (int d2 = 0; d2 < 4; ++d2) {
                    if (d2 == rev) continue;
                    point nb2(pos.x + dr[d2], pos.y + dc[d2]);
                    point pp2(pos.x - dr[d2], pos.y - dc[d2]);
                    if (nb2.x < 0 || nb2.x >= rows || nb2.y < 0 || nb2.y >= cols) continue;
                    if (wall_grid[nb2.x][nb2.y]) continue;  // B4+B5
                    if (box_bomb_obs_grid[nb2.x][nb2.y]) continue;  // box/bomb 阻挡推到的位置 (查表, 等价 is_occupied 去墙)
                    if (pp2.x < 0 || pp2.x >= rows || pp2.y < 0 || pp2.y >= cols) continue;
                    if (wall_grid[pp2.x][pp2.y]) continue;  // B4+B5
                    if (box_bomb_obs_grid[pp2.x][pp2.y]) continue;  // box/bomb 阻挡推源位置(玩家行走) (查表, 等价 is_occupied 去墙)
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
            if (wall_grid[nb2.x][nb2.y]) {  // B4+B5
                mobility[d] = m1; continue;
            }
            int m2 = mob_at(nb2, d ^ 1);
            mobility[d] = m1 < m2 ? m1 : m2;
        }

        // 评分 = continuity_bonus - h_after×4 + mobility(越高越优)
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
#if 0
        SDBG_LOG("[SDBG] DIR_SCORE box(%d,%d) tgt(%d,%d) mob[%d,%d,%d,%d] h[%d,%d,%d,%d] ord[%d,%d,%d,%d]\n",
            (int)curr.b_pos.x, (int)curr.b_pos.y, (int)target_pos.x, (int)target_pos.y,
            mobility[0], mobility[1], mobility[2], mobility[3],
            h_after[0], h_after[1], h_after[2], h_after[3],
            dir_order[0], dir_order[1], dir_order[2], dir_order[3]);
#endif
        PROF_END(PROF_DIR, _pt);

        PROF_BEG(_pt);
        for(int di=0; di<4; ++di) {
            // E1: 每方向头部双 reset, 保证相邻 di-iteration 数据不串流。
            // reset 必须在任何 continue 之前 (作用域顶端), 与原 ctor 时机等价。
            g_subtask_p_path_size = 0;
            g_subtask_reversed_size = 0;
            int i = dir_order[di];
            point next_box(curr.b_pos.x + dr[i], curr.b_pos.y + dc[i]);
            point push_pos(curr.b_pos.x - dr[i], curr.b_pos.y - dc[i]); // 玩家站在这里推
            
            // 检查边界
            if (next_box.x < 0 || next_box.x >= rows || next_box.y < 0 || next_box.y >= cols) continue;
            if (push_pos.x < 0 || push_pos.x >= rows || push_pos.y < 0 || push_pos.y >= cols) continue;
            
            // 检查墙 (箱子不能移入墙,除非是 bomb 撞向目标墙)
            bool wall_collision = wall_grid[next_box.x][next_box.y];  // B4+B5
            if (wall_collision) {
                if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                    // 这是合法的:bomb 移入目标墙
                } else {
                    continue; // 普通箱子不能撞墙
                }
            }
            
            // 检查障碍 (其他箱子) - E0 (2026-06-26):
            //   player_obs_grid (cpp:3906-3915) 已在 subtask 入口由 other_boxes 烙制,
            //   subtask 期不变。next_box 已通过 cpp:4185 bound check (< rows <= MAX),
            //   故 [x][y] 查表绝不 OOB。语义与 for-loop 线扫 other_boxes 逐位等价。
            //   候选 A 当时只改了 mob_at lambda 的 is_occupied, 漏改了 EXPAND 这两段。
            if (player_obs_grid[next_box.x][next_box.y]) continue;
            
            if (!is_bomb_task && dl_for_target[next_box.x][next_box.y]) {  // E8: 查表替函数调用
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

            // 检查推源位置的障碍 (玩家除外) - E0 同上, push_pos 由 cpp:4186 bound 保护。
            if (player_obs_grid[push_pos.x][push_pos.y]) continue;
            
            // Check Player Reachability (B-2:(1) 查 dist 表 + O(path) 回溯 parent 重建)
            // 原实现:每个方向都拼接 player_obs(other_boxes + curr.b_pos) 并调 bfs_path
            // 等价性:与 bfs_path 使用相同的障碍集和四连通规则,路径 start..end 包含 box 的顺序
            //
            /* ============================================================
             * X1 (2026-06-26): VIS_GET_G 预剪枝上提
             *
             * 原代码顺序: BFS-trace → 反转 → reduce → step_cost → VIS_GET_G → 写池
             * X1 改造后:  step_cost (pre) → VIS_GET_G → BFS-trace → 反转 → reduce → 写池
             *
             * 关键命门 (字节级):
             *   1. walk_steps_pre ≡ player_dist[push_pos] (BFS 保最短 + reduce 保 Manhattan 长度)
             *      - 分支 A (curr.p_pos == push_pos): walk_steps = 0
             *      - 分支 B (player_dist_ver match): walk_steps = player_dist[push_pos.x][push_pos.y]
             *   2. VIS_GET_G 是纯函数 (仅读 subtask_seen_table / subtask_best_g_table)
             *   3. 4 个 case 全部字节级等价:
             *      - 剪枝命中: 原/X1 都 continue, 都不写池
             *      - 剪枝通过: 原/X1 都做 BFS-trace + reduce + 写池
             *      - BFS-trace 异常 (defense): 原/X1 都 continue
             *      - push_pos OOB / dist_ver mismatch: 原/X1 都 continue
             *
             * 收益: 剪枝命中率 ~30-40% × (REDUCE 35-40% + parent-trace 5-10%) =
             *       EXPAND 内省 12-20% → 全程 -3-5% (N 档 PROF 校准)
             *
             * 真车跑题路径不变: 不改 plan / action_pool 字节内容, 仅顺序重排.
             * ============================================================
             */
            // === X1 STAGE 1: 计算 walk_steps + 快速可达性判定 (无副作用, 不调 BFS-trace) ===
            //   命门: walk_steps ≡ player_dist[push_pos] (BFS 保最短 + reduce 保 Manhattan 长度)
            int walk_steps_pre;
            bool quick_reachable;
            if (curr.p_pos == push_pos) {
                walk_steps_pre = 0;
                quick_reachable = true;
            } else if (push_pos.x >= 0 && push_pos.x < SOLVER_REPLAY_MAX_ROWS &&
                       push_pos.y >= 0 && push_pos.y < SOLVER_REPLAY_MAX_COLS &&
                       player_dist_ver[push_pos.x][push_pos.y] == s_player_dist_cur_ver) {  // B0: 本轮戳=可达
                walk_steps_pre = player_dist[push_pos.x][push_pos.y];
                quick_reachable = true;
            } else {
                quick_reachable = false;
                walk_steps_pre = -1;  // sentinel, 不会被使用
            }
            if (!quick_reachable) continue;

            // === X1 STAGE 2: 算 step_cost (复用原 cpp:4356-4385 整段, walk_steps → walk_steps_pre) ===
            int step_cost_pre = use_vehicle_route_cost
                              ? (walk_steps_pre + 1)
                              : (walk_steps_pre * PLAN_COST_MOVE_STEP +
                                 PLAN_COST_PUSH_STEP);
            if (!use_vehicle_route_cost && curr.last_push_dir < 0) {
                step_cost_pre += walk_steps_pre * PLAN_COST_INITIAL_WALK_FACTOR;
            } else if (!use_vehicle_route_cost && curr.last_push_dir != i) {
#ifdef SUBTASK_G_ALIGN_SCORE
                step_cost_pre += PLAN_COST_PUSH_DIR_CHANGE;
#else
                step_cost_pre += CLASSIC_TURN_PENALTY;
#endif
            }
#ifdef SUBTASK_G_ALIGN_SCORE
            int seg_total = curr.push_segments;
            bool new_push_segment = (walk_steps_pre > 0) || (curr.push_segments == 0);
            if (new_push_segment) {
                ++seg_total;
                if (!use_vehicle_route_cost &&
                    PLAN_COST_COMPOUND_PUSH_PENALTY > 0 && seg_total > 1) {
                    step_cost_pre += PLAN_COST_COMPOUND_PUSH_PENALTY;
                }
            }
#endif
            // doom_penalty: 推 box 后 m1==0 表示该方向推到死区, A* 仍会迭代
            // 但会因推不动反复回退造成来回振荡 (如 box B idx 6 L+RR 净位移 0).
            // 除非 box 已经到达 target (h_after==0), 此时 A* 自然终止.
            // 2026-06-15: 修 box B idx 6+10 来回振荡, 避免 A* 选推后死路.
            if (!use_vehicle_route_cost && mobility[i] == 0 && h_after[i] != 0) {
                step_cost_pre += PLAN_COST_DOOMED_PUSH_PENALTY;
            }
            if (!is_bomb_task && !use_vehicle_route_cost) {
                int before_dist = abs(curr.b_pos.x - target_pos.x) +
                                  abs(curr.b_pos.y - target_pos.y);
                int after_dist = abs(next_box.x - target_pos.x) +
                                 abs(next_box.y - target_pos.y);
                if (after_dist > before_dist) {
                    step_cost_pre += BOX_ROUTE_AWAY_PENALTY;
                }
                if (curr.last_push_dir >= 0 && curr.last_push_dir != i) {
                    step_cost_pre += BOX_ROUTE_DIR_CHANGE_PENALTY;
                    if (i == (curr.last_push_dir ^ 1)) {
                        step_cost_pre += BOX_ROUTE_REVERSE_PENALTY;
                    }
                }
            }

            int g_pre = curr.g + step_cost_pre;

            // === X1 STAGE 3: VIS_GET_G 预剪枝 (上提自原写池位置) ===
            if (g_pre >= VIS_GET_G(next_box.x, next_box.y,
                                   curr.b_pos.x, curr.b_pos.y, i)) {
                continue;
            }

            // === X1 STAGE 4: 通过预剪枝, 现在才做 BFS-trace + reduce ===
            bool player_reachable = false;
            // E1: p_path 改用 file-static g_subtask_p_path_buf (size 由 di-loop 头部 reset)
            if (curr.p_pos == push_pos) {
                // 玩家已在推动位置。保持与原实现一致:p_path 为空,无 MOVE action
                player_reachable = true;
            } else {
                // 从 push_pos 回溯到 curr.p_pos,重建 path
                // (X1: bounds + dist_ver 已在 stage 1 校过, 此处直接 trace; OOB / mismatch 已 continue)
                // E1: reversed 改用 file-static g_subtask_reversed_buf (size 由 di-loop 头部 reset)
                point p = push_pos;
                int guard = SOLVER_REPLAY_MAX_ROWS * SOLVER_REPLAY_MAX_COLS + 8;
                while (!(p == curr.p_pos) && guard-- > 0) {
                    g_subtask_reversed_buf[g_subtask_reversed_size++] = p;
                    point par = player_parent[p.x][p.y];
                    if (par.x < 0) break;
                    p = par;
                }
                if (p == curr.p_pos) {
                    g_subtask_reversed_buf[g_subtask_reversed_size++] = curr.p_pos;
                    for (int ri = g_subtask_reversed_size - 1; ri >= 0; --ri) {
                        g_subtask_p_path_buf[g_subtask_p_path_size++] = g_subtask_reversed_buf[ri];
                    }
                    player_reachable = true;
                    // C1 (2026-06-26): 提前 walk_steps>=2 guard, 削掉 ~30% 空调用
                    // 的 entry/PROF 帧开销。lambda 内已有 `if (path_size <= 2) return;`
                    // (cpp:3683), 此处为同语义的提前 1 帧。语义零变化。
                    if (g_subtask_p_path_size > 2) {
                        PROF_BEG(_pr);
                        reduce_path_turns_bitmap(g_subtask_p_path_buf, g_subtask_p_path_size, 256, curr.b_pos);
                        PROF_END(PROF_REDUCE, _pr);
                    }
                }
            }
            if (!player_reachable) continue;  // BFS-trace 异常 (defense): 与原代码不写池等价

            // === X1 STAGE 5: 写池 (复用原 cpp:4393-4466, step_cost / g 已在 stage 2-3 算过) ===
            // 有效推 box
            StateNode next_node;
            int walk_steps = (g_subtask_p_path_size > 1) ? (g_subtask_p_path_size - 1) : 0;
            /* 严格命门: walk_steps == walk_steps_pre (BFS+reduce 保 Manhattan 长度) */
            (void)walk_steps;  // 仅留作 sanity 文档, 实际写池不再使用
            int step_cost = step_cost_pre;  // 复用 X1 STAGE 2 已算的值
            (void)step_cost;
            next_node.g = g_pre;
            /* 原 cpp:4388 VIS_GET_G 检查已在 X1 STAGE 3 完成, 此处删除重复检查 */

            // P2 overflow 守门: 在向三个池写任何内容之前确认容量充足。
            // 单分支最多新增 (p_path.size MOVE + 1 PUSH + 1 EXPLODE) actions,
            // 1 node, 1 open entry。极端情况(best-g 失效)才会触发, 现场无样本。
            int actions_needed = g_subtask_p_path_size + 2;  // walk_steps + PUSH + 最多 EXPLODE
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

            next_node.h = GOAL_H_COST(next_box);  /* 含换向罚下界 */
            next_node.f = next_node.g + next_node.h;
            next_node.b_pos = next_box;
            next_node.p_pos = curr.b_pos; // 玩家移到箱子原位置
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
#ifdef SUBTASK_G_ALIGN_SCORE
            next_node.push_segments = (int8_t)seg_total;
#endif

            // 本步动作段: parent 指向 curr, 段从 action_pool 当前末尾开始
            next_node.parent = curr_idx;
            next_node.seg_start = action_pool_size;

            // 添加玩家移动动作
            for(int k=1; k<g_subtask_p_path_size; ++k) { // 跳过起点 (index 0)
                // MOVE 动作序列
                 action_pool[action_pool_size++] = {ActionType::MOVE, g_subtask_p_path_buf[k], 0, point()};
            }

            // 添加推动作 (bomb: 推到墙里,然后作为独立步骤爆破)
            Action push_action;
            push_action.type = ActionType::PUSH;
            push_action.pos = next_box; // 箱子移到此处
            push_action.box_char = box_char;
            push_action.player_to = curr.b_pos; // 玩家最终位置
            action_pool[action_pool_size++] = push_action;

            bool exploded = false;
            if (is_bomb_task && box_char == '*' && next_box == target_pos) {
                // Bomb reached target wall 鈥?push complete, now explode at wall.
                // 独立的 EXPLODE 动作,便于 sdbg 回放显示 bomb 在墙边
                // 消失前的状态。
                Action boom;
                boom.type        = ActionType::EXPLODE;
                boom.pos         = target_pos;       // 爆炸中心
                boom.box_char    = '*';
                boom.player_to   = curr.b_pos;       // 玩家不动
                action_pool[action_pool_size++] = boom;
                exploded = true;
            }

            next_node.seg_len = action_pool_size - next_node.seg_start;

            // 记录该状态的已知最优代价。统一签名 (箱,玩家,方向);
            // 新键控用方向 i, 旧键控用玩家位 curr.b_pos —— 二者等价。
            VIS_SET_G(next_box.x, next_box.y, curr.b_pos.x, curr.b_pos.y, i, next_node.g);

            int next_idx = node_pool_size;
            node_pool[node_pool_size++] = next_node;
            open_list[open_list_size++] = {next_node.f, next_node.push_turns,
                                 (int16_t)next_node.h, next_idx};
            if (open_list_size > max_open_size) max_open_size = open_list_size;

            if (exploded) {
                 if (debug_stats) SDBG_LOG("[SDBG] Subtask OK(bomb): iters=%d, max_open=%d\n", iterations, max_open_size);
                 SimpleVector<Action> full = reconstruct_path(node_pool, action_pool, next_idx);
                 SubtaskResult result = {true, box_char, -1, next_box, full, next_node.p_pos};
                 store_subtask_cache(result);
                 return result;
            }
        }
        PROF_END(PROF_EXPAND, _pt);
    }

    if (best_goal_idx >= 0) {
        return make_subtask_success(best_goal_idx);
    }

    if (debug_stats) SDBG_LOG("[SDBG] Subtask FAIL: iters=%d, max_open=%d\n", iterations, max_open_size);
    #undef SUBTASK_VIS_R
    #undef SUBTASK_VIS_C
    #undef SUBTASK_VIS_D
    #undef SUBTASK_BESTG_SECTION
    #undef VIS_IN_BOUND
    #undef VIS_GET_G
    #undef VIS_SET_G
    #undef GOAL_H
    #undef GOAL_H_COST
    #undef SUBTASK_H_TURN_PENALTY
    SubtaskResult result = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    store_subtask_cache(result);
    return result;
}

void SemanticSolver::get_neighbors(point p, point* out, int& out_count) {
    out_count = 0;
    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};

    for (int i = 0; i < 4; ++i) {
        point np(p.x + dr[i], p.y + dc[i]);
        if (!is_wall(np.x, np.y)) {
            out[out_count++] = np;
        }
    }
}

SimpleVector<point> SemanticSolver::bfs_path(point start, point end,
                                             const SimpleVector<point>& obstacles,
                                             int initial_dir) {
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

    struct BfsPathCacheEntry {
        bool valid;
        uint32_t hash;
        point start;
        point end;
        int8_t initial_dir;
        int obstacle_count;
        point obstacles[MAX_BOXES * 2];
        SimpleVector<point> path;

        BfsPathCacheEntry()
            : valid(false),
              hash(0),
              start(-1, -1),
              end(-1, -1),
              initial_dir(-1),
              obstacle_count(0),
              path(0) {
            for (int i = 0; i < MAX_BOXES * 2; ++i) {
                obstacles[i] = point(-1, -1);
            }
        }
    };

    static BfsPathCacheEntry s_bfs_path_cache[256];
    static int s_bfs_path_cache_next = 0;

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

    auto bfs_path_cache_matches = [&](const BfsPathCacheEntry& e) -> bool {
        if (!e.valid || e.hash != path_hash) return false;
        if (!(e.start == start) || !(e.end == end)) return false;
        if (e.initial_dir != normalized_initial_dir) return false;
        if (e.obstacle_count != obstacles.size) return false;
        for (int i = 0; i < obstacles.size && i < MAX_BOXES * 2; ++i) {
            if (!(e.obstacles[i] == obstacles[i])) return false;
        }
        return true;
    };

    for (int ci = 0;
         ci < (int)(sizeof(s_bfs_path_cache) / sizeof(s_bfs_path_cache[0]));
         ++ci) {
        const BfsPathCacheEntry& e = s_bfs_path_cache[ci];
        if (bfs_path_cache_matches(e)) {
            return e.path;
        }
    }

    auto store_bfs_path_cache = [&](const SimpleVector<point>& path) {
        BfsPathCacheEntry& e = s_bfs_path_cache[s_bfs_path_cache_next];
        s_bfs_path_cache_next =
            (s_bfs_path_cache_next + 1) %
            (int)(sizeof(s_bfs_path_cache) / sizeof(s_bfs_path_cache[0]));
        e.valid = true;
        e.hash = path_hash;
        e.start = start;
        e.end = end;
        e.initial_dir = (int8_t)normalized_initial_dir;
        e.obstacle_count = obstacles.size;
        for (int i = 0; i < MAX_BOXES * 2; ++i) {
            e.obstacles[i] = (i < obstacles.size) ? obstacles[i] : point(-1, -1);
        }
        e.path = path;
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

    auto blocked = [&](point p) -> bool {
        if (p.x < 0 || p.x >= rows || p.y < 0 || p.y >= cols) return true;
        if (is_wall(p.x, p.y)) return true;
        for (int k = 0; k < obstacles.size; ++k) {
            if (obstacles[k] == p) return true;
        }
        return false;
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
    static BfsOpenState open_states[32 * 32 * 5 * 2];
    int open_count = 0;
    open_states[open_count++] = {start, (int8_t)start_dir};

    auto walk_metric_cost = [&](int steps, int turns) -> int {
        return steps * PLAN_COST_MOVE_STEP + turns * CLASSIC_TURN_PENALTY;
    };

    auto open_state_better = [&](const BfsOpenState& a,
                                 const BfsOpenState& b) -> bool {
        int sa = best_steps[a.p.x][a.p.y][a.dir];
        int sb = best_steps[b.p.x][b.p.y][b.dir];
        int ta = best_turns[a.p.x][a.p.y][a.dir];
        int tb = best_turns[b.p.x][b.p.y][b.dir];
        int ca = walk_metric_cost(sa, ta);
        int cb = walk_metric_cost(sb, tb);
        if (ca != cb) return ca < cb;
        if (ta != tb) return ta < tb;
        if (sa != sb) return sa < sb;
        if (a.p.x != b.p.x) return a.p.x < b.p.x;
        if (a.p.y != b.p.y) return a.p.y < b.p.y;
        return a.dir < b.dir;
    };

    while (true) {
        point curr(-1, -1);
        int curr_dir = -1;
        int best_open_index = -1;
        for (int i = 0; i < open_count; ++i) {
            BfsOpenState st = open_states[i];
            if (closed[st.p.x][st.p.y][st.dir]) continue;
            if (best_steps[st.p.x][st.p.y][st.dir] >= INF) continue;
            if (best_open_index < 0 ||
                open_state_better(st, open_states[best_open_index])) {
                best_open_index = i;
            }
        }

        if (best_open_index < 0) break;
        curr = open_states[best_open_index].p;
        curr_dir = open_states[best_open_index].dir;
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
            int next_cost = walk_metric_cost(next_steps, next_turns);
            int prev_cost = walk_metric_cost(best_steps[next.x][next.y][d],
                                             best_turns[next.x][next.y][d]);
            if (next_cost > prev_cost ||
                (next_cost == prev_cost &&
                 (next_turns > best_turns[next.x][next.y][d] ||
                  (next_turns == best_turns[next.x][next.y][d] &&
                   next_steps >= best_steps[next.x][next.y][d])))) {
                continue;
            }
            best_steps[next.x][next.y][d] = next_steps;
            best_turns[next.x][next.y][d] = next_turns;
            parent[next.x][next.y][d] = curr;
            parent_dir[next.x][next.y][d] = (int8_t)curr_dir;
            if (open_count < (int)(sizeof(open_states) / sizeof(open_states[0]))) {
                open_states[open_count++] = {next, (int8_t)d};
            }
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

    point neighbors[4];
    int neighbor_count = 0;
    get_neighbors(target_pos, neighbors, neighbor_count);
    for (int n = 0; n < neighbor_count; ++n) {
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

    SimpleVector<point> object_obstacles;
    for (int k = 0; k < obstacles.size; ++k) {
        if (obstacles[k] == target_pos) continue;
        object_obstacles.push_back(obstacles[k]);
    }

    int object_cost = best_cost + 1;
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

bool SemanticSolver::semantic_has_unverified_objects() const {
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && !boxes[i].verified) return true;
    }
    for (int i = 0; i < target_count; ++i) {
        if (!targets[i].verified) return true;
    }
    return false;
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

    int observed_total =
        (active_box_count - unverified_boxes) +
        (target_count - unverified_targets);
    int required_observed = active_box_count + target_count - 1;
    if (observed_total < required_observed) {
        return false;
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
    // Phase 1 must observe the remaining IDs instead of assuming that the last
    // unobserved box and target are a pair.
    (void)infer_box_slot;
    (void)infer_target_slot;
    if (inferred_box_idx) *inferred_box_idx = -1;
    if (inferred_target_idx) *inferred_target_idx = -1;
    return false;

#if 0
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
    // 闁糕晞妗ㄧ花顒勬儎閸涘﹥绨氶悷娆忓€搁惂鍌炴儍閸曨垱锛旈柛鏍ф噹閸ㄧ晫鈧鐔槐浼存煀瀹ュ拋鍤犻悷娆忓???letter闁愁偅濡縤git 闁搞儱鎼悾楣冩晬?
    // 閻熸瑥鍊搁惂鍌炲礆妫颁胶顏???slot 闁汇劌瀚鍫⑩偓娑欏姇濮樸劑寮冲Δ鍐︿粵閻庣數鎳撶花鏌ユ儎椤旂晫鍨奸悗娑櫭﹢顏堟晬閸繂鍐€濞戞柨顑勭€规娊鎮炵拋鍦???
    // confirmed[k] = max(缂佺姾绮鹃～鍥┾偓鐢靛枑??? 闁烩晩鍠楅悥锝囨喆閸屾氨妾???
    // ???sum(confirmed[k]) == active_box_count 闁哄啳顔愮槐婵嬪箥閳ь剟寮?real_id ???
    // 闁轰椒鍗抽崳娲礆閸℃顏寸€瑰憡褰冮悾顒勫礂閵娧€鈧鈧鐔槐婵嬪礈閳衡偓缂嶆垿寮甸鍥舵綆閻庣數鍠撴晶鍧楀传娴ｇ璁查梺顐ｄ亢缁诲啴骞掗幒妤佺彑婵炲娲樼敮褰掑棘椤撴壕鍋?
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
#endif
}

bool SemanticSolver::plan_next_semantic_observation(ObservationPlan* plan) {
    if (!plan) return false;

    apply_semantic_closure_inference();

    ObservationPlan best_plan;
    ObservationPlan fallback_plan;
    bool has_reachable = false;
    bool has_fallback = false;
    bool has_pending = false;

    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active && !boxes[i].verified) {
            has_pending = true;
            break;
        }
    }
    if (!has_pending) {
        for (int i = 0; i < target_count; ++i) {
            if (!targets[i].verified) {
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

    auto plan_rank = [&](const ObservationPlan& candidate, bool reachable) -> int {
        bool is_box = (candidate.type == ObservationTargetType::BOX);
        int retry_penalty = semantic_observation_retry_penalty(is_box, candidate.index);
        if (reachable) {
            if (candidate.path_cost == 0) {
                return retry_penalty + (is_box ? 0 : 1);
            }
            int object_cost = candidate.object_path_cost;
            if (object_cost >= 999999) object_cost = candidate.path_cost + 1;
            return object_cost * 1000000
                 + candidate.path_cost * 1000
                 + retry_penalty
                 + (is_box ? 0 : 1);
        }

        return heuristic(player, candidate.target_pos) * 10000
             + retry_penalty
             + (is_box ? 0 : 1);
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

        if (find_best_observation_plan_for_target(player,
                                                  boxes[i].pos,
                                                  obstacles,
                                                  &candidate)) {
            int candidate_rank = plan_rank(candidate, true);
            int best_rank = has_reachable ? plan_rank(best_plan, true) : 999999999;
            if (!has_reachable || candidate_rank < best_rank) {
                best_plan = candidate;
                has_reachable = true;
            }
        } else {
            int candidate_rank = plan_rank(candidate, false);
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

        if (find_best_observation_plan_for_target(player,
                                                  targets[i].pos,
                                                  obstacles,
                                                  &candidate)) {
            int candidate_rank = plan_rank(candidate, true);
            int best_rank = has_reachable ? plan_rank(best_plan, true) : 999999999;
            if (!has_reachable || candidate_rank < best_rank) {
                best_plan = candidate;
                has_reachable = true;
            }
        } else {
            int candidate_rank = plan_rank(candidate, false);
            int fallback_rank = has_fallback ? plan_rank(fallback_plan, false) : 999999999;
            if (!has_fallback || candidate_rank < fallback_rank) {
                fallback_plan = candidate;
                has_fallback = true;
            }
        }
    }

    if (has_reachable) {
        ObservationPlan enroute_plan;
        int enroute_path_index = -1;
        int enroute_near_dist = -1;
        if (semantic_find_enroute_observation(best_plan,
                                              true,
                                              &enroute_plan,
                                              &enroute_path_index,
                                              &enroute_near_dist)) {
            SDBG_LOG("[OBS-P1] select enroute type=%s idx=%d observe=(%d,%d) planned_type=%s planned_idx=%d path_idx=%d near=%d\n",
                       enroute_plan.type == ObservationTargetType::BOX ? "box" : "target",
                       enroute_plan.index,
                       enroute_plan.observe_pos.x + 1,
                       enroute_plan.observe_pos.y + 1,
                       best_plan.type == ObservationTargetType::BOX ? "box" : "target",
                       best_plan.index,
                       enroute_path_index,
                       enroute_near_dist);
            *plan = enroute_plan;
            return true;
        }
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

bool SemanticSolver::semantic_find_current_observation(ObservationPlan* out_plan) {
    if (!out_plan) return false;

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    ObservationPlan best_plan;
    bool has_best = false;
    int best_rank = 999999999;

    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active || boxes[b].verified) continue;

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

        int rank = semantic_observation_retry_penalty(true, b) * 100
                 + (boxes[b].id >= 'A' && boxes[b].id <= 'J' ? boxes[b].id - 'A' : b);
        if (!has_best || rank < best_rank) {
            best_plan = candidate;
            best_rank = rank;
            has_best = true;
        }
    }

    for (int t = 0; t < target_count; ++t) {
        if (targets[t].verified) continue;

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

        int rank = 50000
                 + semantic_observation_retry_penalty(false, t) * 100
                 + (targets[t].id >= '0' && targets[t].id <= '9' ? targets[t].id - '0' : t);
        if (!has_best || rank < best_rank) {
            best_plan = candidate;
            best_rank = rank;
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
        if (targets[i].pos == pos) return targets[i].verified;
    }
    return false;
}

bool SemanticSolver::semantic_should_defer_bomb_for_observation(
    int next_observation_cost) const {
    if (game_mode == GAME_MODE_CLASSIC) return false;

    bool has_unverified_box = false;
    bool has_unverified_target = false;
    bool has_adjacent_unverified = false;
    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active || boxes[b].verified) continue;
        has_unverified_box = true;
        if (abs(player.x - boxes[b].pos.x) +
            abs(player.y - boxes[b].pos.y) == 1) has_adjacent_unverified = true;
    }
    for (int t = 0; t < target_count; ++t) {
        if (targets[t].verified) continue;
        has_unverified_target = true;
        if (abs(player.x - targets[t].pos.x) +
            abs(player.y - targets[t].pos.y) == 1) has_adjacent_unverified = true;
    }
    if (!has_unverified_box && !has_unverified_target) return false;
    if (has_adjacent_unverified) return true;
    return next_observation_cost < SEMANTIC_ROLL_PREID_MIN_OBS_COST;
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
    if (!plan.exists || !plan.reachable || plan.skip_inference) return false;
    if (plan.path.size <= 1) return false;

    ObservationPlan best_obj_plan;
    int best_path_index = -1;
    int best_near_dist = 999999;
    int best_rank = 999999999;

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

        int rank = near_cost * 10000
                 + near_dist * 1000
                 + candidate.path_cost * 10
                 + (boxes[b].id >= 'A' ? boxes[b].id - 'A' : b);
        if (rank >= best_rank) continue;

        best_obj_plan = candidate;
        best_path_index = near_index;
        best_near_dist = near_dist;
        best_rank = rank;
    }

    if (include_targets) {
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].verified) continue;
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

            int rank = near_cost * 10000
                     + near_dist * 1000
                     + candidate.path_cost * 10
                     + 500
                     + (targets[t].id >= '0' && targets[t].id <= '9'
                            ? targets[t].id - '0'
                            : t);
            if (rank >= best_rank) continue;

            best_obj_plan = candidate;
            best_path_index = near_index;
            best_near_dist = near_dist;
            best_rank = rank;
        }
    }

    if (best_path_index <= 0 || !best_obj_plan.exists) return false;

    *out_plan = best_obj_plan;
    if (out_path_index) *out_path_index = best_path_index;
    if (out_near_dist) *out_near_dist = best_near_dist;
    return true;
}

bool SemanticSolver::semantic_try_phase1_enroute_observation_prefix(const ObservationPlan& plan) {
    if (game_mode == GAME_MODE_CLASSIC) return false;

    ObservationPlan best_plan;
    int best_path_index = -1;
    int best_near_dist = -1;
    if (!semantic_find_enroute_observation(plan,
                                           true,
                                           &best_plan,
                                           &best_path_index,
                                           &best_near_dist)) {
        return false;
    }

    SimpleVector<Action> prefix(0);
    for (int k = 1; k < best_plan.path.size; ++k) {
        Action act;
        act.type = ActionType::MOVE;
        act.pos = best_plan.path[k];
        prefix.push_back(act);
    }
    if (prefix.empty()) return false;

    point observe_pos = best_plan.observe_pos;
    SDBG_LOG("[OBS-P1] enroute observe-first type=%s idx=%d observe=(%d,%d) prefix_actions=%d planned_type=%s planned_idx=%d path_idx=%d near=%d\n",
               best_plan.type == ObservationTargetType::BOX ? "box" : "target",
               best_plan.index,
               observe_pos.x + 1,
               observe_pos.y + 1,
               prefix.size,
               plan.type == ObservationTargetType::BOX ? "box" : "target",
               plan.index,
               best_path_index,
               best_near_dist);

    if (!execute_plan_step_by_step(prefix)) {
        return false;
    }
    player = observe_pos;
    capture_replay_frame();
    print_grid();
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

    SimpleVector<point> obstacles;
    build_identification_obstacles(obstacles);

    point best_wall(-1, -1);
    int best_score = -CLASSIC_INF_COST;
    int best_reachable = 0;
    int best_blocked_reachable = 0;
    int best_bomb_cost = CLASSIC_INF_COST;
    int evaluated = 0;

    auto observation_reachable_after_bomb =
        [&](point object_pos, int* out_cost) -> bool {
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

    for (int r = 1; r < rows - 1; ++r) {
        for (int c = 1; c < cols - 1; ++c) {
            point wall(r, c);
            if (!is_wall(wall.x, wall.y)) continue;
            if (evaluated >= SEMANTIC_OBSERVE_BOMB_CAND_LIMIT) break;

            int wall_bomb_cost = CLASSIC_INF_COST;
            int wall_bomb_idx = -1;
            SubtaskResult wall_bomb_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            for (int b = 0; b < bomb_count; ++b) {
                SubtaskResult direct =
                    {false, 0, -1, point(), SimpleVector<Action>(0), point()};
                SubtaskResult bomb_res =
                    build_direct_bomb_push_plan(bombs[b], wall, &direct)
                        ? direct
                        : solve_subtask_by_pos(bombs[b], wall);
                if (!bomb_res.success) continue;
                int cost = score_subtask_result(bomb_res);
                if (cost < wall_bomb_cost) {
                    wall_bomb_cost = cost;
                    wall_bomb_idx = b;
                    wall_bomb_res = bomb_res;
                }
            }
            if (wall_bomb_idx < 0) continue;

            SimpleVector<point> removed = simulate_blast_inplace(wall);
            if (removed.empty()) continue;

            point saved_player = player;
            point saved_bombs[MAX_BOXES];
            int saved_bomb_count = bomb_count;
            for (int b = 0; b < saved_bomb_count; ++b) {
                saved_bombs[b] = bombs[b];
            }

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
                }
            }
            for (int ti = 0; ti < target_count; ++ti) {
                if (targets[ti].verified) continue;
                int obs_cost = CLASSIC_INF_COST;
                if (observation_reachable_after_bomb(targets[ti].pos, &obs_cost)) {
                    ++reachable_count;
                    if (blocked_plan.type == ObservationTargetType::TARGET &&
                        blocked_plan.index == ti) {
                        blocked_reachable = 1;
                    }
                    if (obs_cost < CLASSIC_INF_COST) total_obs_cost += obs_cost;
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
            invalidate_planning_caches_after_state_change();

            if (reachable_count <= 0) continue;

            ++evaluated;
            int score = reachable_count * 100000
                      + blocked_reachable * 20000
                      - wall_bomb_cost * 20
                      - total_obs_cost
                      - heuristic(wall, blocked_plan.target_pos);
            if (score > best_score ||
                (score == best_score && wall_bomb_cost < best_bomb_cost)) {
                best_score = score;
                best_wall = wall;
                best_reachable = reachable_count;
                best_blocked_reachable = blocked_reachable;
                best_bomb_cost = wall_bomb_cost;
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
    SDBG_LOG("[OBS-BOMB] choose wall0=(%d,%d) wall1=(%d,%d) reachable=%d blocked=%d score=%d bomb_cost=%d eval=%d\n",
               best_wall.x, best_wall.y,
               best_wall.x + 1, best_wall.y + 1,
               best_reachable,
               best_blocked_reachable,
               best_score,
               best_bomb_cost,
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
    // 鍙屾憚鏋舵瀯锛氱墿浣撳拰鏁板瓧妯″瀷濮嬬粓鍒嗗埆灏辩华锛屾棤闇€鍒囨崲
    (void)is_box; (void)target_pos; (void)observe_pos;
}

static bool observation_wait_model_ready(bool is_box, uint32_t timeout_ms)
{
    // 鍙屾憚鏋舵瀯锛氬弻妯″瀷濮嬬粓灏辩华
    (void)is_box; (void)timeout_ms;
    return true;
}

} // namespace

// ============================================================
// 旋转陀螺仪漂移补偿 (2026-06-03) — 前向声明
// 详细定义见文件下方 normalize_heading_deg_local() 之后。
// execute_observation_turn() 在 4022 行就调用, 必须先把声明放前面。
// ============================================================
#if ENABLE_TURN_DRIFT_CORRECTION
// speed_control.c::PID_thread_entry_1 每 5ms 调一次, 喂 ENCODER_5 增量给我们
// 累加 (取反对齐 "推车向前为正" 约定, 跟原 encoder_Follower1_speed 一致)
// 用 extern "C" 是因为 speed_control.c 是 C 文件, 必须 C-linkage
extern "C" void solver_on_enc5_tick(int32_t delta);
static inline void solver_record_turn_anchor(void);
static void solver_apply_turn_drift_correction(const char* reason_tag);
#endif

bool SemanticSolver::execute_observation_turn(point target_pos, const char* pause_reason) {
    if (dry_run) {
        solver_log("dry_run: skip turn to (%d,%d)", target_pos.x + 1, target_pos.y + 1);
        return true;
    }

#if ENABLE_TURN_DRIFT_CORRECTION
    // 旋转开始瞬间记录: 右从动轮编码器积分 + 当前 current_angle
    // (摄像头识别完成后会调 solver_apply_turn_drift_correction 归位)
    solver_record_turn_anchor();
#endif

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
        // 先走行(垂直),再走列(水平)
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
        // 先走列(水平),再走行(垂直)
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
        
        // 确定入口方向以做偏好选择
        bool prefer_row_first = true;
        if (result.size >= 2) {
            point prev = result[result.size - 2];
            point curr = result[result.size - 1];
            // 如果之前在垂直移动(行变),继续时优先走行优先
            prefer_row_first = (curr.x != prev.x);
        }
        
        // 先试最远可达点(贪心)
        for (int j = path.size - 1; j >= i + 2; --j) {
            int dr = path[j].x - path[i].x;
            int dc = path[j].y - path[i].y;

            // 先按偏好方向走
            if (validate_L_path(path[i], path[j], prefer_row_first, obstacles)) {
                best_j = j;
                best_row_first = prefer_row_first;
                break;
            }
            // 再尝试替代方向
            if (validate_L_path(path[i], path[j], !prefer_row_first, obstacles)) {
                best_j = j;
                best_row_first = !prefer_row_first;
                break;
            }
        }
        
        if (best_j > 0) {
            // 输出 L 形路径的中间点(起点已在结果中)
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
            // 此处无法优化,前进 1 步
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
        const Action& action = path.data[i];
        if (action.type == ActionType::MOVE) {
            distance += manhattan(sim_player, action.pos);
            sim_player = action.pos;
        } else if (action.type == ActionType::PUSH) {
            int push_steps = manhattan(sim_player, action.player_to);
            if (push_steps <= 0) push_steps = manhattan(action.player_to, action.pos);
            if (push_steps <= 0) push_steps = 1;
            distance += push_steps;
            sim_player = action.player_to;
        } else if (action.type == ActionType::EXPLODE) {
            sim_player = action.player_to;
        }
    }
    return distance;
}

int SemanticSolver::score_vehicle_turns(const SimpleVector<Action>& path) const {
    int turns = 0;
    int last_dir = -1;
    point sim_player = player;
    for (int i = 0; i < path.size; ++i) {
        const Action& action = path.data[i];
        point next_player = sim_player;
        if (action.type == ActionType::MOVE) {
            next_player = action.pos;
        } else if (action.type == ActionType::PUSH) {
            next_player = action.player_to;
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
    PROF_SCOPE(PROF_SCORE);
    int cost = 0;
    int initial_walk = 0;
    bool before_first_push = true;
    int last_push_dir = -1;
    int push_segment_count = 0;  // 独立 PUSH 段计数（中间穿插 MOVE 即为新段）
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
            // 进入新 PUSH 段：如果上一动作是 PUSH（同方向连续推）则不计数
            bool new_segment = (i == 0) || (path.data[i - 1].type != ActionType::PUSH);
            if (new_segment) ++push_segment_count;

            before_first_push = false;
            int push_steps = manhattan(sim_player, a.player_to);
            if (push_steps <= 0) push_steps = manhattan(a.player_to, a.pos);
            if (push_steps <= 0) push_steps = 1;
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
            // 爆炸本身不移动小车;之前的 bomb 推已经付过移动代价。
            before_first_push = false;
            sim_player = a.player_to;
        }
    }

    if (PLAN_COST_INITIAL_WALK_FACTOR > 0) {
        cost += initial_walk * PLAN_COST_INITIAL_WALK_FACTOR;
    }

    // 复合推惩罚：≥2 个 PUSH 段（即"中间穿插 MOVE"的 L 型/Z 型复合推），
    // 每多一段 +PLAN_COST_COMPOUND_PUSH_PENALTY。1-step lookahead 容易
    // 误选"先做复合推让 player 停在目标附近"的策略，本惩罚让 cost_now
    // 本身更贴合"推一次到位的简单推优于绕路复合推"的人工直觉。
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

    auto path_dir = [&](point a, point b) -> int {
        int dr0 = b.x - a.x;
        int dc0 = b.y - a.y;
        if (dr0 < 0) return 0;
        if (dr0 > 0) return 1;
        if (dc0 < 0) return 2;
        if (dc0 > 0) return 3;
        return -1;
    };
    auto turn_score = [&](const point* pts, int n) -> int {
        int turns = 0;
        int last_dir = -1;
        for (int i = 1; i < n; ++i) {
            int d = path_dir(pts[i - 1], pts[i]);
            if (last_dir >= 0 && d >= 0 && d != last_dir) ++turns;
            if (d >= 0) last_dir = d;
        }
        return turns;
    };
    auto emit_l = [&](point from, point to, bool row_first, point* out_pts) -> int {
        int dr0 = to.x - from.x;
        int dc0 = to.y - from.y;
        int sr = (dr0 > 0) ? 1 : ((dr0 < 0) ? -1 : 0);
        int sc = (dc0 > 0) ? 1 : ((dc0 < 0) ? -1 : 0);
        int n = 0;
        point pos = from;
        out_pts[n++] = pos;
        if (row_first) {
            for (int r = 0; r < abs(dr0); ++r) {
                pos.x += sr;
                out_pts[n++] = pos;
            }
            for (int c = 0; c < abs(dc0); ++c) {
                pos.y += sc;
                out_pts[n++] = pos;
            }
        } else {
            for (int c = 0; c < abs(dc0); ++c) {
                pos.y += sc;
                out_pts[n++] = pos;
            }
            for (int r = 0; r < abs(dr0); ++r) {
                pos.x += sr;
                out_pts[n++] = pos;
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
        int best_score = turn_score(current_pts, current_n);

        point best_l[4];
        int best_n = 0;
        for (int rf = 0; rf < 2; ++rf) {
            bool row_first = (rf == 0);
            if (!validate_L_path(from, to, row_first, obstacles)) continue;
            point cand_l[4];
            int cand_l_n = emit_l(from, to, row_first, cand_l);
            if (cand_l_n != 4) continue;
            point cand_pts[6];
            int cand_n = 0;
            if (w > 0) cand_pts[cand_n++] = walk_path[w - 1];
            for (int k = 0; k < cand_l_n; ++k) cand_pts[cand_n++] = cand_l[k];
            if (w + 4 < walk_path.size) cand_pts[cand_n++] = walk_path[w + 4];
            int cand_score = turn_score(cand_pts, cand_n);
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

int SemanticSolver::estimate_phase2_sequence_cost(const SimpleVector<int>& pending_tasks,
                                                  int depth_limit,
                                                  int* best_next_map_idx) {
    if (best_next_map_idx) *best_next_map_idx = -1;
    if (pending_tasks.empty()) return 0;
    if (pending_tasks.size > MAX_BOXES) return CLASSIC_INF_COST;
    if (depth_limit > PHASE2_SEQUENCE_LOOKAHEAD_DEPTH) {
        depth_limit = PHASE2_SEQUENCE_LOOKAHEAD_DEPTH;
    }
    if (depth_limit <= 0) {
        return estimate_remaining_assignment_cost(pending_tasks, -1, player,
                                                  best_next_map_idx);
    }

    struct Phase2SequenceMemoEntry {
        bool valid;
        uint32_t hash;
        uint32_t environment_hash;
        uint32_t state_epoch;
        int depth_limit;
        int pending_count;
        int pending[MAX_BOXES];
        point player_pos;
        int box_count;
        point box_pos[MAX_BOXES];
        bool box_active[MAX_BOXES];
        int target_count;
        point target_pos[MAX_TARGETS];
        int mapping_count;
        char mapping_box[MAX_BOXES];
        char mapping_target[MAX_BOXES];
        int bomb_count;
        point bomb_pos[MAX_BOXES];
        int cost;
        int best_next;

        Phase2SequenceMemoEntry()
            : valid(false), hash(0), environment_hash(0), state_epoch(0),
              depth_limit(0), pending_count(0), player_pos(-1, -1),
              box_count(0), target_count(0), mapping_count(0), bomb_count(0),
              cost(CLASSIC_INF_COST), best_next(-1) {
            for (int i = 0; i < MAX_BOXES; ++i) {
                pending[i] = -1;
                box_pos[i] = point(-1, -1);
                box_active[i] = false;
                mapping_box[i] = 0;
                mapping_target[i] = 0;
                bomb_pos[i] = point(-1, -1);
            }
            for (int i = 0; i < MAX_TARGETS; ++i) target_pos[i] = point(-1, -1);
        }
    };

    static Phase2SequenceMemoEntry s_phase2_sequence_memo[256];
    static int s_phase2_sequence_memo_next = 0;

    uint32_t environment_hash = 2166136261u;
    auto mix_environment = [&](uint32_t v) {
        environment_hash ^= v;
        environment_hash *= 16777619u;
    };
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            mix_environment((uint32_t)(uint8_t)grid[r][c]);
        }
    }
    mix_environment((uint32_t)bomb_count);
    for (int i = 0; i < bomb_count && i < MAX_BOXES; ++i) {
        mix_environment((uint32_t)(uint8_t)bombs[i].x);
        mix_environment((uint32_t)(uint8_t)bombs[i].y);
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
    mix_u32(planning_state_epoch);
    mix_u32(environment_hash);
    mix_u32((uint32_t)depth_limit);
    mix_u32((uint32_t)pending_tasks.size);
    for (int i = 0; i < pending_tasks.size; ++i) mix_u32((uint32_t)pending_tasks[i]);
    mix_point(player);
    mix_u32((uint32_t)box_count);
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        mix_u32(boxes[b].active ? 1u : 0u);
        mix_point(boxes[b].pos);
    }
    mix_u32((uint32_t)target_count);
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) mix_point(targets[t].pos);
    mix_u32((uint32_t)mapping_count);
    for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
        mix_u32((uint32_t)(uint8_t)mapping[m].box);
        mix_u32((uint32_t)(uint8_t)mapping[m].target);
    }

    auto memo_matches = [&](const Phase2SequenceMemoEntry& e) -> bool {
        if (!e.valid || e.hash != seq_hash || e.environment_hash != environment_hash ||
            e.state_epoch != planning_state_epoch || e.depth_limit != depth_limit) return false;
        if (e.pending_count != pending_tasks.size || !(e.player_pos == player) ||
            e.box_count != box_count || e.target_count != target_count ||
            e.mapping_count != mapping_count || e.bomb_count != bomb_count) return false;
        for (int i = 0; i < pending_tasks.size; ++i) {
            if (e.pending[i] != pending_tasks[i]) return false;
        }
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            if (e.box_active[b] != boxes[b].active || !(e.box_pos[b] == boxes[b].pos)) return false;
        }
        for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
            if (!(e.target_pos[t] == targets[t].pos)) return false;
        }
        for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
            if (e.mapping_box[m] != mapping[m].box ||
                e.mapping_target[m] != mapping[m].target) return false;
        }
        for (int i = 0; i < bomb_count && i < MAX_BOXES; ++i) {
            if (!(e.bomb_pos[i] == bombs[i])) return false;
        }
        return true;
    };

    for (int i = 0; i < 256; ++i) {
        const Phase2SequenceMemoEntry& e = s_phase2_sequence_memo[i];
        if (memo_matches(e)) {
            if (best_next_map_idx) *best_next_map_idx = e.best_next;
            return e.cost;
        }
    }

    auto store_memo = [&](int cost, int best_next) {
        Phase2SequenceMemoEntry& e = s_phase2_sequence_memo[s_phase2_sequence_memo_next];
        s_phase2_sequence_memo_next = (s_phase2_sequence_memo_next + 1) % 256;
        e.valid = true;
        e.hash = seq_hash;
        e.environment_hash = environment_hash;
        e.state_epoch = planning_state_epoch;
        e.depth_limit = depth_limit;
        e.pending_count = pending_tasks.size;
        e.player_pos = player;
        e.box_count = box_count;
        e.target_count = target_count;
        e.mapping_count = mapping_count;
        e.bomb_count = bomb_count;
        for (int i = 0; i < MAX_BOXES; ++i) {
            e.pending[i] = i < pending_tasks.size ? pending_tasks[i] : -1;
            e.box_pos[i] = i < box_count ? boxes[i].pos : point(-1, -1);
            e.box_active[i] = i < box_count ? boxes[i].active : false;
            e.mapping_box[i] = i < mapping_count ? mapping[i].box : 0;
            e.mapping_target[i] = i < mapping_count ? mapping[i].target : 0;
            e.bomb_pos[i] = i < bomb_count ? bombs[i] : point(-1, -1);
        }
        for (int i = 0; i < MAX_TARGETS; ++i) {
            e.target_pos[i] = i < target_count ? targets[i].pos : point(-1, -1);
        }
        e.cost = cost;
        e.best_next = best_next;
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
        if (box_pos.x < 0 || target_pos.x < 0 ||
            box_reached_completion_target(bi, box_pos)) continue;

        SubtaskResult res = solve_subtask(mapping[m].box, m);
        if (!res.success) continue;
        int immediate = score_box_subtask_result(res, box_pos, target_pos);
        if (immediate >= CLASSIC_INF_COST) continue;

        point saved_player = player;
        point saved_box_pos[MAX_BOXES];
        bool saved_box_active[MAX_BOXES];
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            saved_box_pos[b] = boxes[b].pos;
            saved_box_active[b] = boxes[b].active;
        }
        boxes[bi].pos = res.new_box_pos;
        if (box_reached_completion_target(bi, res.new_box_pos) ||
            res.new_box_pos == target_pos) boxes[bi].active = false;
        player = res.new_player_pos;
        s_cached_goal_target = {-1, -1};

        SimpleVector<int> next_pending;
        for (int k = 0; k < pending_tasks.size; ++k) {
            if (pending_tasks[k] != m) next_pending.push_back(pending_tasks[k]);
        }
        int tail = next_pending.empty()
            ? 0
            : estimate_phase2_sequence_cost(next_pending, depth_limit - 1, RT_NULL);
        int score = tail >= CLASSIC_INF_COST ? CLASSIC_INF_COST : immediate + tail;

        player = saved_player;
        for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
            boxes[b].pos = saved_box_pos[b];
            boxes[b].active = saved_box_active[b];
        }
        s_cached_goal_target = {-1, -1};
        if (score < best_score) {
            best_score = score;
            best_next = m;
        }
    }

    if (best_next_map_idx) *best_next_map_idx = best_next;
    store_memo(best_score, best_next);
    return best_score;
}

int SemanticSolver::estimate_phase2_after_task_cost(
    const SimpleVector<int>& pending_tasks,
    int completed_map_idx,
    const SubtaskResult& completed_res,
    int* best_next_map_idx) {
    if (best_next_map_idx) *best_next_map_idx = -1;
    int bi = get_box_index_by_map_idx(completed_map_idx);
    if (bi < 0 || bi >= box_count) {
        return estimate_remaining_assignment_cost(pending_tasks, completed_map_idx,
                                                  completed_res.new_player_pos,
                                                  best_next_map_idx);
    }

    point target_pos = get_target_pos_by_map_idx(completed_map_idx);
    point saved_player = player;
    point saved_box_pos[MAX_BOXES];
    bool saved_box_active[MAX_BOXES];
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        saved_box_pos[b] = boxes[b].pos;
        saved_box_active[b] = boxes[b].active;
    }

    boxes[bi].pos = completed_res.new_box_pos;
    if (box_reached_completion_target(bi, completed_res.new_box_pos) ||
        completed_res.new_box_pos == target_pos) boxes[bi].active = false;
    player = completed_res.new_player_pos;
    s_cached_goal_target = {-1, -1};

    SimpleVector<int> next_pending;
    for (int k = 0; k < pending_tasks.size; ++k) {
        if (pending_tasks[k] != completed_map_idx) next_pending.push_back(pending_tasks[k]);
    }
    int total = next_pending.empty()
        ? 0
        : estimate_phase2_sequence_cost(next_pending,
                                        PHASE2_SEQUENCE_LOOKAHEAD_DEPTH,
                                        best_next_map_idx);

    player = saved_player;
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        boxes[b].pos = saved_box_pos[b];
        boxes[b].active = saved_box_active[b];
    }
    s_cached_goal_target = {-1, -1};
    return total;
}

int SemanticSolver::semantic_estimate_pending_total_cost(
    const SimpleVector<int>& pending_tasks,
    bool* all_solvable) {
    if (all_solvable) *all_solvable = true;
    int total = 0;
    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;
        SubtaskResult res = solve_subtask(mapping[m].box, m);
        if (!res.success) {
            if (all_solvable) *all_solvable = false;
            return CLASSIC_INF_COST;
        }
        int cost = score_box_subtask_result(res, box_pos, target_pos);
        if (cost >= CLASSIC_INF_COST || total >= CLASSIC_INF_COST - cost) {
            if (all_solvable) *all_solvable = false;
            return CLASSIC_INF_COST;
        }
        total += cost;
    }
    return total;
}

bool SemanticSolver::semantic_try_residual_bomb_gain(
    const SimpleVector<int>& pending_tasks) {
    if (bomb_count <= 0 || pending_tasks.empty()) return false;

    bool base_solvable = false;
    int base_total = semantic_estimate_pending_total_cost(pending_tasks, &base_solvable);
    if (!base_solvable || base_total >= CLASSIC_INF_COST) base_total = CLASSIC_INF_COST;

    int preferred_map = -1;
    int preferred_before_cost = CLASSIC_INF_COST;
    SimpleVector<Task> box_tasks;
    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        point target_pos = get_target_pos_by_map_idx(m);
        if (target_pos.x >= 0) {
            box_tasks.push_back({TaskType::TASK_BOX, mapping[m].box, m,
                                 target_pos, 0, 0, 0});
        }
    }
    Task preferred_task;
    SubtaskResult preferred_res =
        {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    if (select_phase2_box_task(pending_tasks, box_tasks,
                               &preferred_task, &preferred_res)) {
        point box_pos = get_box_pos_by_map_idx(preferred_task.map_idx);
        if (box_pos.x >= 0) {
            preferred_map = preferred_task.map_idx;
            preferred_before_cost = score_box_subtask_result(
                preferred_res, box_pos, preferred_task.target);
        }
    }

    struct ResidualBombCandidate {
        point wall;
        int priority;
        uint8_t source_mask;
    };
    const uint8_t RESIDUAL_SRC_PATH = 1u << 0;
    const uint8_t RESIDUAL_SRC_NEAR_BOMB = 1u << 1;
    ResidualBombCandidate candidates[CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT];
    int candidate_count = 0;

    auto add_candidate = [&](point wall, int priority, uint8_t source_mask) {
        if (wall.x <= 0 || wall.x >= rows - 1 ||
            wall.y <= 0 || wall.y >= cols - 1 || !is_wall(wall.x, wall.y)) return;
        for (int i = 0; i < candidate_count; ++i) {
            if (candidates[i].wall == wall) {
                if (priority > candidates[i].priority) candidates[i].priority = priority;
                candidates[i].source_mask |= source_mask;
                return;
            }
        }
        if (candidate_count < CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT) {
            candidates[candidate_count++] = {wall, priority, source_mask};
            return;
        }
        int worst = 0;
        for (int i = 1; i < candidate_count; ++i) {
            if (candidates[i].priority < candidates[worst].priority) worst = i;
        }
        if (priority > candidates[worst].priority) {
            candidates[worst] = {wall, priority, source_mask};
        }
    };

    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;
        SimpleVector<point> walls = get_walls_in_path(
            astar_path_through_walls(box_pos, target_pos));
        for (int w = 0; w < walls.size; ++w) {
            add_candidate(walls[w], 2200 - w * 10, RESIDUAL_SRC_PATH);
        }
    }
    for (int bi = 0; bi < bomb_count; ++bi) {
        point bp = bombs[bi];
        for (int r = bp.x - 4; r <= bp.x + 4; ++r) {
            for (int c = bp.y - 4; c <= bp.y + 4; ++c) {
                point wall(r, c);
                int distance = heuristic(bp, wall);
                if (distance <= 4) {
                    add_candidate(wall, 700 - distance * 20,
                                  RESIDUAL_SRC_NEAR_BOMB);
                }
            }
        }
    }
    for (int a = 0; a < candidate_count - 1; ++a) {
        for (int b = a + 1; b < candidate_count; ++b) {
            if (candidates[b].priority > candidates[a].priority) {
                ResidualBombCandidate tmp = candidates[a];
                candidates[a] = candidates[b];
                candidates[b] = tmp;
            }
        }
    }

    int eval_limit = candidate_count < SEMANTIC_RESIDUAL_BOMB_EVAL_LIMIT
        ? candidate_count : SEMANTIC_RESIDUAL_BOMB_EVAL_LIMIT;
    int best_gain = 0;
    point best_wall(-1, -1);
    int best_after_total = CLASSIC_INF_COST;
    int best_bomb_cost = CLASSIC_INF_COST;
    int best_removed_count = 0;
    int best_saving = 0;
    uint8_t best_source_mask = 0;

    for (int ci = 0; ci < eval_limit; ++ci) {
        point wall = candidates[ci].wall;
        SimpleVector<point> removed = simulate_blast_inplace(wall);
        if (removed.empty()) continue;

        int route_score = CLASSIC_INF_COST;
        int route_cost = CLASSIC_INF_COST;
        int route_bomb_idx = -1;
        point route_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult direct =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            bool used_direct = build_direct_bomb_push_plan(bombs[bi], wall, &direct);
            SubtaskResult route = used_direct ? direct : solve_subtask_by_pos(bombs[bi], wall);
            if (!route.success) continue;
            int score = score_bomb_subtask_result(route, bombs[bi], wall);
            int cost = score_subtask_result(route);
            if (score < route_score || (score == route_score && cost < route_cost)) {
                route_score = score;
                route_cost = cost;
                route_bomb_idx = bi;
                route_player = route.new_player_pos;
            }
        }
        if (route_bomb_idx < 0 || route_cost >= CLASSIC_INF_COST) continue;

        point saved_bombs[MAX_BOXES];
        int saved_bomb_count = bomb_count;
        point saved_player = player;
        for (int bi = 0; bi < saved_bomb_count; ++bi) saved_bombs[bi] = bombs[bi];

        bombs[route_bomb_idx] = bombs[bomb_count - 1];
        --bomb_count;
        player = route_player;

        bool after_solvable = false;
        int after_total = semantic_estimate_pending_total_cost(pending_tasks,
                                                               &after_solvable);
        bool preferred_affected = preferred_map < 0;
        int preferred_after_cost = CLASSIC_INF_COST;
        if (preferred_map >= 0 && preferred_map < mapping_count &&
            preferred_before_cost < CLASSIC_INF_COST) {
            SubtaskResult after = solve_subtask(mapping[preferred_map].box,
                                                preferred_map);
            if (after.success) {
                point box = get_box_pos_by_map_idx(preferred_map);
                point target = get_target_pos_by_map_idx(preferred_map);
                if (box.x >= 0 && target.x >= 0) {
                    preferred_after_cost = score_box_subtask_result(after, box, target);
                    preferred_affected = preferred_after_cost < preferred_before_cost;
                }
            }
        }

        player = saved_player;
        bomb_count = saved_bomb_count;
        for (int bi = 0; bi < saved_bomb_count; ++bi) bombs[bi] = saved_bombs[bi];
        for (int ri = 0; ri < removed.size; ++ri) {
            grid[removed[ri].x][removed[ri].y] = '#';
        }

        if (!after_solvable || after_total >= CLASSIC_INF_COST || !preferred_affected) continue;
        int saving = base_total - after_total;
        int gain = saving - route_cost + removed.size * 2;
        bool path_candidate =
            (candidates[ci].source_mask & RESIDUAL_SRC_PATH) != 0;
        if (!path_candidate &&
            (gain < SEMANTIC_RESIDUAL_NEAR_BOMB_MIN_GAIN ||
             saving < route_cost * SEMANTIC_RESIDUAL_NEAR_BOMB_SAVE_RATIO)) {
            continue;
        }
        if (gain > best_gain) {
            best_gain = gain;
            best_wall = wall;
            best_after_total = after_total;
            best_bomb_cost = route_cost;
            best_removed_count = removed.size;
            best_saving = saving;
            best_source_mask = candidates[ci].source_mask;
        }
    }

    if (best_wall.x < 0 || best_gain < SEMANTIC_RESIDUAL_BOMB_MIN_GAIN) return false;
    SDBG_LOG("[BOMB-GAIN] action wall0=(%d,%d) wall1=(%d,%d) src=%u gain=%d saving=%d base=%d after=%d bomb=%d removed=%d\n",
             best_wall.x, best_wall.y, best_wall.x + 1, best_wall.y + 1,
             (unsigned)best_source_mask, best_gain, best_saving, base_total,
             best_after_total, best_bomb_cost, best_removed_count);
    if (!execute_bomb_task(best_wall, false)) return false;
    capture_replay_frame();
    print_grid();
    return true;
}

bool SemanticSolver::semantic_try_phase1_residual_bomb_gain(
    int next_observation_cost) {
#if !ENABLE_SEMANTIC_RESIDUAL_BOMB_GAIN
    (void)next_observation_cost;
    return false;
#else
    if (game_mode == GAME_MODE_CLASSIC || bomb_count <= 0 ||
        next_observation_cost < SEMANTIC_ROLL_PREID_MIN_OBS_COST ||
        semantic_should_defer_bomb_for_observation(next_observation_cost)) {
        return false;
    }

    struct ResidualBombSkipMemoEntry {
        bool valid;
        uint32_t hash;
        uint32_t state_epoch;
        int next_observation_cost;
        ResidualBombSkipMemoEntry()
            : valid(false), hash(0), state_epoch(0), next_observation_cost(0) {}
    };
    static ResidualBombSkipMemoEntry skip_memo[64];
    static int skip_memo_next = 0;

    uint32_t hash = 2166136261u;
    auto mix_u32 = [&](uint32_t v) { hash ^= v; hash *= 16777619u; };
    auto mix_point = [&](point p) {
        mix_u32((uint32_t)(uint8_t)p.x);
        mix_u32((uint32_t)(uint8_t)p.y);
    };
    mix_u32(planning_state_epoch);
    mix_u32((uint32_t)next_observation_cost);
    mix_point(player);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) mix_u32((uint32_t)(uint8_t)grid[r][c]);
    }
    for (int b = 0; b < box_count && b < MAX_BOXES; ++b) {
        mix_u32(boxes[b].active ? 1u : 0u);
        mix_u32(boxes[b].verified ? 1u : 0u);
        mix_u32((uint32_t)(uint8_t)boxes[b].real_id);
        mix_point(boxes[b].pos);
    }
    mix_u32((uint32_t)bomb_count);
    for (int b = 0; b < bomb_count && b < MAX_BOXES; ++b) mix_point(bombs[b]);
    for (int t = 0; t < target_count && t < MAX_TARGETS; ++t) {
        mix_u32(targets[t].verified ? 1u : 0u);
        mix_u32((uint32_t)(uint8_t)targets[t].real_id);
        mix_point(targets[t].pos);
    }
    for (int i = 0; i < 64; ++i) {
        if (skip_memo[i].valid && skip_memo[i].hash == hash &&
            skip_memo[i].state_epoch == planning_state_epoch &&
            skip_memo[i].next_observation_cost == next_observation_cost) return false;
    }

    int old_mapping_count = mapping_count;
    char old_mapping_box[MAX_BOXES];
    char old_mapping_target[MAX_BOXES];
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        old_mapping_box[i] = mapping[i].box;
        old_mapping_target[i] = mapping[i].target;
    }
    int known_pairs = rebuild_verified_semantic_mapping(false);
    SimpleVector<int> pending_tasks;
    for (int m = 0; m < mapping_count && known_pairs > 0; ++m) {
        point bp = get_box_pos_by_map_idx(m);
        point tp = get_target_pos_by_map_idx(m);
        int bi = get_box_index_by_map_idx(m);
        if (bp.x < 0 || tp.x < 0 ||
            (bi >= 0 && bi < box_count && box_reached_completion_target(bi, bp))) continue;
        pending_tasks.push_back(m);
    }
    bool action_taken = !pending_tasks.empty() &&
                        semantic_try_residual_bomb_gain(pending_tasks);

    mapping_count = old_mapping_count;
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        mapping[i].box = old_mapping_box[i];
        mapping[i].target = old_mapping_target[i];
    }
    if (!action_taken) {
        ResidualBombSkipMemoEntry& e = skip_memo[skip_memo_next];
        skip_memo_next = (skip_memo_next + 1) % 64;
        e.valid = true;
        e.hash = hash;
        e.state_epoch = planning_state_epoch;
        e.next_observation_cost = next_observation_cost;
    }
    return action_taken;
#endif
}

bool SemanticSolver::select_phase2_box_task(const SimpleVector<int>& pending_tasks,
                                            const SimpleVector<Task>& tasks,
                                            Task* selected,
                                            SubtaskResult* selected_result) {
    if (!selected || !selected_result) return false;

    int decision_order[MAX_BOXES];
    int decision_order_count = 0;
    bool has_decision_order = false;
#if ENABLE_PHASE2_GRAPH_RERANK
    has_decision_order = decision_rank_phase2_tasks(pending_tasks,
                                                    decision_order,
                                                    &decision_order_count);
#endif

    int ordered_task_indices[MAX_BOXES];
    int ordered_task_count = 0;
    auto add_ordered_task = [&](int task_index) {
        if (task_index < 0 || task_index >= tasks.size ||
            ordered_task_count >= MAX_BOXES) return;
        for (int i = 0; i < ordered_task_count; ++i) {
            if (ordered_task_indices[i] == task_index) return;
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
        if (tasks[ti].type == TaskType::TASK_BOX) add_ordered_task(ti);
    }

    Task best_task;
    SubtaskResult best_result = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
    int best_score = CLASSIC_INF_COST;
    int best_immediate_cost = CLASSIC_INF_COST;
    int best_remain_cost = 0;
    bool best_sequence_feasible = false;
    bool has_best = false;
    int evaluated = 0;

    for (int oi = 0; oi < ordered_task_count; ++oi) {
        int i = ordered_task_indices[oi];
        Task t = tasks[i];
        if (t.type != TaskType::TASK_BOX) continue;
        int task_box_idx = get_box_index_by_map_idx(t.map_idx);
        bool is_recent_phase1_box = phase1_recent_box_idx >= 0 &&
                                    task_box_idx == phase1_recent_box_idx;
        if (evaluated >= PHASE2_BEAM_TOPK && !is_recent_phase1_box) continue;
        ++evaluated;

        SubtaskResult res = solve_subtask(t.id, t.map_idx);
        if (!res.success && pending_tasks.size == 1) {
            res = solve_subtask_ignoring_inactive_boxes(t.id, t.map_idx);
        }
        if (!res.success) continue;

        point box_pos = get_box_pos_by_map_idx(t.map_idx);
        int immediate = score_box_subtask_result(res, box_pos, t.target);
        int best_next = -1;
        int remain = estimate_phase2_after_task_cost(pending_tasks, t.map_idx,
                                                     res, &best_next);
        bool sequence_feasible = remain < CLASSIC_INF_COST;
        if (!sequence_feasible) {
            remain = estimate_remaining_assignment_cost(pending_tasks, t.map_idx,
                                                        res.new_player_pos, &best_next);
        }
        int score = immediate + remain * PHASE2_LOOKAHEAD_REMAIN_WEIGHT;

        if (t.map_idx == phase0_observed_box_idx && phase0_observed_box_idx >= 0) {
            score -= PLAN_COST_MOVE_STEP * 2;
            if (score < 0) score = 0;
        }

        if (debug_stats) {
            SDBG_LOG("[PHASE2-BEAM] cand map=%d box=%c imm=%d seq=%d next=%d score=%d\n",
                     t.map_idx, t.id, immediate, remain, best_next, score);
        }

        if (!has_best ||
            (sequence_feasible && !best_sequence_feasible) ||
            (sequence_feasible == best_sequence_feasible &&
             (score < best_score ||
              (score == best_score && immediate < best_immediate_cost)))) {
            best_task = t;
            best_result = res;
            best_score = score;
            best_immediate_cost = immediate;
            best_remain_cost = remain;
            best_sequence_feasible = sequence_feasible;
            has_best = true;
        }
    }

    if (!has_best) return false;
    *selected = best_task;
    *selected_result = best_result;
    if (debug_stats) {
        SDBG_LOG("[PHASE2-SELECT] map=%d box=%c imm=%d seq=%d score=%d\n",
                 selected->map_idx,
                 selected->id,
                 best_immediate_cost,
                 best_remain_cost,
                 best_score);
    }
    return true;
}

int SemanticSolver::rebuild_verified_semantic_mapping(bool require_all) {
    mapping_count = 0;
    bool target_used[MAX_TARGETS] = {0};
    int active_count = 0;

    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active) continue;
        ++active_count;
        if (!boxes[b].verified || boxes[b].real_id < 'A' || boxes[b].real_id > 'J') {
            continue;
        }

        char target_real_id = (char)('0' + (boxes[b].real_id - 'A'));
        for (int t = 0; t < target_count; ++t) {
            if (target_used[t]) continue;
            if (!targets[t].verified || targets[t].real_id != target_real_id) continue;
            if (mapping_count >= MAX_BOXES) break;
            mapping[mapping_count].box = boxes[b].id;
            mapping[mapping_count].target = targets[t].id;
            ++mapping_count;
            target_used[t] = true;
            break;
        }
    }

    if (require_all && mapping_count < active_count) return mapping_count;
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

        if (a.type != ActionType::PUSH || a.box_char != push_box) break;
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
        if (ra.type != ActionType::PUSH || ca.type != ActionType::PUSH) break;
        if (!(ra.pos == ca.pos) || !(ra.player_to == ca.player_to)) break;
        ++common;
    }

    if (common <= 0) return false;
    if (common_push_count) *common_push_count = common;
    if (common_action_count) *common_action_count = ref_first + common;
    return true;
}

bool SemanticSolver::semantic_try_uncertain_box_prefix(const char* reason,
                                                       int focus_box_index,
                                                       int focus_target_index) {
#if !ENABLE_SEMANTIC_UNCERTAIN_BOX_PREFIX
    return false;
#else
    if (game_mode == GAME_MODE_CLASSIC) return false;

    bool has_unverified_target = false;
    for (int t = 0; t < target_count; ++t) {
        if (!targets[t].verified) {
            has_unverified_target = true;
            break;
        }
    }
    if (!has_unverified_target) return false;

    int box_order[MAX_BOXES];
    int box_order_count = 0;
    for (int b = 0; b < box_count; ++b) {
        if (!boxes[b].active) continue;
        if (!boxes[b].verified || boxes[b].real_id < 'A' || boxes[b].real_id > 'J') continue;
        if (focus_box_index >= 0 && b != focus_box_index) continue;
        if (box_order_count < MAX_BOXES) box_order[box_order_count++] = b;
    }
    if (box_order_count <= 0) return false;

    for (int i = 0; i < box_order_count - 1; ++i) {
        for (int j = i + 1; j < box_order_count; ++j) {
            int bi = box_order[i];
            int bj = box_order[j];
            int si = heuristic(player, boxes[bi].pos);
            int sj = heuristic(player, boxes[bj].pos);
            if (focus_box_index >= 0) {
                if (bi == focus_box_index) si -= 1000;
                if (bj == focus_box_index) sj -= 1000;
            }
            if (focus_target_index >= 0 && focus_target_index < target_count &&
                targets[focus_target_index].verified) {
                char tr = targets[focus_target_index].real_id;
                if (tr >= '0' && tr <= '9') {
                    char bi_expected = (char)('0' + (boxes[bi].real_id - 'A'));
                    char bj_expected = (char)('0' + (boxes[bj].real_id - 'A'));
                    if (bi_expected == tr) si -= 500;
                    if (bj_expected == tr) sj -= 500;
                }
            }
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
    int best_score = CLASSIC_INF_COST;
    int best_pushes = 0;
    int evaluated_boxes = 0;

    for (int oi = 0; oi < box_order_count; ++oi) {
        if (evaluated_boxes >= SEMANTIC_PREFIX_BOX_CAND_LIMIT) break;
        int b = box_order[oi];
        ++evaluated_boxes;

        point box_pos = boxes[b].pos;
        if (box_reached_completion_target(b, box_pos)) continue;

        char expected_target_real = (char)('0' + (boxes[b].real_id - 'A'));
        bool expected_target_verified = false;
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].verified && targets[t].real_id == expected_target_real) {
                expected_target_verified = true;
                break;
            }
        }
        if (expected_target_verified) continue;

        int target_order[MAX_TARGETS];
        int target_order_count = 0;
        for (int t = 0; t < target_count; ++t) {
            if (targets[t].verified) continue;
            if (target_order_count < MAX_TARGETS) target_order[target_order_count++] = t;
        }
        if (target_order_count < 2) continue;

        for (int i = 0; i < target_order_count - 1; ++i) {
            for (int j = i + 1; j < target_order_count; ++j) {
                int ti = target_order[i];
                int tj = target_order[j];
                int si = heuristic(box_pos, targets[ti].pos);
                int sj = heuristic(box_pos, targets[tj].pos);
                if (focus_target_index >= 0) {
                    if (ti == focus_target_index) si -= 1000;
                    if (tj == focus_target_index) sj -= 1000;
                }
                if (sj < si) {
                    int tmp = target_order[i];
                    target_order[i] = target_order[j];
                    target_order[j] = tmp;
                }
            }
        }
        if (target_order_count > SEMANTIC_PREFIX_TARGET_CAND_LIMIT) {
            target_order_count = SEMANTIC_PREFIX_TARGET_CAND_LIMIT;
        }

        SimpleVector<Action> reference_path(0);
        bool have_reference = false;
        int common_pushes = 0;
        int common_actions = 0;
        int success_count = 0;
        int fail_count = 0;

        for (int ti = 0; ti < target_order_count; ++ti) {
            SubtaskResult res = solve_subtask_by_pos(box_pos, targets[target_order[ti]].pos);
            if (!res.success) {
                ++fail_count;
                continue;
            }

            int cand_pushes = 0;
            int cand_actions = 0;
            if (!truncate_to_common_push_prefix(res.path, res.path,
                                                &cand_pushes, &cand_actions)) {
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
                                                    &next_pushes, &next_actions)) {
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

        if (!have_reference || success_count < 2 ||
            common_pushes < SEMANTIC_PREFIX_MIN_PUSHES) continue;
        if (common_actions <= 0 || common_actions > SEMANTIC_PREFIX_MAX_ACTIONS) continue;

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
            if (targets[t].pos == final_box) {
                lands_on_target = true;
                break;
            }
        }
        if (lands_on_target) continue;

        bool dead_for_any_candidate = false;
        for (int ti = 0; ti < target_order_count; ++ti) {
            if (is_box_deadlocked_for_target(final_box,
                                             targets[target_order[ti]].pos)) {
                dead_for_any_candidate = true;
                break;
            }
        }
        if (dead_for_any_candidate) continue;

        int score = score_plan_actions(partial)
                  + heuristic(player, box_pos) * PLAN_COST_MOVE_STEP
                  + fail_count * 20;
        if (score < best_score) {
            best_score = score;
            best_box = b;
            best_final_box = final_box;
            best_final_player = final_player;
            best_pushes = common_pushes;
            best_partial = partial;
        }
    }

    if (best_box < 0 || best_partial.empty()) return false;

    SDBG_LOG("[ROLL-PREFIX] reason=%s box=%c real=%c actions=%d pushes=%d final=(%d,%d) score=%d\n",
             reason ? reason : "unknown", boxes[best_box].id,
             boxes[best_box].real_id, best_partial.size, best_pushes,
             best_final_box.x + 1, best_final_box.y + 1, best_score);

    if (!execute_plan_step_by_step(best_partial)) return false;
    if (best_box < box_count && boxes[best_box].active) {
        boxes[best_box].pos = best_final_box;
    }
    player = best_final_player;
    invalidate_planning_caches_after_state_change();
    capture_replay_frame();
    print_grid();
    return true;
#endif
}

bool SemanticSolver::semantic_try_enroute_observation_prefix(
    const SimpleVector<Action>& plan,
    const char* reason) {
    if (game_mode == GAME_MODE_CLASSIC || plan.empty()) return false;

    int best_action_index = -1;
    bool best_is_box = false;
    int best_obj_index = -1;
    point best_observe(-1, -1);
    int best_rank = 999999999;
    point sim_player = player;
    bool allow_target_interrupt = !(reason && strcmp(reason, "bomb-enroute") == 0);

    auto consider_observe_position = [&](int action_index) -> bool {
        bool found = false;
        for (int b = 0; b < box_count; ++b) {
            if (!boxes[b].active || boxes[b].verified) continue;
            if (heuristic(sim_player, boxes[b].pos) != 1) continue;
            int rank = action_index * 100 + (boxes[b].id >= 'A' ? boxes[b].id - 'A' : b);
            if (rank >= best_rank) continue;
            best_action_index = action_index;
            best_is_box = true;
            best_obj_index = b;
            best_observe = sim_player;
            best_rank = rank;
            found = true;
        }
        for (int t = 0; t < target_count; ++t) {
            if (!allow_target_interrupt) break;
            if (targets[t].verified || heuristic(sim_player, targets[t].pos) != 1) continue;
            int rank = action_index * 100 + 50 +
                       (targets[t].id >= '0' ? targets[t].id - '0' : t);
            if (rank >= best_rank) continue;
            best_action_index = action_index;
            best_is_box = false;
            best_obj_index = t;
            best_observe = sim_player;
            best_rank = rank;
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
                ai + 1 < plan.size && plan[ai + 1].type == ActionType::PUSH &&
                plan[ai + 1].box_char == a.box_char;
            bool next_is_bomb_explode =
                a.box_char == '*' && ai + 1 < plan.size &&
                plan[ai + 1].type == ActionType::EXPLODE;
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
             reason ? reason : "unknown", best_is_box ? "box" : "target",
             best_obj_index, best_observe.x + 1, best_observe.y + 1, prefix.size);
    if (!prefix.empty() && !execute_plan_step_by_step(prefix)) return false;
    player = best_observe;
    capture_replay_frame();
    print_grid();
    return true;
}

bool SemanticSolver::semantic_box_prefix_preserves_known_reachability(
    const SimpleVector<int>& pending_tasks,
    int changed_map_idx,
    point changed_box_pos,
    point changed_player) {
    if (changed_map_idx < 0 || changed_map_idx >= mapping_count) return false;
    int changed_box_idx = get_box_index_by_map_idx(changed_map_idx);
    if (changed_box_idx < 0 || changed_box_idx >= box_count) return false;

    point saved_player = player;
    point saved_box_pos = boxes[changed_box_idx].pos;
    player = changed_player;
    boxes[changed_box_idx].pos = changed_box_pos;

    bool ok = true;
    for (int i = 0; i < pending_tasks.size && ok; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;
        int bi = get_box_index_by_map_idx(m);
        if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
        if (m == changed_map_idx && box_reached_completion_target(bi, changed_box_pos)) continue;
        if (!solve_subtask(mapping[m].box, m).success) ok = false;
    }

    boxes[changed_box_idx].pos = saved_box_pos;
    player = saved_player;
    s_cached_goal_target = {-1, -1};
    return ok;
}

bool SemanticSolver::semantic_try_interleaved_progress(const char* reason,
                                                       int focus_box_index,
                                                       int focus_target_index,
                                                       bool allow_box_push) {
    if (game_mode == GAME_MODE_CLASSIC) return false;

    bool skip_bomb_interleave = false;
    int old_mapping_count = mapping_count;
    char old_mapping_box[MAX_BOXES];
    char old_mapping_target[MAX_BOXES];
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        old_mapping_box[i] = mapping[i].box;
        old_mapping_target[i] = mapping[i].target;
    }

    int known_pairs = rebuild_verified_semantic_mapping(false);
    if (known_pairs <= 0) {
        mapping_count = old_mapping_count;
        for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
            mapping[i].box = old_mapping_box[i];
            mapping[i].target = old_mapping_target[i];
        }
        return false;
    }

    SimpleVector<int> pending_tasks;
    for (int m = 0; m < mapping_count; ++m) {
        int bi = get_box_index_by_map_idx(m);
        bool focus_match = focus_box_index >= 0
            ? bi == focus_box_index
            : (focus_target_index >= 0 && focus_target_index < target_count &&
               get_target_pos_by_map_idx(m) == targets[focus_target_index].pos);
        if (!focus_match) continue;
        point bp = get_box_pos_by_map_idx(m);
        point tp = get_target_pos_by_map_idx(m);
        if (bp.x < 0 || tp.x < 0) continue;
        if (bi >= 0 && bi < box_count && box_reached_completion_target(bi, bp)) continue;
        pending_tasks.push_back(m);
    }

    bool action_taken = false;
    if (!pending_tasks.empty()) {
        bool has_unverified_object = semantic_has_unverified_objects();
        bool prefer_next_observation = false;
        if (allow_box_push && has_unverified_object) {
            ObservationPlan next_obs;
            if (plan_next_semantic_observation(&next_obs) && next_obs.exists) {
                has_unverified_object = semantic_has_unverified_objects();
                if (next_obs.reachable &&
                    next_obs.path_cost <= SEMANTIC_PREFIX_MAX_ACTIONS) {
                    prefer_next_observation = true;
                    SDBG_LOG("[INTERLEAVE] reason=%s skip=progress observe-first type=%s idx=%d obs_cost=%d\n",
                             reason ? reason : "unknown",
                             next_obs.type == ObservationTargetType::BOX ? "box" : "target",
                             next_obs.index,
                             next_obs.path_cost);
                }
            } else {
                has_unverified_object = semantic_has_unverified_objects();
            }
        }

        SimpleVector<Task> tasks;
        bool tasks_ready = false;
        auto ensure_tasks = [&]() -> SimpleVector<Task>& {
            if (!tasks_ready) {
                tasks = evaluate_tasks(pending_tasks);
                tasks_ready = true;
            }
            return tasks;
        };

        if (!action_taken && allow_box_push && !has_unverified_object &&
            focus_box_index >= 0) {
            Task selected;
            SubtaskResult selected_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            SimpleVector<Task>& focus_tasks = ensure_tasks();
            if (select_phase2_box_task(pending_tasks, focus_tasks,
                                       &selected, &selected_res)) {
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
                        point box_pos = get_box_pos_by_map_idx(m);
                        if (bi < 0 || bi >= box_count || !boxes[bi].active ||
                            box_pos.x < 0 ||
                            box_reached_completion_target(bi, box_pos)) {
                            continue;
                        }
                        route_was_solvable[m] =
                            solve_subtask(mapping[m].box, m).success;
                    }

                    point saved_player = player;
                    point saved_box_pos = boxes[selected_bi].pos;
                    bool saved_box_active = boxes[selected_bi].active;
                    player = selected_res.new_player_pos;
                    boxes[selected_bi].pos = selected_res.new_box_pos;
                    boxes[selected_bi].active = false;

                    for (int m = 0; m < mapping_count && m < MAX_BOXES; ++m) {
                        if (!route_was_solvable[m]) continue;
                        SubtaskResult remaining = solve_subtask(mapping[m].box, m);
                        if (!remaining.success) {
                            remaining = solve_subtask_ignoring_inactive_boxes(
                                mapping[m].box, m);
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

                SDBG_LOG("[INTERLEAVE] reason=%s action=focused-box box=%c map=%d actions=%d target1=(%d,%d)\n",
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
            if (prefer_next_observation && focus_target_index >= 0) {
                SDBG_LOG("[INTERLEAVE] reason=%s skip=bomb reason=next_observation_near target_idx=%d\n",
                         reason ? reason : "unknown",
                         focus_target_index);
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
            if (!(prefer_next_observation && focus_target_index >= 0)) {
                bool global_preid_action = false;
                if (!semantic_preid_run_loop(&global_preid_action,
                                             SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST)) {
                    mapping_count = old_mapping_count;
                    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
                        mapping[i].box = old_mapping_box[i];
                        mapping[i].target = old_mapping_target[i];
                    }
                    return false;
                }
                if (global_preid_action) {
                    mapping_count = old_mapping_count;
                    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
                        mapping[i].box = old_mapping_box[i];
                        mapping[i].target = old_mapping_target[i];
                    }
                    return true;
                }
            }
        }

        SimpleVector<Task>* task_list = RT_NULL;
        if ((!prefer_next_observation || focus_target_index < 0) &&
            !action_taken) {
            task_list = &ensure_tasks();
        }
        for (int i = 0; task_list && i < task_list->size && !action_taken; ++i) {
            Task t = (*task_list)[i];
            if (t.type != TaskType::TASK_BOMB || skip_bomb_interleave) continue;
            if (prefer_next_observation && focus_target_index >= 0) continue;
            int unlock_score = CLASSIC_INF_COST;
            if (!phase2_bomb_unlocks_pending(t.target, pending_tasks,
                                             &unlock_score)) {
                continue;
            }
            SDBG_LOG("[INTERLEAVE] reason=%s action=bomb wall0=(%d,%d) wall1=(%d,%d) priority=%d unlock=%d\n",
                     reason ? reason : "unknown",
                     t.target.x, t.target.y,
                     t.target.x + 1, t.target.y + 1,
                     t.priority,
                     unlock_score);
            if (execute_bomb_task(t.target, true)) {
                capture_replay_frame();
                print_grid();
                action_taken = true;
            }
        }

        if (!action_taken && allow_box_push && !prefer_next_observation &&
            semantic_try_uncertain_box_prefix(reason, focus_box_index,
                                              focus_target_index)) {
            action_taken = true;
        }

        if (!action_taken && allow_box_push && has_unverified_object &&
            !prefer_next_observation) {
            Task selected;
            SubtaskResult selected_res =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            SimpleVector<Task>& box_tasks = ensure_tasks();
            if (select_phase2_box_task(pending_tasks, box_tasks,
                                       &selected, &selected_res)) {
                SimpleVector<Action> partial;
                point partial_box(-1, -1);
                point partial_player(-1, -1);
                if (truncate_to_first_push_segment(selected_res.path, &partial,
                                                   &partial_box, &partial_player)) {
                    if (semantic_try_enroute_observation_prefix(partial, "box-enroute")) {
                        action_taken = true;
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

    mapping_count = old_mapping_count;
    for (int i = 0; i < mapping_count && i < MAX_BOXES; ++i) {
        mapping[i].box = old_mapping_box[i];
        mapping[i].target = old_mapping_target[i];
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
    // 检查移到此格是否产生死角 (corner)
    // 简单死角定义:相邻两墙组成 corner
    bool dead_end = false;
    int wall_count = 0;
    if (is_wall(p.x-1, p.y)) wall_count++;
    if (is_wall(p.x+1, p.y)) wall_count++;
    if (is_wall(p.x, p.y-1)) wall_count++;
    if (is_wall(p.x, p.y+1)) wall_count++;
    
    if (wall_count >= 2) {
        // Corner 检查: (上 && 左) || (上 && 右) || (下 && 左) || (下 && 右)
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
    
    if (dead_end && !is_target_spot) return true; // 是死角
    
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

    // 3 面以上墙:箱子 0-1 个自由邻居。唯一可能的推法
    // 要求玩家站在 3 面墙的某一格上
    // ("push from behind"), which is impossible 鈫?provable deadlock.
    if (wall_count >= 3) return true;

    // 恰好 2 面墙。区分对侧墙(可推)与
    // adjacent walls (corner 鈥?also a local deadlock because the
    // 邻侧墙(要求玩家站在墙格上才能推到任一空格)。
    bool vert_pair = wall_up && wall_down;
    bool hori_pair = wall_left && wall_right;
    if (vert_pair || hori_pair) return false;

    // 2 面邻墙。箱子本地无法推动:两个
    // 推到空格的方向都要求玩家站在墙格上。
    // 但有目标感知过滤:若目标在
    // 与空格同象限(远离两面墙),箱子
    // 仍可能通过外部状态变化到达(bomb、
    // 其他箱子先动)。仅在目标也
    // target is behind both walls 鈥?i.e. the corner direction itself.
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
    // 下墙 && 右墙
    return (dr >= 0 && dc >= 0);
}

SemanticSolver::BufferResult SemanticSolver::find_buffer_move() {
    PRINT_MSG("Trying Buffer Strategy...\n");
    
    for(int i=0; i<box_count; ++i) {
        if (!boxes[i].active) continue;
        
        // 防回环检查:不要重复选刚 buffer 移动过的箱子
        if (boxes[i].id == last_buffer_id && boxes[i].pos == last_buffer_from) {
            continue;
        }

        bool on_target = false;
        // 检查是否已在目标位
        for(int m=0; m<mapping_count; ++m) {
            if(mapping[m].box == boxes[i].id) {
                 for(int k=0; k<target_count; ++k) {
                     if (targets[k].id == mapping[m].target && targets[k].pos == boxes[i].pos) {
                         on_target = true;
                     }
                 }
            }
        }
        if (on_target) continue; // 已在目标位的箱子不动

        // 尝试把这个箱子推到任意相邻可达空格
        point neighbors[4];
        int neighbors_count;
        get_neighbors(boxes[i].pos, neighbors, neighbors_count);

        for(int n=0; n<neighbors_count; ++n) {
             point buffer_pos = neighbors[n];
             if (is_occupied(buffer_pos)) continue; 
             
             // 防回环检查
             if (boxes[i].id == last_buffer_id && buffer_pos == last_buffer_from) {
                 continue;
             }
             
             // 死角检查
             if (is_dead_end(buffer_pos)) {
                 PRINT_MSG("  Skipping dead end at (%d,%d)\n", buffer_pos.x, buffer_pos.y);
                 continue;
             }
             
             // 尝试求解移动到这个 buffer
             SubtaskResult try_move =
                 solve_subtask_by_pos_with_inactive_retry(boxes[i].pos, buffer_pos);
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
                         solve_subtask_by_pos_with_inactive_retry(buffer_pos,
                                                                 mapped_target);
                     boxes[i].pos = saved_box_pos;
                     player = saved_player;
                     if (!after_buffer.success) {
                         SDBG_LOG("[BUFFER] skip unsafe box=%c pos=(%d,%d) target=(%d,%d)\n",
                                  boxes[i].id,
                                  buffer_pos.x + 1, buffer_pos.y + 1,
                                  mapped_target.x + 1, mapped_target.y + 1);
                         continue;
                     }
                 }
                 PRINT_MSG("Buffer Move Found: Box %c to (%d,%d)\n", boxes[i].id, buffer_pos.x, buffer_pos.y);
                 
                 // 更新最近 buffer 状态
                 last_buffer_id = boxes[i].id;
                 last_buffer_from = boxes[i].pos; // 移动源位置
                 
                 return {true, boxes[i].id, bm_idx, buffer_pos, try_move.path, try_move.new_player_pos};
             }
        }
    }

    // 尝试把 bomb 推到 buffer 位
    for(int i=0; i<bomb_count; ++i) {
        point neighbors[4];
        int neighbors_count;
        get_neighbors(bombs[i], neighbors, neighbors_count);
        for(int n=0; n<neighbors_count; ++n) {
             point buffer_pos = neighbors[n];
             if (is_occupied(buffer_pos)) continue; 
             
             if (last_buffer_id == '*' && buffer_pos == last_buffer_from) {
                 continue;
             }
             
             if (is_dead_end(buffer_pos)) {
                 continue;
             }
             
             SubtaskResult try_move =
                 solve_subtask_by_pos_with_inactive_retry(bombs[i], buffer_pos);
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

bool SemanticSolver::execute_bomb_task(point target_wall_in,
                                       bool allow_observation_prefix,
                                       bool* interrupted_for_observation) {
    if (interrupted_for_observation) *interrupted_for_observation = false;
    if (bomb_count == 0) return false;
    PRINT_MSG("Trying Bomb Planning...\n");

    // 从最高优先级任务中识别目标墙
    // 现在如果传入了合法 target_wall 就用它
    point target_wall = target_wall_in;
    
    if (target_wall.x == -1) {
        // 回退到旧逻辑:从 top task 中找墙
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
    
    // 尝试移动任意 bomb 摧毁该墙

    // 2026-06-15 [chain-bomb-unlock-v3.5] essential bomb 排最后:
    //   算 essential mask (哪些 bomb 是 box 死锁墙唯一撞源, 必须留给 box 死锁墙).
    //   bomb_indices 排序时 essential bomb 排最后, 避免贪心消耗 essential.
    //   配合 eval_chain_for_box 的 essential_bomb_mask 跳过 (双保险).
    //   execute_bomb_task 不针对特定 box, 算 essential 时不排除任何 box (exclude=-1).
    uint32_t exec_essential = compute_essential_bombs(-1);

    // 按 bomb 到目标墙的距离排序优先级
    // Sort bombs by distance (essential bomb 排最后, tiebreak 用 essential 位)
    SimpleVector<int> bomb_indices;
    for(int i=0; i<bomb_count; ++i) bomb_indices.push_back(i);

    // 简单冒泡排序
    for(int i=0; i<bomb_count-1; ++i) {
        for(int j=i+1; j<bomb_count; ++j) {
            int d1 = heuristic(bombs[bomb_indices[i]], target_wall);
            int d2 = heuristic(bombs[bomb_indices[j]], target_wall);
            // v3.5: essential bomb 排最后 (essential 位 +1000 dist)
            bool e1 = (exec_essential & (1u << bomb_indices[i])) != 0;
            bool e2 = (exec_essential & (1u << bomb_indices[j])) != 0;
            int s1 = d1 + (e1 ? 1000 : 0);
            int s2 = d2 + (e2 ? 1000 : 0);
            if (s1 > s2) {
                int temp = bomb_indices[i];
                bomb_indices[i] = bomb_indices[j];
                bomb_indices[j] = temp;
            }
        }
    }
    
    int best_bomb = -1;
    int best_score = CLASSIC_INF_COST;
    int best_cost = CLASSIC_INF_COST;
    int best_order = CLASSIC_INF_COST;
    SubtaskResult best_res =
        {false, 0, -1, point(), SimpleVector<Action>(0), point()};

    for (int idx = 0; idx < bomb_indices.size; ++idx) {
        int b = bomb_indices[idx];
        SubtaskResult direct =
            {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        bool used_direct = build_direct_bomb_push_plan(bombs[b], target_wall, &direct);
        SubtaskResult res = used_direct ? direct : solve_subtask_by_pos(bombs[b], target_wall);
        if (!res.success) continue;
        int route_score = score_bomb_subtask_result(res, bombs[b], target_wall);
        int route_cost = score_subtask_result(res);
        if (route_score < best_score ||
            (route_score == best_score && route_cost < best_cost) ||
            (route_score == best_score && route_cost == best_cost && idx < best_order)) {
            best_bomb = b;
            best_score = route_score;
            best_cost = route_cost;
            best_order = idx;
            best_res = res;
        }
    }
    if (best_bomb < 0) {
        SDBG_LOG("[BOMBEXEC] no executable bomb for wall0=(%d,%d) wall1=(%d,%d) bombs=%d\n",
                 target_wall.x, target_wall.y,
                 target_wall.x + 1, target_wall.y + 1,
                 bomb_count);
        return false;
    }

    PRINT_MSG("Bomb Push Plan Found! bomb=%d wall=(%d,%d) score=%d cost=%d\n",
              best_bomb, target_wall.x, target_wall.y, best_score, best_cost);
    SDBG_LOG("[BOMBEXEC] selected bomb=%d path=%d score=%d cost=%d wall0=(%d,%d)\n",
             best_bomb, best_res.path.size, best_score, best_cost,
             target_wall.x, target_wall.y);
    if (allow_observation_prefix &&
        semantic_try_enroute_observation_prefix(best_res.path, "bomb-enroute")) {
        if (interrupted_for_observation) *interrupted_for_observation = true;
        return true;
    }
    if (!execute_plan_step_by_step(best_res.path)) {
        SDBG_LOG("[BOMBEXEC] step executor rejected bomb=%d wall0=(%d,%d) status=%s\n",
                 best_bomb, target_wall.x, target_wall.y, last_action_status);
        return false;
    }
    player = best_res.new_player_pos;
    invalidate_planning_caches_after_state_change();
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

    // 2026-06-18 [bomb-restore-fix] 改走 simulate_blast_inplace
    //   (返回实际被炸的墙, restore 不会误设非墙格为墙)
    SimpleVector<point> removed = simulate_blast_inplace(target_wall);

    if (removed.empty()) {
        return false;
    }

    bool unlocks = false;
    int best_cost = CLASSIC_INF_COST;
    int best_map = -1;

    for (int i = 0; i < pending_tasks.size; ++i) {
        int m = pending_tasks[i];
        if (m < 0 || m >= mapping_count) continue;

        point box_pos = get_box_pos_by_map_idx(m);
        point target_pos = get_target_pos_by_map_idx(m);
        if (box_pos.x < 0 || target_pos.x < 0) continue;

        SubtaskResult res = solve_subtask(mapping[m].box, m);
        if (!res.success) continue;

        int cost = score_subtask_result(res);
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

#if ENABLE_PREID_PLANNING
// ============================================================
// frommao PreID helper 5 functions (Phase 4, 2026-06-23)
// Copied verbatim from frommao_Project/.../semantic_solver_port.cpp L5614-L5788
// (#if ENABLE_PREID_PLANNING wrapping, default 0 -> zero binary delta)
// ============================================================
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
    PreIdReachabilityReport report;
    memset(&report, 0, sizeof(report));
    report.perfect_matching = false;
    report.target_count = target_count < MAX_TARGETS ? target_count : MAX_TARGETS;
    for (int i = 0; i < MAX_TARGETS; ++i) {
        report.match_target_to_box_slot[i] = -1;
    }

    for (int b = 0; b < box_count && report.active_box_count < MAX_BOXES; ++b) {
        if (!boxes[b].active) continue;
        report.active_box_indices[report.active_box_count++] = b;
    }

    if (report.active_box_count == 0) {
        report.perfect_matching = true;
        return report;
    }
    if (report.active_box_count != report.target_count) {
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
    return report;
}

SemanticSolver::PreIdReachabilityReport
SemanticSolver::semantic_preid_evaluate_physical_reachability() {
    PreIdReachabilityReport report;
    memset(&report, 0, sizeof(report));
    report.perfect_matching = false;
    report.target_count = target_count < MAX_TARGETS ? target_count : MAX_TARGETS;
    for (int i = 0; i < MAX_TARGETS; ++i) {
        report.match_target_to_box_slot[i] = -1;
    }

    for (int b = 0; b < box_count && report.active_box_count < MAX_BOXES; ++b) {
        if (!boxes[b].active) continue;
        report.active_box_indices[report.active_box_count++] = b;
    }

    if (report.active_box_count == 0) {
        report.perfect_matching = true;
        return report;
    }
    if (report.active_box_count != report.target_count) {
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
#endif // ENABLE_PREID_PLANNING

#if ENABLE_DECISION_GRAPH
// ============================================================
// frommao decision-graph 23 个函数实现 (Phase 2, 2026-06-23)
// 照抄自 frommao_Project/.../semantic_solver_port.cpp L5790-L6550
// (leaf-first 依赖顺序, 不分段, 一个 #if 包住整段)
// ============================================================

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
}

void SemanticSolver::invalidate_planning_caches_after_state_change() {
    ++planning_state_epoch;
    if (planning_state_epoch == 0) planning_state_epoch = 1;
    decision_invalidate_cache();
    s_cached_goal_target = {-1, -1};
}

bool SemanticSolver::decision_ensure_cache(DecisionGraph** graph,
                                           DecisionBombTable** table,
                                           bool allow_stale) const {
    if (graph) *graph = RT_NULL;
    if (table) *table = RT_NULL;
    if (!grid || rows <= 0 || cols <= 0) return false;

    uint32_t hash = decision_compute_cache_hash();
    if (decision_cache_valid &&
        decision_graph_cache &&
        decision_bomb_table_cache &&
        (allow_stale || decision_cache_hash == hash)) {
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

    // Build the delta from the same collect -> apply semantics without
    // mutating the live solver grid.
    char simulated_storage[SOLVER_REPLAY_MAX_ROWS][SOLVER_REPLAY_MAX_COLS];
    char* simulated_rows[SOLVER_REPLAY_MAX_ROWS];
    for (int r = 0; r < rows; ++r) {
        simulated_rows[r] = simulated_storage[r];
        for (int c = 0; c < cols; ++c) {
            simulated_storage[r][c] = grid[r][c];
        }
    }
    apply_blast_to_grid(simulated_rows, rows, cols, removed_vec);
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

#endif // ENABLE_DECISION_GRAPH

#if ENABLE_PHASE2_GRAPH_RERANK
// ============================================================
// frommao decision_rank_phase2_tasks 实现 (Phase 3, 2026-06-23)
// 照抄自 frommao_Project/.../semantic_solver_port.cpp L6552-L6617
// 依赖 ENABLE_DECISION_GRAPH 提供的 decision_build_graph /
// decision_node_for_cell / decision_graph_distance
// ============================================================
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
        if (m == phase0_observed_box_idx && phase0_observed_box_idx >= 0) {
            score -= 50;
        }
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
#endif // ENABLE_PHASE2_GRAPH_RERANK

#if ENABLE_PREID_PLANNING
// ============================================================
// frommao PreID main body: pick_bomb_candidate + run_loop (Phase 5, 2026-06-23)
// Copied verbatim from frommao_Project/.../semantic_solver_port.cpp L6619-L7587 (969 lines)
// Only edit: run_loop applied_deltas[MAX_BOXES] stack -> heap (13KB), see follow-up commit
// ============================================================
bool SemanticSolver::semantic_preid_pick_bomb_candidate(
    const PreIdReachabilityReport& before,
    const SimpleVector<point>& rejected,
    const DecisionBombDelta* applied_deltas,
    int applied_delta_count,
    PreIdBombCandidate* out) {
    if (!out || bomb_count <= 0) return false;

    PreIdBombCandidate best;
    best.found = false;
    best.bomb_index = -1;
    best.wall = point(-1, -1);
    best.score = -CLASSIC_INF_COST;
    best.bomb_cost = CLASSIC_INF_COST;
    best.gain_box_any = 0;
    best.gain_target_any = 0;
    best.gain_reach = 0;
    best.after = before;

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
                                  const char* source) -> bool {
        if (wall.x <= 0 || wall.x >= rows - 1 ||
            wall.y <= 0 || wall.y >= cols - 1) {
            return false;
        }
        if (wall.x >= SOLVER_REPLAY_MAX_ROWS ||
            wall.y >= SOLVER_REPLAY_MAX_COLS) {
            return false;
        }
        if (!is_wall(wall.x, wall.y)) return false;
        if (semantic_preid_candidate_rejected(wall, rejected)) return false;
        if (verified_wall[wall.x][wall.y]) return false;
        verified_wall[wall.x][wall.y] = 1;
        ++verified_count;
        SDBG_LOG("[PREIDCHK] verify source=%s wall0=(%d,%d) wall1=(%d,%d) expansion=%d bombs=%d\n",
                   source ? source : "unknown",
                   wall.x, wall.y, wall.x + 1, wall.y + 1,
                   expansion_score, bomb_order_count);

        SimpleVector<point> removed = simulate_blast_inplace(wall);
        if (removed.empty()) return false;

        int best_bomb = -1;
        int best_bomb_cost = CLASSIC_INF_COST;
        SubtaskResult best_bomb_res =
            {false, 0, -1, point(), SimpleVector<Action>(0), point()};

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

        for (int bi = 0; bi < bomb_indices.size; ++bi) {
            int b = bomb_indices[bi];
            ++bomb_astar_trials;
            SubtaskResult res = solve_subtask_by_pos(bombs[b], wall);
            if (!res.success) continue;
            int cost = score_subtask_result(res);
            if (cost > SEMANTIC_PREID_MAX_BOMB_COST) continue;
            best_bomb_cost = cost;
            best_bomb = b;
            best_bomb_res = res;
            break;
        }
        if (best_bomb < 0) return false;

        point saved_player = player;
        point saved_bombs[MAX_BOXES];
        int saved_bomb_count = bomb_count;
        for (int b = 0; b < saved_bomb_count; ++b) {
            saved_bombs[b] = bombs[b];
        }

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
        bool strict_new_push_verified = false;
        int best_push_cost = CLASSIC_INF_COST;
        auto verify_push_pair = [&](int bs, int ts) -> bool {
            if (bs < 0 || bs >= cmp_boxes || ts < 0 || ts >= cmp_targets) return false;
            if (!after.can_reach[bs][ts]) return false;
            if (physical_after.can_reach[bs][ts]) return true;
            int bi = after.active_box_indices[bs];
            if (bi < 0 || bi >= box_count || !boxes[bi].active) return false;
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
            if (!physical_before.can_reach[bs][ts] &&
                (!physical_before_box_any[bs] ||
                 !physical_before_target_any[ts])) {
                strict_new_push_verified = true;
            }
            return true;
        };

        for (int bs = 0; bs < cmp_boxes; ++bs) {
            for (int ts = 0; ts < cmp_targets; ++ts) {
                if (!after.can_reach[bs][ts]) continue;
                if (physical_before.can_reach[bs][ts]) continue;
                if (physical_before_box_any[bs] &&
                    physical_before_target_any[ts]) {
                    continue;
                }
                verify_push_pair(bs, ts);
            }
        }

        if (!strict_new_push_verified) {
            if (debug_stats) {
                SDBG_LOG("[PREIDCHK] reject wall0=(%d,%d) wall1=(%d,%d) reason=no_strict_physical_new node_match=%d/%d phys_before=%d/%d phys_after_reach=%d\n",
                           wall.x, wall.y, wall.x + 1, wall.y + 1,
                           after.matched_count, after.active_box_count,
                           physical_before.matched_count,
                           physical_before.active_box_count,
                           physical_after.reachable_count);
            }
            restore_after_verify();
            return false;
        }

        if (!after.perfect_matching) {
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
        if (!physical_after.perfect_matching) {
            if (debug_stats) {
                SDBG_LOG("[PREIDCHK] reject wall0=(%d,%d) wall1=(%d,%d) reason=physical_not_perfect node_match=%d/%d phys_after=%d/%d reach=%d strict=%d\n",
                           wall.x, wall.y, wall.x + 1, wall.y + 1,
                           after.matched_count, after.active_box_count,
                           physical_after.matched_count,
                           physical_after.active_box_count,
                           physical_after.reachable_count,
                           strict_new_push_verified ? 1 : 0);
            }
            restore_after_verify();
            return false;
        }

        int physical_gain_box_any = 0;
        int physical_gain_target_any = 0;
        for (int bs = 0; bs < cmp_boxes; ++bs) {
            if (!physical_before_box_any[bs] && physical_after_box_any[bs]) {
                ++physical_gain_box_any;
            }
        }
        for (int ts = 0; ts < cmp_targets; ++ts) {
            if (!physical_before_target_any[ts] && physical_after_target_any[ts]) {
                ++physical_gain_target_any;
            }
        }

        restore_after_verify();

        int score = physical_gain_box_any * 20000
                  + physical_gain_target_any * 20000
                  + gain_reach * 1000
                  + removed.size * 50
                  + expansion_score / 10
                  - best_bomb_cost
                  - best_push_cost / 4;
        if (debug_stats) {
            SDBG_LOG("[PREIDCHK] accept source=%s wall0=(%d,%d) wall1=(%d,%d) bomb=%d bomb_cost=%d node_match=%d/%d phys_after=%d/%d gain_box=%d gain_tgt=%d score=%d\n",
                       source ? source : "unknown",
                       wall.x, wall.y, wall.x + 1, wall.y + 1,
                       best_bomb,
                       best_bomb_cost,
                       after.matched_count, after.active_box_count,
                       physical_after.matched_count,
                       physical_after.active_box_count,
                       physical_gain_box_any,
                       physical_gain_target_any,
                       score);
        }
        if (!best.found || score > best.score ||
            (score == best.score && best_bomb_cost < best.bomb_cost)) {
            best.found = true;
            best.bomb_index = best_bomb;
            best.wall = wall;
            best.score = score;
            best.bomb_cost = best_bomb_cost;
            best.gain_box_any = physical_gain_box_any;
            best.gain_target_any = physical_gain_target_any;
            best.gain_reach = gain_reach;
            best.after = after;
        }
        ++useful_verified;
        return true;
    };

    for (int bs = 0; bs < before.active_box_count && !best.found; ++bs) {
        int bi = before.active_box_indices[bs];
        if (bi < 0 || bi >= box_count || !boxes[bi].active) continue;
        for (int ts = 0; ts < before.target_count && !best.found; ++ts) {
            if (physical_before.can_reach[bs][ts]) continue;
            SimpleVector<point> through_path =
                astar_path_through_walls(boxes[bi].pos, targets[ts].pos);
            SimpleVector<point> path_walls = get_walls_in_path(through_path);
            for (int wi = 0; wi < path_walls.size && !best.found; ++wi) {
                verify_wall_online(path_walls[wi],
                                   RT_NULL,
                                   0,
                                   0,
                                   "preid-physical-missing-path");
            }
        }
    }
    if (best.found) {
        SDBG_LOG("[PREID] physical-missing fallback verified useful=%d bomb_astar=%d push_astar=%d\n",
                   useful_verified,
                   bomb_astar_trials,
                   box_push_astar_trials);
        *out = best;
        return true;
    }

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
    if (decision_ensure_cache(&decision_graph, &bomb_table,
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
                 box_slot < before.active_box_count && !best.found;
                 ++box_slot) {
                if (box_reach_count[box_slot] <= 0) continue;
                for (int target_slot = 0;
                     target_slot < before.target_count && !best.found;
                     ++target_slot) {
                    if (physical_before.can_reach[box_slot][target_slot]) continue;
                    if (before_box_any[box_slot] && before_target_any[target_slot]) continue;
                    if (target_reach_count[target_slot] <= 0) continue;

                    for (int oi = 0; oi < wall_order_count && !best.found; ++oi) {
                        int di = wall_order[oi];
                        const DecisionBombDelta& delta = bomb_table->deltas[di];
                        if (!delta.valid) continue;
                        if (semantic_preid_candidate_rejected(delta.wall, rejected)) continue;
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
                                if (verify_wall_online(delta.wall,
                                                       wall_bomb_order[di],
                                                       wall_bomb_order_count[di],
                                                       wall_score_cache[di],
                                                       "preid-cached-wall")) {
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
                            if (verify_wall_online(eval_delta->wall,
                                                   wall_bomb_order[di],
                                                   wall_bomb_order_count[di],
                                                   expansion_score,
                                                   overlaps_applied
                                                       ? "preid-overlap-delta"
                                                       : "preid-direct-bridge")) {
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

    if (!best.found && bomb_count > 0) {
        struct NearBombWallCandidate {
            point wall;
            int bomb_order[MAX_BOXES];
            int bomb_order_count;
            int score;
        };
        NearBombWallCandidate near[SEMANTIC_PREID_NEAR_BOMB_WALL_LIMIT];
        int near_count = 0;

        auto add_near_wall = [&](point wall) {
            if (wall.x <= 0 || wall.x >= rows - 1 ||
                wall.y <= 0 || wall.y >= cols - 1 || !is_wall(wall.x, wall.y) ||
                semantic_preid_candidate_rejected(wall, rejected)) return;
            for (int i = 0; i < near_count; ++i) {
                if (near[i].wall == wall) return;
            }

            int order[MAX_BOXES];
            int order_count = 0;
            int best_dist = CLASSIC_INF_COST;
            for (int b = 0; b < bomb_count && order_count < MAX_BOXES; ++b) {
                int distance = bomb_wall_order_cost(bombs[b], wall);
                int pos = order_count;
                while (pos > 0 &&
                       bomb_wall_order_cost(bombs[order[pos - 1]], wall) > distance) {
                    order[pos] = order[pos - 1];
                    --pos;
                }
                order[pos] = b;
                ++order_count;
                if (distance < best_dist) best_dist = distance;
            }
            if (order_count <= 0) return;

            int score = 10000 - best_dist * 200;
            int slot = near_count;
            if (near_count < SEMANTIC_PREID_NEAR_BOMB_WALL_LIMIT) {
                ++near_count;
            } else {
                int worst = 0;
                for (int i = 1; i < near_count; ++i) {
                    if (near[i].score < near[worst].score) worst = i;
                }
                if (score <= near[worst].score) return;
                slot = worst;
            }
            near[slot].wall = wall;
            near[slot].bomb_order_count = order_count;
            near[slot].score = score;
            for (int i = 0; i < order_count; ++i) near[slot].bomb_order[i] = order[i];
        };

        for (int b = 0; b < bomb_count; ++b) {
            point bp = bombs[b];
            for (int r = bp.x - SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS;
                 r <= bp.x + SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS; ++r) {
                for (int c = bp.y - SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS;
                     c <= bp.y + SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS; ++c) {
                    point wall(r, c);
                    if (bomb_wall_order_cost(bp, wall) <=
                        SEMANTIC_PREID_NEAR_BOMB_WALL_RADIUS) {
                        add_near_wall(wall);
                    }
                }
            }
        }
        for (int a = 0; a < near_count - 1; ++a) {
            for (int b = a + 1; b < near_count; ++b) {
                if (near[b].score > near[a].score) {
                    NearBombWallCandidate tmp = near[a];
                    near[a] = near[b];
                    near[b] = tmp;
                }
            }
        }
        for (int i = 0; i < near_count && !best.found; ++i) {
            verify_wall_online(near[i].wall, near[i].bomb_order,
                               near[i].bomb_order_count, near[i].score,
                               "preid-near-bomb-wall");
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
    // Phase 5 stack->heap: DecisionBombDelta[MAX_BOXES] ~= 13 KB, lift to heap to keep stack ~50 KB safe.
    DecisionBombDelta* applied_deltas =
        (DecisionBombDelta*)solver_malloc(sizeof(DecisionBombDelta) * MAX_BOXES);
    if (!applied_deltas) {
        solver_log("PreID stop: applied_deltas malloc failed (heap exhausted)");
        return true;
    }
    int applied_delta_count = 0;
    int preid_bombs_used = 0;
    int preid_bomb_limit = bomb_count;
    if (preid_bomb_limit > SEMANTIC_PREID_MAX_BOMBS_USED) {
        preid_bomb_limit = SEMANTIC_PREID_MAX_BOMBS_USED;
    }
    for (int iter = 0; iter < SEMANTIC_PREID_MAX_ITER; ++iter) {
        if (preid_bombs_used >= preid_bomb_limit) {
            solver_log("PreID stop: bomb use limit reached used=%d left=%d",
                       preid_bombs_used, bomb_count);
            SDBG_LOG("[PREID] stop reason=bomb_limit used=%d left=%d\n",
                       preid_bombs_used, bomb_count);
            solver_free(applied_deltas);
            return true;
        }
        if (bomb_count <= SEMANTIC_PREID_MIN_REMAINING_BOMBS) {
            solver_log("PreID stop: keep remaining bombs left=%d min=%d",
                       bomb_count, SEMANTIC_PREID_MIN_REMAINING_BOMBS);
            SDBG_LOG("[PREID] stop reason=min_remaining left=%d min=%d\n",
                       bomb_count, SEMANTIC_PREID_MIN_REMAINING_BOMBS);
            solver_free(applied_deltas);
            return true;
        }
        PreIdReachabilityReport before = semantic_preid_evaluate_reachability();
        semantic_preid_log_report(before, "before");
        if (before.perfect_matching) {
            if (before.active_box_count > 1) {
                solver_log("PreID defer: multi-box graph matching left to Phase2");
                SDBG_LOG("[PREID] defer reason=multi_box_graph_perfect boxes=%d targets=%d reach=%d bombs=%d\n",
                           before.active_box_count,
                           before.target_count,
                           before.reachable_count,
                           bomb_count);
                solver_free(applied_deltas);
                return true;
            }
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
                solver_free(applied_deltas);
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
            solver_free(applied_deltas);
            return true;
        }

        PreIdBombCandidate candidate;
        candidate.found = false;
        candidate.bomb_index = -1;
        candidate.wall = point(-1, -1);
        candidate.score = -CLASSIC_INF_COST;
        candidate.bomb_cost = CLASSIC_INF_COST;
        if (!semantic_preid_pick_bomb_candidate(before,
                                                rejected_walls,
                                                applied_deltas,
                                                applied_delta_count,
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
            solver_free(applied_deltas);
            return true;
        }

        solver_log("PreID plan iter=%d wall=(%d,%d) bomb=%d score=%d cost=%d gain_box=%d gain_tgt=%d gain_reach=%d",
                   iter + 1,
                   candidate.wall.x + 1,
                   candidate.wall.y + 1,
                   candidate.bomb_index,
                   candidate.score,
                   candidate.bomb_cost,
                   candidate.gain_box_any,
                   candidate.gain_target_any,
                   candidate.gain_reach);
        if (candidate.bomb_cost > max_candidate_cost) {
            SDBG_LOG("[PREID] yield reason=cost_gate iter=%d wall1=(%d,%d) cost=%d max=%d\n",
                     iter + 1, candidate.wall.x + 1, candidate.wall.y + 1,
                     candidate.bomb_cost, max_candidate_cost);
            solver_free(applied_deltas);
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
                   iter + 1,
                   candidate.wall.x, candidate.wall.y,
                   candidate.wall.x + 1, candidate.wall.y + 1,
                   candidate.bomb_index,
                   candidate.score,
                   candidate.bomb_cost);
        bool interrupted_for_observation = false;
        if (execute_bomb_task(candidate.wall, true,
                              &interrupted_for_observation)) {
            if (action_taken) *action_taken = true;
            if (interrupted_for_observation) {
                SDBG_LOG("[PREID] yield reason=enroute_observation iter=%d wall1=(%d,%d)\n",
                         iter + 1, candidate.wall.x + 1, candidate.wall.y + 1);
                solver_free(applied_deltas);
                return true;
            }
            ++preid_bombs_used;
            if (executed_delta.valid && applied_delta_count < MAX_BOXES) {
                applied_deltas[applied_delta_count++] = executed_delta;
            }
            capture_replay_frame();
            print_grid();
            PreIdReachabilityReport after_exec = semantic_preid_evaluate_reachability();
            semantic_preid_log_report(after_exec, "after-exec");
            SDBG_LOG("[PREID] yield reason=one_step iter=%d used=%d left=%d\n",
                     iter + 1, preid_bombs_used, bomb_count);
            solver_free(applied_deltas);
            return true;
        }

        if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
            strncmp(last_action_status, "Move failed", 11) == 0) {
            solver_log("PreID abort: %s", last_action_status);
            solver_free(applied_deltas);
            return false;
        }

        solver_log("PreID reject wall=(%d,%d): %s",
                   candidate.wall.x + 1,
                   candidate.wall.y + 1,
                   last_action_status);
        rejected_walls.push_back(candidate.wall);
    }

        solver_log("PreID stop: iteration limit reached");
        SDBG_LOG("[PREID] stop reason=iter_limit used=%d left=%d\n",
                   preid_bombs_used, bomb_count);
        solver_free(applied_deltas);
        return true;
#endif
}
#endif // ENABLE_PREID_PLANNING

// 优化版路径节点函数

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
        
        // MOVE 或 PUSH 序列起点
        // 确定方向
        int dx = 0, dy = 0;
        if (act.type == ActionType::MOVE) {
            dx = act.pos.x - curr.x;
            dy = act.pos.y - curr.y;
        } else { // PUSH
            dx = act.player_to.x - curr.x;
            dy = act.player_to.y - curr.y;
        }
        
        // 前瞻
        int j = i + 1;
        Action merged = act;
        
        while (j < rawPath.size) {
            Action next_act = rawPath[j];
            if (next_act.type != act.type) break;
            
            // 如果是 PUSH,box_char 必须匹配
            if (act.type == ActionType::PUSH && next_act.box_char != act.box_char) break;
            
            int ndx = 0, ndy = 0;
            if (next_act.type == ActionType::MOVE) {
                ndx = next_act.pos.x - merged.pos.x;
                ndy = next_act.pos.y - merged.pos.y;
            } else { // PUSH
                ndx = next_act.player_to.x - merged.player_to.x;
                ndy = next_act.player_to.y - merged.player_to.y;
            }
            
            // 检查是否同方向
            bool same_dir = false;
            // 求解器只生成严格水平或垂直动作
            if (dx != 0 && ndx != 0 && ((dx > 0) == (ndx > 0)) && dy == 0 && ndy == 0) same_dir = true;
            else if (dy != 0 && ndy != 0 && ((dy > 0) == (ndy > 0)) && dx == 0 && ndx == 0) same_dir = true;
            
            if (!same_dir) break;
            
            // 扩展
            if (merged.type == ActionType::MOVE) {
                merged.pos = next_act.pos;
            } else { // PUSH
                merged.pos = next_act.pos; // 箱子最终位置
                merged.player_to = next_act.player_to; // 玩家最终位置
            }
            j++;
        }
        
        // 生成合并动作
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
    // 优化路径以减少电机指令

    // 从 raw_plan 计算路径指标供 SDBG 诊断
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
    if (plan.empty() && (final_offset_x != 0.0f || final_offset_y != 0.0f)) {
        Action stay;
        stay.type = ActionType::MOVE;
        stay.pos = player;
        stay.box_char = 0;
        stay.player_to = point(0, 0);
        plan.push_back(stay);
    }
    if (!prepare_pending_collision_margin_recenter_for_plan(plan,
                                                            0,
                                                            final_offset_x,
                                                            final_offset_y,
                                                            "step_plan")) {
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
        if (game_mode == GAME_MODE_CLASSIC) {
            classic_exec_diag_latch(CLASSIC_EXEC_DIAG_RECENTER,
                                    move_debug_get_last_result(),
                                    pending_margin_recenter_valid ? pending_margin_recenter_center : player,
                                    point(-1, -1));
        }
#endif
        return false;
    }

    for(int i=0; i<plan.size; ++i) {
        if (!prepare_pending_collision_margin_recenter_for_plan(plan,
                                                                i,
                                                                final_offset_x,
                                                                final_offset_y,
                                                                "step_action")) {
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
            if (game_mode == GAME_MODE_CLASSIC) {
                classic_exec_diag_latch(CLASSIC_EXEC_DIAG_RECENTER,
                                        move_debug_get_last_result(),
                                        pending_margin_recenter_valid ? pending_margin_recenter_center : player,
                                        point(-1, -1));
            }
#endif
            return false;
        }
        Action action = plan[i];
        float move_reposition_row_offset_grid = 0.0f;
        float move_reposition_col_offset_grid = 0.0f;
        float push_target_row_offset_grid = 0.0f;
        float push_target_col_offset_grid = 0.0f;
        const char* push_margin_tag = "push_normal";
        PushRepositionPathAnalysis move_reposition_analysis = {};
        bool move_reposition_applied = get_move_reposition_margin_offset(plan,
                                                                         initial_player,
                                                                         i,
                                                                         &move_reposition_row_offset_grid,
                                                                         &move_reposition_col_offset_grid,
                                                                         &move_reposition_analysis);
        bool push_target_margin_applied = get_push_collision_margin_offset(
                                              plan,
                                              initial_player,
                                              i,
                                              &push_target_row_offset_grid,
                                              &push_target_col_offset_grid,
                                              &push_margin_tag);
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
        
        // --- 新增:移动字符串与物理移动 ---
        point target_pos = player;
        
        bool merged_with_push = false;
        if (action.type == ActionType::MOVE) {
            target_pos = action.pos;
            // 合并规则:C 段 2 + B/D 同方向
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

        if (move_reposition_applied) {
            point offset_dir = margin_offset_dir_from_grid(move_reposition_row_offset_grid,
                                                           move_reposition_col_offset_grid);
            point next_dir = next_action_step_dir(plan, i, target_pos);
            if (!collision_margin_offset_is_safe(target_pos,
                                                 offset_dir,
                                                 REPOSITION_LEAVE_COLLISION_MARGIN_GRID,
                                                 next_dir,
                                                 point(-1, -1),
                                                 "reposition")) {
                move_reposition_applied = false;
                move_reposition_row_offset_grid = 0.0f;
                move_reposition_col_offset_grid = 0.0f;
            }
            point approach_dir = normalize_axis_step(player, target_pos);
            if (move_reposition_applied &&
                !collision_margin_entry_is_safe(target_pos,
                                                offset_dir,
                                                REPOSITION_LEAVE_COLLISION_MARGIN_GRID,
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
#if PUSH_COLLISION_MARGIN_RECENTER_ENABLED
            point next_dir(0, 0);
#else
            point next_dir = next_action_step_dir(plan, i, target_pos);
#endif
            if (!collision_margin_offset_is_safe(target_pos,
                                                 offset_dir,
                                                 offset_distance_grid,
                                                 next_dir,
                                                 action.pos,
                                                 push_margin_tag)) {
                push_target_margin_applied = false;
                push_target_row_offset_grid = 0.0f;
                push_target_col_offset_grid = 0.0f;
            }
            point approach_dir = normalize_axis_step(player, target_pos);
            if (push_target_margin_applied &&
                !collision_margin_entry_is_safe(target_pos,
                                                offset_dir,
                                                offset_distance_grid,
                                                approach_dir,
                                                action.pos,
                                                push_margin_tag)) {
                push_target_margin_applied = false;
                push_target_row_offset_grid = 0.0f;
                push_target_col_offset_grid = 0.0f;
            }
        }
        bool final_offset_applied = (action.type == ActionType::MOVE &&
                                     i == plan.size - 1 &&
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
                                                 "final_offset")) {
                final_offset_x = 0.0f;
                final_offset_y = 0.0f;
                final_offset_applied = false;
            }
            if (final_offset_applied &&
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
        
        // 构造移动字符串
        char move_str[64];
        memset(move_str, 0, sizeof(move_str));
        
        int dx = target_pos.x - player.x;
        int dy = target_pos.y - player.y;
        float action_sync_offset_x = 0.0f;
        float action_sync_offset_y = 0.0f;
        bool push_target_margin_executed = false;
        bool move_needed = (dx != 0 || dy != 0 || final_offset_applied ||
                            push_target_margin_applied);
        
        if (move_needed) {
            char dir = 0;
            int dist = 0;
            
            if (dx < 0) { dir = 'U'; dist = -dx; }
            else if (dx > 0) { dir = 'D'; dist = dx; }
            else if (dy < 0) { dir = 'L'; dist = -dy; }
            else if (dy > 0) { dir = 'R'; dist = dy; }
            else if (push_target_margin_applied || final_offset_applied) {
                point offset_dir = push_target_margin_applied
                                   ? margin_offset_dir_from_grid(push_target_row_offset_grid,
                                                                 push_target_col_offset_grid)
                                   : margin_offset_dir_from_grid(final_offset_y / GRID_Y_UNIT,
                                                                 final_offset_x / GRID_X_UNIT);
                if (offset_dir.x < 0) dir = 'U';
                else if (offset_dir.x > 0) dir = 'D';
                else if (offset_dir.y < 0) dir = 'L';
                else if (offset_dir.y > 0) dir = 'R';
            }
            
            if (dist >= sizeof(move_str)) dist = sizeof(move_str) - 1;
            
            for(int k=0; k<dist; ++k) move_str[k] = dir;
            move_str[dist] = '\0';

            // 状态显示优化:"Move" 不打日志,只打到状态头
            rt_snprintf(last_action_status, sizeof(last_action_status), "Move: %s", move_str);
            // PRINT_MSG("Move: %s -> (%d,%d)\n", move_str, target_pos.x + 1, target_pos.y + 1); // 屏蔽防刷屏
            if (debug_stats) SDBG_LOG("[MOVE EXEC] path=%s from=(%d,%d) to=(%d,%d) action=%d idx=%d/%d\n",
                       move_str,
                       player.x + 1, player.y + 1,
                       target_pos.x + 1, target_pos.y + 1,
                       (int)action.type, i + 1, plan.size);
            
            // 更新全局目标变量用于显示(1-based)
            solver_current_row = player.x + 1;
            solver_current_col = player.y + 1;
            solver_next_target_row = target_pos.x + 1;
            solver_next_target_col = target_pos.y + 1;
            solver_next_dir = move_str[0] ? move_str[0] : dir;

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
            
            extern int g_motion_profile_bucket;
            // 2026-06-13 [bucket-judgment-euclid] 同 plan-step 块: 用 dx²+dy² 替代 dist==1
            //   详见 semantic_solver_port.h::SHORT_BUCKET_EUCLID_MAX_GRID_SQ.
            //   当前 solver 仅 UDLR 直行, 直 1 格行为零变化; 未来加斜向 action 直接生效.
            const int euclid_sq = dx * dx + dy * dy;
            point profile_dir = normalize_axis_step(player, target_pos);
            if (point_manhattan_len(profile_dir) != 1) {
                if (push_target_margin_applied) {
                    profile_dir = margin_offset_dir_from_grid(push_target_row_offset_grid,
                                                              push_target_col_offset_grid);
                } else if (final_offset_applied) {
                    profile_dir = margin_offset_dir_from_grid(final_offset_y / GRID_Y_UNIT,
                                                              final_offset_x / GRID_X_UNIT);
                }
            }
            if (euclid_sq > SHORT_BUCKET_EUCLID_MAX_GRID_SQ &&
                (action.type == ActionType::PUSH ||
                 action.type == ActionType::EXPLODE)) {
                g_motion_profile_bucket = MOTION_BUCKET_LONG;
            } else if ((euclid_sq <= SHORT_BUCKET_EUCLID_MAX_GRID_SQ || final_offset_applied) &&
                       (action.type == ActionType::PUSH ||
                        action.type == ActionType::MOVE ||
                        action.type == ActionType::EXPLODE)) {
                g_motion_profile_bucket = MOTION_BUCKET_SHORT;
            } else {
                g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
            }
            // 2026-06-12 [6档-profile-fix-v5] direction 切: 跟 plan 块同款, helper 走标准反投影
            //   原版 (dx != 0) 当纵向, 等于把 row 方向 (U/D) 当车体前进/后退, 车头旋了 90° 后错位.
            //   v5 helper 走数学对的标准反投影, 用 α_virt = current_angle + g_target_board_offset_deg
            //   (任务方向基于虚拟世界, 物理 yaw 转虚拟 yaw, 用户 2026-06-12 19:15 确认).
            // 2026-07-01 [speed-pid-4way] 速度环 4 向方向档: 跟 profile direction 同站点写
            g_speed_pid_direction = motion_speed_pid_dir_from_global_dxdy(profile_dir.x, profile_dir.y);
            g_is_long_push = (g_motion_profile_bucket == MOTION_BUCKET_LONG) ? 1 : 0;
            // 信任度调度: 按桶号 + 是否在二次发车保护段 → 写入 KF
            {
                int inherited_left = motion_get_inherited_angle_segments_remaining();
                int trust_pct = motion_trust_pct_for_segment(g_motion_profile_bucket, inherited_left > 0);
                motion_set_follower_trust_pct(trust_pct);
                if (inherited_left > 0) {
                    SDBG_LOG("[MOVE-PREP] bucket=%d inherited_left=%d trust=%d (%s)\n",
                             g_motion_profile_bucket, inherited_left, trust_pct,
                             motion_trust_pct_name(trust_pct));
                } else {
                    SDBG_LOG("[MOVE-PREP] bucket=%d trust=%d (%s)\n",
                             g_motion_profile_bucket, trust_pct,
                             motion_trust_pct_name(trust_pct));
                }
            }
            
            // 调用物理移动
            if (!dry_run) {
                MoveResult move_result;
                float vis_target_row = (float)(target_pos.x + 1);
                float vis_target_col = (float)(target_pos.y + 1);
                if (push_target_margin_applied) {
                    vis_target_row += push_target_row_offset_grid;
                    vis_target_col += push_target_col_offset_grid;
                    action_sync_offset_x += push_target_col_offset_grid * GRID_X_UNIT;
                    action_sync_offset_y += push_target_row_offset_grid * GRID_Y_UNIT;
                    push_target_margin_executed = true;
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
                uint8_t first_move_force_visual = semantic_first_move_visual_guided_consume(
                    action.type == ActionType::MOVE ? 1u : 0u);
                if (first_move_force_visual && semantic_axis_log_enabled()) {
                    SDBG_LOG("[ODOM_ONLY] first MOVE after departure uses visual guide target=(%.2f,%.2f)\n",
                               (double)vis_target_row,
                               (double)vis_target_col);
                }
                if (!semantic_execute_target_float(vis_target_row,
                                                   vis_target_col,
                                                   (action.type == ActionType::PUSH || merged_with_push) ? 1u : 0u,
                                                   first_move_force_visual,
                                                   first_move_force_visual ? 0u : 1u,
                                                   &move_result)) {
                    g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
                    g_is_long_push = 0;
                    g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
                    motion_consume_inherited_angle_protection();
                    move_clear_segment_preview();
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                    if (game_mode == GAME_MODE_CLASSIC) {
                        classic_exec_diag_latch(CLASSIC_EXEC_DIAG_MOVE_CALL,
                                                move_result,
                                                target_pos,
                                                point(-1, -1));
                    }
#endif
                    buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL); g_omv_solver_exec_failed = true;
                    return false;
                }
                if (debug_stats) SDBG_LOG("[MOVE EXEC] result=%s path=%s target=(%d,%d)\n",
                           move_result_name(move_result), move_str,
                           target_pos.x + 1, target_pos.y + 1);
                if (!semantic_move_result_allows_progress(move_result)) {
                    solver_log("Move failed: %s target=(%d,%d) path=%s",
                               move_result_name(move_result), target_pos.x + 1, target_pos.y + 1, move_str);
                    set_move_failure_status(last_action_status, sizeof(last_action_status), move_result);
                    g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
                    g_is_long_push = 0;
                    g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
                    motion_consume_inherited_angle_protection();
                    move_clear_segment_preview();
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                    if (game_mode == GAME_MODE_CLASSIC) {
                        classic_exec_diag_latch(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                                move_result,
                                                target_pos,
                                                point(-1, -1));
                    }
#endif
                    buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL); g_omv_solver_exec_failed = true;
                    return false;
                }
                commit_pending_collision_margin_recenter_merge("step_action");
                if (push_target_margin_executed && debug_stats) {
                    SDBG_LOG("[PUSH-MARGIN] exec=step kind=%s box=(%d,%d) to=(%d,%d)\n",
                             push_margin_tag,
                             action.player_to.x + 1, action.player_to.y + 1,
                             action.pos.x + 1, action.pos.y + 1);
                }
#if PUSH_COLLISION_MARGIN_RECENTER_ENABLED
                if (push_target_margin_executed) {
                    point offset_dir = margin_offset_dir_from_grid(push_target_row_offset_grid,
                                                                   push_target_col_offset_grid);
                    point recenter_dir((int8_t)(-offset_dir.x), (int8_t)(-offset_dir.y));
                    if (!defer_collision_margin_recenter(target_pos,
                                                         recenter_dir,
                                                         push_margin_tag)) {
                        g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
                        g_is_long_push = 0;
                        g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
                        motion_consume_inherited_angle_protection();
                        move_clear_segment_preview();
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                        if (game_mode == GAME_MODE_CLASSIC) {
                            classic_exec_diag_latch(CLASSIC_EXEC_DIAG_RECENTER_QUEUE,
                                                    move_debug_get_last_result(),
                                                    target_pos,
                                                    point(-1, -1));
                        }
#endif
                        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL); g_omv_solver_exec_failed = true;
                        return false;
                    }
                }
#endif
            } // end if (!dry_run)

            g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
            g_is_long_push = 0;
            g_speed_pid_direction = SPEED_PID_DIR_FORWARD;
            motion_consume_inherited_angle_protection();
            move_clear_segment_preview();
        }
        
        point player_before_action = player;

        // 更新内部状态(玩家)
        player = target_pos;
        {
            if (!handle_pose_sync_after_motion(player, target_pos, "after push/boom",
                                               action_sync_offset_x, action_sync_offset_y)) {
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                if (game_mode == GAME_MODE_CLASSIC) {
                    classic_exec_diag_latch(CLASSIC_EXEC_DIAG_POSE_SYNC,
                                            -1,
                                            pose_sync_last_expected,
                                            pose_sync_last_observed);
                }
#endif
                buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL); g_omv_solver_exec_failed = true;
                return false;
            }
        }
        
        // 更新箱子/bomb 状态
        if (action.type == ActionType::PUSH) {
             rt_snprintf(last_action_status, sizeof(last_action_status), "PUSH %c to (%d,%d)", action.box_char, action.pos.x+1, action.pos.y+1);
             point push_dir = normalize_axis_step(action.player_to, action.pos);
             point pushed_object_from((int8_t)(player_before_action.x + push_dir.x),
                                      (int8_t)(player_before_action.y + push_dir.y));
             
             if (action.box_char == '*') {
                 // 在推前位置找 bomb。对于合并的长推动作,
                 // action.player_to 是玩家最终位置,不是原始 object 格。
                 bool bomb_found = false;
                 for(int b=0; b<bomb_count; ++b) {
                     if (bombs[b] == pushed_object_from) {
                         bombs[b] = action.pos;
                         bomb_found = true;
                         break;
                     }
                 }
                 // 兜底:精确匹配失败时,试曼哈顿距离 <= 1
                 if (!bomb_found) {
                     int best_b = -1;
                     int best_dist = 2; // 阈值:只接受 dist <= 1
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
                 // 优先按位置 + 字符兜底(对重复 ID 安全)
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

                 // 按位置的 "last push" 检查:从同一位置
                 // 后续的 PUSH 意味着同一箱子被再次推动。
                 // 对重复 box ID 安全,不依赖字符匹配。
                 bool is_last_push = push_action_is_last_for_object(plan, initial_player, i);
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
            
            // 统一双半径爆炸语义：collect -> apply -> state/cache update。
            SimpleVector<point> tiles;
            collect_blast_tiles(action.pos, &tiles, /*skip_player=*/true, /*skip_boxes=*/true);
            apply_blast_to_grid(grid, rows, cols, tiles);
            
            // 移除 Bomb —— 前面的 PUSH 已把 bomb 移到
            // action.pos(墙)上,搜索那里而不是 target_pos。
            int bomb_idx = -1;
            for(int b=0; b<bomb_count; ++b) {
                if (bombs[b] == action.pos) {
                    bomb_idx = b;
                    break;
                }
            }
            if (bomb_idx != -1) {
                // 从数组中移除
                if (bomb_idx < bomb_count - 1) bombs[bomb_idx] = bombs[bomb_count - 1];
                bomb_count--;
            } else {
                 // 兜底:bomb 在爆炸中心曼哈顿距离 1 内
                 for(int k=0; k<bomb_count; ++k) {
                     if (heuristic(bombs[k], action.pos) <= 1) {
                         if (k < bomb_count - 1) bombs[k] = bombs[bomb_count - 1];
                         bomb_count--;
                         break;
                     }
                 }
            }

            // 玩家已通过前序 PUSH 到达 action.player_to
            player = action.player_to;
            invalidate_planning_caches_after_state_change();
        }

        capture_replay_frame();

        if (g_demo_enabled) {
            print_grid();
            // my_sleep_ms(100); // 缩短延时
        }

        if (!dry_run && !semantic_manual_pause_if_stepwise(SEMANTIC_MANUAL_STATE_PAUSED_STEP, last_action_status)) {
            /* 码 41: stepwise 暂停等待外部命令失败 (g_manual_solver_sem ERROR 等),
             * 走的也是 execute_plan_step_by_step 中止路径 */
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
            if (game_mode == GAME_MODE_CLASSIC) {
                classic_exec_diag_latch(CLASSIC_EXEC_DIAG_MANUAL_PAUSE,
                                        -1,
                                        player,
                                        point(-1, -1));
            }
#endif
            buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL); g_omv_solver_exec_failed = true;
            return false;
        }
    }
    
    print_grid();
    // dry_run 跳过 100ms demo 节奏阻塞: 该 sleep 仅服务真车 demo 节奏感, sdbg/
    // 仿真路径不需要节奏停顿; 真车 (dry_run==false) 行为字节级不变。
    // 调研 (d442ec5 OBS PROF 日志) 显示 execute_plan_step_by_step 在 dry_run
    // 下被 OBS_P1_MOVE+SEM_EXEC 占总时 ~31.6%, 其中相当一部分是这条 100ms 阻塞
    // (每次 solve 内每次 execute_plan_step_by_step 末尾都会触发, n ~ 10-15/solve)。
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
        // 这里仍把 player 对齐到观察到的位置,方便日志/界面显示真实锚点。
        // 但返回 DESYNC 让上层立即停下并重新接续,而不是继续执行旧计划。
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
    angle_deg = fmodf(angle_deg, 360.0f);
    if (angle_deg > 180.0f) angle_deg -= 360.0f;
    else if (angle_deg <= -180.0f) angle_deg += 360.0f;
    return angle_deg;
}

static bool turn_to_physical_angle(float target_physical_angle) {
    float physical_target = normalize_heading_deg_local(target_physical_angle);
    float initial_err = normalize_heading_deg_local(physical_target - current_angle);
    bool rotated = fabsf(initial_err) >= TURN_ARRIVAL_THRESHOLD_DEG;
    int prev_angle_pid_mode = motion_angle_pid_get_mode();
    float prev_turn_maxo = SysAngleTurnPID_MaxO;
    float prev_turn_fine_maxo = SysAngleTurnFinePID_MaxO;

    set_position_integration(0);
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
    SysAngleTurnPID_MaxO = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT;
    SysAngleTurnFinePID_MaxO = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT;
    AngleSetpoint = physical_target;

    for (int i = 0; i < 200; ++i) {
        float err = normalize_heading_deg_local(physical_target - current_angle);
        if (fabsf(err) < TURN_ARRIVAL_THRESHOLD_DEG) break;
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }

    move_stop();
    SysAngleTurnPID_MaxO = prev_turn_maxo;
    SysAngleTurnFinePID_MaxO = prev_turn_fine_maxo;
    set_position_integration(1);
    motion_angle_pid_set_mode(prev_angle_pid_mode);
    return rotated;
}

static bool turn_to_angle(float target_angle) {
    // Absolute virtual heading command. Values outside one circle are reduced
    // modulo 360; e.g. 400 deg means virtual heading 40 deg, not a 400 deg spin.
    float virtual_target = normalize_heading_deg_local(target_angle);
    float initial_err = normalize_heading_deg_local(
        virtual_target - (current_angle + g_target_board_offset_deg));
    bool rotated = fabsf(initial_err) >= TURN_ARRIVAL_THRESHOLD_DEG;
    int prev_angle_pid_mode = motion_angle_pid_get_mode();
    float prev_turn_maxo = SysAngleTurnPID_MaxO;
    float prev_turn_fine_maxo = SysAngleTurnFinePID_MaxO;

    // 用系统 PID 转弯
    set_position_integration(0); // 旋转期间暂停位置积分
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
    SysAngleTurnPID_MaxO = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT; // 降低最大输出让旋转更顺
    SysAngleTurnFinePID_MaxO = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT;
    float physical_target = normalize_heading_deg_local(virtual_target - g_target_board_offset_deg);
    AngleSetpoint = physical_target;

    // 等待完成 (超时 4s)
    for(int i=0; i<200; ++i) {
        float err = normalize_heading_deg_local(
            virtual_target - (current_angle + g_target_board_offset_deg));

        if (fabsf(err) < TURN_ARRIVAL_THRESHOLD_DEG) break;

        // 确保没有手动速度干扰
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }
    move_stop();
    SysAngleTurnPID_MaxO = prev_turn_maxo; // 恢复转向模式原输出限幅
    SysAngleTurnFinePID_MaxO = prev_turn_fine_maxo;
    set_position_integration(1); // 恢复位置积分
    motion_angle_pid_set_mode(prev_angle_pid_mode);
    return rotated;
}

#if POSITION_LOOP_EXPERIMENT_ENABLED
extern "C" int solver_turn_to_virtual_angle(float target_angle)
{
    return turn_to_angle(target_angle) ? 1 : 0;
}
#endif

static bool turn_to_face_static(point player_pos, point target_pos) {
    int dx = target_pos.x - player_pos.x; // 行差(下+)
    int dy = target_pos.y - player_pos.y; // 列差(右+)

    // 网格 (行, 列) 映射到角度 (0=右, 90=下)
    // dx=1 (下) -> 90
    // dx=-1 (上) -> -90
    // dy=1 (右) -> 0
    // dy=-1 (左) -> 180
    // 根据 motion_model.c 校正:
    // 角度 0:小车正向与全局下(Y+)对齐
    // 角度 90:小车正向与全局右(X+)对齐

//    float target_angle = 0;
//    if (dx > 0) target_angle = 0.0f;      // Down
//    else if (dx < 0) target_angle = 180.0f; // Up
//    else if (dy > 0) target_angle = 90.0f;  // Right
//    else if (dy < 0) target_angle = -90.0f; // Left

//    return turn_to_angle(target_angle);
//}
	//---------------------------------------
    float target_angle = 0;
    if (dx > 0) target_angle = 0.0f;      // 下
    else if (dx < 0) target_angle = 180.0f; // Up
    else if (dy > 0) target_angle = 90.0f;  // 右
    else if (dy < 0) target_angle = -90.0f; // 左

    // 2026-06-05: turn_to_angle 前的 current_angle 通用偏置.
    //   任意 current 起点, 按"实际旋转方向 + 角度"分类, 4 个 case 各自一个宏.
    //   物理目标 = target_angle - 180 (跟 turn_to_angle 内部 physical_target 一致, 不归一化).
    //   delta = physical_target - current_angle, 归一化到 (-180, 180].
    //   分类: |delta| < 0.5 → 不转; |delta| ≤ 90 → 90° case (按符号分 cw/ccw); 否则 180° case.
    {
        float physical_target_raw = target_angle - g_target_board_offset_deg;  // = target - 180
        float delta = physical_target_raw - current_angle;
        while (delta > 180.0f) delta -= 360.0f;
        while (delta < -180.0f) delta += 360.0f;
        float abs_delta = fabsf(delta);
        if (abs_delta <=TURN_ARRIVAL_THRESHOLD_DEG) {
            // 不转, 不补偿
        } else if (abs_delta <= 90.0f) {
            // 90° 旋转
            if (delta > 0.0f) {
                current_angle += TURN_FACE_BIAS_90_CCW_DEG;  // 逆时针 90°
            } else {
                current_angle -= TURN_FACE_BIAS_90_CW_DEG;   // 顺时针 90°
            }
        } else {
            // 180° 旋转 (90 < abs_delta ≤ 180)
            if (delta > 0.0f) {
                current_angle += TURN_FACE_BIAS_180_CCW_DEG; // 逆时针 180°
            } else {
                current_angle -= TURN_FACE_BIAS_180_CW_DEG;  // 顺时针 180°
            }
        }
    }

    return turn_to_angle(target_angle);
}
// ============================================================
// 旋转陀螺仪漂移补偿 (2026-06-03) — 见 semantic_solver_port.h 顶部注释
// ------------------------------------------------------------
// 独立累加 (绕开 FOLLOWER_DISABLED 的 encoder_data5_position 强制清零):
//   speed_control.c::PID_thread_entry_1() 末尾, 在
//   encoder_clear_count(ENCODER_5) 清零之前, 调
//   solver_on_enc5_tick(-encoder_get_count(ENCODER_5))
//   我们这边只把 delta 累加到 s_turn_drift_enc5_sum, 不读任何
//   现有变量。这样省赛拆从动轮模式 (FOLLOWER_DISABLED=1) 下,
//   encoder_data5_position 仍被强制 0, 但我们的累加器照常工作。
// 用法:
//   execute_observation_turn() 入口 → solver_record_turn_anchor()
//   摄像头识别完成 → solver_apply_turn_drift_correction(reason)
// 关闭: ENABLE_TURN_DRIFT_CORRECTION = 0 整段消解, 行为回退到现状。
// ============================================================
#if ENABLE_TURN_DRIFT_CORRECTION
// 注: speed_control.c 用 int32_t (stdint.h 风格), 跟这边保持一致避免类型警告
extern "C" void solver_on_enc5_tick(int32_t delta);
static inline void solver_record_turn_anchor(void);
static void solver_apply_turn_drift_correction(const char* reason_tag);

// 独立累加器 — 跟 speed_control.c::encoder_data5_position 完全解耦
// speed_control.c 每 5ms 喂一次增量 (5ms 周期读 + 取反 + 累加, 见该文件末尾)
static int32  s_turn_drift_enc5_sum = 0;    // 累计 ENCODER_5 脉冲 (取反后, 向前为正)
// anchor 快照
static int32  s_turn_anchor_enc5    = 0;    // 旋转开始时的 s_turn_drift_enc5_sum
static float  s_turn_anchor_angle   = 0.0f; // 旋转开始时的 current_angle
static uint8  s_turn_anchor_valid   = 0u;   // 1=有 anchor 待 apply, 0=无

// 5ms 周期 hook: 由 speed_control.c::PID_thread_entry_1() 调用
// 必须 extern "C" 包裹: speed_control.c 是 C 文件, C-linkage 才能找到符号
extern "C" void solver_on_enc5_tick(int32_t delta)
{
    s_turn_drift_enc5_sum += delta;
}

// 在 execute_observation_turn() 入口处调用, 记录"旋转开始瞬间"的快照。
// dry_run 模式下不实际旋转, 也跳过 anchor 记录(后续 apply 会被 dry_run 跳过)。
static inline void solver_record_turn_anchor(void)
{
    s_turn_anchor_enc5  = s_turn_drift_enc5_sum;
    s_turn_anchor_angle = current_angle;
    s_turn_anchor_valid = 1u;
    SDBG_LOG("[TURN-DRIFT] anchor set enc5=%d angle=%.2f\n",
              (int)s_turn_anchor_enc5, (double)s_turn_anchor_angle);
}

// 摄像头识别完成后调用: 读独立累加器 s_turn_drift_enc5_sum 当前值, 与
// anchor 作差, 乘 K 加到 current_angle 上, 同时把 AngleSetpoint 设回
// anchor_angle, 等角度环把车带回到 anchor 角度, 误差 < 阈值或达到超时即返回。
// reason_tag 仅用于日志, 不影响行为。
static void solver_apply_turn_drift_correction(const char* reason_tag)
{
    if (!s_turn_anchor_valid) {
        SDBG_LOG("[TURN-DRIFT] skip %s: no anchor\n",
                  reason_tag ? reason_tag : "?");
        return;
    }
    // 注: dry_run 模式下 execute_observation_turn 入口直接 return,
    //     不会设 anchor, 所以这里 s_turn_anchor_valid 必为 0, 上面会早返。
    //     实际所有调用点(phase 0/phase 1 识别完成)都只在 !dry_run 分支调,
    //     不需要在归位函数里再判一次 dry_run。

    // 归位跟主旋转一致: 临时降 TURN 角度 PID max output, 退出前还原原值
    // (主旋转 turn_to_angle 期间用 ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT, 退出时还原; 这里镜像同样模式)
    int prev_angle_pid_mode = motion_angle_pid_get_mode();
    float prev_turn_maxo = SysAngleTurnPID_MaxO;
    float prev_turn_fine_maxo = SysAngleTurnFinePID_MaxO;
    motion_angle_pid_set_mode(MOTION_ANGLE_PID_MODE_TURN);
    SysAngleTurnPID_MaxO = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT;
    SysAngleTurnFinePID_MaxO = ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT;

    int32  delta_encoder    = s_turn_drift_enc5_sum - s_turn_anchor_enc5;
    float  angle_correction = (float)delta_encoder * TURN_DRIFT_K;

    // 按用户原话: 差值乘 K 加到 current_angle 上; 角度设定值设回 anchor
    current_angle += angle_correction;
    AngleSetpoint  = s_turn_anchor_angle;

    SDBG_LOG("[TURN-DRIFT] apply %s: d_enc=%d d_ang=%.3f anchor=%.2f set=%.2f cur=%.2f\n",
              reason_tag ? reason_tag : "?", (int)delta_encoder,
              (double)angle_correction,
              (double)s_turn_anchor_angle,
              (double)AngleSetpoint,
              (double)current_angle);

    // 等角度环把车带回 anchor 角度
    uint32_t t0 = rt_tick_get();
    while (rt_tick_get() - t0 < TURN_DRIFT_RETURN_TIMEOUT_MS) {
        float err = AngleSetpoint - current_angle;
        if (fabsf(err) < TURN_DRIFT_RETURN_THRESHOLD_DEG) {
            SDBG_LOG("[TURN-DRIFT] settled %s err=%.3f elapsed=%dms\n",
                      reason_tag ? reason_tag : "?",
                      (double)err, (int)(rt_tick_get() - t0));
            break;
        }
        // 维持 0 平移, 让角度环独立工作
        move_omnidirectional(0, 0, 0, 0);
        rt_thread_mdelay(20);
    }
    move_stop();
    // 还原转向模式原 max output (跟 turn_to_angle 退出时的还原一致)
    SysAngleTurnPID_MaxO = prev_turn_maxo;
    SysAngleTurnFinePID_MaxO = prev_turn_fine_maxo;
    motion_angle_pid_set_mode(prev_angle_pid_mode);
    // 单次有效, 防止下一次非旋转路径意外触发
    s_turn_anchor_valid = 0u;
}

// 测试入口: main.c 按键1 调用, 模拟执行任务中一次观察旋转 + 摄像头识别 + 归位
//   - 复刻 execute_observation_turn() 入口的 anchor 记录 (solver_record_turn_anchor)
//   - 调 turn_to_angle 实际旋转到 target_angle
//   - 模拟摄像头识别: 等 recog_ms
//   - 调 solver_apply_turn_drift_correction 走归位逻辑
// 用于现场观察: 编码器差 d_enc / 角度修正量 d_ang / 归位时间 / 是否成功收敛
extern "C" void solver_test_turn_drift_cycle(float target_angle, uint32_t recog_ms)
{
    LOG_I("[TURN-DRIFT-TEST] === KEY1 trigger target=%.1f recog=%dms ===\n",
                (double)target_angle, (int)recog_ms);
    // 1. 模拟 execute_observation_turn() 入口: 记 anchor
    solver_record_turn_anchor();
    // 2. 实际旋转
    turn_to_angle(target_angle);
    // 3. 模拟摄像头识别 (主线程 sleep, 期间 PID 线程继续喂 encoder 增量)
    rt_thread_mdelay(recog_ms);
    // 4. 归位
    solver_apply_turn_drift_correction("key1-test");
    LOG_I("[TURN-DRIFT-TEST] === KEY1 cycle done ===\n");
}
#endif
// 测试入口: main.c 按键1 #else 分支调用, 单纯走一次 turn_to_angle
//   用于现场验证任务执行中的单次角度旋转, 不记 anchor / 不延时 / 不归位
//   看 [TURN-ONLY-TEST] 日志: rotated=1 表示真的转动了, rotated=0 表示已在阈值内没动
extern "C" void solver_test_turn_angle_only(float target_angle)
{
    LOG_I("[TURN-ONLY-TEST] === KEY1 #else trigger target=%.1f ===\n",
                (double)target_angle);
    bool rotated = turn_to_angle(target_angle);
    LOG_I("[TURN-ONLY-TEST] === done rotated=%d final_heading=%.2f ===\n",
                (int)rotated, (double)current_angle);
}
// ----------------------------------------------------------------------------
// select_nearest_return_target
// 从左右两个发车区中心目标中选择距离当前位置最近的一个
// cur_x, cur_y    输入: 当前物理坐标(cm)
// target          输出: 最近发车区的 dock 浮点坐标(G0)
// ----------------------------------------------------------------------------
struct ReturnTargetSelection {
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
    // [fix-2026-06-05 省赛] RETURN_TO_ORIGINAL_ZONE=1: 不再用 ABS 录制坐标作为返航终点.
    // ABS 录制在 leave_start_zone_thread_entry (2283) / stable_xxx_before_depart (2579/2633)
    // 触发, 录制时车在发车区附近但 ABS 可能有 0.1~0.3 G0 偏差, 导致返航到偏差位置而不是
    // RETURN_TARGET_LEFT/RIGHT 整数网格中心. 跟 =0 行为对比:
    //   RETURN_TO_ORIGINAL_ZONE=0: 用 cur_x/cur_y 选最近
    //   RETURN_TO_ORIGINAL_ZONE=1: 用 SWITCH3 派生方向选固定区
    // 行为本体一致 (走 LEFT/RIGHT 候选数组 + 物理坐标 (col+1)*20), 区别只在上一步的选区策略.
    //
    // 2026-06-12 [fix-return-zone-original-up-down] 改用 g_depart_start_zone_is_right:
    //   原用 start_zone_offset_direction (移出方向), 漏了 KEY1/3 (=3, =4) 路径.
    //   KEY1/3 只决定"开出去朝场地 -Y / +Y", 不决定"从 LEFT 还是 RIGHT 出发".
    //   发车区永远只有 LEFT/RIGHT, KEY1/3 也得从 SWITCH3 (首次) / g_last (二次+) 取区.
    //   返航选区需要的是"发车区在哪边", 不是"开出去方向".
    //
    // g_depart_start_zone_is_right 语义 (serial_uart.c:1737):
    //   0 = 从 LEFT 发车区出发  → 返航回 LEFT  (anchor_g0=(5,1))
    //   1 = 从 RIGHT 发车区出发 → 返航回 RIGHT (anchor_g0=(5,14))
    //
    // 生命周期: start_zone_handoff_prepare_for_restart (serial_uart.c:1972/1976) 清零,
    // 但返航在 prepare_for_restart 之前 (select_nearest_return_target 在 solver 线程
    // 调, 返航后才 g_auto_run_count++ 和 prepare_for_restart), 所以关卡一/二返航时
    // 都能读到上一次发车时记录的区.
    if (g_depart_start_zone_is_right == 0 || g_depart_start_zone_is_right == 1) {
        // 跟 fallback 一样的 LEFT/RIGHT 候选, 但只取发车区选的那个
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
        // g_depart_start_zone_is_right=1 → 从 RIGHT 出发 → 选 RIGHT (idx=0)
        // g_depart_start_zone_is_right=0 → 从 LEFT 出发  → 选 LEFT  (idx=1)
        int sw_idx = (g_depart_start_zone_is_right == 1) ? 0 : 1;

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
    // g_depart_start_zone_is_right==0: 异常 fallback, 走下面"选最近"路径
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
        SDBG_LOG("[P3-RETURN] target selected zone=%s cur_cm=(%d,%d) offset_g0=(%s,%s) dock_g0=(%s,%s)\n",
               target->zone_tag,
               (int)cur_x, (int)cur_y,
               row_offset_buf, col_offset_buf,
               dock_row_buf, dock_col_buf);
    }
}

static MoveResult execute_return_target_visual_guided_float(float target_row_1based, float target_col_1based)
{
    int target_row_display = (int)(target_row_1based + 0.5f);
    int target_col_display = (int)(target_col_1based + 0.5f);
    MoveResult move_ret = MOVE_RESULT_ABORTED;
    // 2026-06-02 fix: dock 拉回前重置 trust 到基线 (pct=100)
    //   之前 LONG/SHORT 段可能把 KF 切到 K=0.95 (LONG) 或 K=0.83 (SHORT)
    //   dock 拉回是 4+ grid 斜向移动, 过信从动轮会让斜向累积误差被当真值 → 位置飘
    //   重置到 pct=100 → R=0.25 → K=0.88, 跟 5/29 之前 (无 trust 调度) 行为一致
    motion_set_follower_trust_pct(100);
    if (!semantic_execute_target_float(target_row_1based,
                                       target_col_1based,
                                       0u,
                                       1u,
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
                LOG_I("[P3-RETURN-RECHECK] settle ok waited=%ums stable=%ums speed_x100=%d gyro_x100=%d\n",
                           (unsigned int)waited_ms,
                           (unsigned int)stable_ms,
                           (int)(body_speed_cmps * 100.0f + 0.5f),
                           (int)(yaw_rate_dps * 100.0f + 0.5f));
                return true;
            }
        } else {
            if ((waited_ms % 100u) == 0u) {
                LOG_I("[P3-RETURN-RECHECK] settle waiting pose_valid=%d speed_x100=%d gyro_x100=%d stable=%u/%u\n",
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

    LOG_I("[P3-RETURN-RECHECK] settle timeout after %ums, continue conservatively\n",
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
            LOG_I("[P3-RETURN-RECHECK] confirmed NOMAP zone=%s compensate=%d\n",
                       return_target.zone_tag, compensation_count);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, RGB565_GREEN, "杩旇埅澶嶆鎴愬姛 宸插洖鍙戣溅鍖");
            return_recheck_reset();
            return true;
        }

        if (state == RETURN_RECHECK_GOT_VALID_MAP) {
            MoveResult move_ret;
            if (compensation_count >= RETURN_RECHECK_MAX_COMPENSATIONS) {
                LOG_I("[P3-RETURN-RECHECK] compensation limit reached=%d\n",
                           RETURN_RECHECK_MAX_COMPENSATIONS);
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "杩旇埅澶嶆琛ュ伩瓒呴檺");
                return_recheck_reset();
                return false;
            }
            compensation_count++;
            LOG_I("[P3-RETURN-RECHECK] valid map detected zone=%s, compensation #%d\n",
                       return_target.zone_tag, compensation_count);
            ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "杩旇埅澶嶆:鏈夊湴鍥?琛ュ伩涓");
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
                LOG_I("[P3-RETURN-RECHECK] compensation failed result=%s\n",
                           move_result_name(move_ret));
                ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "杩旇埅琛ュ伩澶辫触:%s", move_result_name(move_ret));
                return false;
            }
            continue;
        }

        LOG_I("[P3-RETURN-RECHECK] wait result timeout/idle state=%d zone=%s\n",
                   (int)state, return_target.zone_tag);
        LOG_I("[P3-RETURN-RECHECK] wait result timeout\n");
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "杩旇埅澶嶆瓒呮椂");
        return_recheck_reset();
        return false;
    }
}
#endif // ENABLE_RETURN_RECHECK_COMPENSATION

// =============================================================================
// Phase 0 Observation Simulation (SDBG dry_run only)
// 贪心最近邻 + BFS,遍历所有箱子和目标旁边的观察点
// 箱子和目标。用于在回放中可视化观察路径。
// =============================================================================
bool SemanticSolver::simulate_phase0_observation() {
    if (game_mode != 1) return true;  // 浠?Semantic 妯″紡

    // --- 1. 收集所有需要观察的目标 ---
    struct ObsTarget {
        point target_pos;   // 被观察物体的位置
        int type;           // 0=箱子,1=目标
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
    // 障碍物判定:墙('#') + 箱子位置
    // 目标值可空跳过,Phase 0 不推箱子

    // 内部 lambda:检查某点是否可达
    auto is_walkable = [&](int r, int c) -> bool {
        if (r < 0 || r >= rows || c < 0 || c >= cols) return false;
        if (grid[r][c] == '#') return false;
        for (int b = 0; b < box_count; b++) {
            if (boxes[b].active && boxes[b].pos.x == r && boxes[b].pos.y == c)
                return false;
        }
        return true;
    };

    // BFS 计算距离(不回溯路径)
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
        return -1; // 涓嶅彲杈?
    };

    // BFS 获取路径并构建 Action 序列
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
        // 鍙嶈浆骞舵瀯閫?Action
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

        // --- 4. 构建路径并执行 ---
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
    if (game_mode != 0) {  // Semantic 妯″紡锛圕lassic 璧?infer_mapping锛?
        // 由 id 字符推断 real_id(模拟 Phase 1 识别结果)
        for (int i = 0; i < box_count; i++) {
            if (boxes[i].active) {
                mark_semantic_observation_success(true, i, boxes[i].id);  // id 瀛樺偍鐨勬槸 A-J
            }
        }
        for (int i = 0; i < target_count; i++) {
            mark_semantic_observation_success(false, i, targets[i].id);  // id 瀛樺偍鐨勬槸 0-9
        }
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: simulated Phase 1 identification from map chars\n");
    } else {
        // Classic 妯″紡锛氭爣璁?verified 鍗冲彲锛孭hase 2 浣跨敤 infer_mapping() 缁撴灉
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
    solve_impl();

    if (!pending_margin_recenter_valid) {
        return;
    }
    if (pending_margin_recenter_flush_failed) {
        solver_log("Margin recenter exit cleanup already failed; pending retained at (%d,%d)",
                   pending_margin_recenter_center.x + 1,
                   pending_margin_recenter_center.y + 1);
        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL);
        g_omv_solver_exec_failed = true;
        return;
    }
    if (!flush_pending_collision_margin_recenter("solve_exit")) {
        solver_log("Margin recenter exit cleanup failed; pending retained at (%d,%d)",
                   pending_margin_recenter_center.x + 1,
                   pending_margin_recenter_center.y + 1);
        buzzer_set_persistent_error(BUZZ_DIGIT_EXEC_FAIL);
        g_omv_solver_exec_failed = true;
    }
}

void SemanticSolver::solve_impl() {
    if (!grid) {
        PRINT_MSG("Error: Grid not allocated, cannot solve.\n");
        return;
    }
    /* 端到端计时埋点(仅 debug_stats 下生效):
     * 覆盖 solve() 全程——含 print_grid、inter 日志、MOVE EXEC 打印、
     * execute_plan_step_by_step 等所有 UART 和 debug 输出,对应你手按串口
     * 看到的 96s/110s 那个区间。下次不用手按,直接读 TOTAL elapsed_ms 即可。*/
    uint32_t t_solve_start = debug_stats ? rt_tick_get() : 0;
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

    // 重置子项计时/计数的暂存区,避免上段残留并防最后末端状态误报
    s_classic_build_ms    = 0;
    s_classic_core_ms     = 0;
    s_classic_core_status = "N/A";

    reset_pose_sync_state();
    if (!dry_run) {
        semantic_first_move_visual_guided_arm();
    } else {
        semantic_first_move_visual_guided_disarm();
    }
    if (debug_stats) SDBG_LOG("[SOLVER] solve entered before print_grid. rows=%d cols=%d boxes=%d targets=%d bombs=%d pos=(%d,%d)\n",
               rows, cols, box_count, target_count, bomb_count,
               player.x + 1, player.y + 1);
    print_grid();
    SDBG_LOG("[DIAG-01] print_grid done, entering phase0 logic\n");

    // 鐐稿脊鐢?bomb_count>0 鏁版嵁椹卞姩锛屼笉璁剧嫭绔嬫ā寮忋€侰lassic / Semantic 鐢?Phase 0 棣栫偣 ID 瑙傚療缁撴灉鍐冲畾銆?

    // --- 初始位置检查 ---
    if (dry_run) {
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: skip initial verify\n");
    } else {
        PRINT_MSG("Checking Initial Position...\n");
        verify_position_with_openmv(player.x, player.y);
    }
    
    // 若发生校正则更新玩家位置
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
    
    // --- Phase 0:游戏模式识别 ---
    // Classic / Semantic 用观察点 ID 观察结果决定(A-J → Semantic,其他 → Classic),爆破用 bomb_count>0 数据驱动。
    SDBG_LOG("[DIAG-02] entering game mode detection\n");
    PRINT_MSG("Phase 0: Game Mode Detection...\n");
    SDBG_LOG("[PHASE0] enter: demo=%d box_count=%d player=(%d,%d)\n",
               g_demo_enabled ? 1 : 0,
               box_count,
               player.x + 1, player.y + 1);
#if PHASE0_AUTO_MODE_BY_LEVEL
    // ============================================================
    // 按关卡号自动设定模式, 跳过 Phase 0 观察识别
    //   g_auto_run_count == 0 (第一关) → Classic
    //   g_auto_run_count >  0 (第二关+) → Semantic (炸弹由 bomb_count 数据驱动)
    // dry_run/sdbg 没有关卡完成递增语义, 仍按地图真值判定模式。
    // ============================================================
    if (dry_run) {
        bool has_semantic_id = dry_run_map_has_semantic_truth();
        game_mode = has_semantic_id ? GAME_MODE_SEMANTIC : GAME_MODE_CLASSIC;
        SDBG_LOG("[PHASE0-SKIP] dry_run map truth => mode=%s\n",
                 game_mode_name(game_mode));
        solver_log("Phase 0 SKIPPED (dry_run map truth). Mode=%s",
                   game_mode_name(game_mode));
    } else {
        game_mode = (g_auto_run_count == 0) ? GAME_MODE_CLASSIC : GAME_MODE_SEMANTIC;
        SDBG_LOG("[PHASE0-SKIP] auto_run_count=%d => mode=%s\n",
                 g_auto_run_count, game_mode_name(game_mode));
        solver_log("Phase 0 SKIPPED (by level). Level=%d => %s",
                   g_auto_run_count + 1, game_mode_name(game_mode));
    }
    PRINT_MSG("Phase 0 SKIPPED. Mode: %s\n", game_mode_name(game_mode));
    print_grid();

    // --- 保留: manual pause 检查 (跟原 Phase 0 尾部一致) ---
    if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
        LOG_I("[PHASE0-SKIP] hand over to KEY3 step mode\n");
        if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                        "phase0 skipped, hand over to step mode")) {
            return;
        }
    }

    // --- 保留: PreID 炸弹预处理 (Semantic + bomb_count>0 时生效) ---
#if ENABLE_PREID_PLANNING
    if (game_mode != GAME_MODE_CLASSIC) {
        PRINT_MSG("Pre-ID: planning bomb preprocessing...\n");
        if (!semantic_preid_run_loop()) {
            SDBG_LOG("[PREID] abort\n");
            return;
        }
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
    }
#endif

#else   /* !PHASE0_AUTO_MODE_BY_LEVEL — 原 Phase 0 逻辑, 逐字节不动 */
#if SOLVER_PROFILE_SEGMENTS
    if (box_count > 0) {
        PROF_OUT_SCOPE(PROF_OUT_OBS);
        PROF_OUT_SCOPE(PROF_OBS_PHASE0);
        // 通过评估每个活跃箱子周围空闲观察格的最短路径,找最近可达箱子
        // 选最优可达格子作为该箱子观察点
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
            point neighbors[4];
            int neighbors_count;
            get_neighbors(box_pos, neighbors, neighbors_count);
            SimpleVector<point> candidate_path;
            point candidate_neighbor(-1, -1);
            int candidate_path_len = 9999;
            int candidate_alignment = 0;  // 0=不能推; 1=可推但远离目标; 3=可推且靠近目标

            for(int n=0; n<neighbors_count; ++n) {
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
                    // 推断方向预判:从 nb 推 box,箱子会沿 box_pos-nb 方向移动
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
                            align = 1;  // 可推,有有效推方向
                            for(int t=0; t<target_count; ++t) {
                                int before = abs(box_pos.x - targets[t].pos.x)
                                            + abs(box_pos.y - targets[t].pos.y);
                                int after  = abs(pushed_to.x - targets[t].pos.x)
                                            + abs(pushed_to.y - targets[t].pos.y);
                                if (after < before) { align = 3; break; }  // 推近目标
                            }
                        }
                    }
                    // 有效路径长 = 实际路径 - 对齐奖励(至多偏移 3 步,避免绕远路)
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

            // 若该箱子无任何可达观察格,自动跳到下一个箱子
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
                // 移动到该位置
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
                float safe_margin = 0.0f;
                if (OBSERVE_COLLISION_MARGIN_GRID > 0.0f) {
                    float dir_row = (float)(best_neighbor.x - nearest_box.x);
                    float dir_col = (float)(best_neighbor.y - nearest_box.y);
                    safe_margin = clamp_observe_margin_for_motion(
                                      best_neighbor, nearest_box,
                                      OBSERVE_COLLISION_MARGIN_GRID,
                                      path_final_step_dir(best_path),
                                      "observe");
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
                    SDBG_LOG("[OBS-GUARD] obs=(%d,%d) tgt=(%d,%d) margin=%.2f->%.2f (%s)\n",
                               best_neighbor.x + 1, best_neighbor.y + 1,
                               nearest_box.x + 1, nearest_box.y + 1,
                               OBSERVE_COLLISION_MARGIN_GRID, safe_margin,
                               safe_margin < OBSERVE_COLLISION_MARGIN_GRID ? "clamped" : "ok");
#endif
                    final_offset_x = dir_col * safe_margin * GRID_X_UNIT;
                    final_offset_y = dir_row * safe_margin * GRID_Y_UNIT;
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
                if (!execute_observe_margin_recenter(best_neighbor, nearest_box, safe_margin)) {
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

                // --- Phase 0:通过 OpenART 校准位置 ---
#if ENABLE_PHASE0_CALIBRATION
                SDBG_LOG("[DIAG-03] before calibrate_position_with_openart at observe=(%d,%d)\n", best_neighbor.x+1, best_neighbor.y+1);
                const ObserverPose* pose_before_cal = get_solver_pose();
                solver_log("Pre-Calibration Pos: %.1f, %.1f", pose_before_cal->x_cm, pose_before_cal->y_cm);
                
                // 调用校准函数
                calibrate_position_with_openart(best_neighbor.x, best_neighbor.y);
                SDBG_LOG("[DIAG-04] calibrate_position_with_openart returned\n");
                
                const ObserverPose* pose_after_cal = get_solver_pose();
                solver_log("Post-Calibration Pos: %.1f, %.1f", pose_after_cal->x_cm, pose_after_cal->y_cm);
                
#else
                const ObserverPose* pose_skip_cal = get_solver_pose();
                solver_log("Phase 0 Calibration SKIPPED. Pos: %.1f, %.1f", pose_skip_cal->x_cm, pose_skip_cal->y_cm);
#endif
                
                // 转向面向目标
                SDBG_LOG("[DIAG-05] before observation turn player=(%d,%d) box=(%d,%d)\n", player.x+1, player.y+1, nearest_box.x+1, nearest_box.y+1);
                if (!execute_observation_turn(nearest_box, "phase0 rotate complete")) {
                    return;
                }
                SDBG_LOG("[DIAG-06] observation turn done\n");

                // --- 棣栫偣瑙傚療锛氱洿鎺ョ敤 REQ:ID锛屾ā鍨嬬粨鏋滃尯鍒?Classic/Semantic ---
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
                        LOG_I("[PHASE0] REQ:ID timeout, default Semantic\n");
                    } else if (incoming_id >= 'A' && incoming_id <= 'J') {
                        solver_log("REQ:ID -> '%c'. Mode = Semantic", incoming_id);
                        game_mode = 1;
                        mark_semantic_observation_success(true, target_idx, incoming_id);
                        LOG_I("[PHASE0] REQ:ID='%c' => Semantic with concrete box id\n", incoming_id);
                    } else if (incoming_id == 'N') {
                        solver_log("REQ:ID -> 'N' (background). Mode = Classic");
                        apply_phase0_classic();
                        LOG_I("[PHASE0] REQ:ID='N' => Classic\n");
                    } else {
                        solver_log("Unknown REQ:ID '%c'. Defaulting to Semantic.", incoming_id);
                        game_mode = 1;
                        LOG_I("[PHASE0] unexpected REQ:ID='%c'(%d), default Semantic\n",
                                   (incoming_id >= 32 && incoming_id < 127) ? incoming_id : '?',
                                   (int)incoming_id);
                    }
                    rt_snprintf(last_action_status, sizeof(last_action_status), "Phase0 mode: %s",
                                game_mode == 0 ? "Classic" : "Semantic");
                    if (game_mode != 0) buzzer_try_send(1);
#if ENABLE_TURN_DRIFT_CORRECTION
                    // Phase 0 观察完成: 用 execute_observation_turn() 入口记录的
                    // 编码器 + current_angle 锚点, 修正陀螺仪漂移, 把车带回到
                    // 旋转前的航向, 再继续后续任务。
                    solver_apply_turn_drift_correction("phase0-recog-done");
#endif
                    SDBG_LOG("[DIAG-12] before 2nd print_grid, game_mode=%d\n", game_mode);
                    print_grid();
                    SDBG_LOG("[DIAG-13] after 2nd print_grid, phase0 complete\n");
                } else {
                    // dry_run:用地图 ID 模拟首次观察,不用摄像头。
                    // 从地图内容检测游戏模式(A-J 箱子 = Semantic,否则 Classic)。
                    {
                        // parse_map 给 Classic $ 箱子也分配了合成 A/B ID,
                        // 所以用 show_id 区分:Semantic 箱子 show_id=true。
                        bool has_semantic_id = dry_run_map_has_semantic_truth();
                        game_mode = has_semantic_id ? 1 : 0;
                        if (target_idx >= 0 && target_idx < box_count) {
                            if (has_semantic_id) {
                                char sim_id = boxes[target_idx].id;
                                mark_semantic_observation_success(true, target_idx, sim_id);
                                solver_log("dry_run Phase0: simulated box %c at (%d,%d)", sim_id,
                                           boxes[target_idx].pos.x + 1, boxes[target_idx].pos.y + 1);
                            } else {
                                // Classic 模式:标记箱子已观察(无需语义 ID)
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
            LOG_I("[PHASE0] skipped: no reachable box. demo=%d box_count=%d\n",
                       g_demo_enabled ? 1 : 0, box_count);
        }
    } else {
        LOG_I("[PHASE0] skipped: box_count=0 demo=%d\n", g_demo_enabled ? 1 : 0);
    }

    if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
        LOG_I("[PHASE0] skipped or no extra move, hand over to KEY3 step mode\n");
        if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                        "phase0 skipped, hand over to step mode")) {
            return;
        }
    }
    // === Phase 6: PreID 接入 (frommao L10048-10056 对位; ENABLE_PREID_PLANNING 默认 0 → 零字节码增量) ===
#if ENABLE_PREID_PLANNING
    if (game_mode != GAME_MODE_CLASSIC) {
        PRINT_MSG("Pre-ID: planning bomb preprocessing...\n");
        if (!semantic_preid_run_loop()) {
            SDBG_LOG("[PREID] abort\n");
            return;
        }
        // PreID 炸过墙 -> BFS goal cache 失效 (调查报告 7.13.2, 唯一允许的自加偏离)
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
    }
#endif
#else
    if (box_count > 0) {
        PROF_OUT_SCOPE(PROF_OUT_OBS);
        // 通过评估每个活跃箱子周围空闲观察格的最短路径,找最近可达箱子
        // 选最优可达格子作为该箱子观察点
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
            point neighbors[4];
            int neighbors_count;
            get_neighbors(box_pos, neighbors, neighbors_count);
            SimpleVector<point> candidate_path;
            point candidate_neighbor(-1, -1);
            int candidate_path_len = 9999;
            int candidate_alignment = 0;  // 0=不能推; 1=可推但远离目标; 3=可推且靠近目标

            for(int n=0; n<neighbors_count; ++n) {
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
                    // 推断方向预判:从 nb 推 box,箱子会沿 box_pos-nb 方向移动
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
                            align = 1;  // 可推,有有效推方向
                            for(int t=0; t<target_count; ++t) {
                                int before = abs(box_pos.x - targets[t].pos.x)
                                            + abs(box_pos.y - targets[t].pos.y);
                                int after  = abs(pushed_to.x - targets[t].pos.x)
                                            + abs(pushed_to.y - targets[t].pos.y);
                                if (after < before) { align = 3; break; }  // 推近目标
                            }
                        }
                    }
                    // 有效路径长 = 实际路径 - 对齐奖励(至多偏移 3 步,避免绕远路)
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

            // 若该箱子无任何可达观察格,自动跳到下一个箱子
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
                // 移动到该位置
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
                float safe_margin = 0.0f;
                if (OBSERVE_COLLISION_MARGIN_GRID > 0.0f) {
                    float dir_row = (float)(best_neighbor.x - nearest_box.x);
                    float dir_col = (float)(best_neighbor.y - nearest_box.y);
                    safe_margin = clamp_observe_margin_for_motion(
                                      best_neighbor, nearest_box,
                                      OBSERVE_COLLISION_MARGIN_GRID,
                                      path_final_step_dir(best_path),
                                      "observe");
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
                    SDBG_LOG("[OBS-GUARD] obs=(%d,%d) tgt=(%d,%d) margin=%.2f->%.2f (%s)\n",
                               best_neighbor.x + 1, best_neighbor.y + 1,
                               nearest_box.x + 1, nearest_box.y + 1,
                               OBSERVE_COLLISION_MARGIN_GRID, safe_margin,
                               safe_margin < OBSERVE_COLLISION_MARGIN_GRID ? "clamped" : "ok");
#endif
                    final_offset_x = dir_col * safe_margin * GRID_X_UNIT;
                    final_offset_y = dir_row * safe_margin * GRID_Y_UNIT;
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
                if (!execute_observe_margin_recenter(best_neighbor, nearest_box, safe_margin)) {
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

                // --- Phase 0:通过 OpenART 校准位置 ---
#if ENABLE_PHASE0_CALIBRATION
                SDBG_LOG("[DIAG-03] before calibrate_position_with_openart at observe=(%d,%d)\n", best_neighbor.x+1, best_neighbor.y+1);
                const ObserverPose* pose_before_cal = get_solver_pose();
                solver_log("Pre-Calibration Pos: %.1f, %.1f", pose_before_cal->x_cm, pose_before_cal->y_cm);
                
                // 调用校准函数
                calibrate_position_with_openart(best_neighbor.x, best_neighbor.y);
                SDBG_LOG("[DIAG-04] calibrate_position_with_openart returned\n");
                
                const ObserverPose* pose_after_cal = get_solver_pose();
                solver_log("Post-Calibration Pos: %.1f, %.1f", pose_after_cal->x_cm, pose_after_cal->y_cm);
                
#else
                const ObserverPose* pose_skip_cal = get_solver_pose();
                solver_log("Phase 0 Calibration SKIPPED. Pos: %.1f, %.1f", pose_skip_cal->x_cm, pose_skip_cal->y_cm);
#endif
                
                // 转向面向目标
                SDBG_LOG("[DIAG-05] before observation turn player=(%d,%d) box=(%d,%d)\n", player.x+1, player.y+1, nearest_box.x+1, nearest_box.y+1);
                if (!execute_observation_turn(nearest_box, "phase0 rotate complete")) {
                    return;
                }
                SDBG_LOG("[DIAG-06] observation turn done\n");

                // --- 棣栫偣瑙傚療锛氱洿鎺ョ敤 REQ:ID锛屾ā鍨嬬粨鏋滃尯鍒?Classic/Semantic ---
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
                        LOG_I("[PHASE0] REQ:ID timeout, default Semantic\n");
                    } else if (incoming_id >= 'A' && incoming_id <= 'J') {
                        solver_log("REQ:ID -> '%c'. Mode = Semantic", incoming_id);
                        game_mode = 1;
                        mark_semantic_observation_success(true, target_idx, incoming_id);
                        LOG_I("[PHASE0] REQ:ID='%c' => Semantic with concrete box id\n", incoming_id);
                    } else if (incoming_id == 'N') {
                        solver_log("REQ:ID -> 'N' (background). Mode = Classic");
                        apply_phase0_classic();
                        LOG_I("[PHASE0] REQ:ID='N' => Classic\n");
                    } else {
                        solver_log("Unknown REQ:ID '%c'. Defaulting to Semantic.", incoming_id);
                        game_mode = 1;
                        LOG_I("[PHASE0] unexpected REQ:ID='%c'(%d), default Semantic\n",
                                   (incoming_id >= 32 && incoming_id < 127) ? incoming_id : '?',
                                   (int)incoming_id);
                    }
                    rt_snprintf(last_action_status, sizeof(last_action_status), "Phase0 mode: %s",
                                game_mode == 0 ? "Classic" : "Semantic");
                    if (game_mode != 0) buzzer_try_send(1);
#if ENABLE_TURN_DRIFT_CORRECTION
                    // Phase 0 观察完成: 用 execute_observation_turn() 入口记录的
                    // 编码器 + current_angle 锚点, 修正陀螺仪漂移, 把车带回到
                    // 旋转前的航向, 再继续后续任务。
                    solver_apply_turn_drift_correction("phase0-recog-done");
#endif
                    SDBG_LOG("[DIAG-12] before 2nd print_grid, game_mode=%d\n", game_mode);
                    print_grid();
                    SDBG_LOG("[DIAG-13] after 2nd print_grid, phase0 complete\n");
                } else {
                    // dry_run:用地图 ID 模拟首次观察,不用摄像头。
                    // 从地图内容检测游戏模式(A-J 箱子 = Semantic,否则 Classic)。
                    {
                        // parse_map 给 Classic $ 箱子也分配了合成 A/B ID,
                        // 所以用 show_id 区分:Semantic 箱子 show_id=true。
                        bool has_semantic_id = dry_run_map_has_semantic_truth();
                        game_mode = has_semantic_id ? 1 : 0;
                        if (target_idx >= 0 && target_idx < box_count) {
                            if (has_semantic_id) {
                                char sim_id = boxes[target_idx].id;
                                mark_semantic_observation_success(true, target_idx, sim_id);
                                solver_log("dry_run Phase0: simulated box %c at (%d,%d)", sim_id,
                                           boxes[target_idx].pos.x + 1, boxes[target_idx].pos.y + 1);
                            } else {
                                // Classic 模式:标记箱子已观察(无需语义 ID)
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
            LOG_I("[PHASE0] skipped: no reachable box. demo=%d box_count=%d\n",
                       g_demo_enabled ? 1 : 0, box_count);
        }
    } else {
        LOG_I("[PHASE0] skipped: box_count=0 demo=%d\n", g_demo_enabled ? 1 : 0);
    }

    if (g_manual_debug_enabled && g_manual_pause_mode == SEMANTIC_MANUAL_PAUSE_AFTER_PHASE0_MOVE) {
        g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_STEPWISE;
        LOG_I("[PHASE0] skipped or no extra move, hand over to KEY3 step mode\n");
        if (!semantic_manual_pause_here(SEMANTIC_MANUAL_STATE_PAUSED_PHASE0_MOVE,
                                        "phase0 skipped, hand over to step mode")) {
            return;
        }
    }
    // === Phase 6: PreID 接入 (frommao L10048-10056 对位; ENABLE_PREID_PLANNING 默认 0 → 零字节码增量) ===
#if ENABLE_PREID_PLANNING
    if (game_mode != GAME_MODE_CLASSIC) {
        PRINT_MSG("Pre-ID: planning bomb preprocessing...\n");
        if (!semantic_preid_run_loop()) {
            SDBG_LOG("[PREID] abort\n");
            return;
        }
        // PreID 炸过墙 -> BFS goal cache 失效 (调查报告 7.13.2, 唯一允许的自加偏离)
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
    }
#endif
#endif  // SOLVER_PROFILE_SEGMENTS (OBS Phase0 profiling)
#endif  // PHASE0_AUTO_MODE_BY_LEVEL
    // --- Phase 1:识别 ---
#if SEM_INCREMENTAL_PAIRDRIVEN
    // ===== 新主循环 (2026-06-17 Pair-Driven): 仅 Semantic 模式接管 7892~8474 整段 =====
    //   Classic 模式仍走原 classic_solve_phase2 (game_mode==0 分支不变).
    if (game_mode != 0) {
        bool ok = incremental_pairdriven_main();
        if (!ok) {
            // STUCK / 异常: 跟旧路径一样直接 return (Phase 3 不跑)
            print_dry_run_timing("dry_run abort (sem-pd)");
            return;
        }
        SDBG_LOG("[SEM-PD] main loop exited cleanly, entering Phase 3\n");
    } else {
        PRINT_MSG("Phase 1: Skipped (Classic Mode)\n");
        if (!classic_solve_phase2()) {
            print_dry_run_timing("dry_run abort (classic)");
            return;
        }
    }
#else
#if SOLVER_PROFILE_SEGMENTS
    if (game_mode != 0) {  // Semantic 妯″紡闇€瑕?Phase 1 閫愮偣 ID 璇嗗埆锛孋lassic 璺宠繃
        PROF_OUT_SCOPE(PROF_OUT_OBS);
        PRINT_MSG("Phase 1: Identification...\n");
        phase1_recent_box_idx = -1;
        
        while(true) {
            if (!dry_run && !g_demo_enabled) { SDBG_LOG("[OBS-P1] demo disabled, abort Phase 1\n"); return; }

            ObservationPlan plan;
            if (!PROF_OUT_EXPR(PROF_OBS_P1_PLAN, plan_next_semantic_observation(&plan)) || !plan.exists) {
                if (semantic_try_phase1_residual_bomb_gain(
                        SEMANTIC_ROLL_PREID_MIN_OBS_COST)) {
                    continue;
                }
                PRINT_MSG("All verified!\n");
                SDBG_LOG("[OBS-P1] all verified, exiting Phase 1 loop\n");
                break;
            }

            if (plan.reachable && bomb_count > 0 &&
                plan.path_cost >= SEMANTIC_ROLL_PREID_MIN_OBS_COST) {
                if (semantic_should_defer_bomb_for_observation(plan.path_cost)) {
                    SDBG_LOG("[ROLL] skip=preid-before-observe reason=local-observation obs_cost=%d\n",
                             plan.path_cost);
                } else if (semantic_try_phase1_residual_bomb_gain(plan.path_cost)) {
                    continue;
                } else {
                PreIdReachabilityReport physical =
                    semantic_preid_evaluate_physical_reachability();
                if (!physical.perfect_matching) {
                    int preid_cost_gate = plan.path_cost + 18;
                    if (preid_cost_gate < 18) preid_cost_gate = 18;
                    if (preid_cost_gate > SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST) {
                        preid_cost_gate = SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST;
                    }
                    bool preid_action_taken = false;
                    if (!semantic_preid_run_loop(&preid_action_taken, preid_cost_gate)) {
                        SDBG_LOG("[ROLL] abort=preid-before-observe\n");
                        return;
                    }
                    if (preid_action_taken) {
                        SDBG_LOG("[ROLL] action=preid-before-observe obs_cost=%d gate=%d\n",
                                 plan.path_cost, preid_cost_gate);
                        continue;
                    }
                }
                }
            }

            // [优化⑤] 原 plan.skip_inference 消费分支已删除.
            //   闭包推断现在统一由 plan_next_semantic_observation 入口 + 真实观察成功后
            //   (见下面的 apply_semantic_closure_inference() 调用) 触发,
            //   不再下发"合成 plan"占用一个 while 迭代. 数学等价, 代码更扁.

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
            if (plan_walk_cost >= SEMANTIC_ROLL_PREID_MIN_OBS_COST &&
                !semantic_should_defer_bomb_for_observation(plan_walk_cost) &&
                try_observation_bomb_unblock(plan)) {
                SDBG_LOG("[OBS-P1] bomb cost-reduction applied, replanning observation\n");
                continue;
            }

            if (semantic_try_phase1_enroute_observation_prefix(plan)) {
                continue;
            }

            if (!dry_run) {
                solver_log("Pre-switch to %s Model before move...", observation_plan_model_name(is_box));
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 pre-switch %s",
                            is_box ? "obj" : "digit");
                observation_request_model_if_needed(is_box, target_pos, plan.observe_pos);
            }

            // 3. 移动到该位置
            SimpleVector<Action> move_actions;
            for(int k=1; k<plan.path.size; ++k) {
                 Action act; act.type = ActionType::MOVE; act.pos = plan.path[k];
                 move_actions.push_back(act);
            }
            float final_offset_x = 0.0f, final_offset_y = 0.0f;
            float safe_margin = 0.0f;  // 提到外面, 后退重校要用
            if (OBSERVE_COLLISION_MARGIN_GRID > 0.0f) {
                float dir_row = (float)(plan.observe_pos.x - plan.target_pos.x);
                float dir_col = (float)(plan.observe_pos.y - plan.target_pos.y);
                safe_margin = clamp_observe_margin_for_motion(
                                  plan.observe_pos, plan.target_pos,
                                  OBSERVE_COLLISION_MARGIN_GRID,
                                  path_final_step_dir(plan.path),
                                  "observe");
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
                SDBG_LOG("[OBS-GUARD] obs=(%d,%d) tgt=(%d,%d) margin=%.2f->%.2f (%s)\n",
                           plan.observe_pos.x + 1, plan.observe_pos.y + 1,
                           plan.target_pos.x + 1, plan.target_pos.y + 1,
                           OBSERVE_COLLISION_MARGIN_GRID, safe_margin,
                           safe_margin < OBSERVE_COLLISION_MARGIN_GRID ? "clamped" : "ok");
#endif
                final_offset_x = dir_col * safe_margin * GRID_X_UNIT;
                final_offset_y = dir_row * safe_margin * GRID_Y_UNIT;
            }
            if (!PROF_OUT_EXPR(PROF_OBS_P1_MOVE,
                               execute_plan_step_by_step(move_actions, final_offset_x, final_offset_y))) {
                solver_log("Phase 1 aborted: %s", last_action_status);
                return;
            }
            if (!execute_observe_margin_recenter(plan.observe_pos, plan.target_pos, safe_margin)) {
                return;
            }

            // 4. 转向面向
            if (!PROF_OUT_EXPR(PROF_OBS_P1_TURN,
                               execute_observation_turn(target_pos, "turn to target complete"))) {
                return;
            }

            bool timeout = false;
            bool switch_timeout = false;
            {
                PROF_OUT_SCOPE(PROF_OBS_P1_ID);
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
                    // 5. 请求 ID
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
                         if (rt_tick_get() - req_start > 10000) { // 10s 超时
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
#if ENABLE_TURN_DRIFT_CORRECTION
                // Phase 1 观察完成: 修正陀螺仪漂移, 把车带回到旋转前航向,
                // 再继续后续 mark_semantic_observation_* / 推箱动作。
                solver_apply_turn_drift_correction("phase1-recog-done");
#endif
            }
            }

            // 6. 更新 ID
            {
                PROF_OUT_SCOPE(PROF_OBS_P1_APPLY);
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
                buzzer_try_send(2); // 警告双响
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
                if (is_box) phase1_recent_box_idx = target_idx;
                solver_log("ID: %c", incoming_id);
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 ID: %c", incoming_id);
                SDBG_LOG("[OBS-P1] accepted id='%c' for %s at (%d,%d)\n",
                           incoming_id,
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) {
                    buzzer_try_send(1); // 成功单响
                }
                // [防御⑥] 真实观察成功后再跑一次闭包推断:
                //   - 当 total_confirmed 刚好补到 N 或某 slot 出现 missing_slots==1 时,
                //     这里能把剩余未识别物批量直接 verify, 省下 1+ 次后续观察循环.
                //   - 与函数入口的 apply_*() 形成"双锚点": 入口 = 进入下一轮规划前预收敛,
                //     这里 = 一次真实观察的增量收敛. 两次调用都是幂等的(已 verified 的物
                //     不会被重写), 没有副作用.
                if (apply_semantic_closure_inference()) {
                    SDBG_LOG("[OBS-P1] closure inference applied after %s observation\n",
                               observation_plan_type_name(is_box));
                }
                semantic_try_interleaved_progress("phase1-id",
                                                  is_box ? target_idx : -1,
                                                  is_box ? -1 : target_idx,
                                                  true);
            }
            capture_replay_frame();
            print_grid();
            }
        }
    } else {
        PRINT_MSG("Phase 1: Skipped (Classic Mode)\n");
    }
    
#else
    if (game_mode != 0) {  // Semantic 妯″紡闇€瑕?Phase 1 閫愮偣 ID 璇嗗埆锛孋lassic 璺宠繃
        PROF_OUT_SCOPE(PROF_OUT_OBS);
        PRINT_MSG("Phase 1: Identification...\n");
        phase1_recent_box_idx = -1;
        
        while(true) {
            if (!dry_run && !g_demo_enabled) { SDBG_LOG("[OBS-P1] demo disabled, abort Phase 1\n"); return; }

            ObservationPlan plan;
            if (!plan_next_semantic_observation(&plan) || !plan.exists) {
                if (semantic_try_phase1_residual_bomb_gain(
                        SEMANTIC_ROLL_PREID_MIN_OBS_COST)) {
                    continue;
                }
                PRINT_MSG("All verified!\n");
                SDBG_LOG("[OBS-P1] all verified, exiting Phase 1 loop\n");
                break;
            }

            if (plan.reachable && bomb_count > 0 &&
                plan.path_cost >= SEMANTIC_ROLL_PREID_MIN_OBS_COST) {
                if (semantic_should_defer_bomb_for_observation(plan.path_cost)) {
                    SDBG_LOG("[ROLL] skip=preid-before-observe reason=local-observation obs_cost=%d\n",
                             plan.path_cost);
                } else if (semantic_try_phase1_residual_bomb_gain(plan.path_cost)) {
                    continue;
                } else {
                PreIdReachabilityReport physical =
                    semantic_preid_evaluate_physical_reachability();
                if (!physical.perfect_matching) {
                    int preid_cost_gate = plan.path_cost + 18;
                    if (preid_cost_gate < 18) preid_cost_gate = 18;
                    if (preid_cost_gate > SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST) {
                        preid_cost_gate = SEMANTIC_ROLL_PREID_INTERLEAVE_MAX_COST;
                    }
                    bool preid_action_taken = false;
                    if (!semantic_preid_run_loop(&preid_action_taken, preid_cost_gate)) {
                        SDBG_LOG("[ROLL] abort=preid-before-observe\n");
                        return;
                    }
                    if (preid_action_taken) {
                        SDBG_LOG("[ROLL] action=preid-before-observe obs_cost=%d gate=%d\n",
                                 plan.path_cost, preid_cost_gate);
                        continue;
                    }
                }
                }
            }

            // [优化⑤] 原 plan.skip_inference 消费分支已删除.
            //   闭包推断现在统一由 plan_next_semantic_observation 入口 + 真实观察成功后
            //   (见下面的 apply_semantic_closure_inference() 调用) 触发,
            //   不再下发"合成 plan"占用一个 while 迭代. 数学等价, 代码更扁.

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
            if (plan_walk_cost >= SEMANTIC_ROLL_PREID_MIN_OBS_COST &&
                !semantic_should_defer_bomb_for_observation(plan_walk_cost) &&
                try_observation_bomb_unblock(plan)) {
                SDBG_LOG("[OBS-P1] bomb cost-reduction applied, replanning observation\n");
                continue;
            }

            if (semantic_try_phase1_enroute_observation_prefix(plan)) {
                continue;
            }

            if (!dry_run) {
                solver_log("Pre-switch to %s Model before move...", observation_plan_model_name(is_box));
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 pre-switch %s",
                            is_box ? "obj" : "digit");
                observation_request_model_if_needed(is_box, target_pos, plan.observe_pos);
            }

            // 3. 移动到该位置
            SimpleVector<Action> move_actions;
            for(int k=1; k<plan.path.size; ++k) {
                 Action act; act.type = ActionType::MOVE; act.pos = plan.path[k];
                 move_actions.push_back(act);
            }
            float final_offset_x = 0.0f, final_offset_y = 0.0f;
            float safe_margin = 0.0f;  // 提到外面, 后退重校要用
            if (OBSERVE_COLLISION_MARGIN_GRID > 0.0f) {
                float dir_row = (float)(plan.observe_pos.x - plan.target_pos.x);
                float dir_col = (float)(plan.observe_pos.y - plan.target_pos.y);
                safe_margin = clamp_observe_margin_for_motion(
                                  plan.observe_pos, plan.target_pos,
                                  OBSERVE_COLLISION_MARGIN_GRID,
                                  path_final_step_dir(plan.path),
                                  "observe");
#if OBSERVE_MARGIN_OBSTACLE_GUARD_ENABLED
                SDBG_LOG("[OBS-GUARD] obs=(%d,%d) tgt=(%d,%d) margin=%.2f->%.2f (%s)\n",
                           plan.observe_pos.x + 1, plan.observe_pos.y + 1,
                           plan.target_pos.x + 1, plan.target_pos.y + 1,
                           OBSERVE_COLLISION_MARGIN_GRID, safe_margin,
                           safe_margin < OBSERVE_COLLISION_MARGIN_GRID ? "clamped" : "ok");
#endif
                final_offset_x = dir_col * safe_margin * GRID_X_UNIT;
                final_offset_y = dir_row * safe_margin * GRID_Y_UNIT;
            }
            if (!execute_plan_step_by_step(move_actions, final_offset_x, final_offset_y)) {
                solver_log("Phase 1 aborted: %s", last_action_status);
                return;
            }
            if (!execute_observe_margin_recenter(plan.observe_pos, plan.target_pos, safe_margin)) {
                return;
            }

            // 4. 转向面向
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
                    // 5. 请求 ID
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
                         if (rt_tick_get() - req_start > 10000) { // 10s 超时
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
#if ENABLE_TURN_DRIFT_CORRECTION
                // Phase 1 观察完成: 修正陀螺仪漂移, 把车带回到旋转前航向,
                // 再继续后续 mark_semantic_observation_* / 推箱动作。
                solver_apply_turn_drift_correction("phase1-recog-done");
#endif
            }
            
            // 6. 更新 ID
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
                buzzer_try_send(2); // 警告双响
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
                if (is_box) phase1_recent_box_idx = target_idx;
                solver_log("ID: %c", incoming_id);
                rt_snprintf(last_action_status, sizeof(last_action_status), "P1 ID: %c", incoming_id);
                SDBG_LOG("[OBS-P1] accepted id='%c' for %s at (%d,%d)\n",
                           incoming_id,
                           observation_plan_type_name(is_box),
                           target_pos.x + 1, target_pos.y + 1);
                if (!dry_run) {
                    buzzer_try_send(1); // 成功单响
                }
                // [防御⑥] 真实观察成功后再跑一次闭包推断:
                //   - 当 total_confirmed 刚好补到 N 或某 slot 出现 missing_slots==1 时,
                //     这里能把剩余未识别物批量直接 verify, 省下 1+ 次后续观察循环.
                //   - 与函数入口的 apply_*() 形成"双锚点": 入口 = 进入下一轮规划前预收敛,
                //     这里 = 一次真实观察的增量收敛. 两次调用都是幂等的(已 verified 的物
                //     不会被重写), 没有副作用.
                if (apply_semantic_closure_inference()) {
                    SDBG_LOG("[OBS-P1] closure inference applied after %s observation\n",
                               observation_plan_type_name(is_box));
                }
                semantic_try_interleaved_progress("phase1-id",
                                                  is_box ? target_idx : -1,
                                                  is_box ? -1 : target_idx,
                                                  true);
            }
            capture_replay_frame();
            print_grid(); 
        }
    } else {
        PRINT_MSG("Phase 1: Skipped (Classic Mode)\n");
    }
    
#endif  // SOLVER_PROFILE_SEGMENTS (OBS Phase1 profiling)
    // --- Phase 2:推箱子 ---
    if (game_mode == 0) {
        // Classic 模式:独立求解路径
        if (!classic_solve_phase2()) {
            print_dry_run_timing("dry_run abort (classic)");
            return;
        }
    } else {
    SDBG_LOG("[PHASE2] enter: game_mode=%d box_count=%d\n", game_mode, box_count);
    PRINT_MSG("Phase 2: Pushing...\n");
    
    // Semantic 模式动态重推 mapping (Classic 用 ctor 的 infer_mapping())
    if (game_mode != 0) {
        rebuild_verified_semantic_mapping(true);
        
        // 确认前置条件:所有活跃箱子必须完成识别并建立 mapping,否则拒绝进入 Phase 2
        // 之前这里是 warn-and-continue,会导致未配对箱子留在场上、回收不一致但任务未完成
        int active_phase2_boxes = 0;
        for (int b = 0; b < box_count; ++b) {
            if (boxes[b].active) ++active_phase2_boxes;
        }
        SDBG_LOG("[PHASE2] mapping_count=%d active_box_count=%d box_count=%d\n",
                 mapping_count, active_phase2_boxes, box_count);
        if (mapping_count < active_phase2_boxes) {
            int missing_count = active_phase2_boxes - mapping_count;
            solver_log("FATAL: %d/%d active boxes lack identification, Phase 2 blocked",
                       missing_count, active_phase2_boxes);
            SDBG_LOG("[PHASE2] FATAL: %d/%d active boxes lack identification, Phase 2 blocked\n",
                     missing_count, active_phase2_boxes);
            PRINT_MSG("#FATAL# Identification incomplete: %d active boxes not identified. Phase 2 aborted.\n",
                      missing_count);
            if (!dry_run) {
                char err[64];
                rt_snprintf(err, sizeof(err), "#FATAL#%d boxes not identified", missing_count);
                wifi_spi_queue_datagram((const uint8 *)err, (uint16)strlen(err));
                buzzer_try_send(3);
                g_omv_solver_exec_failed = true;
            }
            return;
        }
    }
    // Classic 模式,mapping_count 已在构造时由 infer_mapping() 基于地图文件 ID 设置。
    
    SimpleVector<int> pending_tasks;
    for(int i=0; i<mapping_count; ++i) {
        int bi = get_box_index_by_map_idx(i);
        point bp = get_box_pos_by_map_idx(i);
        if (bi < 0 || bi >= box_count || !boxes[bi].active || bp.x < 0 ||
            box_reached_completion_target(bi, bp)) {
            SDBG_LOG("[PHASE2-PENDING] skip map=%d box=%c reason=done_or_inactive bi=%d bp=(%d,%d)\n",
                     i, mapping[i].box, bi, bp.x + 1, bp.y + 1);
            continue;
        }
        pending_tasks.push_back(i);
    }

    bool phase2_stuck = false;
#if SOLVER_PROFILE_SEGMENTS
    while (!pending_tasks.empty()) {
        if (!dry_run && !g_demo_enabled) { SDBG_LOG("[PHASE2] demo disabled, abort Phase 2\n"); return; }
        if (semantic_try_residual_bomb_gain(pending_tasks)) {
            continue;
        }
        solver_log("Planning...");
        SimpleVector<Task> tasks = PROF_OUT_EXPR(PROF_SEM_EVAL_TASKS,
                                                  evaluate_tasks(pending_tasks));
        bool action_taken = false;

        Task selected_box_task;
        SubtaskResult selected_box_res = {false, 0, -1, point(), SimpleVector<Action>(0), point()};
        bool selector_ready = false;
        bool has_selected_box = false;

        has_selected_box = PROF_OUT_EXPR(PROF_SEM_SELECT_TASK,
                                          select_phase2_box_task(pending_tasks,
                                                                 tasks,
                                                                 &selected_box_task,
                                                                 &selected_box_res));
        selector_ready = true;

        {
            PROF_OUT_SCOPE(PROF_SEM_TASK_LOOP);
            for(int i=0; i<tasks.size; ++i) {
            Task t = tasks[i];
            
            if (t.type == TaskType::TASK_BOMB) {
                bool is_chain_bomb = (t.priority >= 5500);
                if (has_selected_box) {
                    // 2026-06-15 [chain-bomb-unlock-v3.1] 修 has_selected_box 永久屏蔽
                    //   chain bomb 的 bug: map_2 中 Box B 0-bomb 可解 → has_selected_box
                    //   = true → Box A/C 的 chain TASK_BOMB 全被 continue 跳过, 直到 Box B
                    //   推完才触发 chain 兜底.
                    //   修复: chain bomb (prio>=5500) 在"存在 A* 失败的死锁 box"时不被
                    //   屏蔽. 普通 bomb (prio<5500) 仍被屏蔽, 不影响 map_3/4.
                    if (!is_chain_bomb) {
                        continue;
                    }
                    bool has_deadlocked_box = false;
                    for (int pi = 0; pi < pending_tasks.size; ++pi) {
                        int pm = pending_tasks[pi];
                        if (pm < 0 || pm >= mapping_count) continue;
                        SubtaskResult st = solve_subtask(mapping[pm].box, pm);
                        if (!st.success) { has_deadlocked_box = true; break; }
                    }
                    if (!has_deadlocked_box) {
                        continue;
                    }
                    // 有死锁 box, 放行 chain bomb (穿透 has_selected_box 屏蔽)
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
                if (PROF_OUT_EXPR(PROF_SEM_BOMB, execute_bomb_task(t.target))) {
                    PROF_OUT_DO(PROF_SEM_REPLAY, capture_replay_frame());  // 抓取 bomb 后状态
                    action_taken = true;
                    break;
                } else if (strncmp(last_action_status, "Pose desync", 11) == 0 ||
                           strncmp(last_action_status, "Move failed", 11) == 0) {
                    solver_log("Phase 2 bomb task aborted: %s", last_action_status);
                    return;
                }
            } else {
                if (!selector_ready) {
                    has_selected_box = PROF_OUT_EXPR(PROF_SEM_SELECT_TASK,
                                                      select_phase2_box_task(pending_tasks,
                                                                             tasks,
                                                                             &selected_box_task,
                                                                             &selected_box_res));
                    selector_ready = true;
                }
                if (has_selected_box) {
                    t = selected_box_task;
                }
                solver_log("Sel: BOX %c P:%d", t.id, t.priority);
                SubtaskResult res = has_selected_box ? selected_box_res
                                                     : solve_subtask(t.id, t.map_idx);
                if (res.success) {
                    if (!PROF_OUT_EXPR(PROF_SEM_EXEC, execute_plan_step_by_step(res.path))) {
                        solver_log("Phase 2 aborted: %s", last_action_status);
                        return;
                    }

                    // 对照实际箱子位置(不只是计划结果)校验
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
                            PROF_OUT_DO(PROF_SEM_REPLAY, capture_replay_frame());
                        }
                        PROF_OUT_DO(PROF_SEM_REPLAY, print_grid());
                    } else {
                        set_box_pos_by_map_idx(t.map_idx, res.new_box_pos);
                    }
                    player = res.new_player_pos;
                    action_taken = true;
                    PROF_OUT_DO(PROF_SEM_REPLAY, capture_replay_frame());
                    break;
                }
                // res.success=false: 该 box task 推不动, 重新允许 BOMB 分支执行
                // (否则 has_selected_box=true 会永久阻止 BOMB, 死循环)
                // 2026-06-14 [chain-bomb-unlock-v2] 修 has_selected_box 永久阻止 BOMB 的 bug
                if (has_selected_box) {
                    has_selected_box = false;
                    // 不 break, 继续 for 循环遍历剩余 task
                    // (剩余 task 含 TASK_BOMB @ chain 解锁的 wall, 应该被 BOMB 分支抓到)
                }
            }
        }
        }

        // 2026-06-15 [chain-bomb-unlock-v3.2] chain 主动扫描:
        // v3.0 兜底仅在 !action_taken 时触发 — map_2 中 Box B 0-bomb 可解,
        // 每轮 action_taken=true, chain 永远不触发, Box A/C 死锁到比赛结束.
        // v3.2 改为: 无条件 (不依赖 action_taken) 扫描死锁 box.
        //   有死锁 box + 有 bomb → 立即炸墙, 不等"全部推不动"才触发.
        //   每轮主循环: 先推能推的 box (action_taken=true), 再检查死锁 box 主动炸.
        //   一轮只炸 1 颗 (break), 下轮 continue 重评估.
        //   chain 只对 A* 失败的 box 触发, buffer 对能推但路被占的 box 触发, 不冲突.
        if (bomb_count > 0) {
            PROF_OUT_SCOPE(PROF_SEM_BOMB);
            for (int pi = 0; pi < pending_tasks.size; ++pi) {
                int m = pending_tasks[pi];
                if (m < 0 || m >= mapping_count) continue;
                char bid = mapping[m].box;
                int b_idx = -1;
                for (int b = 0; b < box_count; ++b) {
                    if (boxes[b].active && boxes[b].id == bid) { b_idx = b; break; }
                }
                if (b_idx < 0) continue;
                // 只对 A* 找不到完整路径的 box (物理真死锁) 跑 chain
                SubtaskResult st0 = solve_subtask(bid, m);
                if (st0.success) continue;
                if (try_chain_bomb_unlock(b_idx, "phase2-proactive-chain")) {
                    PROF_OUT_DO(PROF_SEM_REPLAY, capture_replay_frame());
                    action_taken = true;
                    break;
                }
            }
        }

        if (!action_taken) {
            BufferResult buf_res = PROF_OUT_EXPR(PROF_SEM_BUFFER, find_buffer_move());
            if (buf_res.success) {
                solver_log("Buffer: %c -> (%d,%d)", buf_res.box_char, buf_res.target_pos.x, buf_res.target_pos.y);
                if (!PROF_OUT_EXPR(PROF_SEM_EXEC, execute_plan_step_by_step(buf_res.path))) {
                    solver_log("Buffer strategy aborted: %s", last_action_status);
                    return;
                }
                set_box_pos_by_map_idx(buf_res.map_idx, buf_res.target_pos);
                player = buf_res.new_player_pos;

                // 检查 buffer 推是否把箱子送到了目标位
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

                PROF_OUT_DO(PROF_SEM_REPLAY, capture_replay_frame());
                action_taken = true;
            } else {
                // --- 璺ㄦā寮忓厹搴?classic_try_buffer_unblock(妯″紡鏃犲叧) ---
                // find_buffer_move 找任意一个能推的箱子推到空闲格
                // 姣旇緝娉?classic_try_buffer_unblock 涓撻棬鎵?鍏?INF 琛岀殑
                // stuck box + 鎸¤矾 blocker"鍋氱簿纭?buffer,澶勭悊 caged 閾惧紡
                // 锁定。但语义模式下任何被卡住的箱子,重 ID 互锁或墙挡住
                // 都能被这一步处理。
                {
                    // 把 pending_tasks 的 mapping 索引转成 boxes[] 数组索引
                    int box_indices_buf[MAX_BOXES];
                    int nb_buf = 0;
                    for (int pp = 0; pp < pending_tasks.size; ++pp) {
                        int mi = pending_tasks[pp];
                        int bi = get_box_index_by_map_idx(mi);
                        if (bi >= 0 && bi < box_count && boxes[bi].active) {
                            box_indices_buf[nb_buf++] = bi;
                        }
                    }
                    // classic_compute_raw_cost 内部直接用 targets[] 数组下标
                    // A* 路径,所以这里直接给所有目标下标(模式无关)。
                    int tgt_indices_buf[MAX_TARGETS];
                    int nt_buf = 0;
                    for (int ti = 0; ti < target_count; ++ti) {
                        tgt_indices_buf[nt_buf++] = ti;
                    }
                    if (nb_buf > 0 && nt_buf > 0 &&
                        PROF_OUT_EXPR(PROF_SEM_BOMB,
                                      classic_try_buffer_unblock(box_indices_buf, nb_buf,
                                                                 tgt_indices_buf, nt_buf))) {
                        solver_log("[PHASE2] classic_try_buffer_unblock rescued the chain");
                        action_taken = true;
                    }
                }

                if (!action_taken) {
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
                        if (PROF_OUT_EXPR(PROF_SEM_BOMB, execute_bomb_task(bt.target))) {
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
                        const char *stuck_msg = "#STUCK#Path blocked by obstacles";
                        wifi_spi_queue_datagram((const uint8 *)stuck_msg, (uint16)strlen(stuck_msg));
                        /* 码 9 (SOLVE_DEADEND): Phase 2 增量求解判定无解, pending 任务无法完成 */
                        buzzer_set_persistent_error(BUZZ_DIGIT_SOLVE_DEADEND);
                        }
                        phase2_stuck = true;
                        break;
                    }
                }
            }

        }
    }
#else
    while (!pending_tasks.empty()) {
        if (!dry_run && !g_demo_enabled) { SDBG_LOG("[PHASE2] demo disabled, abort Phase 2\n"); return; }
        if (semantic_try_residual_bomb_gain(pending_tasks)) {
            continue;
        }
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
                bool is_chain_bomb = (t.priority >= 5500);
                if (has_selected_box) {
                    // 2026-06-15 [chain-bomb-unlock-v3.1] 修 has_selected_box 永久屏蔽
                    //   chain bomb 的 bug: map_2 中 Box B 0-bomb 可解 → has_selected_box
                    //   = true → Box A/C 的 chain TASK_BOMB 全被 continue 跳过, 直到 Box B
                    //   推完才触发 chain 兜底.
                    //   修复: chain bomb (prio>=5500) 在"存在 A* 失败的死锁 box"时不被
                    //   屏蔽. 普通 bomb (prio<5500) 仍被屏蔽, 不影响 map_3/4.
                    if (!is_chain_bomb) {
                        continue;
                    }
                    bool has_deadlocked_box = false;
                    for (int pi = 0; pi < pending_tasks.size; ++pi) {
                        int pm = pending_tasks[pi];
                        if (pm < 0 || pm >= mapping_count) continue;
                        SubtaskResult st = solve_subtask(mapping[pm].box, pm);
                        if (!st.success) { has_deadlocked_box = true; break; }
                    }
                    if (!has_deadlocked_box) {
                        continue;
                    }
                    // 有死锁 box, 放行 chain bomb (穿透 has_selected_box 屏蔽)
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
                if (execute_bomb_task(t.target)) {
                    capture_replay_frame();  // 抓取 bomb 后状态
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

                    // 对照实际箱子位置(不只是计划结果)校验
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
                // res.success=false: 该 box task 推不动, 重新允许 BOMB 分支执行
                // (否则 has_selected_box=true 会永久阻止 BOMB, 死循环)
                // 2026-06-14 [chain-bomb-unlock-v2] 修 has_selected_box 永久阻止 BOMB 的 bug
                if (has_selected_box) {
                    has_selected_box = false;
                    // 不 break, 继续 for 循环遍历剩余 task
                    // (剩余 task 含 TASK_BOMB @ chain 解锁的 wall, 应该被 BOMB 分支抓到)
                }
            }
        }

        // 2026-06-15 [chain-bomb-unlock-v3.2] chain 主动扫描:
        // v3.0 兜底仅在 !action_taken 时触发 — map_2 中 Box B 0-bomb 可解,
        // 每轮 action_taken=true, chain 永远不触发, Box A/C 死锁到比赛结束.
        // v3.2 改为: 无条件 (不依赖 action_taken) 扫描死锁 box.
        //   有死锁 box + 有 bomb → 立即炸墙, 不等"全部推不动"才触发.
        //   每轮主循环: 先推能推的 box (action_taken=true), 再检查死锁 box 主动炸.
        //   一轮只炸 1 颗 (break), 下轮 continue 重评估.
        //   chain 只对 A* 失败的 box 触发, buffer 对能推但路被占的 box 触发, 不冲突.
        if (bomb_count > 0) {
            for (int pi = 0; pi < pending_tasks.size; ++pi) {
                int m = pending_tasks[pi];
                if (m < 0 || m >= mapping_count) continue;
                char bid = mapping[m].box;
                int b_idx = -1;
                for (int b = 0; b < box_count; ++b) {
                    if (boxes[b].active && boxes[b].id == bid) { b_idx = b; break; }
                }
                if (b_idx < 0) continue;
                // 只对 A* 找不到完整路径的 box (物理真死锁) 跑 chain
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
                    return;
                }
                set_box_pos_by_map_idx(buf_res.map_idx, buf_res.target_pos);
                player = buf_res.new_player_pos;

                // 检查 buffer 推是否把箱子送到了目标位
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
                // --- 璺ㄦā寮忓厹搴?classic_try_buffer_unblock(妯″紡鏃犲叧) ---
                // find_buffer_move 找任意一个能推的箱子推到空闲格
                // 姣旇緝娉?classic_try_buffer_unblock 涓撻棬鎵?鍏?INF 琛岀殑
                // stuck box + 鎸¤矾 blocker"鍋氱簿纭?buffer,澶勭悊 caged 閾惧紡
                // 锁定。但语义模式下任何被卡住的箱子,重 ID 互锁或墙挡住
                // 都能被这一步处理。
                {
                    // 把 pending_tasks 的 mapping 索引转成 boxes[] 数组索引
                    int box_indices_buf[MAX_BOXES];
                    int nb_buf = 0;
                    for (int pp = 0; pp < pending_tasks.size; ++pp) {
                        int mi = pending_tasks[pp];
                        int bi = get_box_index_by_map_idx(mi);
                        if (bi >= 0 && bi < box_count && boxes[bi].active) {
                            box_indices_buf[nb_buf++] = bi;
                        }
                    }
                    // classic_compute_raw_cost 内部直接用 targets[] 数组下标
                    // A* 路径,所以这里直接给所有目标下标(模式无关)。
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
                        const char *stuck_msg = "#STUCK#Path blocked by obstacles";
                        wifi_spi_queue_datagram((const uint8 *)stuck_msg, (uint16)strlen(stuck_msg));
                        /* 码 9 (SOLVE_DEADEND): Phase 2 增量求解判定无解, pending 任务无法完成 */
                        buzzer_set_persistent_error(BUZZ_DIGIT_SOLVE_DEADEND);
                        }
                        phase2_stuck = true;
                        break;
                    }
                }
            }

        }
    }
#endif  // SOLVER_PROFILE_SEGMENTS (Semantic Phase2 profiling)
    if (phase2_stuck || !pending_tasks.empty()) {
        LOG_I("[PHASE2] abort: %d pending tasks remain, status=%s\n",
                   pending_tasks.size,
                   last_action_status);
        print_dry_run_timing("dry_run abort");
        return;
    }
    SDBG_LOG("[PHASE2] while loop exited, entering Phase 3\n");
    } // end of else (Semantic Phase 2)
#endif  // SEM_INCREMENTAL_PAIRDRIVEN
    // --- Phase 3: pending 偏移由 dock 绝对目标吸收，不单独回整数格中心 ---
    if (!consume_pending_collision_margin_recenter_for_absolute_return("phase3_dock")) {
        return;
    }
    semantic_first_move_visual_guided_disarm();
    if (dry_run) {
        if (debug_stats) SDBG_LOG("[SOLVER] dry_run: skip Phase 3 return\n");
        print_dry_run_timing("dry_run end");
        PRINT_MSG("Solver Finished (dry_run).\n");
        return;
    }
    SDBG_LOG("[P3-DIAG-01] Phase3 enter\n");
    PRINT_MSG("Phase 3: Returning to Start...\n");

    // 1. 鑾峰彇褰撳墠浣嶅Э
    {
        const ObserverPose* pose = motion_pose_get();
        float cur_x = pose ? pose->x_cm : 0.0f;
        float cur_y = pose ? pose->y_cm : 0.0f;

        // 2. 閫夋嫨鏈€杩戠洰鏍囩偣
        ReturnTargetSelection return_target = {0};
        bool return_reached = false;
        select_nearest_return_target(cur_x, cur_y, &return_target);

        // 每关任务完成后地图内墙体消失，dock 是 Phase 3 唯一高层运动目标。
        SDBG_LOG("[P3-RETURN] exec direct ABS dock target zone=%s\n", return_target.zone_tag);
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

        if (!return_reached) {
#if ENABLE_RETURN_RECHECK_COMPENSATION
            LOG_I("[P3-HANDOFF] dock visual target not reached, switch to return recheck loop\n");
            PRINT_MSG("Return dock target not reached. Switch to return recheck loop.\n");
#else
            LOG_I("[P3-HANDOFF] dock visual target not reached, abort level completion\n");
            PRINT_MSG("Return dock target not reached. Keep current level active.\n");
            return_recheck_reset();
            return;
#endif
        } else {
#if ENABLE_RETURN_RECHECK_COMPENSATION
            LOG_I("[P3-HANDOFF] dock visual target reached, still require NOMAP recheck\n");
#else
            LOG_I("[P3-HANDOFF] dock visual target reached, allow level completion\n");
#endif
        }

#if ENABLE_RETURN_RECHECK_COMPENSATION
        if (!run_return_recheck_loop(return_target)) {
            LOG_I("[P3-HANDOFF] return recheck failed, stop post process\n");
            return;
        }

        LOG_I("[P3-HANDOFF] return recheck confirmed NOMAP, enter handoff stage\n");
#else
        // 一段返航导航:标志位引导完成后直接进入 handoff,不做 NOMAP 复检和回零位
        // 避免 OpenART 地图判定耗时导致已在发车区的小车被 +1.0 G0 误推
        // 盖住"return_recheck_reset + 终结"分支,使后续 handoff 状态机更顺
        LOG_I("[P3-HANDOFF] one-shot return (recheck compensation disabled), enter handoff stage\n");
        return_recheck_reset();
#endif
    }
    
    PRINT_MSG("Solver Finished.\n");

    // --- 鍏冲崱缁撴潫閫昏緫 ---
    g_auto_run_count++;

    if (MAX_AUTO_RUN_LIMIT > 0 && g_auto_run_count >= MAX_AUTO_RUN_LIMIT) {
        PRINT_MSG("Reached maximum auto run limit (%d). Halting.\n", MAX_AUTO_RUN_LIMIT);
        second_departure_set_error(SD_ERR_MAX_RUN_REACHED, "auto run limit reached");
        /* 码 9 (SOLVE_DEADEND): 自动发车次数用完, 比赛回合数到顶 */
        buzzer_set_persistent_error(BUZZ_DIGIT_SOLVE_DEADEND);
        /* 涵道风扇: 所有关卡完成 + 已回发车区, 2秒后自动关闭 */
        rt_thread_mdelay(2000);
        duct_fan_off();
        LOG_I("[DUCT_FAN] auto-off after all levels completed (count=%d).\r\n", g_auto_run_count);
        ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_RED, "宸茶揪鏈€澶у彂杞︽鏁?鍋滄杩愯");
        return; // 达到次数限制,不再下放 $REMAP$ 和换地图,直接踢起流程
    }

    // 任务完成后回到发车区,清理状态,等待视觉端重新识别并用覆写钩接管发车
    SDBG_LOG("[P3-DIAG-07] post-proc enter\n");
    PRINT_MSG("Level completed. Return dock target reached. Triggering REMAP and yielding to UART thread...\n");
    ipsPhone_show(IPS_X_LEFT, IPS_LINE0, COL_YELLOW, "鍏冲崱瀹屾垚 鍑嗗閲嶆壂");
    
#if !ENABLE_KEEP_HEADING_ON_SECOND_DEPARTURE
    if (g_start_zone_recorded_heading_valid) {
        float recorded_heading = normalize_heading_deg_local(g_start_zone_recorded_heading_deg);
        float heading_err = normalize_heading_deg_local(recorded_heading - current_angle);
        SDBG_LOG("[P3-RETURN] restore physical heading target=%d current=%d err=%d\n",
                   (int)recorded_heading, (int)current_angle, (int)heading_err);
        if (fabsf(heading_err) > 2.0f) {
            PRINT_MSG("Restoring recorded physical heading...\n");
            ipsPhone_show(IPS_X_LEFT, IPS_LINE1, COL_YELLOW, "鎭㈠鍘熺墿鐞嗘湞鍚?..");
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
    // 2026-06-01 二次发车: 继承第一关完成后的 current_angle, 不主动 turn 回第一次发车录制航向。
    // g_start_zone_recorded_heading 是第一次发车前录的开机航向, 与"返航完成角度"通常不同,
    // 强制 turn 会让发车前原地多转 360° 内任意角, 既费时又容易把车转出发车区。
    // 2026-06-03: 加 SECOND_DEPARTURE_ANGLE_BIAS_DEG 漂移补偿 (宏定义在文件顶部)
    current_angle += SECOND_DEPARTURE_ANGLE_BIAS_DEG;
//    SDBG_LOG("[P3-RETURN] 二次发车:保持当前角度=%d (不转向已记录航向),偏移=%.2f°\n",
//               (int)current_angle, (double)SECOND_DEPARTURE_ANGLE_BIAS_DEG);
//    rt_thread_mdelay(200);
#endif
    imu_heading_default_set_deg(current_angle);
    SDBG_LOG("[P3-DIAG-08] head aligned\n");
    

    extern char openmv_last_map[256];
    extern volatile bool openmv_last_valid;
    openmv_last_map[0] = '\0';
    openmv_last_valid = false;

   // 【2026-06-05 省赛省时】返航到达 dock 后不再切到 ARMED_WAIT_NOMAP 等视觉端 NOMAP,
   // 而是直接本地拉起 trigger_leave_start_zone(),leave_start_zone 线程会自己:
   //   (1) 起步 delay(已砍到 200ms,见 serial_uart.c:2282)
   //   (2) sync ABS(用返航录的 ABS 即可,不需要视觉端确认)
   //   (3) 横移 40cm 出区
   //   (4) move 完成后才发 REMAP/REQ:MAP 拿真图(走 handoff_mode=OFF 的旧路径)
   // 这样省掉了视觉端 2 次稳定 NOMAP 的 ~430ms 防抖 + 1s 起步 delay = ~1.4s。
   extern void trigger_leave_start_zone(void);
   trigger_leave_start_zone();

}

// sdbg-maps-array: 默认硬编码地图改用 maps.h 的 sdbg_maps 注册表。
//   SDBG_DEFAULT_MAP_IDX = 常规多图模式 3 (原 map_4 内容) / 单图验证模式 0 (定义于 maps.h)。
//   semantic_solve 仅是调试 MSH 命令; SDBG_ENABLED=0 时整段不编译,
//   正式(摄像头)链路走 openmv_map_cache, 不依赖此处, 零开销。
#if SDBG_ENABLED
static const char* default_map_str = sdbg_maps[SDBG_DEFAULT_MAP_IDX].data;

static void semantic_solve_entry(void* parameter) {

    if (map_buffer == NULL) {
        map_buffer = (char*)rt_memheap_alloc(&sdram_heap, 4096);
        if (map_buffer == NULL) {
            LOG_I("Error: Failed to allocate map_buffer in SDRAM!\n");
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
        LOG_I("Warning: solver thread is already running; duplicate start rejected.\n");
        return;
    }

    // 创建大栈线程(64KB)防止栈溢出
    // 并在其中运行求解器。
    rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry, RT_NULL,
                                       64 * 1024,
                                       20, 20);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        LOG_I("Error: Failed to create solver thread! (OOM)\n");
    }
}
MSH_CMD_EXPORT(semantic_solve, Run Semantic Sokoban Solver);
#endif /* SDBG_ENABLED */

static void openmv_fill_map_buffer(const char* map_12x16) {
    if (!map_12x16) return;
    if (map_buffer == NULL) {
        map_buffer = (char*)rt_memheap_alloc(&sdram_heap, 4096);
        if (map_buffer == NULL) {
            LOG_I("Error: Failed to allocate map_buffer in SDRAM!\n");
            return;
        }
    }

    // UART 层已将数据格式化为 12行 × 16列(带换行符)
    // 此处直接拷贝进解析,不再进行任何旋转
    
    int idx = 0;
    const char* p = map_12x16;
    
    for (int r = 0; r < 12; ++r) {
        for (int c = 0; c < 16; ++c) {
            char ch = '-';
            // 查找下一个有效字符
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

static void openmv_path_thread_entry(void* parameter) {
    fault_monitor_mark(FAULT_BC_OMVPATH_ENTRY, "omvpath_entry");
    g_omv_solver_exec_failed = false;  /* 进新一关清零, 末尾据此决定 41 / 33 / 成功双响 */
    buzzer_clear_persistent_error();   /* 新关启动清掉上一关遗留的错误循环 */
    openmv_fill_map_buffer(openmv_map_cache);
    semantic_diag_dump_start_context("omvpath_thread_entry", openmv_map_cache);
    if (!map_buffer) {
        semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "map buffer null");
        /* 码 3: 求解入口失败 (合并 map_buffer null / solver alloc null / state ERROR),
         * kprintf 文本区分具体原因。自动模式 (g_manual_debug_enabled=0) 原来完全静默。 */
        buzzer_set_persistent_error(BUZZ_DIGIT_OMV_ENTRY_FAIL);
        LOG_I("[OMVPATH] ENTRY FAIL: map_buffer NULL\r\n");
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
        fault_monitor_mark(FAULT_BC_OMVPATH_SOLVE_BEGIN, "omvpath_solve_begin");
        solver->solve();
        fault_monitor_mark(FAULT_BC_OMVPATH_SOLVE_RETURN, "omvpath_solve_return");
        solver->~SemanticSolver();
        solver_free(solver);
        /* 码 3 (OMV_ENTRY_FAIL) / 0 (OK) / 4 (EXEC_FAIL): solve() 已返回, 三档分流。
         * - g_omv_solver_exec_failed=true: execute_plan_step_by_step 中途 abort,
         *   码 4 已在失败位置响过, 这里静默 (避免成功声混在错误声后给"已完成"错觉)。
         * - state==ERROR: solver 内部其它路径上抛 (Phase 0/1 已有局部 buzzer 兜底),
         *   码 3 (与入口失败合并发声, kprintf 文本区分)。
         * - 其它 (FINISHED/RUNNING): 视为本关完成, 码 0 长划 (▬▬▬▬▬, ~3.9s 悠扬)。 */
        if (g_omv_solver_exec_failed) {
            /* 沉默, 码 4 已响 */
        } else if (g_manual_debug_state == SEMANTIC_MANUAL_STATE_ERROR) {
            buzzer_set_persistent_error(BUZZ_DIGIT_OMV_ENTRY_FAIL);
            LOG_I("[OMVPATH] SOLVE_RETURN with state=ERROR\r\n");
        } else {
            buzzer_play_morse_digit(BUZZ_DIGIT_OK);
        }
        if (g_manual_debug_enabled &&
            g_manual_debug_state == SEMANTIC_MANUAL_STATE_RUNNING) {
            semantic_manual_set_state(SEMANTIC_MANUAL_STATE_FINISHED, "solver returned");
            g_manual_pause_mode = SEMANTIC_MANUAL_PAUSE_NONE;
        }
    } else {
        /* 码 3 (合并入口失败): solver_malloc 返回 NULL (OOM / heap 损坏)。
         * 原代码仅在 g_manual_debug_enabled 下 set_state(ERROR), 自动模式完全静默。 */
        buzzer_set_persistent_error(BUZZ_DIGIT_OMV_ENTRY_FAIL);
        LOG_I("[OMVPATH] ENTRY FAIL: solver_malloc returned NULL\r\n");
        if (g_manual_debug_enabled) {
            semantic_manual_set_state(SEMANTIC_MANUAL_STATE_ERROR, "solver alloc failed");
        }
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

    // 下一次跑可能在前一个 omvpath worker 仍在
    // 清理时到达。稍等以干净交接,而不是直接拒绝
    // 下一个求解请求。
    if (!wait_for_openmv_solver_idle(OPENMV_SOLVER_REENTRY_WAIT_TIMEOUT_MS)) {
        LOG_I("Warning: omvpath worker did not become idle, skip re-entry.\n");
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

// 新增缓存更新函数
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
            // 跳过
        } else {
            if (*p == '@') {
                set_current_position_from_grid(r, c);

                // 初始化 solver 当前位置全局变量(1-based)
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
        LOG_I("Starting solver with cached map...\n");
        semantic_solve_openmv_path(openmv_map_cache);
    } else {
        LOG_I("No map cached! Send map via UART8 first.\n");
        // 可选:使用默认地图测试
        // semantic_solve_openmv_path(default_map_str);
    }
}
MSH_CMD_EXPORT(solve_now, Solve map received from OpenMV);

// =========================================================================
// Classic 求解器实现 (game_mode == 0)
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

 * ------------------------------------------------------------------ */

// 开放地图快查:箱子 → 目标 L 形直线上无障碍(墙 + 其他箱),直接返回 -1 代价值。
// 跳过完整 A*。返回 -1 表示快查不可用,调用方再走 A*。
// 含义与 classic_compute_real_cost 定义一致:推 1 步 + 玩家步数 + 空跑惩罚 + 转向惩罚。
int SemanticSolver::classic_try_fast_cost(int box_idx, int target_idx) {
    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    int dr = tgt_pos.x - box_pos.x;
    int dc = tgt_pos.y - box_pos.y;
    int sr = (dr > 0) ? 1 : (dr < 0) ? -1 : 0;
    int sc = (dc > 0) ? 1 : (dc < 0) ? -1 : 0;

    // 扫一遍:判断直线 (r1,c1)→(r2,c2) 上是否无墙且无其他活跃箱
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

    // L 形两条边选路径:先行后列 / 先列后行
    bool row_first = line_clear(box_pos.x, box_pos.y, tgt_pos.x, box_pos.y)
                  && line_clear(tgt_pos.x, box_pos.y, tgt_pos.x, tgt_pos.y);
    bool col_first = line_clear(box_pos.x, box_pos.y, box_pos.x, tgt_pos.y)
                  && line_clear(box_pos.x, tgt_pos.y, tgt_pos.x, tgt_pos.y);

    if (!row_first && !col_first) return -1;

    int pushes = abs(dr) + abs(dc);

    // 玩家到推算起点的实际距离。不能用 Manhattan:在满墙地图里隔墙估算非常乐观,
    // 减小该值:让 Hungarian/lookahead 选实际更远的箱子。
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

    // 方向切换时的玩家重定位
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

#if ENABLE_DECISION_GRAPH
bool SemanticSolver::classic_decision_pair_allowed(
    int box_idx,
    int target_idx,
    const DecisionGraph* graph) const {
    if (box_idx < 0 || box_idx >= box_count ||
        target_idx < 0 || target_idx >= target_count ||
        !boxes[box_idx].active) return false;

    DecisionGraph* cached_graph = RT_NULL;
    if (!graph) {
        if (!decision_ensure_cache(&cached_graph, RT_NULL, false)) return true;
        graph = cached_graph;
    }
    if (!graph) return true;

    int box_node = decision_node_for_cell(*graph, boxes[box_idx].pos);
    int target_node = decision_node_for_cell(*graph, targets[target_idx].pos);
    if (box_node < 0 || target_node < 0 || box_node == target_node) return true;
    for (int b = 0; b < box_count; ++b) {
        if (b == box_idx || !boxes[b].active) continue;
        if (decision_node_for_cell(*graph, boxes[b].pos) == target_node) return false;
    }
    return decision_graph_distance(*graph, box_node, target_node) < CLASSIC_INF_COST;
}

bool SemanticSolver::classic_decision_pair_allowed_with_delta(
    int box_idx,
    int target_idx,
    const DecisionGraph& graph,
    const DecisionBombDelta& delta) const {
    if (box_idx < 0 || box_idx >= box_count ||
        target_idx < 0 || target_idx >= target_count ||
        !boxes[box_idx].active) return false;

    int box_node = decision_node_for_cell(graph, boxes[box_idx].pos);
    int target_node = decision_node_for_cell(graph, targets[target_idx].pos);
    if (box_node < 0 || target_node < 0 || box_node == target_node) return true;
    for (int b = 0; b < box_count; ++b) {
        if (b == box_idx || !boxes[b].active) continue;
        if (decision_node_for_cell(graph, boxes[b].pos) == target_node) return false;
    }
    if (decision_graph_distance(graph, box_node, target_node) < CLASSIC_INF_COST) return true;

    int reachable[DECISION_MAX_REACH_NODES];
    int reachable_count = 0;
    decision_collect_reachable_with_deltas(graph, &box_node, 1,
                                           RT_NULL, 0, true,
                                           reachable, &reachable_count,
                                           DECISION_MAX_REACH_NODES, &delta);
    return decision_node_in_set(reachable, reachable_count, target_node);
}
#endif

int SemanticSolver::classic_compute_real_cost(int box_idx, int target_idx) {
    if (!boxes[box_idx].active) return CLASSIC_INF_COST;
#if ENABLE_DECISION_GRAPH
    if (!classic_decision_pair_allowed(box_idx, target_idx)) return CLASSIC_INF_COST;
#endif

    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    // 开放地图快查:L 形无障碍则跳过 A*
#ifdef CLASSIC_FAST_PATH
    {
        int fast = classic_try_fast_cost(box_idx, target_idx);
        if (fast >= 0) return fast;
    }
#endif

    // 回退到完整 A*(无快查时,跳过不修改)
    SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);

    if (!res.success) return CLASSIC_INF_COST;

    int cost = score_box_subtask_result(res, box_pos, tgt_pos);
    return cost;
}

int SemanticSolver::classic_compute_raw_cost(int box_idx, int target_idx) {
    if (!boxes[box_idx].active) return CLASSIC_INF_COST;
#if ENABLE_DECISION_GRAPH
    if (!classic_decision_pair_allowed(box_idx, target_idx)) return CLASSIC_INF_COST;
#endif

    point box_pos = boxes[box_idx].pos;
    point tgt_pos = targets[target_idx].pos;

    if (box_pos == tgt_pos) return 0;

    SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, tgt_pos);

    if (!res.success) return CLASSIC_INF_COST;

    return score_box_subtask_result(res, box_pos, tgt_pos);
}

void SemanticSolver::classic_build_cost_matrix(int* cost, int* box_indices, int nb, int* target_indices, int nt) {
    // cost 是 nb x nt 矩阵,行优先: cost[b * nt + t]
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

    {
        PROF_OUT_SCOPE(PROF_OUT_MATRIX);
        // §2 (2026-06-25): 外循环 t 内循环 b 让 CLASSIC_BFS_CACHE 在每个 target 下
        // 命中 nb-1 次 (原 outer-b/inner-t 每次 target 都换 → 100% miss)。BFS 在
        // #ifdef CLASSIC_BFS_CACHE 下不绕箱 (cpp:3668-3678 不变量), 结果只依赖墙,
        // 跨 box 复用语义等价; cost[b*n+t] 单点赋值, 遍历序与最终矩阵内容无关。
        for (int t = 0; t < nt; ++t) {
            for (int b = 0; b < nb; ++b) {
                cost[b * n + t] = classic_compute_raw_cost(box_indices[b], target_indices[t]);
            }
        }
    }

    int assignment[MAX_BOXES];
    for (int i = 0; i < n; ++i) assignment[i] = -1;
    {
        PROF_OUT_SCOPE(PROF_OUT_HUNGARIAN);
        classic_hungarian(cost, n, assignment);
    }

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

#if ENABLE_DECISION_GRAPH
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
            if (!classic_decision_pair_allowed_with_delta(bi, ti, graph, delta)) continue;
            point box_pos = boxes[bi].pos;
            point target_pos = targets[ti].pos;
            if (box_pos == target_pos) {
                cost[b * n + t] = 0;
                continue;
            }
            SubtaskResult res = solve_subtask_by_pos_with_inactive_retry(box_pos, target_pos);
            if (res.success) {
                cost[b * n + t] = score_box_subtask_result(res, box_pos, target_pos);
            }
        }
    }

    int assignment[MAX_BOXES];
    for (int i = 0; i < n; ++i) assignment[i] = -1;
    classic_hungarian(cost, n, assignment);
    int sum = 0;
    for (int b = 0; b < nb; ++b) {
        int t = assignment[b];
        if (t < 0 || t >= nt || cost[b * n + t] >= CLASSIC_INF_COST) return false;
        sum += cost[b * n + t];
    }
    if (total_cost) *total_cost = sum;
    return true;
}
#endif

bool SemanticSolver::classic_try_path_bomb_unblock(const int* box_indices, int nb,
                                                   const int* target_indices, int nt,
                                                   const char* reason) {
    if (bomb_count <= 0 || nb <= 0 || nt <= 0) return false;

    // 2026-06-16 [chain-bomb-opt-A] path_unblock feasible 门控
    //   旧: 找到第一个 bomb 可达 wall 就立即 execute_bomb_task (贪心).
    //   弊: map_3 bomb (6,11) 在 iteration 1 被浪费于非关键墙 (3,11),
    //       导致后续永久不可达. (见 solver_bomb_chain_optimization.md §1)
    //   新: 炸前模拟 blast + 移除 1 颗 bomb, 跑 classic_assignment_has_finite_solution
    //       验证整体任务仍可解, 才执行. feasible=false 的墙 skip 到下一面.
    //   零退化: 旧行为 = 炸第一面可达墙; 若旧找到解, 那面墙 feasible 必为 true
    //     (即使旧未检查), 新行为也会炸它. 若旧炸错墙 ABORT, 新可能 skip → 尝试后续 → ≥ 旧行为.
    //   复杂度: ≤10 wall × (1 collect_blast + 1 assignment) < 1ms.
    //   save/restore 范围: grid (blast 改 '#'), bombs[]/bomb_count (移除 1 颗).
    auto path_feasible_after_blast = [&](point wall) -> bool {
        // 1. 保存 grid + bombs
        char grid_save[32][32];
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                grid_save[r][c] = grid[r][c];
        point bombs_save[16];
        int bomb_count_save = bomb_count;
        for (int bb = 0; bb < bomb_count; ++bb) bombs_save[bb] = bombs[bb];

        // 2. 模拟 blast (改 grid '#'-→'-'-)
        simulate_blast_inplace(wall);

        // 3. 移除最近 1 颗 bomb (跟 execute_bomb_task 消耗语义一致)
        if (bomb_count > 0) {
            int nearest = -1, nearest_dist = 999;
            for (int bb = 0; bb < bomb_count; ++bb) {
                int d2 = abs(bombs[bb].x - wall.x) + abs(bombs[bb].y - wall.y);
                if (d2 < nearest_dist) { nearest_dist = d2; nearest = bb; }
            }
            if (nearest >= 0) {
                if (grid[bombs[nearest].x][bombs[nearest].y] == '*')
                    grid[bombs[nearest].x][bombs[nearest].y] = '-';
                if (nearest < bomb_count - 1)
                    bombs[nearest] = bombs[bomb_count - 1];
                bomb_count--;
            }
        }

        // 4. 跑整体任务可解性 (用 raw_cost + Hungarian)
        bool feasible = classic_assignment_has_finite_solution(
            box_indices, nb, target_indices, nt, RT_NULL);

        // 5. 恢复
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                grid[r][c] = grid_save[r][c];
        bomb_count = bomb_count_save;
        for (int bb = 0; bb < bomb_count; ++bb) bombs[bb] = bombs_save[bb];

        return feasible;
    };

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
                // [chain-bomb-opt-A] feasible 门控: 炸此墙后整体任务必须仍可解
                if (!path_feasible_after_blast(walls[w])) {
                    if (debug_stats) {
                        SDBG_LOG("[CLASSIC-BOMB] path-gate SKIP wall=(%d,%d) (infeasible after blast)\n",
                                 walls[w].x + 1, walls[w].y + 1);
                    }
                    continue;  // 防浪费关键 bomb, 试下一面墙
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
    bool is_plain_gain = reason && strcmp(reason, "gain") == 0;
    if (is_plain_gain && base_feasible &&
        base_total < CLASSIC_BOMB_GAIN_MIN_BASE_TOTAL) return false;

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

    // 2026-06-18 [bomb-params-centralize] chain-bomb gain 评估改走
    //   collect_blast_tiles + apply_blast_to_grid (跟 5 处统一入口一致),
    //   自动跟随 BOMB_BLAST_RADIUS，不保留独立半径表。

    bool is_deadlock_gain = reason && strcmp(reason, "deadlock-gain") == 0;
    int configured_eval_limit = is_deadlock_gain
        ? CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT
        : CLASSIC_BOMB_GAIN_EVAL_LIMIT;
    int eval_limit = cand_count < configured_eval_limit
                   ? cand_count : configured_eval_limit;
    int best_score = 0;
    point best_wall(-1, -1);
    int best_after_total = CLASSIC_INF_COST;
    int best_bomb_cost = CLASSIC_INF_COST;
    int best_removed_count = 0;
    point saved_bombs[MAX_BOXES];
    bool best_after_feasible = false;
#if ENABLE_DECISION_GRAPH
    DecisionGraph* base_graph = RT_NULL;
    DecisionBombTable* base_table = RT_NULL;
    bool have_decision_delta =
        decision_ensure_cache(&base_graph, &base_table, false) &&
        base_graph && base_table;
#endif

    for (int ci = 0; ci < eval_limit; ++ci) {
        point wall = cand[ci].wall;

        int bomb_cost = CLASSIC_INF_COST;
        int best_bomb_idx = -1;
        point best_bomb_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult direct =
                {false, 0, -1, point(), SimpleVector<Action>(0), point()};
            bool used_direct = build_direct_bomb_push_plan(bombs[bi], wall, &direct);
            SubtaskResult br = used_direct
                ? direct
                : solve_subtask_by_pos_with_inactive_retry(bombs[bi], wall);
            if (!br.success) continue;
            int c = score_bomb_subtask_result(br, bombs[bi], wall);
            if (c < bomb_cost) {
                bomb_cost = c;
                best_bomb_idx = bi;
                best_bomb_player = br.new_player_pos;
            }
        }
        if (bomb_cost >= CLASSIC_INF_COST) continue;

        // 2026-06-18 [bomb-restore-fix] 改走 simulate_blast_inplace
        //   (返回实际被炸的墙, restore 不会误设非墙格为墙)
        SimpleVector<point> removed = simulate_blast_inplace(wall);
        if (removed.size == 0) continue;

#if ENABLE_DECISION_GRAPH
        DecisionBombDelta local_delta;
        const DecisionBombDelta* eval_delta = RT_NULL;
        if (have_decision_delta) {
            eval_delta = decision_find_bomb_delta(*base_table, wall);
            if (!eval_delta) {
                memset(&local_delta, 0, sizeof(local_delta));
                if (decision_build_bomb_delta(*base_graph, wall, &local_delta)) {
                    eval_delta = &local_delta;
                }
            }
            if (!eval_delta || !eval_delta->valid || eval_delta->edge_count <= 0) {
                for (int k = 0; k < removed.size; ++k) {
                    grid[removed[k].x][removed[k].y] = '#';
                }
                continue;
            }
        }
#endif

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
        bool after_feasible = false;
#if ENABLE_DECISION_GRAPH
        if (have_decision_delta && eval_delta) {
            after_feasible = classic_assignment_has_finite_solution_with_delta(
                box_indices, nb, target_indices, nt,
                *base_graph, *eval_delta, &after_total);
        } else
#endif
        {
            after_feasible = classic_assignment_has_finite_solution(
                box_indices, nb, target_indices, nt, &after_total);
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

        int score = 0;
        if (!base_feasible) {
            score = CLASSIC_BOMB_FEASIBILITY_BONUS - after_total;
        } else {
            score = base_total - after_total;
        }
        score -= (bomb_cost * CLASSIC_BOMB_PUSH_COST_NUM) / CLASSIC_BOMB_PUSH_COST_DEN;
        score += removed.size * BOMB_CHAIN_WALL_SCORE_GAIN;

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
        if (cand_walls.size < CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT) {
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

    // 2026-06-18 [bomb-params-centralize] chain-bomb estimate 评估改走
    //   collect_blast_tiles + apply_blast_to_grid 统一语义。

    int best = CLASSIC_INF_COST;
    point saved_bombs[MAX_BOXES];

    for (int w = 0; w < cand_walls.size; ++w) {
        point wall = cand_walls[w];

        int best_bomb_cost = CLASSIC_INF_COST;
        int best_bomb_idx = -1;
        point best_bomb_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult br =
                solve_subtask_by_pos_with_inactive_retry(bombs[bi], wall);
            if (!br.success) continue;
            int c = score_bomb_subtask_result(br, bombs[bi], wall);
            if (c < best_bomb_cost) {
                best_bomb_cost = c;
                best_bomb_idx = bi;
                best_bomb_player = br.new_player_pos;
            }
        }
        if (best_bomb_cost >= CLASSIC_INF_COST) continue;

        // 2026-06-18 [bomb-restore-fix] 改走 simulate_blast_inplace
        //   (返回实际被炸的墙, restore 不会误设非墙格为墙)
        SimpleVector<point> removed = simulate_blast_inplace(wall);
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

        int estimate = best_bomb_cost + after_total - removed.size * BOMB_CHAIN_WALL_SCORE_EST;
        if (estimate < best) best = estimate;
    }

    if (best >= CLASSIC_INF_COST) return false;
    if (estimated_cost) *estimated_cost = best;
    return true;
}

// -----------------------------------------------------------------------------
// classic_try_buffer_unblock —— 非 bomb 兜底,处理 caged box 死锁锁死
//
// 瑙﹀彂鍦烘櫙: 1-step lookahead 瀵规墍鏈夊€欓€夐兘鎶?"infeasible remainder"
//   (剩余箱子中有 2+ 个全 INF 的 stuck box),且 bomb_count==0。
//   1 步前瞻看不出 "先推 A 间接释放 B" 的链式依赖,但纯贪婪求解
//   重建 cost 矩阵就能自然解开 —— 本函数就是填这一手。
//
// 绛栫暐:
//   1) 閲嶅缓 cost 鐭╅樀(鏃?bomb 鏃剁洿鎺ヨ皟 classic_compute_raw_cost)
//   2) 鎵惧叏 INF 琛?鈫?stuck box
//   3) 找 stuck box 的 4 邻居,被另一台活跃箱子堵的就是 blocker
//   4) 给 blocker 找一个非墙、非其他箱、非目标、非自身同样的 buffer_pos
//      (优先选离 stuck box 邻居最近的格,这样推过去后 stuck box 解锁受益最大)
//   5) solve_subtask_by_pos 楠岃瘉 A* 鐪熻兘鎺?
//   6) execute + set_box_pos + 鏇存柊 player / last_buffer,return true
//      让主循环 continue 重建 cost 矩阵
//   7) last_buffer_id / last_buffer_from 鎶楀洖鐜?
//
// 复杂度:每次调用 O(nb*nt + stuck * 4 * 4) 的 A* 试探,远低于
//   1-step lookahead 重算 Hungarian 的成本。一旦失败立即返回 false,
//   不影响主路径。
// -----------------------------------------------------------------------------
bool SemanticSolver::classic_try_buffer_unblock(const int* box_indices, int nb,
                                                const int* target_indices, int nt) {
    if (nb <= 0 || nt <= 0) return false;

    // --- Step 1: 找一圈成本矩阵里全 INF 的 stuck 行 -----------------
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
        return false;  // 娌℃湁 stuck box,buffer 鎺ㄥ府涓嶄笂蹇?
    }

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BUF] %d stuck box(es) detected, trying buffer move\n",
                 stuck_count);
    }

    const int bdr[4] = {-1, 1, 0, 0};
    const int bdc[4] = {0, 0, -1, 1};
    auto bomb_wall_caged_by_buffer = [&](point candidate, point* wall_out) -> bool {
        for (int bi = 0; bi < bomb_count; ++bi) {
            int dr = candidate.x - bombs[bi].x;
            int dc = candidate.y - bombs[bi].y;
            if (abs(dr) + abs(dc) != 1) continue;

            point wall(bombs[bi].x - dr, bombs[bi].y - dc);
            if (wall.x <= 0 || wall.x >= rows - 1 ||
                wall.y <= 0 || wall.y >= cols - 1 || !is_wall(wall.x, wall.y)) {
                continue;
            }
            if (wall_out) *wall_out = wall;
            return true;
        }
        return false;
    };
    auto explode_before_caging_buffer = [&](point candidate) -> bool {
        point wall(-1, -1);
        if (!bomb_wall_caged_by_buffer(candidate, &wall)) return false;
        SDBG_LOG("[CLASSIC-BUF] bomb-before-buffer candidate=(%d,%d) wall=(%d,%d)\n",
                 candidate.x + 1, candidate.y + 1,
                 wall.x + 1, wall.y + 1);
        if (!execute_bomb_task(wall)) return false;
        capture_replay_frame();
        print_grid();
        return true;
    };

    // --- Step 2-6: 閫愪釜 stuck box 鎵惧彲鐢?buffer 鎺?-------------------
    for (int s = 0; s < stuck_count; ++s) {
        int sb = stuck_local_idx[s];
        int sbi = box_indices[sb];
        if (sbi < 0 || sbi >= box_count) continue;
        point sbox = boxes[sbi].pos;
        if (sbox.x < 0) continue;

        // 鎵?stuck box 鐨?4 閭诲眳鎵?blocker
        for (int d = 0; d < 4; ++d) {
            point nb_pos(sbox.x + bdr[d], sbox.y + bdc[d]);
            if (nb_pos.x < 0 || nb_pos.x >= rows ||
                nb_pos.y < 0 || nb_pos.y >= cols) continue;
            if (is_wall(nb_pos.x, nb_pos.y)) continue;

            // 找哪台活跃箱子堵了 nb_pos(blocker)
            int blocker_idx = -1;
            for (int b2 = 0; b2 < box_count; ++b2) {
                if (!boxes[b2].active) continue;
                if (boxes[b2].pos == nb_pos) {
                    blocker_idx = b2;
                    break;
                }
            }
            if (blocker_idx < 0) continue;

            // 推回试:同一箱子不能反复推 buffer 到同一格
            if (boxes[blocker_idx].id == last_buffer_id &&
                boxes[blocker_idx].pos == last_buffer_from) {
                continue;
            }

            // 鎵?blocker 鐨?buffer 鎺ㄤ綅:鎵?blocker 鐨?4 閭诲眳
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

            if (explode_before_caging_buffer(best_buf)) {
                return true;
            }
            if (bomb_wall_caged_by_buffer(best_buf, RT_NULL)) continue;

            // 鐢?A* 楠岃瘉鑳藉惁鐪熸帹杩囧幓
            // solve_subtask_by_pos 内部会基于当前 boxes 状态独立求解
            // other_boxes,这里直接调即可。
            SubtaskResult try_move =
                solve_subtask_by_pos_with_inactive_retry(boxes[blocker_idx].pos,
                                                         best_buf);
            if (!try_move.success) continue;

            if (debug_stats) {
                SDBG_LOG("[CLASSIC-BUF] pushing blocker %c (%d,%d) -> buffer (%d,%d) "
                         "to free stuck box (%d,%d)\n",
                         boxes[blocker_idx].id,
                         boxes[blocker_idx].pos.x + 1, boxes[blocker_idx].pos.y + 1,
                         best_buf.x + 1, best_buf.y + 1,
                         sbox.x + 1, sbox.y + 1);
            }

            // 真推过去?
            if (!execute_plan_step_by_step(try_move.path)) {
                solver_log("Classic buffer move exec failed: %s", last_action_status);
                return false;
            }
            point old_buffer_pos = boxes[blocker_idx].pos;
            set_box_pos(boxes[blocker_idx].id, best_buf);
            player = try_move.new_player_pos;
            last_buffer_id = boxes[blocker_idx].id;
            last_buffer_from = old_buffer_pos;

            capture_replay_frame();
            return true;  // 涓诲惊鐜?continue 閲嶅缓 cost 鐭╅樀
        }
    }

    // code_fiiiiinal3: an all-INF box may first need to leave its own
    // position before a complete box-to-target route becomes available.
    for (int s = 0; s < stuck_count; ++s) {
        int stuck_local = stuck_local_idx[s];
        int stuck_box_idx = box_indices[stuck_local];
        if (stuck_box_idx < 0 || stuck_box_idx >= box_count ||
            !boxes[stuck_box_idx].active) {
            continue;
        }
        point from = boxes[stuck_box_idx].pos;

        for (int d = 0; d < 4; ++d) {
            point candidate(from.x + bdr[d], from.y + bdc[d]);
            if (candidate.x <= 0 || candidate.x >= rows - 1 ||
                candidate.y <= 0 || candidate.y >= cols - 1) continue;
            if (is_wall(candidate.x, candidate.y) || is_occupied(candidate)) continue;
            if (is_dead_end(candidate)) continue;
            if (boxes[stuck_box_idx].id == last_buffer_id &&
                candidate == last_buffer_from) continue;
            if (classic_find_free_target_at(candidate) >= 0) continue;

            if (explode_before_caging_buffer(candidate)) {
                return true;
            }
            if (bomb_wall_caged_by_buffer(candidate, RT_NULL)) continue;

            SubtaskResult try_move =
                solve_subtask_by_pos_with_inactive_retry(from, candidate);
            if (!try_move.success) continue;

            if (!execute_plan_step_by_step(try_move.path)) {
                solver_log("Classic self-buffer move exec failed: %s",
                           last_action_status);
                return false;
            }
            set_box_pos(boxes[stuck_box_idx].id, candidate);
            player = try_move.new_player_pos;
            last_buffer_id = boxes[stuck_box_idx].id;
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
        if (cand_walls.size < CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT) {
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

    int best_score = CLASSIC_INF_COST;
    point best_wall(-1, -1);
    int best_total = CLASSIC_INF_COST;
    int best_removed_count = 0;

    // 2026-06-18 [bomb-params-centralize] chain-bomb path unblock 评估改走
    //   collect_blast_tiles + apply_blast_to_grid 统一语义。
    //   原 dead restore-loop (if (removed.size == 0) { for (...size...) restore }) 顺手清掉, 逻辑等价.

    for (int w = 0; w < cand_walls.size; ++w) {
        point wall = cand_walls[w];

        bool bomb_can_reach = false;
        int best_bomb_cost = CLASSIC_INF_COST;
        int best_bomb_idx = -1;
        point best_bomb_player(-1, -1);
        for (int bi = 0; bi < bomb_count; ++bi) {
            SubtaskResult br =
                solve_subtask_by_pos_with_inactive_retry(bombs[bi], wall);
            if (!br.success) continue;
            int c = score_bomb_subtask_result(br, bombs[bi], wall);
            if (c < best_bomb_cost) {
                best_bomb_cost = c;
                best_bomb_idx = bi;
                best_bomb_player = br.new_player_pos;
            }
            bomb_can_reach = true;
        }
        if (!bomb_can_reach) continue;

        // 2026-06-18 [bomb-restore-fix] 改走 simulate_blast_inplace
        //   (返回实际被炸的墙, restore 不会误设非墙格为墙)
        SimpleVector<point> removed = simulate_blast_inplace(wall);
        if (removed.size == 0) continue;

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

        int score = total + best_bomb_cost - removed.size * BOMB_CHAIN_WALL_SCORE_PATH;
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
    // 匈牙利算法 (Kuhn-Munkres) 求最小代价分配
    // cost: n x n 矩阵,行优先
    // assignment: 输出,assignment[i] = j 表示行 i 分给列 j

    if (n == 0) return;
    if (n == 1) { assignment[0] = 0; return; }

    // 内部用 1-indexed 方便实现(标准 Hungarian 公式)
    // u[i], v[j]: 行和列的势
    // p[j]: 分给列 j 的行(0 = 未分配)
    // way[j]: 用于增广路径重构
    
    const int MAXN = MAX_BOXES + 1; // 17,足够 n <= 16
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
                    // cost 是 0-indexed: 行 (i0-1), 列 (j-1)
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
        
        // 增广路径
        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }
    
    // 提取分配(从 1-indexed 转 0-indexed)
    for (int j = 1; j <= n; ++j) {
        if (p[j] != 0) {
            assignment[p[j] - 1] = j - 1;
        }
    }
}

// =========================================================================
// Gradient 1: 贪婪分配求解器
// =========================================================================

bool SemanticSolver::classic_solve_greedy() {
    // Initialize target occupation state
    memset(classic_target_occupied, 0, sizeof(classic_target_occupied));
    
    solver_log("Classic Greedy: start");
    g_classic_error_code = CLS_ERR_NONE;
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
    classic_exec_diag_reset();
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

        int assignment[MAX_BOXES];
        for (int i = 0; i < cur_n; ++i) assignment[i] = -1;
        classic_hungarian(cur_cost, cur_n, assignment);
        for (int b = 0; b < cur_nb; ++b) {
            int t = assignment[b];
            if (t < 0 || t >= cur_nt) continue;
            int base = cur_cost[b * cur_n + t];
            if (base >= CLASSIC_INF_COST) continue;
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
        if (pair_count <= 0) return false;
        if (pair_count > CLASSIC_POST_PUSH_BOMB_PAIR_LIMIT) {
            pair_count = CLASSIC_POST_PUSH_BOMB_PAIR_LIMIT;
        }

        struct BombWallCandidate {
            point wall;
            int priority;
            int pair_hint;
        };
        BombWallCandidate cand[16];
        int cand_count = 0;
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
            for (int i = 0; i < cand_count; ++i) {
                if (cand[i].wall == w) {
                    if (priority > cand[i].priority) {
                        cand[i].priority = priority;
                        cand[i].pair_hint = pair_hint;
                    }
                    return;
                }
            }
            if (cand_count < (int)(sizeof(cand) / sizeof(cand[0]))) {
                cand[cand_count++] = {w, priority, pair_hint};
                return;
            }
            int worst = 0;
            for (int i = 1; i < cand_count; ++i) {
                if (cand[i].priority < cand[worst].priority) worst = i;
            }
            if (priority > cand[worst].priority) {
                cand[worst] = {w, priority, pair_hint};
            }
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
        if (cand_count <= 0) return false;

        for (int a = 0; a < cand_count - 1; ++a) {
            for (int b = a + 1; b < cand_count; ++b) {
                if (cand[b].priority > cand[a].priority) {
                    BombWallCandidate tmp = cand[a];
                    cand[a] = cand[b];
                    cand[b] = tmp;
                }
            }
        }

        point saved_bombs[MAX_BOXES];
        int best_gain = 0;
        point best_wall(-1, -1);
        int best_before = CLASSIC_INF_COST;
        int best_after = CLASSIC_INF_COST;
        int best_bomb_cost = CLASSIC_INF_COST;
        int eval_limit = cand_count < CLASSIC_POST_PUSH_BOMB_EVAL_LIMIT
                       ? cand_count : CLASSIC_POST_PUSH_BOMB_EVAL_LIMIT;
        for (int ci = 0; ci < eval_limit; ++ci) {
            point wall = cand[ci].wall;
            int bomb_cost = CLASSIC_INF_COST;
            int best_bomb_idx = -1;
            point best_bomb_player(-1, -1);
            for (int bi = 0; bi < bomb_count; ++bi) {
                SubtaskResult br = solve_subtask_by_pos_with_inactive_retry(bombs[bi], wall);
                if (!br.success) continue;
                int c = score_bomb_subtask_result(br, bombs[bi], wall);
                if (c < bomb_cost) {
                    bomb_cost = c;
                    best_bomb_idx = bi;
                    best_bomb_player = br.new_player_pos;
                }
            }
            if (best_bomb_idx < 0) continue;

            SimpleVector<point> removed;
            collect_blast_tiles(wall, &removed,
                                /*skip_player=*/true,
                                /*skip_boxes=*/true);
            if (removed.empty()) continue;

            int saved_bomb_count = bomb_count;
            point saved_player = player;
            for (int bi = 0; bi < saved_bomb_count; ++bi) {
                saved_bombs[bi] = bombs[bi];
            }
            bombs[best_bomb_idx] = bombs[bomb_count - 1];
            bomb_count--;
            player = best_bomb_player;
            apply_blast_to_grid(grid, rows, cols, removed);
#ifdef CLASSIC_BFS_CACHE
            s_cached_goal_target = {-1, -1};
#endif

            int first_pair = cand[ci].pair_hint;
            int last_pair = first_pair;
            if (first_pair < 0 || first_pair >= pair_count) {
                first_pair = 0;
                last_pair = pair_count - 1;
            }
            for (int pi = first_pair; pi <= last_pair; ++pi) {
                SubtaskResult after_res =
                    solve_subtask_by_pos_with_inactive_retry(boxes[pairs[pi].bi].pos,
                                                             targets[pairs[pi].ti].pos);
                if (!after_res.success) continue;
                classic_apply_enroute_target_truncate(&after_res);
                int after_score = score_subtask_result(after_res);
                int total_after = bomb_cost + after_score;
                int gain = pairs[pi].before_score - total_after + removed.size * 2;
                if (gain > best_gain) {
                    best_gain = gain;
                    best_wall = wall;
                    best_before = pairs[pi].before_score;
                    best_after = after_score;
                    best_bomb_cost = bomb_cost;
                }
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
        }

        int required_gain = CLASSIC_POST_PUSH_BOMB_MIN_GAIN;
        if (best_bomb_cost < CLASSIC_INF_COST) {
            int gain_num = initial_route
                         ? CLASSIC_INITIAL_ROUTE_BOMB_GAIN_NUM
                         : CLASSIC_POST_PUSH_BOMB_GAIN_NUM;
            int gain_den = initial_route
                         ? CLASSIC_INITIAL_ROUTE_BOMB_GAIN_DEN
                         : CLASSIC_POST_PUSH_BOMB_GAIN_DEN;
            int cost_gate =
                (best_bomb_cost * gain_num + gain_den - 1) / gain_den;
            if (cost_gate > required_gain) required_gain = cost_gate;
        }
        if (best_wall.x < 0 || best_gain < required_gain) {
            return false;
        }

        SDBG_LOG("[BOMBEXEC] source=%s wall0=(%d,%d) wall1=(%d,%d) gain=%d before=%d after=%d bomb=%d\n",
                 reason_tag ? reason_tag : "classic-route-gain",
                 best_wall.x, best_wall.y,
                 best_wall.x + 1, best_wall.y + 1,
                 best_gain, best_before, best_after, best_bomb_cost);
        if (!execute_bomb_task(best_wall)) return false;
        capture_replay_frame();
        print_grid();
        return true;
    };

    while (true) {
        // 濠㈡儼椴???BFS 閻犵儤绻勯‖鍥╂偘閵娧呭??????闁哄牜鍓濋悿鍡涘矗椤栨繂鍘撮柡鍫濐槺閸嬨垹顕ｉ崷顓炰划濠⒀勭懃椤曢亶鎳?grid 闁告瑦锚???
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
                point best_wall(-1, -1);
                int best_score = CLASSIC_INF_COST;
                int best_after = CLASSIC_INF_COST;
                int best_removed = 0;
                point saved_bombs[MAX_BOXES];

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

                            int best_bomb_cost = CLASSIC_INF_COST;
                            int best_bomb_idx = -1;
                            point best_bomb_player(-1, -1);
                            for (int bi = 0; bi < bomb_count; ++bi) {
                                SubtaskResult br = solve_subtask_by_pos_with_inactive_retry(bombs[bi], wall);
                                if (!br.success) continue;
                                int bc = score_bomb_subtask_result(br, bombs[bi], wall);
                                if (bc < best_bomb_cost) {
                                    best_bomb_cost = bc;
                                    best_bomb_idx = bi;
                                    best_bomb_player = br.new_player_pos;
                                }
                            }
                            if (best_bomb_idx < 0) continue;

                            SimpleVector<point> removed;
                            collect_blast_tiles(wall, &removed,
                                                /*skip_player=*/true,
                                                /*skip_boxes=*/true);
                            if (removed.empty()) continue;

                            int saved_bomb_count = bomb_count;
                            point saved_player = player;
                            for (int bi = 0; bi < saved_bomb_count; ++bi) {
                                saved_bombs[bi] = bombs[bi];
                            }
                            bombs[best_bomb_idx] = bombs[bomb_count - 1];
                            bomb_count--;
                            player = best_bomb_player;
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
                            int score = after_for_target + best_bomb_cost - removed.size * 4;
                            if (score < best_score) {
                                best_score = score;
                                best_wall = wall;
                                best_after = after_for_target;
                                best_removed = removed.size;
                            }
                        }
                    }
                }

                if (best_wall.x < 0) return false;
                SDBG_LOG("[BOMBEXEC] source=classic-target-column wall0=(%d,%d) wall1=(%d,%d) after=%d removed=%d\n",
                         best_wall.x, best_wall.y,
                         best_wall.x + 1, best_wall.y + 1,
                         best_after, best_removed);
                if (!execute_bomb_task(best_wall)) return false;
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
                // ???all-inf box (???map_2 box C) 閹甸箖鎽???wall 鎼村繐鍨? 閹笛嗩攽???1 ???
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
                            classic_apply_enroute_target_truncate(&res);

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

        // 3. Hungarian assignment
        int assignment[MAX_BOXES];
        for (int i = 0; i < n; ++i) assignment[i] = -1;
        classic_hungarian(cost, n, assignment);
        
        int best_b = -1;
        int best_cost = CLASSIC_INF_COST;
        int best_t = -1;
        int best_total = CLASSIC_INF_COST;
        bool best_uses_bomb_after = false;
        bool safe_prefix_found = false;
        int safe_prefix_box_idx = -1;
        int safe_prefix_score = CLASSIC_INF_COST;
        point safe_prefix_box_pos(-1, -1);
        point safe_prefix_player(-1, -1);
        SimpleVector<Action> safe_prefix;

#ifndef CLASSIC_USE_FULL_LOOKAHEAD
        // 4. Pure greedy: sort Hungarian-assigned boxes by cost_now
        //    (path + travel penalty), pick the cheapest.  No deadlock
        //    safety check required ???boxes disappear on targets, and
        //    each target is assigned only once, so an occupied target
        //    never blocks another box's destination.
        struct {
            int b, bi, t, ti, cost_now;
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

            int cost_now = score_subtask_result(res);

            // Phase 0 鐟欏倸鐧傞崑蹇曠枂閿涘潛reedy 鐠侯垰绶為敍娑樼秼???build ???CLASSIC_USE_FULL_LOOKAHEAD
            // 瀹告彃鐣炬稊澶涚礉閺堫剙娼???dead code閿涘奔绲炬穱婵囧瘮???LA 鐠侯垰绶炴稉鈧懛杈剧窗cost_now ???total閿???
            if (CLASSIC_PHASE0_TOTAL_BIAS > 0 &&
                bi == phase0_observed_box_idx &&
                phase0_observed_box_idx >= 0) {
                cost_now -= CLASSIC_PHASE0_TOTAL_BIAS;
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
            cands[pos].t = t_assigned;
            cands[pos].ti = ti;
            cands[pos].cost_now = cost_now;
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

                    int cost_now = score_subtask_result(res);
                    int pos = nc;
                    while (pos > 0 && cands[pos - 1].cost_now > cost_now) {
                        cands[pos] = cands[pos - 1];
                        pos--;
                    }
                    cands[pos].b = b;
                    cands[pos].bi = bi;
                    cands[pos].t = t;
                    cands[pos].ti = ti;
                    cands[pos].cost_now = cost_now;
                    nc++;
                }
            }
        }

        bool use_fallback = (nc == 0);

        if (nc > 0) {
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
                    best_cost = cands[ci].cost_now;
                    best_t = cand_t;
                    best_total = cands[ci].cost_now;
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
                    best_cost = cands[ci].cost_now;
                    best_t = cand_t;
                    best_total = cands[ci].cost_now;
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
                    int prefix_score = score_plan_actions(prefix);
                    if (!safe_prefix_found || prefix_score < safe_prefix_score) {
                        safe_prefix_found = true;
                        safe_prefix_box_idx = cand_bi;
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
        bool use_fallback = true;
#endif

        if (best_b == -1 && safe_prefix_found && safe_prefix_box_idx >= 0) {
            point prefix_from = boxes[safe_prefix_box_idx].pos;
            if (!execute_plan_step_by_step(safe_prefix)) {
                solver_log("Classic safe-prefix exec failed: %s", last_action_status);
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                classic_exec_diag_latch(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                        move_debug_get_last_result(),
                                        safe_prefix_box_pos,
                                        point(-1, -1));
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
        //  1 婵縿鍎辨晶鐘绘儔閼姐倖绠欏☉鎾崇Т???闁稿繐鐗???A 闂傚倸鐡ㄧ敮瀵告喆閿濆棙鏉?B"闁汇劌瀚伴幗鐓庮嚕韫囧海璐???map_6 闁稿繒顭??????
        //  鐟滅増鎸绘晶宥夊嫉婢跺ň鍋撳▎鎾亾婢跺本鐣?total=INF ???闂侇偀鍋撻柤鏉挎湰閻即宕楅懜娈垮仹???cost_now 闁哄牃鍋撻悘蹇撶箳濞堟垶绋夐埀???
        //  闁烩晛鐡ㄧ敮鎾箳?濞戞捁顕ч幆濠囨偝椤栨瑧鐟撳☉鎾亾閺夌儐鍣ｉ崳绋款嚈?cost 闁活厸鏅犲Ο鈧?闂侇偅鑹鹃悥鍫曟煣閹呯闂佸じ鐒﹂鎾嚊椤忓嫬袟閻熸瑱绲界槐鎴﹀Υ?
        int fallback_b         = -1;
        int fallback_t         = -1;
        int fallback_cost_now  = CLASSIC_INF_COST;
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
                // Phase 0 鐟欏倸鐧傞崑蹇曠枂閿涙矮绮???build 鐠ч些???total 缁狙冨焼
                // (鐟欎椒绗???CLASSIC_PHASE0_TOTAL_BIAS)閿涘本顒濇径鍕瑝閸愬秴顕?cost_now ???3
                // 闁灝鍘???total-bias 闁插秴顦查崣鐘插???
                // --- Patch B: 閻犱焦婢???cost_now 闁哄牃鍋撻悘蹇撶箳濞堟垿宕愬▎鎾亾????total 闂傚嫭鍔??? ---
                //  濞戞挸绉???total 闁哄嫷鍨???INF,闁告瑯浜濋惁顔芥綇?cost_now 闁哄牜鍓濋棅鈺呭Υ閸屾粎鎼肩€甸偊浜為獮鍡欑磼閹惧瓨灏?
                //  濠碘€冲€???best_b 濞寸姴绉???-1(???infeasible),???fallback 闁告帗濯界换鏍Υ?
                if (cost_now < fallback_cost_now) {
                    fallback_cost_now = cost_now;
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

                // Phase 0 鐟欏倸鐧傞崑蹇曠枂閿涘澅otal 缁狙嶇礆閿涙艾甯?cost_now-=3 ???cost_now=0 ???
                // ???cap 婢惰鲸鏅ラ敍鍧p_7 "閺勫孩妲戞＃鏍仯閸忓牆鍩屽锔跨瑐娴ｅ棜顫︾紒鏇炵磻"閿涘鈧倹婀伴崑蹇曠枂閻╁瓨甯?
                // 娴ｆ粎鏁???total 娑撳绱濈憰鍡欐磰 cost_now=0 鏉堝湱鏅敍灞藉繁閸掓儼顔€鐟欏倸鐧?box 娴兼ê鍘涢幒???
                // 娴犲懎缍?total 閸欘垵顢?(< INF) 閺冨墎鏁撻弫鍫礉娑撳秷顔€娑撳秴褰茬悰灞解偓娆撯偓澶婎槻濞???
                if (CLASSIC_PHASE0_TOTAL_BIAS > 0 &&
                    bi == phase0_observed_box_idx &&
                    phase0_observed_box_idx >= 0 &&
                    total < CLASSIC_INF_COST) {
                    total -= CLASSIC_PHASE0_TOTAL_BIAS;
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
            // 闂佺偓鍎崇槐锟犳煥娴ｈ鍔ラ柛锔惧劋???map_6): 1 婵縿鍎辨晶鐘绘儔閼姐倖绠欏☉鎾崇Т???闁稿繐鐗???A 闂傚倸鐡ㄧ敮瀵告喆閿濆棙鏉?B"???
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
        classic_apply_enroute_target_truncate(&res);
        
        // 7. Execute path.  A box subtask may opportunistically route through
        // multiple optional bombs; stop after the first explosion so boxes and
        // remaining bombs are scored together on the updated map.
        int first_explode = -1;
        for (int ai = 0; ai < res.path.size; ++ai) {
            if (res.path[ai].type == ActionType::EXPLODE) {
                first_explode = ai;
                break;
            }
        }
        if (first_explode >= 0) {
            SimpleVector<Action> prefix(0);
            for (int ai = 0; ai <= first_explode; ++ai) {
                prefix.push_back(res.path[ai]);
            }
            if (!execute_plan_step_by_step(prefix)) {
                solver_log("Classic: exec failed: %s", last_action_status);
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
                classic_exec_diag_latch(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                        move_debug_get_last_result(),
                                        res.path[first_explode].player_to,
                                        point(-1, -1));
#endif
                g_classic_error_code = CLS_ERR_EXEC_FAIL;
                return false;
            }
            player = res.path[first_explode].player_to;
            plain_gain_cooldown = true;
            continue;
        }

        if (!execute_plan_step_by_step(res.path)) {
            solver_log("Classic: exec failed: %s", last_action_status);
#if CLASSIC_EXEC_IPS_DIAG_ENABLED
            classic_exec_diag_latch(CLASSIC_EXEC_DIAG_MOVE_RESULT,
                                    move_debug_get_last_result(),
                                    tgt_pos,
                                    point(-1, -1));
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
            set_box_pos(boxes[bi].id, final_box_pos);
        }
        
        player = res.new_player_pos;
        post_push_gain_pending =
            (completed_target && bomb_count > 0);
        plain_gain_cooldown = false;
        
        // Loop back to rebuild cost matrix and re-plan
    }
}


// =========================================================================
// Classic Phase 2 Dispatcher (阶梯3 hybrid strategy)
// =========================================================================
bool SemanticSolver::classic_solve_phase2() {
    PRINT_MSG("Phase 2: Classic Pushing...\n");
    solver_log("Classic Phase 2 enter");
    
    // 统计活跃箱子数
    int active_count = 0;
    for (int i = 0; i < box_count; ++i) {
        if (boxes[i].active) active_count++;
    }
    
    solver_log("Classic: %d active boxes, %d targets", active_count, target_count);

    /* ------------------------------------------------------------------
     * 地图复杂度诊断(Part A)—— 仅在 debug_stats 下打印,不影响分发。
     *   目的:给用户一个数字化地图画像,后续才能定阈值。
     *   计算:Q(rows*cols),高层特征仅 4 个(free / wall / corridor / deadend)。
     *   注:h0 不在此算,IDA* 入口处有完整的避墙 BFS 预算,可放那里打印。
     * ------------------------------------------------------------------ */
    if (debug_stats) {
        int cells_total   = rows * cols;
        int cells_free    = 0;
        int cells_wall    = 0;
        int cells_corr    = 0;  /* free cell 涓旀伆鏈?2 涓?free 閭诲眳 鈫?閫氶亾 */
        int cells_dead    = 0;  /* free cell 涓斿彧鏈?1 涓?free 閭诲眳 鈫?姝昏儭鍚?*/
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
    
    // 统一使用贪婪分配 + 重算。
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
            const char *stuck_msg = "#STUCK#Classic solver stuck";
            wifi_spi_queue_datagram((const uint8 *)stuck_msg, (uint16)strlen(stuck_msg));
            /* 码 9 (SOLVE_DEADEND): Classic 求解器卡死, 走 greedy 全失败, 算法判定无解 */
            buzzer_set_persistent_error(BUZZ_DIGIT_SOLVE_DEADEND);
        }
    }
    return solved;
}

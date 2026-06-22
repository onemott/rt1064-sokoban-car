/*
 * solver_debug.cpp
 * Solver debug module — interactive path-planning visualization via FinSH.
 * Commands: sdbg_list / sdbg_load / sdbg_solve / sdbg_step / sdbg_back
 *           sdbg_auto / sdbg_stop / sdbg_reset / sdbg_info
 */

#include "solver_debug.h"
#include "semantic_solver_port.h"
#include "serial_uart.h"
#include "maps.h"
#include "point.h"
#include <rtthread.h>
#include <string.h>

/* sdbg-maps-array: 整个 solver_debug 模块受 SDBG_ENABLED (定义于 maps.h) 门控。
 * SDBG_ENABLED=0 时本文件除头文件外不产出任何代码/数据/FinSH 命令注册,
 * 正式固件零开销。注意: #include "maps.h" 必须在本 #if 之前以取得 SDBG_ENABLED。 */
#if SDBG_ENABLED

/* ------------------------------------------------------------------ */
/*  Map Registry                                                       */
/* ------------------------------------------------------------------ */
/* sdbg-maps-array: 注册表来自 maps.h 的 sdbg_maps[] (map_1, map_2, ...)。
 * 保留 map_table / MAP_COUNT 旧名做别名, 下方所有引用无需改动。
 * 加图只改 maps.h 数组, MAP_COUNT 经 SDBG_MAP_NUM 自动跟随 (sizeof 推导)。 */
static const SdbgMap* const map_table = sdbg_maps;
static const int MAP_COUNT = SDBG_MAP_NUM;

/* ------------------------------------------------------------------ */
/*  Debug Session State                                                */
/* ------------------------------------------------------------------ */

/* Loaded map index (-1 = none) */
static int dbg_loaded_map = -1;
/* Has solve() completed? */
static volatile bool dbg_solved = false;
/* Is solve thread currently running? */
static volatile bool dbg_solving = false;

/* Initial-state snapshot (saved after parse_map) */
static char  dbg_init_grid[12][16];
static point dbg_init_player;
static int   dbg_init_rows = 0;
static int   dbg_init_cols = 0;

typedef SolverReplayBoxSnap DbgBoxSnap;
typedef SolverReplayTargetSnap DbgTargetSnap;

static DbgBoxSnap    dbg_init_boxes[16];
static int           dbg_init_box_count = 0;
static DbgTargetSnap dbg_init_targets[16];
static int           dbg_init_target_count = 0;
static point         dbg_init_bombs[16];
static int           dbg_init_bomb_count = 0;

/* Captured solver replay frames */
#define DBG_INITIAL_FRAME_CAPACITY 128
#define DBG_MAX_REPLAY_FRAMES      1024
static SolverReplayFrame* dbg_frames = RT_NULL;
static int                dbg_frame_count = 0;
static int                dbg_frame_capacity = 0;
static int                dbg_frame_idx = 0;
static bool               dbg_frames_truncated = false;

/* Current replay state (mutable copy) */
static char        dbg_cur_grid[12][16];
static point       dbg_cur_player;
static DbgBoxSnap  dbg_cur_boxes[16];
static int         dbg_cur_box_count = 0;
static point       dbg_cur_bombs[16];
static int         dbg_cur_bomb_count = 0;

/* Auto-play control */
static volatile bool dbg_auto_playing = false;
static rt_thread_t   dbg_auto_thread  = RT_NULL;

/* ------------------------------------------------------------------ */
/*  Map Mode Detection                                                  */
/* ------------------------------------------------------------------ */

/**
 * detect_map_mode - scan map string to determine Classic vs Semantic.
 * Returns 1 (Semantic) if any A-J character is found, else 0 (Classic).
 */
static int detect_map_mode(const char* map_str)
{
    if (map_str == RT_NULL) return 0;
    const char* p = map_str;
    while (*p) {
        if (*p >= 'A' && *p <= 'J') {
            return 1;  /* Semantic */
        }
        ++p;
    }
    return 0;  /* Classic */
}

/* ------------------------------------------------------------------ */
/*  Internal Helpers                                                    */
/* ------------------------------------------------------------------ */

/* Save initial snapshot from a freshly-parsed solver */
static void dbg_save_snapshot(SemanticSolver* solver)
{
    dbg_init_rows   = solver->rows;
    dbg_init_cols   = solver->cols;
    dbg_init_player = solver->player;

    int r, c, i;
    for (r = 0; r < solver->rows && r < 12; ++r)
        for (c = 0; c < solver->cols && c < 16; ++c)
            dbg_init_grid[r][c] = solver->grid[r][c];

    dbg_init_box_count = solver->box_count;
    for (i = 0; i < solver->box_count && i < 16; ++i) {
        dbg_init_boxes[i].id       = solver->boxes[i].id;
        dbg_init_boxes[i].pos      = solver->boxes[i].pos;
        dbg_init_boxes[i].active   = solver->boxes[i].active;
        dbg_init_boxes[i].show_id  = solver->boxes[i].show_id;
        dbg_init_boxes[i].verified = solver->boxes[i].verified;
        dbg_init_boxes[i].real_id  = solver->boxes[i].real_id;
    }

    dbg_init_target_count = solver->target_count;
    for (i = 0; i < solver->target_count && i < 16; ++i) {
        dbg_init_targets[i].id       = solver->targets[i].id;
        dbg_init_targets[i].pos      = solver->targets[i].pos;
        dbg_init_targets[i].show_id  = solver->targets[i].show_id;
        dbg_init_targets[i].verified = solver->targets[i].verified;
        dbg_init_targets[i].real_id  = solver->targets[i].real_id;
    }

    dbg_init_bomb_count = solver->bomb_count;
    for (i = 0; i < solver->bomb_count && i < 16; ++i) {
        dbg_init_bombs[i] = solver->bombs[i];
    }
}

static void dbg_release_frames(void)
{
    if (dbg_frames != RT_NULL) {
        solver_free(dbg_frames);
        dbg_frames = RT_NULL;
    }
    dbg_frame_count = 0;
    dbg_frame_capacity = 0;
    dbg_frame_idx = 0;
    dbg_frames_truncated = false;
}

static bool dbg_reserve_frames(int required)
{
    if (required <= dbg_frame_capacity) {
        return true;
    }

    int new_capacity = (dbg_frame_capacity > 0) ? dbg_frame_capacity : DBG_INITIAL_FRAME_CAPACITY;
    while (new_capacity < required && new_capacity < DBG_MAX_REPLAY_FRAMES) {
        new_capacity *= 2;
    }
    if (new_capacity > DBG_MAX_REPLAY_FRAMES) {
        new_capacity = DBG_MAX_REPLAY_FRAMES;
    }
    if (required > new_capacity) {
        return false;
    }

    SolverReplayFrame* new_frames =
        (SolverReplayFrame*)solver_malloc(sizeof(SolverReplayFrame) * new_capacity);
    if (new_frames == RT_NULL) {
        return false;
    }

    if (dbg_frames != RT_NULL && dbg_frame_count > 0) {
        memcpy(new_frames, dbg_frames, sizeof(SolverReplayFrame) * dbg_frame_count);
        solver_free(dbg_frames);
    }
    dbg_frames = new_frames;
    dbg_frame_capacity = new_capacity;
    return true;
}

static void dbg_capture_frame(const SolverReplayFrame* frame, void* user_ctx)
{
    (void)user_ctx;
    if (frame == RT_NULL) {
        return;
    }
    if (dbg_frame_count >= DBG_MAX_REPLAY_FRAMES) {
        dbg_frames_truncated = true;
        return;
    }
    if (!dbg_reserve_frames(dbg_frame_count + 1)) {
        dbg_frames_truncated = true;
        return;
    }
    dbg_frames[dbg_frame_count++] = *frame;
}

/* Reset mutable replay state to initial snapshot */
static void dbg_reset_to_init(void)
{
    memcpy(dbg_cur_grid, dbg_init_grid, sizeof(dbg_init_grid));
    dbg_cur_player = dbg_init_player;
    memcpy(dbg_cur_boxes, dbg_init_boxes, sizeof(dbg_init_boxes));
    dbg_cur_box_count = dbg_init_box_count;
    memcpy(dbg_cur_bombs, dbg_init_bombs, sizeof(dbg_init_bombs));
    dbg_cur_bomb_count = dbg_init_bomb_count;
    dbg_frame_idx = 0;
}

static char dbg_box_char(const DbgBoxSnap& box)
{
    if (box.verified && box.real_id != 0) {
        return box.real_id;
    }
    return box.show_id ? box.id : '$';
}

static char dbg_target_char(const DbgTargetSnap& target)
{
    if (target.verified && target.real_id != 0) {
        return target.real_id;
    }
    return target.show_id ? target.id : '.';
}

static void dbg_build_snapshot_frame(SolverReplayFrame* frame)
{
    if (frame == RT_NULL) {
        return;
    }

    SolverReplayFrame local = {};
    local.rows = (dbg_init_rows < SOLVER_REPLAY_MAX_ROWS) ? dbg_init_rows : SOLVER_REPLAY_MAX_ROWS;
    local.cols = (dbg_init_cols < SOLVER_REPLAY_MAX_COLS) ? dbg_init_cols : SOLVER_REPLAY_MAX_COLS;
    local.player = dbg_cur_player;

    int r, c, i;
    for (r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c) {
            local.grid[r][c] = ' ';
        }
    }
    for (r = 0; r < dbg_init_rows && r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (c = 0; c < dbg_init_cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
            local.grid[r][c] = dbg_cur_grid[r][c];
        }
    }

    local.box_count = dbg_cur_box_count;
    for (i = 0; i < dbg_cur_box_count && i < MAX_BOXES; ++i) {
        local.boxes[i] = dbg_cur_boxes[i];
    }

    local.target_count = dbg_init_target_count;
    for (i = 0; i < dbg_init_target_count && i < MAX_TARGETS; ++i) {
        local.targets[i] = dbg_init_targets[i];
    }

    local.bomb_count = dbg_cur_bomb_count;
    for (i = 0; i < dbg_cur_bomb_count && i < MAX_BOXES; ++i) {
        local.bombs[i] = dbg_cur_bombs[i];
    }

    *frame = local;
}

static const SolverReplayFrame* dbg_get_current_frame(SolverReplayFrame* scratch)
{
    if (dbg_solved && dbg_frame_count > 0 &&
        dbg_frame_idx >= 0 && dbg_frame_idx < dbg_frame_count) {
        return &dbg_frames[dbg_frame_idx];
    }

    dbg_build_snapshot_frame(scratch);
    return scratch;
}

/* Render the current grid to terminal (ANSI clear-screen) */
static void dbg_render_grid(void)
{
    int r, c, i;
    bool drawn;
    SolverReplayFrame scratch = {};
    const SolverReplayFrame* frame = dbg_get_current_frame(&scratch);
    int total_moves = (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0;
    int total_frames = (dbg_frame_count > 0) ? dbg_frame_count : 1;
    int frame_number = (dbg_solved && dbg_frame_count > 0) ? (dbg_frame_idx + 1) : 1;

    /* ANSI: clear screen + cursor home */
    rt_kprintf("\033[2J\033[1;1H");

    rt_kprintf("=== Solver Debug | Map: %s | Move: %d/%d | Frame: %d/%d ===\n",
               (dbg_loaded_map >= 0) ? map_table[dbg_loaded_map].name : "none",
               (dbg_solved && dbg_frame_count > 0) ? dbg_frame_idx : 0,
               total_moves,
               frame_number,
               total_frames);
    if (dbg_frames_truncated) {
        rt_kprintf("[SDBG] Replay frames truncated at %d captures.\n", DBG_MAX_REPLAY_FRAMES);
    }
    rt_kprintf("Player: g0=(%d,%d) g1=(%d,%d)\n",
               (int)frame->player.x, (int)frame->player.y,
               (int)frame->player.x + 1, (int)frame->player.y + 1);

    for (r = 0; r < frame->rows; ++r) {
        for (c = 0; c < frame->cols; ++c) {
            point p((int8_t)r, (int8_t)c);

            if (frame->player == p) {
                rt_kprintf("@");
                continue;
            }

            drawn = false;

            for (i = 0; i < frame->box_count && !drawn; ++i) {
                if (frame->boxes[i].active && frame->boxes[i].pos == p) {
                    rt_kprintf("%c", dbg_box_char(frame->boxes[i]));
                    drawn = true;
                }
            }

            for (i = 0; i < frame->bomb_count && !drawn; ++i) {
                if (frame->bombs[i] == p) {
                    rt_kprintf("*");
                    drawn = true;
                }
            }

            for (i = 0; i < frame->target_count && !drawn; ++i) {
                if (frame->targets[i].pos == p) {
                    /* 与 SemanticSolver::print_grid 的 completed_box 语义对齐：
                     * 若该格上存在已 inactive 的箱子（任务完成后被保留在原 target 位置），
                     * 则视为该目的地已被完成箱子覆盖，目的地不再绘制，回落为底色。
                     * 这样可消除 sdbg 回放中 "箱子消失但目的地仍显示" 的差异。 */
                    bool completed_box = false;
                    int k;
                    for (k = 0; k < frame->box_count; ++k) {
                        if (!frame->boxes[k].active && frame->boxes[k].pos == p) {
                            completed_box = true;
                            break;
                        }
                    }
                    if (!completed_box) {
                        rt_kprintf("%c", dbg_target_char(frame->targets[i]));
                        drawn = true;
                    }
                    break;
                }
            }

            if (!drawn) {
                rt_kprintf("%c", frame->grid[r][c]);
            }
        }
        rt_kprintf("\n");
    }
    rt_kprintf("---\n");
}

/* Helper: create a temporary solver, parse map, save snapshot, free solver */
static bool dbg_parse_and_snapshot(int map_idx)
{
    const char* map_str = map_table[map_idx].data;

    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (!mem) {
        rt_kprintf("[SDBG] ERROR: solver_malloc failed (%d bytes)\n",
                   (int)sizeof(SemanticSolver));
        return false;
    }

    SemanticSolver* solver = new (mem) SemanticSolver(map_str);
    solver->dry_run = true;
        solver->debug_stats = true;  /* sdbg 专用：打印 subtask 统计到串口 */

    dbg_save_snapshot(solver);

    solver->~SemanticSolver();
    solver_free(mem);
    return true;
}

/* ------------------------------------------------------------------ */
/*  Thread Entry: solve                                                */
/* ------------------------------------------------------------------ */
static void dbg_solve_thread_entry(void* param)
{
    (void)param;
    const char* map_str = map_table[dbg_loaded_map].data;

    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (!mem) {
        rt_kprintf("[SDBG] ERROR: solver_malloc failed\n");
        dbg_solving = false;
        return;
    }

    start_zone_handoff_debug_pause(1u);

    SemanticSolver* solver = new (mem) SemanticSolver(map_str);
    solver->dry_run = true;
        solver->debug_stats = true;  /* sdbg 专用：打印 subtask 统计到串口 */

    /* Save snapshot (in case user did not sdbg_load first) */
    dbg_save_snapshot(solver);

    dbg_release_frames();
    solver->set_replay_capture(dbg_capture_frame, RT_NULL);

    rt_kprintf("[SDBG] Solving map %d in dry_run mode ...\n", dbg_loaded_map);

#if !SDBG_MINIMAL_OUTPUT
    rt_kprintf("[SDBG] Reusing shared semantic observation planner in dry_run solve ...\n");
#endif
    solver->solve();

    solver->~SemanticSolver();
    solver_free(mem);
    start_zone_handoff_debug_pause(0u);

    dbg_solved  = true;
    dbg_solving = false;
    dbg_reset_to_init();

    rt_kprintf("[SDBG] Solve ended. Replay frames: %d, moves: %d\n",
               dbg_frame_count,
               (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0);
#if !SDBG_MINIMAL_OUTPUT
    if (dbg_frames_truncated) {
        rt_kprintf("[SDBG] WARNING: replay capture truncated at %d frames.\n",
                   DBG_MAX_REPLAY_FRAMES);
    }
    rt_kprintf("[SDBG] Use 'sdbg_step' to step, 'sdbg_auto' to auto-play\n");
#endif
}

/* ------------------------------------------------------------------ */
/*  Thread Entry: auto-play                                            */
/* ------------------------------------------------------------------ */
static void dbg_auto_thread_entry(void* param)
{
    int delay_ms = (int)(rt_uint32_t)param;
    if (delay_ms <= 0) delay_ms = 500;

    rt_kprintf("[SDBG] Auto-play started (interval %d ms)\n", delay_ms);

    while (dbg_auto_playing && dbg_frame_idx < (dbg_frame_count - 1)) {
        ++dbg_frame_idx;
        dbg_render_grid();
        rt_thread_mdelay(delay_ms);
    }

    if (dbg_frame_idx >= (dbg_frame_count - 1)) {
        rt_kprintf("[SDBG] Auto-play finished (reached end)\n");
    } else {
        rt_kprintf("[SDBG] Auto-play stopped\n");
    }

    dbg_auto_playing = false;
    dbg_auto_thread  = RT_NULL;
}

/* ------------------------------------------------------------------ */
/*  MSH Command Implementations                                        */
/* ------------------------------------------------------------------ */

int sdbg_list(int argc, char** argv)
{
    (void)argc; (void)argv;
    int i;
    rt_kprintf("[SDBG] Available maps:\n");
    for (i = 0; i < MAP_COUNT; ++i) {
        int mode = detect_map_mode(map_table[i].data);
        rt_kprintf("  [%d] %s  (%s)\n", i, map_table[i].name,
                   mode ? "Semantic" : "Classic");
    }
    return 0;
}

int sdbg_load(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: sdbg_load <0-%d>\n", MAP_COUNT - 1);
        return -1;
    }

    int idx = 0;
    const char* s = argv[1];
    while (*s >= '0' && *s <= '9') {
        idx = idx * 10 + (*s - '0');
        ++s;
    }

    if (idx < 0 || idx >= MAP_COUNT) {
        rt_kprintf("[SDBG] Invalid index %d (range 0-%d)\n", idx, MAP_COUNT - 1);
        return -1;
    }

    /* Stop any ongoing auto-play */
    dbg_auto_playing = false;

    /* Reset previous session */
    dbg_solved   = false;
    dbg_solving  = false;
    dbg_release_frames();

    rt_kprintf("[SDBG] Loading map %d: %s ...\n", idx, map_table[idx].name);

    /* --- Step 1: detect mode from raw map string --- */
    const char* raw_map = map_table[idx].data;
    int detected_mode = detect_map_mode(raw_map);

    /* --- Step 2: set g_game_mode via semantic_set_mode --- */
    {
        char mode_arg[4];
        mode_arg[0] = (char)('0' + detected_mode);
        mode_arg[1] = '\0';
        char* fake_argv[2] = { (char*)"semantic_set_mode", mode_arg };
        semantic_set_mode(2, fake_argv);
    }

    /* --- Step 3: parse map and save initial snapshot --- */
    if (!dbg_parse_and_snapshot(idx)) {
        return -1;
    }

    dbg_loaded_map = idx;
    dbg_reset_to_init();

    /* --- Step 4: print raw map text verbatim --- */
#if !SDBG_MINIMAL_OUTPUT
    rt_kprintf("--- Raw Map ---\n");
    rt_kprintf("%s", raw_map);
    rt_kprintf("--- End Raw Map ---\n");
#endif

    /* --- Step 5: render interactive grid --- */
    dbg_render_grid();

    rt_kprintf("[SDBG] Map %s loaded, auto-detected mode: %s\n",
               map_table[idx].name, detected_mode ? "Semantic" : "Classic");
#if !SDBG_MINIMAL_OUTPUT
    rt_kprintf("[SDBG] Use 'sdbg_solve' to compute path.\n");
#endif
    return 0;
}

int sdbg_solve(int argc, char** argv)
{
    (void)argc; (void)argv;
    if (dbg_loaded_map < 0) {
        rt_kprintf("[SDBG] No map loaded. Use 'sdbg_load <N>' first.\n");
        return -1;
    }
    if (dbg_solving) {
        rt_kprintf("[SDBG] Solve already in progress.\n");
        return -1;
    }

    dbg_solved   = false;
    dbg_solving  = true;
    dbg_release_frames();

    rt_thread_t tid = rt_thread_create("sdbg",
                                       dbg_solve_thread_entry,
                                       RT_NULL,
                                       65536,   /* 64 KB stack */
                                       20,      /* priority */
                                       10);     /* tick */
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_kprintf("[SDBG] ERROR: failed to create solve thread\n");
        dbg_solving = false;
        return -1;
    }
    return 0;
}

int sdbg_step(int argc, char** argv)
{
    (void)argc; (void)argv;
    if (dbg_loaded_map < 0) {
        rt_kprintf("[SDBG] No map loaded.\n");
        return -1;
    }
    if (!dbg_solved) {
        rt_kprintf("[SDBG] Not solved yet. Run 'sdbg_solve' first.\n");
        return -1;
    }
    if (dbg_frame_count <= 0) {
        rt_kprintf("[SDBG] No replay frames captured.\n");
        return -1;
    }
    if (dbg_frame_idx >= dbg_frame_count - 1) {
        rt_kprintf("[SDBG] Already at final replay frame (%d/%d).\n",
                   dbg_frame_idx, dbg_frame_count - 1);
        return -1;
    }

    ++dbg_frame_idx;
    dbg_render_grid();
    return 0;
}

int sdbg_back(int argc, char** argv)
{
    (void)argc; (void)argv;
    if (dbg_loaded_map < 0) {
        rt_kprintf("[SDBG] No map loaded.\n");
        return -1;
    }
    if (!dbg_solved) {
        rt_kprintf("[SDBG] Not solved yet.\n");
        return -1;
    }
    if (dbg_frame_idx <= 0) {
        rt_kprintf("[SDBG] Already at initial state.\n");
        return -1;
    }

    --dbg_frame_idx;
    dbg_render_grid();
    return 0;
}

int sdbg_auto(int argc, char** argv)
{
    if (dbg_loaded_map < 0) {
        rt_kprintf("[SDBG] No map loaded.\n");
        return -1;
    }
    if (!dbg_solved) {
        rt_kprintf("[SDBG] Not solved yet. Run 'sdbg_solve' first.\n");
        return -1;
    }
    if (dbg_auto_playing) {
        rt_kprintf("[SDBG] Auto-play already running. Use 'sdbg_stop' first.\n");
        return -1;
    }

    /* Parse optional interval (ms) */
    int delay_ms = 500;
    if (argc >= 2) {
        const char* s = argv[1];
        int val = 0;
        while (*s >= '0' && *s <= '9') {
            val = val * 10 + (*s - '0');
            ++s;
        }
        if (val > 0) delay_ms = val;
    }

    /* Reset to beginning if already at end */
    if (dbg_frame_count <= 0) {
        rt_kprintf("[SDBG] No replay frames captured.\n");
        return -1;
    }

    if (dbg_frame_idx >= dbg_frame_count - 1) {
        dbg_frame_idx = 0;
    }

    dbg_auto_playing = true;

    rt_thread_t tid = rt_thread_create("sdbg_a",
                                       dbg_auto_thread_entry,
                                       (void*)(rt_uint32_t)delay_ms,
                                       4096,    /* 4 KB stack */
                                       21,      /* slightly lower priority */
                                       10);
    if (tid != RT_NULL) {
        dbg_auto_thread = tid;
        rt_thread_startup(tid);
    } else {
        rt_kprintf("[SDBG] ERROR: failed to create auto-play thread\n");
        dbg_auto_playing = false;
        return -1;
    }
    return 0;
}

int sdbg_stop(int argc, char** argv)
{
    (void)argc; (void)argv;
    if (!dbg_auto_playing) {
        rt_kprintf("[SDBG] Auto-play is not running.\n");
        return -1;
    }
    dbg_auto_playing = false;
    rt_kprintf("[SDBG] Stopping auto-play ...\n");
    return 0;
}

int sdbg_reset(int argc, char** argv)
{
    (void)argc; (void)argv;
    if (dbg_loaded_map < 0) {
        rt_kprintf("[SDBG] No map loaded.\n");
        return -1;
    }

    /* Stop auto-play if running */
    dbg_auto_playing = false;

    dbg_reset_to_init();
    dbg_render_grid();
    rt_kprintf("[SDBG] Reset to initial state.\n");
    return 0;
}

int sdbg_info(int argc, char** argv)
{
    (void)argc; (void)argv;
    int i;
    SolverReplayFrame scratch = {};
    const SolverReplayFrame* frame = dbg_get_current_frame(&scratch);
    int total_moves = (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0;

    rt_kprintf("====== Solver Debug Info ======\n");

    if (dbg_loaded_map < 0) {
        rt_kprintf("  No map loaded.\n");
        rt_kprintf("===============================\n");
        return 0;
    }

    rt_kprintf("  Map     : %d - %s\n", dbg_loaded_map, map_table[dbg_loaded_map].name);
    rt_kprintf("  Size    : %d x %d\n", dbg_init_rows, dbg_init_cols);
    rt_kprintf("  Solved  : %s\n", dbg_solved ? "YES" : "NO");
    if (dbg_solving) {
        rt_kprintf("  (Solve in progress ...)\n");
    }
    rt_kprintf("  Frames  : %d\n", dbg_frame_count);
    rt_kprintf("  Move    : %d / %d\n",
               (dbg_solved && dbg_frame_count > 0) ? dbg_frame_idx : 0,
               total_moves);
    rt_kprintf("  Player  : g0=(%d,%d) g1=(%d,%d)\n",
               (int)frame->player.x, (int)frame->player.y,
               (int)frame->player.x + 1, (int)frame->player.y + 1);

    if (frame->player_moves > 0 || frame->push_count > 0) {
        rt_kprintf("  --- Last Plan Metrics ---\n");
        rt_kprintf("  Player path : %d moves, %d turns\n",
                   (int)frame->player_moves, (int)frame->player_turns);
        rt_kprintf("  Box pushes  : %d pushes, %d dir-changes\n",
                   (int)frame->push_count, (int)frame->push_dir_changes);
    }
    if (dbg_frames_truncated) {
        rt_kprintf("  Replay  : TRUNCATED at %d frames\n", DBG_MAX_REPLAY_FRAMES);
    }

    rt_kprintf("  Boxes   : %d\n", frame->box_count);
    for (i = 0; i < frame->box_count; ++i) {
        rt_kprintf("    [%c] (%d,%d) %s\n",
                   frame->boxes[i].id,
                   (int)frame->boxes[i].pos.x,
                   (int)frame->boxes[i].pos.y,
                   frame->boxes[i].active ? "active" : "INACTIVE");
    }

    rt_kprintf("  Targets : %d\n", frame->target_count);
    for (i = 0; i < frame->target_count; ++i) {
        rt_kprintf("    [%c] (%d,%d)\n",
                   dbg_target_char(frame->targets[i]),
                   (int)frame->targets[i].pos.x,
                   (int)frame->targets[i].pos.y);
    }

    rt_kprintf("  Bombs   : %d\n", frame->bomb_count);
    for (i = 0; i < frame->bomb_count; ++i) {
        rt_kprintf("    (%d,%d)\n",
                   (int)frame->bombs[i].x,
                   (int)frame->bombs[i].y);
    }

    rt_kprintf("  Auto-play: %s\n", dbg_auto_playing ? "RUNNING" : "stopped");

    // ----- Algorithm Metrics (基于 replay frames 后处理, 求解链路 0 开销) -----
    // 设计: 不在 solve() 中插桩, 而在 sdbg_info 调用时遍历已捕获的 dbg_frames
    //       做 frame-diff 反推路径指标. 真实物理事件 (player 走/箱推/炸墙) 都已
    //       存在 frames 里. estimated_ms 用经验权重做比赛时间估算, 标定后可调.
    if (dbg_solved && dbg_frame_count >= 2) {
        uint32_t moves = 0;          // 玩家走过的格子数
        uint32_t pushes = 0;          // 推箱次数 (任一 box.pos 变化的帧)
        uint32_t turns_total = 0;     // 玩家方向改变次数 (含 90° 和 180°)
        uint32_t bombs = 0;           // 实际触发的爆炸数 (grid '#' 消失的帧)
        int prev_dx = 0, prev_dy = 0;

        for (int fi = 1; fi < dbg_frame_count; ++fi) {
            const SolverReplayFrame& a = dbg_frames[fi - 1];
            const SolverReplayFrame& b = dbg_frames[fi];

            // 玩家位移 (曼哈顿)
            int dx = b.player.x - a.player.x;
            int dy = b.player.y - a.player.y;
            int dist = (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
            moves += dist;

            // 方向变化 (only count if moved this frame)
            if (dx != 0 || dy != 0) {
                if ((prev_dx != 0 || prev_dy != 0) &&
                    (prev_dx != dx || prev_dy != dy)) {
                    ++turns_total;
                }
                prev_dx = dx; prev_dy = dy;
            }

            // 推箱: 任一 active box 的位置变化
            for (int k = 0; k < a.box_count && k < b.box_count; ++k) {
                if (a.boxes[k].active && b.boxes[k].active &&
                    (a.boxes[k].pos.x != b.boxes[k].pos.x ||
                     a.boxes[k].pos.y != b.boxes[k].pos.y)) {
                    ++pushes;
                    break;  // 一帧最多一次推 (sokoban 物理)
                }
            }

            // 炸墙: grid 中 '#' 变非 '#' 的帧
            bool wall_removed = false;
            for (int r = 0; r < a.rows && r < SOLVER_REPLAY_MAX_ROWS && !wall_removed; ++r) {
                for (int c = 0; c < a.cols && c < SOLVER_REPLAY_MAX_COLS; ++c) {
                    if (a.grid[r][c] == '#' && b.grid[r][c] != '#') {
                        wall_removed = true;
                        break;
                    }
                }
            }
            if (wall_removed) ++bombs;
        }

        // 加权比赛时间估算 (经验权重, 后续标定调整)
        // 权重含义: move=直线走一格, turn=方向改变一次, push=推一格, bomb=炸一次
        static const uint32_t W_MOVE = 300;
        static const uint32_t W_TURN = 600;
        static const uint32_t W_PUSH = 400;
        static const uint32_t W_BOMB = 1500;
        uint32_t est_ms = moves * W_MOVE + turns_total * W_TURN +
                          pushes * W_PUSH + bombs * W_BOMB;

        rt_kprintf("  --- Path Quality ---\n");
        rt_kprintf("  Moves: %u  Pushes: %u  Turns: %u  Bombs: %u\n",
                   (unsigned)moves, (unsigned)pushes,
                   (unsigned)turns_total, (unsigned)bombs);
        rt_kprintf("  Est. race time: %u ms (%u.%03us)  [w: move=%u turn=%u push=%u bomb=%u]\n",
                   (unsigned)est_ms,
                   (unsigned)(est_ms / 1000u), (unsigned)(est_ms % 1000u),
                   (unsigned)W_MOVE, (unsigned)W_TURN,
                   (unsigned)W_PUSH, (unsigned)W_BOMB);
    }

    rt_kprintf("===============================\n");
    return 0;
}

/* ------------------------------------------------------------------ */
/*  v30 Algorithm sdbg Commands (V30_ENABLED=1 时生效)               */
/* ------------------------------------------------------------------ */
#if V30_ENABLED

/* helper: 按 name 找 map_table idx (name 支持 map_1 / map_2 / ... map_16)
 * sdbg-maps-array: name 来自 sdbg_maps[].name, 无尾空格, 直接整串 strcmp。
 * v30-sdbg-num-alias: 纯数字 alias "0".."MAP_COUNT-1" (跟 sdbg_load 0-15 一致)
 *   - 全数字串 -> 逐位累加成 idx, 范围越界返 -1 (支持两位数 10-15)
 *   - 含非数字字符走字符串路径
 */
static int sdbg_v30_find_map(const char* name)
{
    if (name == RT_NULL || name[0] == '\0') return -1;
    // v30-sdbg-num-alias: 全数字 alias (0..MAP_COUNT-1), 跟 sdbg_load 一致
    {
        const char* s = name;
        int idx = 0;
        while (*s >= '0' && *s <= '9') { idx = idx * 10 + (*s - '0'); ++s; }
        if (*s == '\0') {  // 整串都是数字
            if (idx >= 0 && idx < MAP_COUNT) return idx;
            return -1;
        }
    }
    for (int i = 0; i < MAP_COUNT; ++i) {
        if (strcmp(name, map_table[i].name) == 0) return i;
    }
    return -1;
}

/* sdbg_v30_test <map_name>  用 v30 算法跑指定地图, 输出 plan */
int sdbg_v30_test(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: sdbg_v30_test <map_name|0-15>\n");
        rt_kprintf("  map_name: map_1 / map_2 / ... / map_16  (alias 0-15)\n");
        return -1;
    }
    int idx = sdbg_v30_find_map(argv[1]);
    if (idx < 0) {
        rt_kprintf("[V30] unknown map: '%s'\n", argv[1]);
        rt_kprintf("[V30] valid: map_1 / map_2 / ... / map_16, or 0-15\n");
        return -1;
    }
    const char* raw_map = map_table[idx].data;
    rt_kprintf("[V30] running on map %d: %s\n", idx, map_table[idx].name);

    // v30-sdbg-static-fix: 局部 plan (~12-15K) + log_buf[4096] (4K) 改 static, 省 ~16-19K tshell 栈
    // sdbg MSH 串行, 无多线程竞争; 入口 memset 清 0 避免上次残留
    // tshell 48K 装 4 层 v30 递归 50-56K 紧 2-8K (map_box 跑通率 80%)
    // 5 决赛 7 步 84-98K vs 48K 紧 36-50K, 真爆备选: 升 FINSH 64K + V30_MAX_DEAD_STATES 64
    static V30FullPlan plan;
    static char log_buf[V30_MAX_LOG_LEN];
    memset(&plan, 0, sizeof(plan));
    log_buf[0] = '\0';
    int ret = v30_run_on_map(raw_map, &plan, log_buf);
    if (ret < 0) {
        rt_kprintf("[V30] v30_run_on_map failed: %d\n", ret);
        rt_kprintf("%s\n", log_buf);
        return -1;
    }
    rt_kprintf("%s\n", log_buf);
    if (plan.ok) {
        rt_kprintf("[V30] plan ok: %d push steps, %d bombs (V30_GBASE=%d, V30_BOMB_TABLE=%d, V30_BRIDGE_BOMB=%d, V30_SEARCH=%d)\n",
                   plan.push_step_count, plan.bomb_count,
                   V30_GBASE_ENABLED, V30_BOMB_TABLE_ENABLED,
                   V30_BRIDGE_BOMB_ENABLED, V30_SEARCH_ENABLED);
    } else {
        rt_kprintf("[V30] plan failed (V30_SEARCH 完整 searchStatePlan 启用 v30.1, 1:1 ahead.cpp L888-985, fallback multi_box 也失败)\n");
    }
    return 0;
}

/* sdbg_v30_graph <map_name>  用 v30 build_graph, dump G_base */
int sdbg_v30_graph(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: sdbg_v30_graph <map_name|0-15>\n");
        rt_kprintf("  alias: map_1 / map_2 / ... / map_16  (0-15)\n");
        return -1;
    }
    int idx = sdbg_v30_find_map(argv[1]);
    if (idx < 0) {
        rt_kprintf("[V30] unknown map: '%s'\n", argv[1]);
        return -1;
    }
    /* parse + build_graph + dump */
    V30Problem p;
    int ret = v30_parse_problem(map_table[idx].data, &p);
    if (ret < 0) {
        rt_kprintf("[V30] v30_parse_problem failed: %d\n", ret);
        return -1;
    }
    /* build graph using v30 graph structure */
    /* v30-graph-heap-fix: V30Graph(~100KB) 改 SDRAM 堆分配, 避免撑爆 FINSH 48KB 栈 */
    V30Graph* g_buf = (V30Graph*)solver_malloc(sizeof(V30Graph));
    if (g_buf == RT_NULL) {
        rt_kprintf("[V30] solver_malloc V30Graph failed\n");
        return -1;
    }
    V30Graph& g = *g_buf;
    memset(&g, 0, sizeof(g));
    for (int r = 0; r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < V30_MAX_COLS; ++c) {
            g.grid[r][c] = p.walls[r][c];
        }
    }
    g.rows = V30_MAX_ROWS;
    g.cols = V30_MAX_COLS;
    v30_build_graph(&g);
    char log_buf[V30_MAX_LOG_LEN];
    v30_dump_graph(&g, log_buf);
    rt_kprintf("%s\n", log_buf);
    solver_free(g_buf);
    return 0;
}

/* sdbg_v30_bomtable <map_name>  用 v30 build_bomb_table, dump */
int sdbg_v30_bomtable(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: sdbg_v30_bomtable <map_name|0-15>\n");
        rt_kprintf("  alias: map_1 / map_2 / ... / map_16  (0-15)\n");
        return -1;
    }
    int idx = sdbg_v30_find_map(argv[1]);
    if (idx < 0) {
        rt_kprintf("[V30] unknown map: '%s'\n", argv[1]);
        return -1;
    }
    V30Problem p;
    int ret = v30_parse_problem(map_table[idx].data, &p);
    if (ret < 0) {
        rt_kprintf("[V30] v30_parse_problem failed: %d\n", ret);
        return -1;
    }
    /* v30-graph-heap-fix: V30BombTable(~130KB, 含 deltas[100]×new_edges[128][2])
       改 SDRAM 堆分配, 避免撑爆 FINSH 48KB 栈 */
    V30BombTable* table_buf = (V30BombTable*)solver_malloc(sizeof(V30BombTable));
    if (table_buf == RT_NULL) {
        rt_kprintf("[V30] solver_malloc V30BombTable failed\n");
        return -1;
    }
    V30BombTable& table = *table_buf;
    v30_build_bomb_table(&table, p.walls, V30_MAX_ROWS, V30_MAX_COLS);
    char log_buf[V30_MAX_LOG_LEN];
    v30_dump_bomb_table(&table, log_buf);
    rt_kprintf("%s\n", log_buf);
    solver_free(table_buf);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  sdbg_v30_solve: 把 v30 plan 展开成 replay frames, 复用 step/back/auto  */
/* ------------------------------------------------------------------ */
/* v30-replay: 与 v23 sdbg 对齐 —— sdbg_v30_solve 跑完后, 用现有
 * sdbg_step / sdbg_back / sdbg_auto / sdbg_reset / sdbg_info 单步对比。
 * 粒度: 每个 plan 动作 1 帧 (推 1 箱到目标 / 炸 1 次), 比 v23 逐格推粗,
 *       足够对比箱序 / 炸弹顺序。player 不被 v30 规划 (仅显示起点 @)。 */
/* v30-reach-diag: Kuhn 增广 (box i - goal j 当 dmat[i][j]>=0), 算最大二分匹配 */
static bool v30_diag_augment(int i, int n,
                             const int dmat[V30_MAX_BOXES][V30_MAX_BOXES],
                             int* match_goal, bool* used)
{
    for (int j = 0; j < n; ++j) {
        if (dmat[i][j] >= 0 && !used[j]) {
            used[j] = true;
            if (match_goal[j] < 0 ||
                v30_diag_augment(match_goal[j], n, dmat, match_goal, used)) {
                match_goal[j] = i;
                return true;
            }
        }
    }
    return false;
}

static void v30_fill_replay_frame(SolverReplayFrame* f,
                                  const char walls[V30_MAX_ROWS][V30_MAX_COLS],
                                  int rows, int cols, point player,
                                  const point* box_pos, const bool* box_active, int box_n,
                                  const point* goals, int goal_n,
                                  const point* bomb_pos, const bool* bomb_active, int bomb_n)
{
    SolverReplayFrame local = {};
    local.rows = (rows < SOLVER_REPLAY_MAX_ROWS) ? rows : SOLVER_REPLAY_MAX_ROWS;
    local.cols = (cols < SOLVER_REPLAY_MAX_COLS) ? cols : SOLVER_REPLAY_MAX_COLS;
    local.player = player;
    for (int r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r)
        for (int c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c)
            local.grid[r][c] = (char)' ';
    for (int r = 0; r < local.rows; ++r)
        for (int c = 0; c < local.cols; ++c)
            local.grid[r][c] = (walls[r][c] == '#') ? '#' : '-';
    int bc = 0;
    for (int i = 0; i < box_n && bc < MAX_BOXES; ++i) {
        local.boxes[bc].id = (char)('A' + i);
        local.boxes[bc].pos = box_pos[i];
        local.boxes[bc].active = box_active[i];
        local.boxes[bc].show_id = true;
        local.boxes[bc].verified = false;
        local.boxes[bc].real_id = 0;
        ++bc;
    }
    local.box_count = bc;
    int tc = 0;
    for (int i = 0; i < goal_n && tc < MAX_TARGETS; ++i) {
        local.targets[tc].id = (char)('0' + i);
        local.targets[tc].pos = goals[i];
        local.targets[tc].show_id = true;
        local.targets[tc].verified = false;
        local.targets[tc].real_id = 0;
        ++tc;
    }
    local.target_count = tc;
    int mc = 0;
    for (int i = 0; i < bomb_n && mc < MAX_BOXES; ++i) {
        if (bomb_active[i]) local.bombs[mc++] = bomb_pos[i];
    }
    local.bomb_count = mc;
    *f = local;
}

/* ------------------------------------------------------------------ */
/*  v30-replay-anim: 把 v30 plan 的"瞬移"动作细化成逐格动画帧          */
/*  与原 sdbg 链路对齐: @ 走位 + 逐格推箱 + 炸弹推墙清墙               */
/* ------------------------------------------------------------------ */
/* 4 邻方向 (上/下/左/右), 与 row=x col=y 对应 */
static const int8_t V30_DR[4] = { -1, 1, 0, 0 };
static const int8_t V30_DC[4] = {  0, 0, -1, 1 };

/* 某格是否被墙/活动箱/活动炸弹占据 (excl_box/excl_bomb = 正在移动的对象, 不算自身) */
static bool v30_dyn_blocked(int r, int c,
                            const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                            const point* box_pos, const bool* box_active, int box_n, int excl_box,
                            const point* bomb_pos, const bool* bomb_active, int bomb_n, int excl_bomb)
{
    if (r < 0 || r >= rows || c < 0 || c >= cols) return true;
    if (walls[r][c] == '#') return true;
    for (int i = 0; i < box_n; ++i)
        if (i != excl_box && box_active[i] && (int)box_pos[i].x == r && (int)box_pos[i].y == c) return true;
    for (int i = 0; i < bomb_n; ++i)
        if (i != excl_bomb && bomb_active[i] && (int)bomb_pos[i].x == r && (int)bomb_pos[i].y == c) return true;
    return false;
}

/* 玩家自由行走 BFS: src -> dst, 只走空格 (避开墙/箱/炸弹)。
 * 填 out_path (不含 src, 含 dst), 返回格数; src==dst 返 0; 不可达返 -1。*/
static int v30_bfs_player_path(const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                               point src, point dst,
                               const point* box_pos, const bool* box_active, int box_n,
                               const point* bomb_pos, const bool* bomb_active, int bomb_n,
                               point* out_path, int max_out)
{
    if (src == dst) return 0;
    static int16_t parent[V30_MAX_GRID_CELLS];
    static int16_t queue[V30_MAX_GRID_CELLS];
    for (int i = 0; i < V30_MAX_GRID_CELLS; ++i) parent[i] = -2;
    int head = 0, tail = 0;
    int sidx = (int)src.x * V30_MAX_COLS + (int)src.y;
    int didx = (int)dst.x * V30_MAX_COLS + (int)dst.y;
    parent[sidx] = -1;
    queue[tail++] = (int16_t)sidx;
    bool found = false;
    while (head < tail) {
        int cur = queue[head++];
        if (cur == didx) { found = true; break; }
        int r = cur / V30_MAX_COLS, c = cur % V30_MAX_COLS;
        for (int k = 0; k < 4; ++k) {
            int nr = r + V30_DR[k], nc = c + V30_DC[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int nidx = nr * V30_MAX_COLS + nc;
            if (parent[nidx] != -2) continue;
            if (v30_dyn_blocked(nr, nc, walls, rows, cols,
                                box_pos, box_active, box_n, -1,
                                bomb_pos, bomb_active, bomb_n, -1)) continue;
            parent[nidx] = (int16_t)cur;
            queue[tail++] = (int16_t)nidx;
        }
    }
    if (!found) return -1;
    static int cells[V30_MAX_GRID_CELLS];
    int len = 0, cur = didx;
    while (cur != sidx) { cells[len++] = cur; cur = parent[cur]; }
    int n = 0;
    for (int i = len - 1; i >= 0 && n < max_out; --i)
        out_path[n++] = point((int8_t)(cells[i] / V30_MAX_COLS), (int8_t)(cells[i] % V30_MAX_COLS));
    return n;
}

/* 推箱/推炸弹 BFS (简化 Sokoban): 物体 S -> G, 每步要求目标格空 + 物体身后格空
 * (玩家须站身后才能推)。填 out_cells (不含 S, 含 G), 返回格数; 不可达返 -1。*/
static int v30_bfs_push_path(const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                             point S, point G,
                             const point* box_pos, const bool* box_active, int box_n, int excl_box,
                             const point* bomb_pos, const bool* bomb_active, int bomb_n, int excl_bomb,
                             point* out_cells, int max_out)
{
    if (S == G) return 0;
    static int16_t parent[V30_MAX_GRID_CELLS];
    static int16_t queue[V30_MAX_GRID_CELLS];
    for (int i = 0; i < V30_MAX_GRID_CELLS; ++i) parent[i] = -2;
    int head = 0, tail = 0;
    int sidx = (int)S.x * V30_MAX_COLS + (int)S.y;
    int didx = (int)G.x * V30_MAX_COLS + (int)G.y;
    parent[sidx] = -1;
    queue[tail++] = (int16_t)sidx;
    bool found = false;
    while (head < tail) {
        int cur = queue[head++];
        if (cur == didx) { found = true; break; }
        int r = cur / V30_MAX_COLS, c = cur % V30_MAX_COLS;
        for (int k = 0; k < 4; ++k) {
            int dr = V30_DR[k], dc = V30_DC[k];
            int nr = r + dr, nc = c + dc;   /* 物体落点 */
            int br = r - dr, bc = c - dc;   /* 玩家身后位 */
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int nidx = nr * V30_MAX_COLS + nc;
            if (parent[nidx] != -2) continue;
            if (v30_dyn_blocked(nr, nc, walls, rows, cols,
                                box_pos, box_active, box_n, excl_box,
                                bomb_pos, bomb_active, bomb_n, excl_bomb)) continue;
            if (v30_dyn_blocked(br, bc, walls, rows, cols,
                                box_pos, box_active, box_n, excl_box,
                                bomb_pos, bomb_active, bomb_n, excl_bomb)) continue;
            parent[nidx] = (int16_t)cur;
            queue[tail++] = (int16_t)nidx;
        }
    }
    if (!found) return -1;
    static int cells[V30_MAX_GRID_CELLS];
    int len = 0, cur = didx;
    while (cur != sidx) { cells[len++] = cur; cur = parent[cur]; }
    int n = 0;
    for (int i = len - 1; i >= 0 && n < max_out; --i)
        out_cells[n++] = point((int8_t)(cells[i] / V30_MAX_COLS), (int8_t)(cells[i] % V30_MAX_COLS));
    return n;
}

/* sdbg_v30_solve <map>  跑 v30 + 展开 replay, 之后用 sdbg_step/auto/back 调试 */
int sdbg_v30_solve(int argc, char** argv)
{
    if (argc < 2) {
        rt_kprintf("Usage: sdbg_v30_solve <map_name|0-15>\n");
        rt_kprintf("  之后用 sdbg_step / sdbg_back / sdbg_auto / sdbg_reset / sdbg_info 调试\n");
        return -1;
    }
    int idx = sdbg_v30_find_map(argv[1]);
    if (idx < 0) {
        rt_kprintf("[V30] unknown map: '%s'\n", argv[1]);
        return -1;
    }
    const char* raw_map = map_table[idx].data;
    rt_kprintf("[V30] solving map %d: %s\n", idx, map_table[idx].name);

    static V30Problem p;
    int ret = v30_parse_problem(raw_map, &p);
    if (ret < 0) {
        rt_kprintf("[V30] v30_parse_problem failed: %d\n", ret);
        return -1;
    }

    /* 扫描原始地图文本找 player @ + 计算 rows/cols (V30Problem 不存 player/rows/cols) */
    point player((int8_t)-1, (int8_t)-1);
    int rows = 0, cols = 0;
    {
        int r = 0, c = 0, maxc = 0;
        for (const char* s = raw_map; *s; ++s) {
            if (*s == '\n') { if (c > maxc) maxc = c; ++r; c = 0; }
            else if (*s == '\r') { /* skip CR */ }
            else { if (*s == '@') player = point((int8_t)r, (int8_t)c); ++c; }
        }
        if (c > 0) { if (c > maxc) maxc = c; ++r; }
        rows = r; cols = maxc;
        if (rows > V30_MAX_ROWS) rows = V30_MAX_ROWS;
        if (cols > V30_MAX_COLS) cols = V30_MAX_COLS;
    }

    static V30FullPlan plan;
    plan = v30_solve_with_bombs(&p);

    /* v30-reach-diag: 坐实"下标配对"假设。对每个 box i, 算它在初始图(其它箱当障碍,
     * 不炸墙)能否到达每个 goal j; 临时把 goals[i] 换成 goals[j] 复用 v30_solve_step。
     * 对角线 i->i 是 v30 实际用的下标配对。若某行对角 -1 但他列可达 => 失败由下标配对致。*/
    {
        int all_bombs[V30_MAX_BOMBS];
        for (int b = 0; b < p.bomb_count && b < V30_MAX_BOMBS; ++b) all_bombs[b] = b;
        int dmat[V30_MAX_BOXES][V30_MAX_BOXES];
        for (int i = 0; i < p.box_count && i < V30_MAX_BOXES; ++i)
            for (int j = 0; j < p.box_count && j < V30_MAX_BOXES; ++j) {
                V30Problem pc = p;
                pc.goals[i] = p.goals[j];
                V30StepPlan st = v30_solve_step(&pc, 0, i, all_bombs, p.bomb_count);
                dmat[i][j] = st.dist;
            }
        rt_kprintf("[V30 REACH] box->goal 距离 (初始图, 其它箱=障碍, 不炸墙; -1=不可达)\n");
        rt_kprintf("       ");
        for (int j = 0; j < p.box_count; ++j) rt_kprintf("  g%d ", j);
        rt_kprintf("\n");
        for (int i = 0; i < p.box_count; ++i) {
            rt_kprintf("   %c: ", (char)('A' + i));
            for (int j = 0; j < p.box_count; ++j) {
                if (dmat[i][j] < 0) rt_kprintf("  -1 ");
                else                rt_kprintf(" %3d ", dmat[i][j]);
            }
            rt_kprintf("\n");
        }
        /* 最大二分匹配: 若 < box_count 则无完整无炸墙分配 -> 必须炸墙 */
        int match_goal[V30_MAX_BOXES];
        for (int j = 0; j < p.box_count; ++j) match_goal[j] = -1;
        int matched = 0;
        for (int i = 0; i < p.box_count; ++i) {
            bool used[V30_MAX_BOXES];
            for (int j = 0; j < p.box_count; ++j) used[j] = false;
            if (v30_diag_augment(i, p.box_count, dmat, match_goal, used)) ++matched;
        }
        bool diag_perfect = true;
        for (int i = 0; i < p.box_count; ++i) if (dmat[i][i] < 0) diag_perfect = false;
        rt_kprintf("[V30 REACH] diag i->i: ");
        for (int i = 0; i < p.box_count; ++i)
            rt_kprintf("%c->%d=%s ", (char)('A' + i), i, (dmat[i][i] < 0) ? "X" : "ok");
        rt_kprintf("\n");
        rt_kprintf("[V30 REACH] 无炸墙最大匹配=%d/%d\n", matched, p.box_count);
        if (matched < p.box_count)
            rt_kprintf("[V30 REACH] => 无完整分配, 必须炸墙 (#2)\n");
        else if (!diag_perfect)
            rt_kprintf("[V30 REACH] => 有完整分配但非下标配对 (#1)\n");
        else
            rt_kprintf("[V30 REACH] => 下标配对即完整可达, 查搜索 (#3)\n");
    }
    /* v30-bomb-diag: 根态每颗炸弹能推到的墙 (pushable_walls), 探"炸弹桥接"能力。
     * movement_grid = 全部箱 + 其它炸弹 当墙 (跟搜索根态一致)。仅根态: 有些墙要先
     * 炸开别的才可达, 此处看不到; 但能判断 v30 是否连根态该炸的墙都够不着。坐标 0-based。*/
    rt_kprintf("[V30 BOMB] boxes=%d bombs=%d\n", p.box_count, p.bomb_count);
    for (int bi = 0; bi < p.bomb_count; ++bi) {
        int all_boxes[V30_MAX_BOXES];
        for (int k = 0; k < p.box_count; ++k) all_boxes[k] = k;
        int other_bombs[V30_MAX_BOMBS];
        int oc = 0;
        for (int k = 0; k < p.bomb_count; ++k) if (k != bi) other_bombs[oc++] = k;
        char mg[V30_MAX_ROWS][V30_MAX_COLS];
        v30_with_dynamic_obstacles(&p, all_boxes, p.box_count, other_bombs, oc, mg);
        point pw[V30_MAX_WALLS];
        int nw = v30_pushable_walls_for_bomb(p.walls, V30_MAX_ROWS, V30_MAX_COLS,
                                             mg, p.bombs[bi], pw, V30_MAX_WALLS);
        rt_kprintf("[V30 BOMB] bomb%d@(%d,%d) 可推墙=%d:", bi,
                   (int)p.bombs[bi].x, (int)p.bombs[bi].y, nw);
        for (int k = 0; k < nw && k < 12; ++k)
            rt_kprintf(" (%d,%d)", (int)pw[k].x, (int)pw[k].y);
        rt_kprintf("\n");
    }
    if (!plan.ok) {
        rt_kprintf("[V30] plan failed (no solution) — replay 未建立\n");
        return -1;
    }

    /* 工作态 (随动作逐步演进) */
    point cur_player = player;
    point cur_box[V30_MAX_BOXES];
    bool  box_active[V30_MAX_BOXES];
    for (int i = 0; i < p.box_count && i < V30_MAX_BOXES; ++i) { cur_box[i] = p.boxes[i]; box_active[i] = true; }
    point cur_bomb[V30_MAX_BOMBS];
    bool bomb_active[V30_MAX_BOMBS];
    for (int i = 0; i < p.bomb_count && i < V30_MAX_BOMBS; ++i) { cur_bomb[i] = p.bombs[i]; bomb_active[i] = true; }
    char cur_walls[V30_MAX_ROWS][V30_MAX_COLS];
    memcpy(cur_walls, p.walls, sizeof(cur_walls));

    /* 填 dbg_init_* (供 reset / 非 solved 快照路径) */
    dbg_loaded_map = idx;
    dbg_init_rows = rows; dbg_init_cols = cols; dbg_init_player = player;
    for (int r = 0; r < 12; ++r) for (int c = 0; c < 16; ++c)
        dbg_init_grid[r][c] = (r < V30_MAX_ROWS && c < V30_MAX_COLS && cur_walls[r][c] == '#') ? '#' : '-';
    dbg_init_box_count = p.box_count;
    for (int i = 0; i < p.box_count && i < 16; ++i) {
        dbg_init_boxes[i].id = (char)('A' + i); dbg_init_boxes[i].pos = p.boxes[i];
        dbg_init_boxes[i].active = true; dbg_init_boxes[i].show_id = true;
        dbg_init_boxes[i].verified = false; dbg_init_boxes[i].real_id = 0;
    }
    dbg_init_target_count = p.box_count;
    for (int i = 0; i < p.box_count && i < 16; ++i) {
        dbg_init_targets[i].id = (char)('0' + i); dbg_init_targets[i].pos = p.goals[i];
        dbg_init_targets[i].show_id = true; dbg_init_targets[i].verified = false;
        dbg_init_targets[i].real_id = 0;
    }
    dbg_init_bomb_count = p.bomb_count;
    for (int i = 0; i < p.bomb_count && i < 16; ++i) dbg_init_bombs[i] = p.bombs[i];

    /* 展开 frames: frame0 = 初始, 之后每个动作细化成"按段合并"的动画帧
     * v30-replay-anim2: @走位(同向合并) + 推箱/炸弹(先绕到身后再推, 同向合并) +
     *   箱到目的地后消失 + 炸弹推墙清墙; 全程 BFS 不穿墙, 与原 sdbg 链路对齐 */
    dbg_release_frames();
    SolverReplayFrame f;
    #define V30_EMIT_FRAME() do { \
        v30_fill_replay_frame(&f, cur_walls, rows, cols, cur_player, \
                              cur_box, box_active, p.box_count, \
                              p.goals, p.box_count, cur_bomb, bomb_active, p.bomb_count); \
        dbg_capture_frame(&f, RT_NULL); \
    } while (0)

    static point walk_buf[V30_MAX_GRID_CELLS];
    static point push_buf[V30_MAX_GRID_CELLS];

    /* 玩家从当前位置 BFS 走到 dst, 同向移动合并成一帧 (拐点/终点各 1 帧); 走不通则保持原位 */
    #define V30_WALK_TO(dst) do { \
        point _d = (dst); \
        int _wn = v30_bfs_player_path(cur_walls, rows, cols, cur_player, _d, \
                                      cur_box, box_active, p.box_count, \
                                      cur_bomb, bomb_active, p.bomb_count, \
                                      walk_buf, V30_MAX_GRID_CELLS); \
        if (_wn > 0) { \
            point _ps = cur_player; \
            for (int _w = 0; _w < _wn; ++_w) { \
                point _din = walk_buf[_w] - ((_w == 0) ? _ps : walk_buf[_w-1]); \
                bool _emit = (_w == _wn - 1); \
                if (!_emit) { point _dout = walk_buf[_w+1] - walk_buf[_w]; if (_dout != _din) _emit = true; } \
                cur_player = walk_buf[_w]; \
                if (_emit) V30_EMIT_FRAME(); \
            } \
        } \
    } while (0)

    V30_EMIT_FRAME();   /* frame0: 初始态 */

    int bomb_seq = 0;
    for (int i = 0; i < plan.action_id_count; ++i) {
        const char* aid = plan.action_ids[i];
        if (aid[0] == 'P') {
            int bid = aid[2] - '0';   /* "P:<id>" id 0-9 */
            if (bid < 0 || bid >= p.box_count) continue;
            point S = cur_box[bid];
            point G = p.goals[bid];
            int pn = v30_bfs_push_path(cur_walls, rows, cols, S, G,
                                       cur_box, box_active, p.box_count, bid,
                                       cur_bomb, bomb_active, p.bomb_count, -1,
                                       push_buf, V30_MAX_GRID_CELLS);
            if (pn > 0) {
                int s = 0;
                while (s < pn) {
                    point P = (s == 0) ? S : push_buf[s-1];   /* 段前箱位 */
                    point d = push_buf[s] - P;                /* 推动方向 */
                    int e = s;
                    while (e + 1 < pn && (push_buf[e+1] - push_buf[e]) == d) ++e;
                    cur_box[bid] = P;                         /* 箱在 P, 作为玩家障碍 */
                    V30_WALK_TO(P - d);                       /* 推前先绕到箱身后 */
                    cur_box[bid] = push_buf[e];               /* 同向一次推到段尾 */
                    cur_player = push_buf[e] - d;             /* 玩家紧随箱后 */
                    V30_EMIT_FRAME();
                    s = e + 1;
                }
            }
            cur_box[bid] = G;
            box_active[bid] = false;   /* 箱到目的地后消失 (与原 sdbg deactivate 对齐) */
            V30_EMIT_FRAME();
        } else if (aid[0] == 'B') {
            if (bomb_seq >= plan.bomb_count) continue;
            const V30BombAction* ba = &plan.bombs[bomb_seq++];
            int bomb_id = ba->bomb_id;
            point W = ba->wall;
            bool animated = false;
            if (bomb_id >= 0 && bomb_id < p.bomb_count && bomb_active[bomb_id] &&
                W.x >= 0 && W.x < rows && W.y >= 0 && W.y < cols) {
                point Bs = cur_bomb[bomb_id];
                /* 找一个可从其推炸弹入墙的邻格 n: n = W - d, 玩家位 = n - d 均须空 */
                for (int k = 0; k < 4 && !animated; ++k) {
                    int dr = V30_DR[k], dc = V30_DC[k];
                    point n((int8_t)(W.x - dr), (int8_t)(W.y - dc));
                    point pl((int8_t)(n.x - dr), (int8_t)(n.y - dc));
                    if (v30_dyn_blocked(n.x, n.y, cur_walls, rows, cols,
                                        cur_box, box_active, p.box_count, -1,
                                        cur_bomb, bomb_active, p.bomb_count, bomb_id)) continue;
                    if (v30_dyn_blocked(pl.x, pl.y, cur_walls, rows, cols,
                                        cur_box, box_active, p.box_count, -1,
                                        cur_bomb, bomb_active, p.bomb_count, bomb_id)) continue;
                    int pn = v30_bfs_push_path(cur_walls, rows, cols, Bs, n,
                                               cur_box, box_active, p.box_count, -1,
                                               cur_bomb, bomb_active, p.bomb_count, bomb_id,
                                               push_buf, V30_MAX_GRID_CELLS);
                    if (pn < 0) continue;
                    int s = 0;
                    while (s < pn) {
                        point P = (s == 0) ? Bs : push_buf[s-1];
                        point d = push_buf[s] - P;
                        int e = s;
                        while (e + 1 < pn && (push_buf[e+1] - push_buf[e]) == d) ++e;
                        cur_bomb[bomb_id] = P;
                        V30_WALK_TO(P - d);
                        cur_bomb[bomb_id] = push_buf[e];
                        cur_player = push_buf[e] - d;
                        V30_EMIT_FRAME();
                        s = e + 1;
                    }
                    if (pn == 0) {
                        /* 炸弹已在 n: 仍需玩家绕到身后再引爆 */
                        V30_WALK_TO(pl);
                    }
                    cur_bomb[bomb_id] = n;
                    /* 引爆: 墙炸为空地 + 炸弹消失 */
                    for (int rw = 0; rw < ba->removed_count && rw < V30_MAX_REMOVED; ++rw) {
                        point w = ba->removed_walls[rw];
                        if (w.x >= 0 && w.x < V30_MAX_ROWS && w.y >= 0 && w.y < V30_MAX_COLS)
                            cur_walls[(int)w.x][(int)w.y] = '-';
                    }
                    bomb_active[bomb_id] = false;
                    V30_EMIT_FRAME();
                    animated = true;
                }
            }
            if (!animated) {
                /* 回退: 无法逐格推则直接清墙 + 撤炸弹 (旧行为) */
                for (int rw = 0; rw < ba->removed_count && rw < V30_MAX_REMOVED; ++rw) {
                    point w = ba->removed_walls[rw];
                    if (w.x >= 0 && w.x < V30_MAX_ROWS && w.y >= 0 && w.y < V30_MAX_COLS)
                        cur_walls[(int)w.x][(int)w.y] = '-';
                }
                if (bomb_id >= 0 && bomb_id < p.bomb_count) bomb_active[bomb_id] = false;
                V30_EMIT_FRAME();
            }
        }
    }
    #undef V30_WALK_TO
    #undef V30_EMIT_FRAME

    dbg_solved = true;
    dbg_frame_idx = 0;
    dbg_reset_to_init();
    dbg_render_grid();
    rt_kprintf("[V30] replay ready: %d frames (分段动画: @绕到身后再推+同向合并+箱到位消失+炸弹推墙, %d push + %d bomb). "
               "sdbg_step/back/auto/reset/info 可用。\n",
               dbg_frame_count, plan.push_step_count, plan.bomb_count);
    return 0;
}

#endif /* V30_ENABLED sdbg commands */

/* ------------------------------------------------------------------ */
/*  sdbg_prof: 子任务 A* 分段计时 (需 SOLVER_PROFILE_SEGMENTS=1)        */
/* ------------------------------------------------------------------ */
#if SOLVER_PROFILE_SEGMENTS
static void dbg_prof_thread_entry(void* param)
{
    (void)param;
    const char* map_str = map_table[dbg_loaded_map].data;

    void* mem = solver_malloc(sizeof(SemanticSolver));
    if (!mem) {
        rt_kprintf("[PROF] ERROR: solver_malloc failed\n");
        dbg_solving = false;
        return;
    }

    /* 完整镜像 dbg_solve_thread_entry 的已验证 setup, 只把 debug_stats 关掉
     * (避免串口打印挤进计时), 并在 solve 前后做 prof reset / 打印。 */
    start_zone_handoff_debug_pause(1u);

    SemanticSolver* solver = new (mem) SemanticSolver(map_str);
    solver->dry_run = true;
    solver->debug_stats = false;          /* 不打印, 防止污染计时占比 */

    dbg_save_snapshot(solver);
    dbg_release_frames();
    solver->set_replay_capture(dbg_capture_frame, RT_NULL);

    rt_kprintf("[PROF] solving map %d (%s) ... (debug_stats off)\n",
               dbg_loaded_map, map_table[dbg_loaded_map].name);

    solver_prof_reset();                  /* 使能 DWT + 清零累加器 */
    uint32_t t0 = solver_prof_now();
    solver->solve();
    uint32_t total = solver_prof_now() - t0;

    solver->~SemanticSolver();
    solver_free(mem);
    start_zone_handoff_debug_pause(0u);

    dbg_solved  = true;

    static const char* const names[PROF_N] = {
        "SCAN  (open_list 找最小)",
        "BFS   (玩家可达)",
        "DIR   (方向评分)",
        "EXPAND(扩展, 含 REDUCE)",
        "  +-> REDUCE(reduce_path_turns)",
        "GOAL  (goal-dist BFS/子任务)",
        "SCORE (score_plan_actions)",
        "[SUBTASK 函数体合计/聚合]"
    };
    /* leaf 合计: 互不重叠的叶子段, 累加趋近 total。
     *   排除 REDUCE(EXPAND 子集) 与 SUBTASK(聚合, 含 SCAN/BFS/DIR/EXPAND/GOAL)。 */
    uint32_t leaf_inside = g_solver_prof_cyc[PROF_SCAN] + g_solver_prof_cyc[PROF_BFS]
                         + g_solver_prof_cyc[PROF_DIR]  + g_solver_prof_cyc[PROF_EXPAND]
                         + g_solver_prof_cyc[PROF_GOAL];           /* 子任务内已细分 */
    uint32_t sub_total  = g_solver_prof_cyc[PROF_SUBTASK];        /* 子任务函数体合计 */
    /* OTHER 拆两半:
     *   inside_unmeasured = 子任务内未细分(setup + reconstruct_path + node_pool/open_list 增长)
     *   outside_subtask   = solve 内、子任务外(矩阵构建循环 + Hungarian + 观察模拟 + replay 抓帧 + score) */
    uint32_t inside_unmeasured = (sub_total > leaf_inside) ? (sub_total - leaf_inside) : 0;
    uint32_t outside_subtask   = (total > sub_total) ? (total - sub_total) : 0;
    rt_kprintf("\n[PROF] map %d (%s)  total=%u cyc  (~%u us @600MHz)\n",
               dbg_loaded_map, map_table[dbg_loaded_map].name, total, total / 600);
    for (int i = 0; i < PROF_N; ++i) {
        uint32_t pct = total ? (uint32_t)((uint64_t)g_solver_prof_cyc[i] * 100 / total) : 0;
        rt_kprintf("  %-32s %10u cyc  %3u%%  (n=%u)\n",
                   names[i], g_solver_prof_cyc[i], pct, g_solver_prof_cnt[i]);
    }
    /* 把旧的 OTHER 拆成两半, 钉死它的来源(SUBTASK 聚合与叶子段不重复计数): */
    rt_kprintf("  -- OTHER 拆分 (SCAN/BFS/DIR/EXPAND/GOAL 之外的全部) --\n");
    rt_kprintf("  %-32s %10u cyc  %3u%%   (setup + reconstruct_path + 容器增长)\n",
               "OTHER-子任务内(未细分)", inside_unmeasured,
               total ? (uint32_t)((uint64_t)inside_unmeasured * 100 / total) : 0);
    rt_kprintf("  %-32s %10u cyc  %3u%%   (矩阵/Hungarian/观察/replay; 含上面 SCORE)\n",
               "OTHER-子任务外(solve 层)", outside_subtask,
               total ? (uint32_t)((uint64_t)outside_subtask * 100 / total) : 0);
    if (g_solver_prof_cnt[PROF_SCAN] == 0) {
        rt_kprintf("[PROF] 警告: 各段计数为 0 -> 本次 solve 没走到 solve_subtask_by_pos "
                   "(可能 map 由其它路径求解, 或 solve 提前返回)。\n");
    }

    dbg_reset_to_init();
    dbg_solving = false;
}

int sdbg_prof(int argc, char** argv)
{
    (void)argc; (void)argv;
    rt_kprintf("[PROF] cmd entered (SOLVER_PROFILE_SEGMENTS=1)\n");
    if (dbg_loaded_map < 0) {
        rt_kprintf("[PROF] No map loaded. Use 'sdbg_load <N>' first.\n");
        return -1;
    }
    if (dbg_solving) {
        rt_kprintf("[PROF] Busy.\n");
        return -1;
    }
    dbg_solved   = false;
    dbg_solving  = true;
    dbg_release_frames();
    rt_thread_t tid = rt_thread_create("sdbgprof", dbg_prof_thread_entry,
                                       RT_NULL, 65536, 20, 10);
    if (tid != RT_NULL) {
        rt_thread_startup(tid);
    } else {
        rt_kprintf("[PROF] ERROR: failed to create prof thread\n");
        dbg_solving = false;
        return -1;
    }
    return 0;
}
#endif /* SOLVER_PROFILE_SEGMENTS */

/* ------------------------------------------------------------------ */
/*  MSH Command Export                                                 */
/* ------------------------------------------------------------------ */
MSH_CMD_EXPORT(sdbg_list,  List available maps for solver debug);
MSH_CMD_EXPORT(sdbg_load,  Load map N for debug: sdbg_load <0-15>);
MSH_CMD_EXPORT(sdbg_solve, Solve loaded map in dry_run mode);
MSH_CMD_EXPORT(sdbg_step,  Step forward one captured replay frame);
MSH_CMD_EXPORT(sdbg_back,  Step backward one captured replay frame);
MSH_CMD_EXPORT(sdbg_auto,  Auto-play captured replay frames: sdbg_auto [interval_ms]);
MSH_CMD_EXPORT(sdbg_stop,  Stop auto-play);
MSH_CMD_EXPORT(sdbg_reset, Reset replay to initial state);
MSH_CMD_EXPORT(sdbg_info,  Show current debug session info);
#if SOLVER_PROFILE_SEGMENTS
MSH_CMD_EXPORT(sdbg_prof,  Profile solve segments: sdbg_load <N> then sdbg_prof);
#endif
#if V30_ENABLED
MSH_CMD_EXPORT(sdbg_v30_test,     v30 test on map: sdbg_v30_test <map_name>);
MSH_CMD_EXPORT(sdbg_v30_graph,    v30 dump G_base: sdbg_v30_graph <map_name>);
MSH_CMD_EXPORT(sdbg_v30_bomtable, v30 dump bomb_table: sdbg_v30_bomtable <map_name>);
MSH_CMD_EXPORT(sdbg_v30_solve,     v30 solve+replay: sdbg_v30_solve <map_name>);
#endif

#endif /* SDBG_ENABLED — 整个 solver_debug 模块门控收尾 */

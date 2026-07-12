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

#if 1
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
#if 1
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
#if 1
    rt_kprintf("--- Raw Map ---\n");
    rt_kprintf("%s", raw_map);
    rt_kprintf("--- End Raw Map ---\n");
#endif

    /* --- Step 5: render interactive grid --- */
    dbg_render_grid();

    rt_kprintf("[SDBG] Map %s loaded, auto-detected mode: %s\n",
               map_table[idx].name, detected_mode ? "Semantic" : "Classic");
#if 1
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

int sdbg_last(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    if (dbg_loaded_map < 0 || !dbg_solved || dbg_frame_count <= 0) {
        rt_kprintf("[SDBG] No solved replay available.\n");
        return -1;
    }
    dbg_auto_playing = false;
    dbg_frame_idx = dbg_frame_count - 1;
    dbg_render_grid();
    rt_kprintf("[SDBG] Jumped to final replay frame.\n");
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
        uint32_t push_segments = 0;   // 连续推段数 (用于估算复合推罚)
        uint32_t push_dir_changes = 0;// 推箱方向变化次数 (上一次推 vs 本次推, 跨 MOVE)
        int prev_dx = 0, prev_dy = 0;
        bool in_push_run = false;
        int last_push_dx = 0, last_push_dy = 0;
        bool seen_push = false;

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
            bool is_push_this_frame = false;
            int push_dx = 0, push_dy = 0;
            for (int k = 0; k < a.box_count && k < b.box_count; ++k) {
                if (a.boxes[k].active && b.boxes[k].active &&
                    (a.boxes[k].pos.x != b.boxes[k].pos.x ||
                     a.boxes[k].pos.y != b.boxes[k].pos.y)) {
                    is_push_this_frame = true;
                    push_dx = b.boxes[k].pos.x - a.boxes[k].pos.x;
                    push_dy = b.boxes[k].pos.y - a.boxes[k].pos.y;
                    ++pushes;
                    break;  // 一帧最多一次推 (sokoban 物理)
                }
            }

            // 推段/推方向统计 (帧后处理, 求解链路 0 开销)
            if (is_push_this_frame) {
                if (!in_push_run) ++push_segments;
                if (seen_push && (push_dx != last_push_dx || push_dy != last_push_dy)) {
                    ++push_dir_changes;
                }
                last_push_dx = push_dx; last_push_dy = push_dy;
                seen_push = true;
                in_push_run = true;
            } else {
                in_push_run = false;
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

        // 推算估 g/score 端的可调代价分量 (与 PLAN_COST_* 对齐)
        uint32_t compound_cost   = (push_segments > 1) ?
            (push_segments - 1) * PLAN_COST_COMPOUND_PUSH_PENALTY : 0;
        uint32_t dir_change_cost = push_dir_changes * PLAN_COST_PUSH_DIR_CHANGE;

        rt_kprintf("  --- Path Quality ---\n");
        rt_kprintf("  Moves: %u  Pushes: %u  Turns: %u  Bombs: %u\n",
                   (unsigned)moves, (unsigned)pushes,
                   (unsigned)turns_total, (unsigned)bombs);
        rt_kprintf("  PushSeg: %u  PushDirChg: %u  CompoundCost: %u  DirChgCost: %u\n",
                   (unsigned)push_segments, (unsigned)push_dir_changes,
                   (unsigned)compound_cost, (unsigned)dir_change_cost);
    }

    rt_kprintf("===============================\n");
    return 0;
}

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
        "[SUBTASK 函数体合计/聚合]",
        "OUT_MATRIX (外层矩阵, excl subtask)",
        "OUT_HUNGARIAN (分配)",
        "OUT_LOOKAHEAD (前瞻, excl subtask)",
        "OUT_BOMB (bomb/unblock)",
        "OUT_REPLAY (执行/抓帧)",
        "OUT_OBS (观察/Phase0/P1)",
        "OUT_REST (保留/未直接计时)",
        "SEM_EVAL_TASKS (evaluate_tasks)",
        "SEM_SELECT_TASK (select_phase2)",
        "SEM_TASK_LOOP (任务调度外壳)",
        "SEM_BOMB (Phase2 bomb/chain)",
        "SEM_EXEC (Phase2 执行)",
        "SEM_REPLAY (Phase2 抓帧/打印)",
        "SEM_BUFFER (buffer move)",
        "OBS_PHASE0 (Phase0/PreID)",
        "OBS_P1_PLAN (plan observation)",
        "OBS_P1_MOVE (move/backoff)",
        "OBS_P1_TURN (turn to observe)",
        "OBS_P1_ID (ID/dry_run)",
        "OBS_P1_APPLY (apply/capture)"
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

    uint32_t out_named = g_solver_prof_cyc[PROF_OUT_MATRIX]
                       + g_solver_prof_cyc[PROF_OUT_HUNGARIAN]
                       + g_solver_prof_cyc[PROF_OUT_LOOKAHEAD]
                       + g_solver_prof_cyc[PROF_OUT_BOMB]
                       + g_solver_prof_cyc[PROF_OUT_REPLAY]
                       + g_solver_prof_cyc[PROF_OUT_OBS]
                       + g_solver_prof_cyc[PROF_SEM_EVAL_TASKS]
                       + g_solver_prof_cyc[PROF_SEM_SELECT_TASK]
                       + g_solver_prof_cyc[PROF_SEM_TASK_LOOP]
                       + g_solver_prof_cyc[PROF_SEM_BOMB]
                       + g_solver_prof_cyc[PROF_SEM_EXEC]
                       + g_solver_prof_cyc[PROF_SEM_REPLAY]
                       + g_solver_prof_cyc[PROF_SEM_BUFFER]
                       + g_solver_prof_cyc[PROF_OBS_PHASE0]
                       + g_solver_prof_cyc[PROF_OBS_P1_PLAN]
                       + g_solver_prof_cyc[PROF_OBS_P1_MOVE]
                       + g_solver_prof_cyc[PROF_OBS_P1_TURN]
                       + g_solver_prof_cyc[PROF_OBS_P1_ID]
                       + g_solver_prof_cyc[PROF_OBS_P1_APPLY];
    uint32_t out_rest = (outside_subtask > out_named) ? (outside_subtask - out_named) : 0;
    rt_kprintf("  -- OTHER-外细分 (exclusive; solve_subtask_by_pos 自动暂停外层计时) --\n");
    rt_kprintf("  %-32s %10u cyc  %3u%%\n", "OUT_SUM(命名段合计)", out_named,
               total ? (uint32_t)((uint64_t)out_named * 100 / total) : 0);
    rt_kprintf("  %-32s %10u cyc  %3u%%\n", "OUT_REST(未命名残差)", out_rest,
               total ? (uint32_t)((uint64_t)out_rest * 100 / total) : 0);
    rt_kprintf("  %-32s %10u cyc  %3u%%\n", "OUT_UNACCOUNTED(负值截0)",
               (out_named > outside_subtask) ? (out_named - outside_subtask) : 0,
               total ? (uint32_t)((uint64_t)((out_named > outside_subtask) ? (out_named - outside_subtask) : 0) * 100 / total) : 0);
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
MSH_CMD_EXPORT(sdbg_last,  Jump directly to the final captured replay frame);
MSH_CMD_EXPORT(sdbg_auto,  Auto-play captured replay frames: sdbg_auto [interval_ms]);
MSH_CMD_EXPORT(sdbg_stop,  Stop auto-play);
MSH_CMD_EXPORT(sdbg_reset, Reset replay to initial state);
MSH_CMD_EXPORT(sdbg_info,  Show current debug session info);
#if SOLVER_PROFILE_SEGMENTS
MSH_CMD_EXPORT(sdbg_prof,  Profile solve segments: sdbg_load <N> then sdbg_prof);
#endif

#endif /* SDBG_ENABLED — 整个 solver_debug 模块门控收尾 */

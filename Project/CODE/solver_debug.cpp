/*
 * solver_debug.cpp
 * Solver debug module — interactive path-planning visualization via FinSH.
 * Commands: sdbg_list / sdbg_load / sdbg_solve / sdbg_step / sdbg_back
 *           sdbg_auto / sdbg_stop / sdbg_reset / sdbg_info / sdbg_ai
 */

#include "solver_debug.h"
#include "solver_completion_policy.h"
#include "replay_object_diff.h"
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
/* Has the solve thread finished, making its replay available? */
static volatile bool dbg_solved = false;
/* Does the final, untruncated replay satisfy the puzzle completion rules? */
static volatile bool dbg_solution_complete = false;
/* Is solve thread currently running? */
static volatile bool dbg_solving = false;

/* Initial-state snapshot (saved after parse_map) */
static char  dbg_init_grid[12][16];
static point dbg_init_player;
static SemanticHeading dbg_init_player_heading = SemanticHeading::UP;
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
static SemanticHeading dbg_cur_player_heading = SemanticHeading::UP;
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
    dbg_init_player_heading = solver->player_heading;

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

static int dbg_abs_int(int v)
{
    return (v < 0) ? -v : v;
}

static int dbg_manhattan(point a, point b)
{
    return dbg_abs_int((int)a.x - (int)b.x) + dbg_abs_int((int)a.y - (int)b.y);
}

static char dbg_box_snap_char(const DbgBoxSnap& box)
{
    if (box.verified && box.real_id != 0) {
        return box.real_id;
    }
    return box.show_id ? box.id : '$';
}

static char dbg_target_snap_char(const DbgTargetSnap& target)
{
    if (target.verified && target.real_id != 0) {
        return target.real_id;
    }
    return target.show_id ? target.id : '.';
}

static bool dbg_same_box_snap(const DbgBoxSnap& a, const DbgBoxSnap& b)
{
    return a.pos == b.pos &&
           a.active == b.active &&
           dbg_box_snap_char(a) == dbg_box_snap_char(b);
}

static bool dbg_same_target_snap(const DbgTargetSnap& a, const DbgTargetSnap& b)
{
    return a.pos == b.pos &&
           dbg_target_snap_char(a) == dbg_target_snap_char(b);
}

static bool dbg_same_replay_world(const SolverReplayFrame& a, const SolverReplayFrame& b)
{
    if (a.rows != b.rows || a.cols != b.cols ||
        a.box_count != b.box_count ||
        a.target_count != b.target_count ||
        a.bomb_count != b.bomb_count) {
        return false;
    }

    for (int r = 0; r < SOLVER_REPLAY_MAX_ROWS; ++r) {
        for (int c = 0; c < SOLVER_REPLAY_MAX_COLS; ++c) {
            if (a.grid[r][c] != b.grid[r][c]) {
                return false;
            }
        }
    }

    for (int i = 0; i < a.box_count; ++i) {
        if (!dbg_same_box_snap(a.boxes[i], b.boxes[i])) {
            return false;
        }
    }

    for (int i = 0; i < a.target_count; ++i) {
        if (!dbg_same_target_snap(a.targets[i], b.targets[i])) {
            return false;
        }
    }

    return replay_object_diff_is_same_set(
        replay_object_set_diff(a.bombs, a.bomb_count,
                               b.bombs, b.bomb_count));
}

static bool dbg_same_replay_state(const SolverReplayFrame& a,
                                  const SolverReplayFrame& b)
{
    return a.player == b.player &&
           a.player_heading == b.player_heading &&
           dbg_same_replay_world(a, b);
}

static bool dbg_is_player_overshoot_frame(const SolverReplayFrame& before,
                                          const SolverReplayFrame& mid,
                                          const SolverReplayFrame& after)
{
    if (before.player == mid.player || mid.player == after.player) {
        return false;
    }

    int direct = dbg_manhattan(before.player, after.player);
    int via_mid = dbg_manhattan(before.player, mid.player) +
                  dbg_manhattan(mid.player, after.player);

    return direct <= 1 && via_mid > direct;
}

static void dbg_capture_frame(const SolverReplayFrame* frame, void* user_ctx)
{
    (void)user_ctx;
    if (frame == RT_NULL) {
        return;
    }

    if (dbg_frame_count >= 1 &&
        dbg_same_replay_state(dbg_frames[dbg_frame_count - 1], *frame)) {
        // Keep current counters without exposing a duplicate state as WAIT.
        dbg_frames[dbg_frame_count - 1] = *frame;
        return;
    }

    if (dbg_frame_count >= 2) {
        SolverReplayFrame& before = dbg_frames[dbg_frame_count - 2];
        SolverReplayFrame& mid = dbg_frames[dbg_frame_count - 1];
        const SolverReplayFrame& after = *frame;
        if (dbg_same_replay_world(before, mid) &&
            dbg_same_replay_world(mid, after) &&
            dbg_is_player_overshoot_frame(before, mid, after)) {
            mid = after;
            return;
        }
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
    dbg_cur_player_heading = dbg_init_player_heading;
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

static int dbg_parse_nonnegative_int(const char* s, int fallback)
{
    if (s == RT_NULL || *s == '\0') {
        return fallback;
    }

    int value = 0;
    bool saw_digit = false;
    while (*s >= '0' && *s <= '9') {
        saw_digit = true;
        value = value * 10 + (*s - '0');
        ++s;
    }

    return (saw_digit && *s == '\0') ? value : fallback;
}

static void dbg_ai_print_boxes(const SolverReplayFrame& frame)
{
    if (frame.box_count <= 0) {
        rt_kprintf("none");
        return;
    }

    for (int i = 0; i < frame.box_count; ++i) {
        if (i > 0) {
            rt_kprintf(",");
        }
        rt_kprintf("%c@(%d,%d):%s:v%d:r%c",
                   dbg_box_char(frame.boxes[i]),
                   (int)frame.boxes[i].pos.x,
                   (int)frame.boxes[i].pos.y,
                   frame.boxes[i].active ? "on" : "done",
                   frame.boxes[i].verified ? 1 : 0,
                   frame.boxes[i].real_id ? frame.boxes[i].real_id : '-');
    }
}

static void dbg_ai_print_bombs(const SolverReplayFrame& frame)
{
    if (frame.bomb_count <= 0) {
        rt_kprintf("none");
        return;
    }

    for (int i = 0; i < frame.bomb_count; ++i) {
        if (i > 0) {
            rt_kprintf(",");
        }
        rt_kprintf("*@(%d,%d)",
                   (int)frame.bombs[i].x,
                   (int)frame.bombs[i].y);
    }
}

static void dbg_ai_print_targets(const SolverReplayFrame& frame)
{
    bool printed = false;
    for (int i = 0; i < frame.target_count; ++i) {
        if (frame.targets[i].consumed) continue;
        if (printed) {
            rt_kprintf(",");
        }
        rt_kprintf("%c@(%d,%d):v%d:r%c",
                   dbg_target_char(frame.targets[i]),
                   (int)frame.targets[i].pos.x,
                   (int)frame.targets[i].pos.y,
                   frame.targets[i].verified ? 1 : 0,
                   frame.targets[i].real_id ? frame.targets[i].real_id : '-');
        printed = true;
    }
    if (!printed) rt_kprintf("none");
}

static bool dbg_ai_is_target_pos(const SolverReplayFrame& frame, point pos)
{
    for (int i = 0; i < frame.target_count; ++i) {
        if (!frame.targets[i].consumed && frame.targets[i].pos == pos) {
            return true;
        }
    }
    return false;
}

static char dbg_ai_move_dir(point from, point to)
{
    int dx = (int)to.x - (int)from.x;
    int dy = (int)to.y - (int)from.y;

    if (dx == 0 && dy == 0) {
        return 'S';
    }
    if (dx < 0 && dy == 0) {
        return 'U';
    }
    if (dx > 0 && dy == 0) {
        return 'D';
    }
    if (dx == 0 && dy < 0) {
        return 'L';
    }
    if (dx == 0 && dy > 0) {
        return 'R';
    }
    return 'X';
}

static void dbg_ai_print_object_move(const SolverReplayFrame* prev,
                                     const SolverReplayFrame& frame)
{
    if (prev == RT_NULL) {
        rt_kprintf("none delivered=0");
        return;
    }

    int common_boxes = (prev->box_count < frame.box_count) ? prev->box_count : frame.box_count;
    for (int i = 0; i < common_boxes; ++i) {
        if (!(prev->boxes[i].pos == frame.boxes[i].pos) ||
            prev->boxes[i].active != frame.boxes[i].active) {
            rt_kprintf("%c:(%d,%d)->(%d,%d) delivered=%d",
                       dbg_box_char(frame.boxes[i]),
                       (int)prev->boxes[i].pos.x,
                       (int)prev->boxes[i].pos.y,
                       (int)frame.boxes[i].pos.x,
                       (int)frame.boxes[i].pos.y,
                       (!frame.boxes[i].active || dbg_ai_is_target_pos(frame, frame.boxes[i].pos)) ? 1 : 0);
            return;
        }
    }

    const ReplayObjectSetDiff bomb_diff = replay_object_set_diff(
        prev->bombs, prev->bomb_count, frame.bombs, frame.bomb_count);
    if (replay_object_diff_is_single_move(bomb_diff)) {
        const point from = prev->bombs[bomb_diff.removed_index];
        const point to = frame.bombs[bomb_diff.added_index];
        rt_kprintf("*:(%d,%d)->(%d,%d) delivered=0",
                   (int)from.x, (int)from.y, (int)to.x, (int)to.y);
        return;
    }

    if (!replay_object_diff_is_same_set(bomb_diff)) {
        if (bomb_diff.removed_index >= 0) {
            const point removed = prev->bombs[bomb_diff.removed_index];
            rt_kprintf("*:removed@(%d,%d) delivered=1",
                       (int)removed.x, (int)removed.y);
        } else {
            rt_kprintf("*:set-changed delivered=0");
        }
        return;
    }

    rt_kprintf("none delivered=0");
}

static void dbg_ai_print_deltas(const SolverReplayFrame* prev,
                                const SolverReplayFrame& frame)
{
    bool printed = false;

    if (prev == RT_NULL) {
        rt_kprintf("none");
        return;
    }

    int common_boxes = (prev->box_count < frame.box_count) ? prev->box_count : frame.box_count;
    for (int i = 0; i < common_boxes; ++i) {
        if (!(prev->boxes[i].pos == frame.boxes[i].pos) ||
            prev->boxes[i].active != frame.boxes[i].active) {
            if (printed) {
                rt_kprintf(";");
            }
            rt_kprintf("box:%c:(%d,%d)->(%d,%d):%s->%s",
                       dbg_box_char(frame.boxes[i]),
                       (int)prev->boxes[i].pos.x,
                       (int)prev->boxes[i].pos.y,
                       (int)frame.boxes[i].pos.x,
                       (int)frame.boxes[i].pos.y,
                       prev->boxes[i].active ? "on" : "done",
                       frame.boxes[i].active ? "on" : "done");
            printed = true;
        }
    }

    const ReplayObjectSetDiff bomb_diff = replay_object_set_diff(
        prev->bombs, prev->bomb_count, frame.bombs, frame.bomb_count);
    if (replay_object_diff_is_single_move(bomb_diff)) {
        const point from = prev->bombs[bomb_diff.removed_index];
        const point to = frame.bombs[bomb_diff.added_index];
        if (printed) {
            rt_kprintf(";");
        }
        rt_kprintf("bomb:(%d,%d)->(%d,%d)",
                   (int)from.x, (int)from.y, (int)to.x, (int)to.y);
        printed = true;
    } else if (!replay_object_diff_is_same_set(bomb_diff)) {
        if (printed) rt_kprintf(";");
        rt_kprintf("bomb_set:removed=%d:added=%d;bomb_count:%d->%d",
                   bomb_diff.removed_count,
                   bomb_diff.added_count,
                   prev->bomb_count,
                   frame.bomb_count);
        printed = true;
    }

    bool grid_delta_printed = false;
    int rows = (prev->rows < frame.rows) ? prev->rows : frame.rows;
    int cols = (prev->cols < frame.cols) ? prev->cols : frame.cols;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (prev->grid[r][c] != frame.grid[r][c]) {
                if (!grid_delta_printed) {
                    if (printed) {
                        rt_kprintf(";");
                    }
                    rt_kprintf("grid:");
                    printed = true;
                    grid_delta_printed = true;
                } else {
                    rt_kprintf(",");
                }
                rt_kprintf("(%d,%d)%c>%c", r, c, prev->grid[r][c], frame.grid[r][c]);
            }
        }
    }

    if (!printed) {
        rt_kprintf("none");
    }
}

static const char* dbg_ai_action_name(const SolverReplayFrame* prev,
                                      const SolverReplayFrame& frame,
                                      char* object_out)
{
    if (object_out != RT_NULL) {
        *object_out = '-';
    }

    if (prev == RT_NULL) {
        return "INIT";
    }

    int common_boxes = (prev->box_count < frame.box_count) ? prev->box_count : frame.box_count;
    for (int i = 0; i < common_boxes; ++i) {
        if (!(prev->boxes[i].pos == frame.boxes[i].pos) ||
            prev->boxes[i].active != frame.boxes[i].active) {
            if (object_out != RT_NULL) {
                *object_out = dbg_box_char(frame.boxes[i]);
            }
            return "PUSH_BOX";
        }
    }

    const ReplayObjectSetDiff bomb_diff = replay_object_set_diff(
        prev->bombs, prev->bomb_count, frame.bombs, frame.bomb_count);
    if (prev->bomb_count != frame.bomb_count ||
        bomb_diff.removed_count != bomb_diff.added_count) {
        if (object_out != RT_NULL) {
            *object_out = '*';
        }
        return "EXPLODE";
    }
    if (replay_object_diff_is_single_move(bomb_diff)) {
        if (object_out != RT_NULL) {
            *object_out = '*';
        }
        return "PUSH_BOMB";
    }

    int rows = (prev->rows < frame.rows) ? prev->rows : frame.rows;
    int cols = (prev->cols < frame.cols) ? prev->cols : frame.cols;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (prev->grid[r][c] != frame.grid[r][c]) {
                return "EXPLODE";
            }
        }
    }

    if (!(prev->player == frame.player)) {
        return "MOVE";
    }

    return "WAIT";
}

static void dbg_ai_print_frame_line(int frame_idx)
{
    if (frame_idx < 0 || frame_idx >= dbg_frame_count) {
        rt_kprintf("[SDBG_AI] invalid_frame=%d range=0-%d\n",
                   frame_idx,
                   (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0);
        return;
    }

    const SolverReplayFrame* prev = (frame_idx > 0) ? &dbg_frames[frame_idx - 1] : RT_NULL;
    const SolverReplayFrame& frame = dbg_frames[frame_idx];
    point from = (prev != RT_NULL) ? prev->player : frame.player;
    char object = '-';
    const char* action = dbg_ai_action_name(prev, frame, &object);
    int total_moves = (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0;
    int move_dist = dbg_manhattan(from, frame.player);
    char move_dir = dbg_ai_move_dir(from, frame.player);

    rt_kprintf("[SDBG_AI] step=%d/%d action=%s obj=%c move=%c%d car=(%d,%d)->(%d,%d) head=%c obj_move=",
               frame_idx,
               total_moves,
               action,
               object,
               move_dir,
               move_dist,
               (int)from.x,
               (int)from.y,
               (int)frame.player.x,
               (int)frame.player.y,
               semantic_heading_char(frame.player_heading));
    dbg_ai_print_object_move(prev, frame);
    rt_kprintf(" delta=");
    dbg_ai_print_deltas(prev, frame);
    rt_kprintf(" boxes=");
    dbg_ai_print_boxes(frame);
    rt_kprintf(" bombs=");
    dbg_ai_print_bombs(frame);
    rt_kprintf(" targets=");
    dbg_ai_print_targets(frame);
    rt_kprintf(" status=\"\"");
    rt_kprintf("\n");
}

static void dbg_ai_print_header(void)
{
    uint32_t planned_grid_distance =
        (dbg_frame_count > 0)
            ? dbg_frames[dbg_frame_count - 1].planned_grid_distance
            : 0u;
    rt_kprintf("[SDBG_AI] schema=v2 map=%d:%s solved=%d frames=%d moves=%d truncated=%d planned_grid_distance=%u\n",
               dbg_loaded_map,
               (dbg_loaded_map >= 0) ? map_table[dbg_loaded_map].name : "none",
               dbg_solution_complete ? 1 : 0,
               dbg_frame_count,
               (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0,
               dbg_frames_truncated ? 1 : 0,
               (unsigned int)planned_grid_distance);
}

/** Prints cumulative task-spanning metrics only for explicit info queries. */
static void dbg_print_task_span_stats(const SolverReplayFrame& frame)
{
    rt_kprintf("[TASK-SPAN] batch_count=%d max_chain=%d physical_merge=%d boundary_split=%d partial_pair_pushes=%d\n",
               (int)frame.task_span_batch_count,
               (int)frame.task_span_max_chain,
               (int)frame.task_span_physical_merge_count,
               (int)frame.task_span_boundary_split_count,
               (int)frame.partial_pair_push_count);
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
    local.player_heading = dbg_cur_player_heading;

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
    rt_kprintf("Player: g0=(%d,%d) g1=(%d,%d) heading=%c\n",
               (int)frame->player.x, (int)frame->player.y,
               (int)frame->player.x + 1, (int)frame->player.y + 1,
               semantic_heading_char(frame->player_heading));

    for (r = 0; r < frame->rows; ++r) {
        for (c = 0; c < frame->cols; ++c) {
            point p((int8_t)r, (int8_t)c);

            if (frame->player == p) {
                rt_kprintf("%c", semantic_heading_char(frame->player_heading));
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
    solver->dry_run_mode_override = solver->game_mode;
    solver->debug_stats = true;  /* sdbg 专用：打印 subtask 统计到串口 */

    if (solver->game_mode == GAME_MODE_CLASSIC) {
        rt_kprintf("[SDBG] Classic plan pipeline: contract=%u preflight=%s\n",
                   (unsigned int)solver->classic_plan_pipeline_contract_version(),
                   solver->classic_plan_pipeline_preflight());
    }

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
    solver->dry_run_mode_override = solver->game_mode;
    solver->debug_stats = true;  /* sdbg 专用：打印 subtask 统计到串口 */

    if (solver->game_mode == GAME_MODE_CLASSIC) {
        rt_kprintf("[SDBG] Classic plan pipeline: contract=%u preflight=%s\n",
                   (unsigned int)solver->classic_plan_pipeline_contract_version(),
                   solver->classic_plan_pipeline_preflight());
    }

    /* Save snapshot (in case user did not sdbg_load first) */
    dbg_save_snapshot(solver);

    dbg_release_frames();
    solver->set_replay_capture(dbg_capture_frame, RT_NULL);

    rt_kprintf("[SDBG] Solving map %d in dry_run mode ...\n", dbg_loaded_map);

#if SDBG_VERBOSE
    rt_kprintf("[SDBG] Reusing shared semantic observation planner in dry_run solve ...\n");
#endif
    solver->solve();

    dbg_solution_complete = solver_replay_solution_complete(
        dbg_frames,
        dbg_frame_count,
        dbg_frames_truncated,
        solver->game_mode != GAME_MODE_CLASSIC);

    solver->~SemanticSolver();
    solver_free(mem);
    start_zone_handoff_debug_pause(0u);

    dbg_solved  = true;
    dbg_solving = false;
    dbg_reset_to_init();

    rt_kprintf("[SDBG] Solve ended. Complete: %s. Replay frames: %d, moves: %d\n",
               dbg_solution_complete ? "YES" : "NO",
               dbg_frame_count,
               (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0);
#if SDBG_VERBOSE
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
    dbg_solution_complete = false;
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
#if SDBG_VERBOSE
    rt_kprintf("--- Raw Map ---\n");
    rt_kprintf("%s", raw_map);
    rt_kprintf("--- End Raw Map ---\n");
#endif

    /* --- Step 5: render interactive grid --- */
    dbg_render_grid();

    rt_kprintf("[SDBG] Map %s loaded, auto-detected mode: %s\n",
               map_table[idx].name, detected_mode ? "Semantic" : "Classic");
#if SDBG_VERBOSE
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
    dbg_solution_complete = false;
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
    const SolverReplayFrame* task_span_frame =
        (dbg_frame_count > 0 && dbg_frames != RT_NULL)
            ? &dbg_frames[dbg_frame_count - 1]
            : frame;
    int total_moves = (dbg_frame_count > 0) ? (dbg_frame_count - 1) : 0;

    rt_kprintf("====== Solver Debug Info ======\n");

    if (dbg_loaded_map < 0) {
        rt_kprintf("  No map loaded.\n");
        rt_kprintf("===============================\n");
        return 0;
    }

    rt_kprintf("  Map     : %d - %s\n", dbg_loaded_map, map_table[dbg_loaded_map].name);
    rt_kprintf("  Size    : %d x %d\n", dbg_init_rows, dbg_init_cols);
    rt_kprintf("  Solved  : %s\n", dbg_solution_complete ? "YES" : "NO");
    if (dbg_solving) {
        rt_kprintf("  (Solve in progress ...)\n");
    }
    rt_kprintf("  Frames  : %d\n", dbg_frame_count);
    rt_kprintf("  Move    : %d / %d\n",
               (dbg_solved && dbg_frame_count > 0) ? dbg_frame_idx : 0,
               total_moves);
    rt_kprintf("  Player  : g0=(%d,%d) g1=(%d,%d) heading=%c\n",
               (int)frame->player.x, (int)frame->player.y,
               (int)frame->player.x + 1, (int)frame->player.y + 1,
               semantic_heading_char(frame->player_heading));

    if (frame->player_moves > 0 || frame->push_count > 0) {
        rt_kprintf("  --- Last Plan Metrics ---\n");
        rt_kprintf("  Player path : %d moves, %d turns\n",
                   (int)frame->player_moves, (int)frame->player_turns);
        rt_kprintf("  Box pushes  : %d pushes, %d dir-changes\n",
                   (int)frame->push_count, (int)frame->push_dir_changes);
    }
    dbg_print_task_span_stats(*task_span_frame);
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
    rt_kprintf("===============================\n");
    return 0;
}

int sdbg_ai(int argc, char** argv)
{
    if (dbg_loaded_map < 0) {
        rt_kprintf("[SDBG_AI] No map loaded. Use 'sdbg_load <N>' first.\n");
        return -1;
    }
    if (!dbg_solved) {
        rt_kprintf("[SDBG_AI] Not solved yet. Run 'sdbg_solve' first and wait for completion.\n");
        return -1;
    }
    if (dbg_frame_count <= 0 || dbg_frames == RT_NULL) {
        rt_kprintf("[SDBG_AI] No replay frames captured.\n");
        return -1;
    }

    if (argc < 2 || strcmp(argv[1], "cur") == 0) {
        dbg_ai_print_header();
        dbg_ai_print_frame_line(dbg_frame_idx);
        return 0;
    }

    if (strcmp(argv[1], "next") == 0) {
        if (dbg_frame_idx < dbg_frame_count - 1) {
            ++dbg_frame_idx;
        }
        dbg_ai_print_header();
        dbg_ai_print_frame_line(dbg_frame_idx);
        return 0;
    }

    if (strcmp(argv[1], "all") == 0) {
        dbg_ai_print_header();
        dbg_print_task_span_stats(dbg_frames[dbg_frame_count - 1]);
        for (int i = 0; i < dbg_frame_count; ++i) {
            dbg_ai_print_frame_line(i);
        }
        return 0;
    }

    if (strcmp(argv[1], "range") == 0) {
        if (argc < 4) {
            rt_kprintf("Usage: sdbg_ai range <start> <end>\n");
            return -1;
        }
        int start = dbg_parse_nonnegative_int(argv[2], -1);
        int end = dbg_parse_nonnegative_int(argv[3], -1);
        if (start < 0 || end < 0 || start >= dbg_frame_count || end >= dbg_frame_count || start > end) {
            rt_kprintf("[SDBG_AI] Invalid range %d-%d (valid 0-%d)\n",
                       start, end, dbg_frame_count - 1);
            return -1;
        }
        dbg_ai_print_header();
        for (int i = start; i <= end; ++i) {
            dbg_ai_print_frame_line(i);
        }
        return 0;
    }

    int frame_idx = dbg_parse_nonnegative_int(argv[1], -1);
    if (frame_idx >= 0 && frame_idx < dbg_frame_count) {
        dbg_ai_print_header();
        dbg_ai_print_frame_line(frame_idx);
        return 0;
    }

    rt_kprintf("Usage: sdbg_ai [cur|next|all|range <start> <end>|<frame_idx>]\n");
    return -1;
}

/* ------------------------------------------------------------------ */
/*  MSH Command Export                                                 */
/* ------------------------------------------------------------------ */
MSH_CMD_EXPORT(sdbg_list,  List available maps for solver debug);
MSH_CMD_EXPORT(sdbg_load,  Load map N for debug: sdbg_load <0-N-1>);
MSH_CMD_EXPORT(sdbg_solve, Solve loaded map in dry_run mode);
MSH_CMD_EXPORT(sdbg_step,  Step forward one captured replay frame);
MSH_CMD_EXPORT(sdbg_back,  Step backward one captured replay frame);
MSH_CMD_EXPORT(sdbg_auto,  Auto-play captured replay frames: sdbg_auto [interval_ms]);
MSH_CMD_EXPORT(sdbg_stop,  Stop auto-play);
MSH_CMD_EXPORT(sdbg_reset, Reset replay to initial state);
MSH_CMD_EXPORT(sdbg_info,  Show current debug session info);
MSH_CMD_EXPORT(sdbg_ai,    Print AI-readable replay state: sdbg_ai [cur|next|all|range a b|idx]);

#endif /* SDBG_ENABLED — 整个 solver_debug 模块门控收尾 */

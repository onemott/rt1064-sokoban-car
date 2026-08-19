#ifdef OPENMV_RECHECK_HOST_TEST
#include "openmv_recheck_relcheck.h"
#include <string.h>
void motion_cancel_request(void);
#ifndef LOG_I
#define LOG_I(...) ((void)0)
#endif
#ifndef SDBG_LOG
#define SDBG_LOG(...) ((void)0)
#endif
static int s_host_irq_dummy;
#define rt_hw_interrupt_disable() (s_host_irq_dummy)
#define rt_hw_interrupt_enable(level) ((void)(level))
typedef int rt_base_t;
#else
#include "openmv_recheck_relcheck.h"
#if OPENART_RECHECK_PIPELINE_ENABLED
#include "My_all_headfile.h"
#include "motion_model.h"
#include <string.h>
/* SDBG_VERBOSE 真源在 maps.h; 本文件是 C 编译单元, 不能 include
 * 含 sdbg_maps/static_assert 的 C++ 地图库。未定义时与 maps.h 兜底一致。 */
#ifndef SDBG_VERBOSE
#define SDBG_VERBOSE 0
#endif
#if SDBG_VERBOSE
#define SDBG_LOG(...) LOG_I(__VA_ARGS__)
#else
#define SDBG_LOG(...) ((void)0)
#endif
#endif
#endif

#if OPENART_RECHECK_PIPELINE_ENABLED

static OpenmvRecheckPredCompact s_pred;
static volatile uint32_t s_pred_seq;
static volatile uint8_t s_pred_armed;
static volatile uint8_t s_fail_streak;
static volatile uint8_t s_mid_recover_request;
static volatile uint8_t s_mid_recover_pending;

static int recheck_abs_i(int v)
{
    return (v < 0) ? -v : v;
}

static int recheck_chebyshev(int dr, int dc)
{
    int adr = recheck_abs_i(dr);
    int adc = recheck_abs_i(dc);
    return (adr > adc) ? adr : adc;
}

static int recheck_sign(int v)
{
    if (v > 0) {
        return 1;
    }
    if (v < 0) {
        return -1;
    }
    return 0;
}

static int recheck_append_cell(int *rows, int *cols, int n, int cap, int r, int c)
{
    if (n > 0 && rows[n - 1] == r && cols[n - 1] == c) {
        return n;
    }
    if (n >= cap) {
        return n;
    }
    rows[n] = r;
    cols[n] = c;
    return n + 1;
}

static int recheck_discrete_path(int r0, int c0, int r1, int c1,
                                 int *rows, int *cols, int cap)
{
    int n = 0;
    int dr = r1 - r0;
    int dc = c1 - c0;
    int adr = recheck_abs_i(dr);
    int adc = recheck_abs_i(dc);
    int sr = recheck_sign(dr);
    int sc = recheck_sign(dc);
    int r;
    int c;

    if (cap <= 0) {
        return 0;
    }
    n = recheck_append_cell(rows, cols, n, cap, r0, c0);
    if (dr == 0 && dc == 0) {
        return n;
    }
    if (dr == 0 || dc == 0) {
        int steps = adr + adc;
        int i;
        for (i = 1; i <= steps; ++i) {
            n = recheck_append_cell(rows, cols, n, cap, r0 + sr * i, c0 + sc * i);
        }
        return n;
    }

    /* Supercover DDA: every discrete cell the segment occupies. */
    r = r0;
    c = c0;
    {
        int err = adr - adc;
        while ((r != r1 || c != c1) && n < cap) {
            int e2 = err * 2;
            int step_r = 0;
            int step_c = 0;
            if (e2 >= -adc) {
                err -= adc;
                step_r = sr;
            }
            if (e2 <= adr) {
                err += adr;
                step_c = sc;
            }
            r += step_r;
            c += step_c;
            n = recheck_append_cell(rows, cols, n, cap, r, c);
        }
    }
    if (n < cap && (rows[n - 1] != r1 || cols[n - 1] != c1)) {
        n = recheck_append_cell(rows, cols, n, cap, r1, c1);
    }
    return n;
}

static int recheck_find_cell(const int *rows, const int *cols, int n, int r, int c)
{
    int i;
    for (i = 0; i < n; ++i) {
        if (rows[i] == r && cols[i] == c) {
            return i;
        }
    }
    return -1;
}

static int recheck_union_add(int8_t *union_dr, int8_t *union_dc, int *union_n,
                             int union_cap, int dr, int dc)
{
    int i;
    if (*union_n >= union_cap) {
        return 0;
    }
    for (i = 0; i < *union_n; ++i) {
        if (union_dr[i] == (int8_t)dr && union_dc[i] == (int8_t)dc) {
            return 1;
        }
    }
    union_dr[*union_n] = (int8_t)dr;
    union_dc[*union_n] = (int8_t)dc;
    *union_n += 1;
    return 1;
}

int openmv_recheck_pred_expand(const OpenmvRecheckPredCompact *pred,
                               OpenmvRecheckExpectedSet *snaps,
                               int snaps_cap,
                               int8_t *union_dr,
                               int8_t *union_dc,
                               int union_cap,
                               int *union_n)
{
    int car_r[OPENMV_RECHECK_MAX_PATH];
    int car_c[OPENMV_RECHECK_MAX_PATH];
    int obj_r[OPENMV_RECHECK_MAX_PATH];
    int obj_c[OPENMV_RECHECK_MAX_PATH];
    int car_n;
    int obj_n;
    int car_steps;
    int obj_steps;
    int contact_idx;
    int contact_r;
    int contact_c;
    int odr;
    int odc;
    int p;
    int snap_n = 0;

    if (union_n != 0) {
        *union_n = 0;
    }
    if (pred == 0 || snaps == 0 || snaps_cap <= 0) {
        return 0;
    }

    car_n = recheck_discrete_path(pred->car_from_r, pred->car_from_c,
                                  pred->car_to_r, pred->car_to_c,
                                  car_r, car_c, OPENMV_RECHECK_MAX_PATH);
    obj_n = recheck_discrete_path(pred->obj_from_r, pred->obj_from_c,
                                  pred->obj_to_r, pred->obj_to_c,
                                  obj_r, obj_c, OPENMV_RECHECK_MAX_PATH);
    if (car_n <= 0 || obj_n <= 0) {
        return 0;
    }
    car_steps = car_n - 1;
    obj_steps = obj_n - 1;

    odr = recheck_sign(pred->obj_to_r - pred->obj_from_r);
    odc = recheck_sign(pred->obj_to_c - pred->obj_from_c);
    if (odr == 0 && odc == 0) {
        contact_r = pred->obj_from_r;
        contact_c = pred->obj_from_c;
    } else {
        contact_r = pred->obj_from_r - odr;
        contact_c = pred->obj_from_c - odc;
    }
    contact_idx = recheck_find_cell(car_r, car_c, car_n, contact_r, contact_c);
    if (contact_idx < 0) {
        contact_idx = recheck_find_cell(car_r, car_c, car_n,
                                        pred->obj_from_r, pred->obj_from_c);
        if (contact_idx > 0) {
            contact_idx -= 1;
        } else if (contact_idx < 0) {
            contact_idx = 0;
        }
    }

    for (p = 0; p <= car_steps; ++p) {
        int car_lag;
        for (car_lag = 0; car_lag <= 1; ++car_lag) {
            int obj_lag;
            for (obj_lag = 0; obj_lag <= 1; ++obj_lag) {
                int car_vis = p - car_lag;
                int obj_prog;
                int obj_vis;
                int orow;
                int ocol;
                int dr;
                int dc;
                OpenmvRecheckExpectedSet *slot;

                if (car_vis < 0) {
                    car_vis = 0;
                }
                if (p < contact_idx) {
                    obj_prog = 0;
                } else {
                    obj_prog = p - contact_idx;
                }
                obj_vis = obj_prog - obj_lag;
                if (obj_vis < 0) {
                    obj_vis = 0;
                }
                if (obj_vis > obj_steps) {
                    obj_vis = obj_steps;
                }
                orow = obj_r[obj_vis];
                ocol = obj_c[obj_vis];

                if (snap_n >= snaps_cap) {
                    return snap_n;
                }
                slot = &snaps[snap_n];
                slot->count = 0u;
                if (pred->expect_disappear_at_to != 0u &&
                    orow == pred->obj_to_r &&
                    ocol == pred->obj_to_c &&
                    (obj_steps == 0 || obj_prog >= obj_steps)) {
                    snap_n += 1;
                    continue;
                }
                dr = orow - car_r[car_vis];
                dc = ocol - car_c[car_vis];
                if (recheck_chebyshev(dr, dc) > RECHECK_REL_WINDOW_RADIUS) {
                    snap_n += 1;
                    continue;
                }
                slot->dr[0] = (int8_t)dr;
                slot->dc[0] = (int8_t)dc;
                slot->count = 1u;
                if (union_dr != 0 && union_dc != 0 && union_n != 0) {
                    (void)recheck_union_add(union_dr, union_dc, union_n,
                                            union_cap, dr, dc);
                }
                snap_n += 1;
            }
        }
    }
    return snap_n;
}

static int recheck_rel_in_union(const int8_t *union_dr, const int8_t *union_dc,
                                int union_n, int dr, int dc)
{
    int i;
    for (i = 0; i < union_n; ++i) {
        if (union_dr[i] == (int8_t)dr && union_dc[i] == (int8_t)dc) {
            return 1;
        }
    }
    return 0;
}

static int recheck_obs_subset_of_snap(const OpenmvRecheckExpectedSet *snap,
                                      const int *obs_dr, const int *obs_dc,
                                      int obs_n)
{
    int i;
    int j;
    if (obs_n > (int)snap->count) {
        return 0;
    }
    for (i = 0; i < obs_n; ++i) {
        int found = 0;
        for (j = 0; j < (int)snap->count; ++j) {
            if (snap->dr[j] == (int8_t)obs_dr[i] &&
                snap->dc[j] == (int8_t)obs_dc[i]) {
                found = 1;
                break;
            }
        }
        if (!found) {
            return 0;
        }
    }
    return 1;
}

int openmv_recheck_match_pred(const OpenmvRecheckPredCompact *pred,
                              const OpenmvRecheckSnapshot *snapshot)
{
    OpenmvRecheckExpectedSet snaps[OPENMV_RECHECK_MAX_SNAP];
    int8_t union_dr[OPENMV_RECHECK_MAX_UNION];
    int8_t union_dc[OPENMV_RECHECK_MAX_UNION];
    int union_n = 0;
    int snap_n;
    int obs_dr[OPENMV_RECHECK_MAX_BOX + OPENMV_RECHECK_MAX_TNT];
    int obs_dc[OPENMV_RECHECK_MAX_BOX + OPENMV_RECHECK_MAX_TNT];
    int obs_n = 0;
    int i;
    int in_window_expected = 0;
    int empty_ok = 0;
    int subset_ok = 0;

    if (pred == 0 || snapshot == 0 || snapshot->valid == 0u ||
        snapshot->car_valid == 0u || pred->armed == 0u) {
        return OPENMV_RECHECK_JUDGE_IGNORE;
    }

    snap_n = openmv_recheck_pred_expand(pred, snaps, OPENMV_RECHECK_MAX_SNAP,
                                        union_dr, union_dc,
                                        OPENMV_RECHECK_MAX_UNION, &union_n);
    if (snap_n <= 0) {
        return OPENMV_RECHECK_JUDGE_IGNORE;
    }

    if (pred->obj_kind == OPENMV_RECHECK_OBJ_BOX) {
        for (i = 0; i < (int)snapshot->box_count && i < OPENMV_RECHECK_MAX_BOX; ++i) {
            int dr = snapshot->box_grid_row[i] - snapshot->car_grid_row;
            int dc = snapshot->box_grid_col[i] - snapshot->car_grid_col;
            int dup;
            int k;
            if (recheck_chebyshev(dr, dc) > RECHECK_REL_WINDOW_RADIUS) {
                continue;
            }
            dup = 0;
            for (k = 0; k < obs_n; ++k) {
                if (obs_dr[k] == dr && obs_dc[k] == dc) {
                    dup = 1;
                    break;
                }
            }
            if (dup) {
                continue;
            }
            obs_dr[obs_n] = dr;
            obs_dc[obs_n] = dc;
            obs_n += 1;
        }
    } else if (pred->obj_kind == OPENMV_RECHECK_OBJ_TNT) {
        for (i = 0; i < (int)snapshot->tnt_count && i < OPENMV_RECHECK_MAX_TNT; ++i) {
            int dr = snapshot->tnt_grid_row[i] - snapshot->car_grid_row;
            int dc = snapshot->tnt_grid_col[i] - snapshot->car_grid_col;
            int dup;
            int k;
            if (recheck_chebyshev(dr, dc) > RECHECK_REL_WINDOW_RADIUS) {
                continue;
            }
            dup = 0;
            for (k = 0; k < obs_n; ++k) {
                if (obs_dr[k] == dr && obs_dc[k] == dc) {
                    dup = 1;
                    break;
                }
            }
            if (dup) {
                continue;
            }
            obs_dr[obs_n] = dr;
            obs_dc[obs_n] = dc;
            obs_n += 1;
        }
    } else {
        return OPENMV_RECHECK_JUDGE_IGNORE;
    }

    for (i = 0; i < snap_n; ++i) {
        if (snaps[i].count > 0u) {
            in_window_expected = 1;
        } else {
            empty_ok = 1;
        }
    }

    if (obs_n == 0) {
        /* Out-of-window / post-delivery empty snapshots make empty legal.
         * Adjacent push with no empty snapshot: consecutive empty is a miss. */
        if (empty_ok) {
            return OPENMV_RECHECK_JUDGE_OK;
        }
        return OPENMV_RECHECK_JUDGE_FAIL_EMPTY;
    }

    if (!in_window_expected && empty_ok) {
        return OPENMV_RECHECK_JUDGE_FAIL_STILL_VIS;
    }

    for (i = 0; i < obs_n; ++i) {
        if (!recheck_rel_in_union(union_dr, union_dc, union_n,
                                  obs_dr[i], obs_dc[i])) {
            if (empty_ok && !in_window_expected) {
                return OPENMV_RECHECK_JUDGE_FAIL_STILL_VIS;
            }
            return OPENMV_RECHECK_JUDGE_FAIL_EXTRA;
        }
    }

    for (i = 0; i < snap_n; ++i) {
        if (recheck_obs_subset_of_snap(&snaps[i], obs_dr, obs_dc, obs_n)) {
            subset_ok = 1;
            break;
        }
    }
    if (!subset_ok) {
        return OPENMV_RECHECK_JUDGE_FAIL_NO_INTERSECT;
    }
    return OPENMV_RECHECK_JUDGE_OK;
}

static const char *recheck_judge_name(int judge)
{
    switch (judge) {
    case OPENMV_RECHECK_JUDGE_OK:
        return "ok";
    case OPENMV_RECHECK_JUDGE_FAIL_EXTRA:
        return "extra";
    case OPENMV_RECHECK_JUDGE_FAIL_EMPTY:
        return "empty";
    case OPENMV_RECHECK_JUDGE_FAIL_STILL_VIS:
        return "still_vis";
    case OPENMV_RECHECK_JUDGE_FAIL_NO_INTERSECT:
        return "no_intersect";
    default:
        return "ignore";
    }
}

void openmv_recheck_pred_publish(uint8_t obj_kind,
                                 int car_from_r, int car_from_c,
                                 int car_to_r, int car_to_c,
                                 int obj_from_r, int obj_from_c,
                                 int obj_to_r, int obj_to_c,
                                 uint8_t expect_disappear_at_to)
{
    rt_base_t level;
    uint32_t next_seq;

    if (obj_kind != OPENMV_RECHECK_OBJ_BOX && obj_kind != OPENMV_RECHECK_OBJ_TNT) {
        return;
    }
    if (s_mid_recover_request != 0u || s_mid_recover_pending != 0u) {
        return;
    }

    level = rt_hw_interrupt_disable();
    next_seq = s_pred_seq + 1u;
    if (next_seq == 0u) {
        next_seq = 1u;
    }
    s_pred.obj_kind = obj_kind;
    s_pred.car_from_r = (int8_t)car_from_r;
    s_pred.car_from_c = (int8_t)car_from_c;
    s_pred.car_to_r = (int8_t)car_to_r;
    s_pred.car_to_c = (int8_t)car_to_c;
    s_pred.obj_from_r = (int8_t)obj_from_r;
    s_pred.obj_from_c = (int8_t)obj_from_c;
    s_pred.obj_to_r = (int8_t)obj_to_r;
    s_pred.obj_to_c = (int8_t)obj_to_c;
    s_pred.expect_disappear_at_to = (expect_disappear_at_to != 0u) ? 1u : 0u;
    s_pred.seq = next_seq;
    s_pred.armed = 1u;
    s_pred_seq = next_seq;
    s_pred_armed = 1u;
    s_fail_streak = 0u;
    rt_hw_interrupt_enable(level);

    LOG_I("[RECHECK] arm seq=%u kind=%u car=(%d,%d)->(%d,%d) obj=(%d,%d)->(%d,%d) disappear=%u\n",
          (unsigned)next_seq,
          (unsigned)obj_kind,
          car_from_r, car_from_c, car_to_r, car_to_c,
          obj_from_r, obj_from_c, obj_to_r, obj_to_c,
          (unsigned)expect_disappear_at_to);
}

void openmv_recheck_pred_disarm(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    s_pred.armed = 0u;
    s_pred_armed = 0u;
    s_fail_streak = 0u;
    rt_hw_interrupt_enable(level);
}

void openmv_recheck_relcheck_analyze(const OpenmvRecheckSnapshot *snapshot)
{
    OpenmvRecheckPredCompact pred;
    OpenmvRecheckSnapshot local;
    uint32_t seq_before;
    uint32_t seq_after;
    uint8_t armed;
    int judge;
    rt_base_t level;

    if (snapshot == 0 || snapshot->valid == 0u || snapshot->car_valid == 0u) {
        return;
    }
    if (s_mid_recover_request != 0u || s_mid_recover_pending != 0u) {
        return;
    }

    level = rt_hw_interrupt_disable();
    seq_before = s_pred_seq;
    armed = s_pred_armed;
    pred = s_pred;
    seq_after = s_pred_seq;
    rt_hw_interrupt_enable(level);

    if (armed == 0u || seq_before != seq_after || pred.armed == 0u ||
        pred.seq != seq_before) {
        return;
    }

    local = *snapshot;
    judge = openmv_recheck_match_pred(&pred, &local);
    if (judge == OPENMV_RECHECK_JUDGE_IGNORE) {
        return;
    }
    if (judge == OPENMV_RECHECK_JUDGE_OK) {
        if (s_fail_streak != 0u) {
            LOG_I("[RECHECK] match recovered seq=%u\n", (unsigned)pred.seq);
        }
        s_fail_streak = 0u;
        return;
    }

    if (s_pred_seq != pred.seq || s_pred_armed == 0u) {
        return;
    }
    if (s_fail_streak < 255u) {
        s_fail_streak = (uint8_t)(s_fail_streak + 1u);
    }
    SDBG_LOG("[RECHECK] fail streak=%u/%u class=%s seq=%u obsB=%u obsT=%u\n",
             (unsigned)s_fail_streak,
             (unsigned)RECHECK_REL_FAIL_STREAK,
             recheck_judge_name(judge),
             (unsigned)pred.seq,
             (unsigned)local.box_count,
             (unsigned)local.tnt_count);
    if (s_fail_streak < (uint8_t)RECHECK_REL_FAIL_STREAK) {
        return;
    }

    motion_cancel_request();
    s_mid_recover_request = 1u;
    openmv_recheck_pred_disarm();
    {
        const char *cls = recheck_judge_name(judge);
        LOG_I("[RECHECK] cancel seq=%u class=%s streak=%u request mid-recover\n",
              (unsigned)pred.seq,
              cls,
              (unsigned)RECHECK_REL_FAIL_STREAK);
        (void)cls;
    }
}

int openmv_recheck_mid_recover_is_requested(void)
{
    return (s_mid_recover_request != 0u) ? 1 : 0;
}

int openmv_recheck_mid_recover_is_pending(void)
{
    return (s_mid_recover_pending != 0u) ? 1 : 0;
}

int openmv_recheck_mid_recover_is_blocking(void)
{
    return (s_mid_recover_request != 0u || s_mid_recover_pending != 0u) ? 1 : 0;
}

void openmv_recheck_mid_recover_mark_pending(void)
{
    s_mid_recover_pending = 1u;
}

void openmv_recheck_mid_recover_clear(void)
{
    s_mid_recover_request = 0u;
    s_mid_recover_pending = 0u;
    openmv_recheck_pred_disarm();
}

#ifdef OPENMV_RECHECK_HOST_TEST
uint8_t openmv_recheck_fail_streak_get(void)
{
    return s_fail_streak;
}

uint8_t openmv_recheck_pred_armed_get(void)
{
    return s_pred_armed;
}

uint32_t openmv_recheck_pred_seq_get(void)
{
    return s_pred_seq;
}
#endif

#endif /* OPENART_RECHECK_PIPELINE_ENABLED */

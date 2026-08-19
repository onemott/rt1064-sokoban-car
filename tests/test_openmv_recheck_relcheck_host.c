#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define OPENMV_RECHECK_HOST_TEST 1
#include "../Project/CODE/openmv_recheck_relcheck.h"

static int g_cancel_count;

void motion_cancel_request(void)
{
    g_cancel_count += 1;
}

static OpenmvRecheckSnapshot make_snap(int car_r, int car_c,
                                       int box_n, const int *box_r, const int *box_c,
                                       int tnt_n, const int *tnt_r, const int *tnt_c)
{
    OpenmvRecheckSnapshot s;
    int i;
    memset(&s, 0, sizeof(s));
    s.valid = 1u;
    s.car_valid = 1u;
    s.car_grid_row = car_r;
    s.car_grid_col = car_c;
    s.box_count = (uint8_t)box_n;
    for (i = 0; i < box_n && i < OPENMV_RECHECK_MAX_BOX; ++i) {
        s.box_grid_row[i] = box_r[i];
        s.box_grid_col[i] = box_c[i];
    }
    s.tnt_count = (uint8_t)tnt_n;
    for (i = 0; i < tnt_n && i < OPENMV_RECHECK_MAX_TNT; ++i) {
        s.tnt_grid_row[i] = tnt_r[i];
        s.tnt_grid_col[i] = tnt_c[i];
    }
    return s;
}

static void expect_eq(int got, int want, const char *name)
{
    if (got != want) {
        fprintf(stderr, "FAIL %s: got=%d want=%d\n", name, got, want);
        exit(1);
    }
}

int main(void)
{
    OpenmvRecheckPredCompact pred;
    OpenmvRecheckSnapshot snap;
    int box_r[2];
    int box_c[2];

    memset(&pred, 0, sizeof(pred));
    pred.armed = 1u;
    pred.seq = 1u;
    pred.obj_kind = OPENMV_RECHECK_OBJ_BOX;
    pred.car_from_r = 5;
    pred.car_from_c = 5;
    pred.car_to_r = 5;
    pred.car_to_c = 7;
    pred.obj_from_r = 5;
    pred.obj_from_c = 6;
    pred.obj_to_r = 5;
    pred.obj_to_c = 8;
    pred.expect_disappear_at_to = 0u;

    box_r[0] = 5;
    box_c[0] = 6;
    snap = make_snap(5, 5, 1, box_r, box_c, 0, 0, 0);
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_OK, "overlap_start");

    box_r[0] = 5;
    box_c[0] = 7;
    snap = make_snap(5, 6, 1, box_r, box_c, 0, 0, 0);
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_OK, "mid_push_rel_01");

    /* Car one cell ahead of the box is a legal 1-grid vision lag. */
    box_r[0] = 5;
    box_c[0] = 6;
    snap = make_snap(5, 6, 1, box_r, box_c, 0, 0, 0);
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_OK, "obj_lag_overlap");

    /* Neighbor nonempty is not success: a side box is extra. */
    box_r[0] = 4;
    box_c[0] = 5;
    snap = make_snap(5, 5, 1, box_r, box_c, 0, 0, 0);
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_FAIL_EXTRA, "side_box_extra");

    snap = make_snap(5, 5, 0, 0, 0, 0, 0, 0);
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_FAIL_EMPTY, "armed_empty");

    /* Delivery: empty expected after object reaches to. */
    pred.expect_disappear_at_to = 1u;
    pred.car_from_r = 3;
    pred.car_from_c = 3;
    pred.car_to_r = 3;
    pred.car_to_c = 4;
    pred.obj_from_r = 3;
    pred.obj_from_c = 4;
    pred.obj_to_r = 3;
    pred.obj_to_c = 5;
    snap = make_snap(3, 4, 0, 0, 0, 0, 0, 0);
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_OK, "delivered_empty_ok");
    box_r[0] = 3;
    box_c[0] = 5;
    snap = make_snap(3, 4, 1, box_r, box_c, 0, 0, 0);
    {
        int delivered_vis = openmv_recheck_match_pred(&pred, &snap);
        if (delivered_vis != OPENMV_RECHECK_JUDGE_OK &&
            delivered_vis != OPENMV_RECHECK_JUDGE_FAIL_STILL_VIS) {
            fprintf(stderr, "FAIL delivered_still_vis_or_lag: got=%d\n",
                    delivered_vis);
            return 1;
        }
    }

    snap.valid = 1u;
    snap.car_valid = 0u;
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_IGNORE, "no_car_ignore");

    pred.armed = 0u;
    snap.car_valid = 1u;
    expect_eq(openmv_recheck_match_pred(&pred, &snap),
              OPENMV_RECHECK_JUDGE_IGNORE, "unarmed_ignore");

    /* Analyze streak: ignore frames do not increment; 3 judged fails cancel. */
    openmv_recheck_mid_recover_clear();
    g_cancel_count = 0;
    openmv_recheck_pred_publish(OPENMV_RECHECK_OBJ_BOX,
                                5, 5, 5, 7,
                                5, 6, 5, 8,
                                0u);
    expect_eq((int)openmv_recheck_pred_armed_get(), 1, "publish_armed");

    snap = make_snap(5, 5, 0, 0, 0, 0, 0, 0);
    snap.car_valid = 0u;
    openmv_recheck_relcheck_analyze(&snap);
    expect_eq((int)openmv_recheck_fail_streak_get(), 0, "no_car_no_streak");
    expect_eq(g_cancel_count, 0, "no_car_no_cancel");

    snap.car_valid = 1u;
    openmv_recheck_relcheck_analyze(&snap);
    expect_eq((int)openmv_recheck_fail_streak_get(), 1, "fail1");
    openmv_recheck_relcheck_analyze(&snap);
    expect_eq((int)openmv_recheck_fail_streak_get(), 2, "fail2");
    expect_eq(g_cancel_count, 0, "no_cancel_before_threshold");
    openmv_recheck_relcheck_analyze(&snap);
    expect_eq(g_cancel_count, 1, "cancel_on_third");
    expect_eq(openmv_recheck_mid_recover_is_requested(), 1, "request_set");
    expect_eq((int)openmv_recheck_pred_armed_get(), 0, "disarmed_after_cancel");

    openmv_recheck_relcheck_analyze(&snap);
    expect_eq(g_cancel_count, 1, "no_repeat_cancel");

    openmv_recheck_mid_recover_mark_pending();
    expect_eq(openmv_recheck_mid_recover_is_pending(), 1, "pending_set");
    openmv_recheck_mid_recover_clear();
    expect_eq(openmv_recheck_mid_recover_is_requested(), 0, "request_cleared");
    expect_eq(openmv_recheck_mid_recover_is_pending(), 0, "pending_cleared");

    printf("ok\n");
    return 0;
}

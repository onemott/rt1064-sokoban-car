#ifndef OPENMV_RECHECK_RELCHECK_H
#define OPENMV_RECHECK_RELCHECK_H

#ifdef OPENMV_RECHECK_HOST_TEST
#include <stdint.h>
#ifndef OPENART_RECHECK_PIPELINE_ENABLED
#define OPENART_RECHECK_PIPELINE_ENABLED  (1)
#endif
#ifndef RECHECK_REL_FAIL_STREAK
#define RECHECK_REL_FAIL_STREAK  (3)
#endif
#ifndef RECHECK_REL_WINDOW_RADIUS
#define RECHECK_REL_WINDOW_RADIUS  (2)
#endif
#ifndef OPENMV_RECHECK_MAX_BOX
#define OPENMV_RECHECK_MAX_BOX  6
#define OPENMV_RECHECK_MAX_TNT  2
#endif
typedef struct
{
    uint8_t valid;
    uint8_t car_valid;
    float car_row;
    float car_col;
    int car_grid_row;
    int car_grid_col;
    uint8_t box_count;
    float box_row[OPENMV_RECHECK_MAX_BOX];
    float box_col[OPENMV_RECHECK_MAX_BOX];
    int box_grid_row[OPENMV_RECHECK_MAX_BOX];
    int box_grid_col[OPENMV_RECHECK_MAX_BOX];
    uint8_t tnt_count;
    float tnt_row[OPENMV_RECHECK_MAX_TNT];
    float tnt_col[OPENMV_RECHECK_MAX_TNT];
    int tnt_grid_row[OPENMV_RECHECK_MAX_TNT];
    int tnt_grid_col[OPENMV_RECHECK_MAX_TNT];
    uint32_t seq;
    uint32_t tick_ms;
} OpenmvRecheckSnapshot;
#else
#include "project_compile_switches.h"
#if OPENART_RECHECK_PIPELINE_ENABLED
#include "serial_uart.h"
#endif
#endif

#if OPENART_RECHECK_PIPELINE_ENABLED

#ifdef __cplusplus
extern "C" {
#endif

#define OPENMV_RECHECK_OBJ_BOX  (1u)
#define OPENMV_RECHECK_OBJ_TNT  (2u)

#define OPENMV_RECHECK_JUDGE_IGNORE           (0)
#define OPENMV_RECHECK_JUDGE_OK               (1)
#define OPENMV_RECHECK_JUDGE_FAIL_EXTRA       (2)
#define OPENMV_RECHECK_JUDGE_FAIL_EMPTY       (3)
#define OPENMV_RECHECK_JUDGE_FAIL_STILL_VIS   (4)
#define OPENMV_RECHECK_JUDGE_FAIL_NO_INTERSECT (5)

typedef struct
{
    uint8_t armed;
    uint32_t seq;
    uint8_t obj_kind;
    int8_t car_from_r;
    int8_t car_from_c;
    int8_t car_to_r;
    int8_t car_to_c;
    int8_t obj_from_r;
    int8_t obj_from_c;
    int8_t obj_to_r;
    int8_t obj_to_c;
    uint8_t expect_disappear_at_to;
} OpenmvRecheckPredCompact;

typedef struct
{
    uint8_t count;
    int8_t dr[2];
    int8_t dc[2];
} OpenmvRecheckExpectedSet;

#define OPENMV_RECHECK_MAX_PATH  (32)
#define OPENMV_RECHECK_MAX_SNAP  (128)
#define OPENMV_RECHECK_MAX_UNION (16)

void openmv_recheck_pred_publish(uint8_t obj_kind,
                                 int car_from_r, int car_from_c,
                                 int car_to_r, int car_to_c,
                                 int obj_from_r, int obj_from_c,
                                 int obj_to_r, int obj_to_c,
                                 uint8_t expect_disappear_at_to);
void openmv_recheck_pred_disarm(void);
void openmv_recheck_relcheck_analyze(const OpenmvRecheckSnapshot *snapshot);

int openmv_recheck_pred_expand(const OpenmvRecheckPredCompact *pred,
                               OpenmvRecheckExpectedSet *snaps,
                               int snaps_cap,
                               int8_t *union_dr,
                               int8_t *union_dc,
                               int union_cap,
                               int *union_n);
int openmv_recheck_match_pred(const OpenmvRecheckPredCompact *pred,
                              const OpenmvRecheckSnapshot *snapshot);

int openmv_recheck_mid_recover_is_requested(void);
int openmv_recheck_mid_recover_is_pending(void);
int openmv_recheck_mid_recover_is_blocking(void);
void openmv_recheck_mid_recover_mark_pending(void);
void openmv_recheck_mid_recover_clear(void);

#ifdef OPENMV_RECHECK_HOST_TEST
uint8_t openmv_recheck_fail_streak_get(void);
uint8_t openmv_recheck_pred_armed_get(void);
uint32_t openmv_recheck_pred_seq_get(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* OPENART_RECHECK_PIPELINE_ENABLED */

#endif

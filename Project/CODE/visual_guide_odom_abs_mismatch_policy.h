/* Compile-gated state helper; it does not select maps, actions, or motion parameters. */
#ifndef VISUAL_GUIDE_ODOM_ABS_MISMATCH_POLICY_H
#define VISUAL_GUIDE_ODOM_ABS_MISMATCH_POLICY_H

typedef struct {
    unsigned int stable_hits;
    float cluster_row;
    float cluster_col;
    float last_row;
    float last_col;
} VisualGuideOdomAbsSettleState;

static inline int visual_guide_odom_abs_mismatch_exceeds(
    float odom_row_1based,
    float odom_col_1based,
    float abs_row_1based,
    float abs_col_1based,
    float max_grid)
{
    float dr;
    float dc;

    if (max_grid <= 0.0f) {
        return 0;
    }
    dr = odom_row_1based - abs_row_1based;
    dc = odom_col_1based - abs_col_1based;
    return ((dr * dr) + (dc * dc)) > (max_grid * max_grid);
}

static inline int visual_guide_odom_abs_frames_stable(
    float row_a,
    float col_a,
    float row_b,
    float col_b,
    float max_grid)
{
    float dr;
    float dc;

    if (max_grid < 0.0f) {
        return 0;
    }
    dr = row_a - row_b;
    if (dr < 0.0f) {
        dr = -dr;
    }
    dc = col_a - col_b;
    if (dc < 0.0f) {
        dc = -dc;
    }
    return (dr <= max_grid) && (dc <= max_grid);
}

static inline void visual_guide_odom_abs_settle_reset(
    VisualGuideOdomAbsSettleState *state)
{
    if (state) {
        state->stable_hits = 0u;
        state->cluster_row = 0.0f;
        state->cluster_col = 0.0f;
        state->last_row = 0.0f;
        state->last_col = 0.0f;
    }
}

static inline int visual_guide_odom_abs_settle_record(
    VisualGuideOdomAbsSettleState *state,
    float row,
    float col,
    float settle_max_grid,
    unsigned int required_frames)
{
    if (!state || required_frames == 0u) {
        return 0;
    }

    if (state->stable_hits == 0u ||
        !visual_guide_odom_abs_frames_stable(state->cluster_row,
                                             state->cluster_col,
                                             row,
                                             col,
                                             settle_max_grid)) {
        state->cluster_row = row;
        state->cluster_col = col;
        state->last_row = row;
        state->last_col = col;
        state->stable_hits = 1u;
    } else {
        state->last_row = row;
        state->last_col = col;
        if (state->stable_hits < ~0u) {
            state->stable_hits++;
        }
    }

    return state->stable_hits >= required_frames;
}

static inline int visual_guide_odom_abs_live_stuck(
    int settle_ready,
    float odom_row_1based,
    float odom_col_1based,
    float abs_row_1based,
    float abs_col_1based,
    float start_row_1based,
    float start_col_1based,
    int start_valid,
    float max_grid)
{
    if (!settle_ready) {
        return 0;
    }
    if (start_valid &&
        !visual_guide_odom_abs_mismatch_exceeds(
            odom_row_1based,
            odom_col_1based,
            start_row_1based,
            start_col_1based,
            max_grid)) {
        return 0;
    }
    return visual_guide_odom_abs_mismatch_exceeds(
        odom_row_1based,
        odom_col_1based,
        abs_row_1based,
        abs_col_1based,
        max_grid);
}

static inline int visual_guide_odom_abs_mismatch_should_retry(
    unsigned int completed_retries,
    unsigned int max_retries)
{
    return completed_retries < max_retries;
}

static inline int visual_guide_odom_abs_mismatch_should_align_retry_start(
    int retreat_enabled,
    int align_enabled,
    int dry_run)
{
    return retreat_enabled && align_enabled && !dry_run;
}

static inline void visual_guide_odom_abs_mismatch_retreat_target_cm(
    float start_x_cm,
    float start_y_cm,
    float *retreat_x_cm,
    float *retreat_y_cm)
{
    if (retreat_x_cm) {
        *retreat_x_cm = start_x_cm;
    }
    if (retreat_y_cm) {
        *retreat_y_cm = start_y_cm;
    }
}

#endif

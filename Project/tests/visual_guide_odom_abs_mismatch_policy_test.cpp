#include <cassert>
#include <cmath>

#include "../CODE/visual_guide_odom_abs_mismatch_policy.h"

static void test_same_pose_does_not_exceed()
{
    assert(!visual_guide_odom_abs_mismatch_exceeds(8.0f, 7.0f, 8.0f, 7.0f, 1.50f));
}

static void test_wall_corner_case_exceeds()
{
    assert(visual_guide_odom_abs_mismatch_exceeds(8.0f, 7.0f, 6.96f, 10.81f, 1.50f));
}

static void test_threshold_is_euclidean()
{
    assert(!visual_guide_odom_abs_mismatch_exceeds(8.0f, 7.0f, 8.0f, 8.40f, 1.50f));
    assert(visual_guide_odom_abs_mismatch_exceeds(8.0f, 7.0f, 8.0f, 8.60f, 1.50f));
}

static void test_non_positive_threshold_never_triggers()
{
    assert(!visual_guide_odom_abs_mismatch_exceeds(1.0f, 1.0f, 9.0f, 9.0f, 0.0f));
    assert(!visual_guide_odom_abs_mismatch_exceeds(1.0f, 1.0f, 9.0f, 9.0f, -1.0f));
}

static void test_retry_budget_allows_exactly_max_retries()
{
    assert(visual_guide_odom_abs_mismatch_should_retry(0u, 2u));
    assert(visual_guide_odom_abs_mismatch_should_retry(1u, 2u));
    assert(!visual_guide_odom_abs_mismatch_should_retry(2u, 2u));
}

static void test_retreat_target_is_the_recorded_start()
{
    float retreat_x = 0.0f;
    float retreat_y = 0.0f;

    visual_guide_odom_abs_mismatch_retreat_target_cm(278.8f, 159.4f, &retreat_x, &retreat_y);
    assert(fabsf(retreat_x - 278.8f) < 0.001f);
    assert(fabsf(retreat_y - 159.4f) < 0.001f);
}

static void test_two_close_frames_settle()
{
    VisualGuideOdomAbsSettleState settle;

    visual_guide_odom_abs_settle_reset(&settle);
    assert(!visual_guide_odom_abs_settle_record(&settle, 6.96f, 10.81f, 0.10f, 2u));
    assert(visual_guide_odom_abs_settle_record(&settle, 6.98f, 10.79f, 0.10f, 2u));
    assert(fabsf(settle.cluster_row - 6.96f) < 0.001f);
    assert(fabsf(settle.cluster_col - 10.81f) < 0.001f);
}

static void test_jumping_frames_reset_settle()
{
    VisualGuideOdomAbsSettleState settle;

    visual_guide_odom_abs_settle_reset(&settle);
    assert(!visual_guide_odom_abs_settle_record(&settle, 6.96f, 10.81f, 0.10f, 2u));
    assert(!visual_guide_odom_abs_settle_record(&settle, 7.50f, 10.81f, 0.10f, 2u));
    assert(settle.stable_hits == 1u);
    assert(visual_guide_odom_abs_settle_record(&settle, 7.52f, 10.80f, 0.10f, 2u));
}

static void test_live_stuck_requires_stable_abs_and_large_odom_gap()
{
    assert(!visual_guide_odom_abs_live_stuck(0, 8.0f, 7.0f, 6.96f, 10.81f, 8.0f, 14.0f, 1, 1.50f));
    assert(!visual_guide_odom_abs_live_stuck(1, 6.96f, 10.81f, 6.96f, 10.81f, 8.0f, 14.0f, 1, 1.50f));
    assert(!visual_guide_odom_abs_live_stuck(1, 8.00f, 7.40f, 8.00f, 7.00f, 8.0f, 14.0f, 1, 1.50f));
    assert(visual_guide_odom_abs_live_stuck(1, 8.0f, 7.0f, 6.96f, 10.81f, 8.0f, 14.0f, 1, 1.50f));
}

static void test_live_stuck_ignores_start_lag_before_leaving_origin()
{
    assert(!visual_guide_odom_abs_live_stuck(1, 8.00f, 13.20f, 7.97f, 13.94f, 7.97f, 13.94f, 1, 1.50f));
    assert(visual_guide_odom_abs_live_stuck(1, 8.00f, 11.00f, 7.97f, 13.94f, 7.97f, 13.94f, 1, 1.50f));
}

static void test_retry_start_align_only_after_live_retreat()
{
    assert(!visual_guide_odom_abs_mismatch_should_align_retry_start(0, 1, 0));
    assert(!visual_guide_odom_abs_mismatch_should_align_retry_start(1, 0, 0));
    assert(!visual_guide_odom_abs_mismatch_should_align_retry_start(1, 1, 1));
    assert(visual_guide_odom_abs_mismatch_should_align_retry_start(1, 1, 0));
}

int main()
{
    test_same_pose_does_not_exceed();
    test_wall_corner_case_exceeds();
    test_threshold_is_euclidean();
    test_non_positive_threshold_never_triggers();
    test_retry_budget_allows_exactly_max_retries();
    test_retreat_target_is_the_recorded_start();
    test_two_close_frames_settle();
    test_jumping_frames_reset_settle();
    test_live_stuck_requires_stable_abs_and_large_odom_gap();
    test_live_stuck_ignores_start_lag_before_leaving_origin();
    test_retry_start_align_only_after_live_retreat();
    return 0;
}

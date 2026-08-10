#include <cassert>

#include "../CODE/visual_guide_diagonal_recheck_policy.h"
#include "../CODE/start_zone_integer_grid_align_policy.h"
#include "../CODE/visual_guide_odom_recheck_policy.h"

static void test_disabled_policy_preserves_every_bypass()
{
    VisualGuideOdomRecheckPolicy policy = {0u};

    for (unsigned int i = 0u; i < 10u; ++i) {
        assert(visual_guide_odom_recheck_should_bypass(&policy, 0, 3u));
        visual_guide_odom_recheck_record_bypass(&policy);
    }
}

static void test_limit_allows_exactly_three_odom_segments()
{
    VisualGuideOdomRecheckPolicy policy = {0u};

    for (unsigned int i = 0u; i < 3u; ++i) {
        assert(visual_guide_odom_recheck_should_bypass(&policy, 1, 3u));
        visual_guide_odom_recheck_record_bypass(&policy);
    }
    assert(!visual_guide_odom_recheck_should_bypass(&policy, 1, 3u));
}

static void test_visual_correction_starts_a_new_odom_streak()
{
    VisualGuideOdomRecheckPolicy policy = {0u};

    visual_guide_odom_recheck_record_bypass(&policy);
    visual_guide_odom_recheck_record_bypass(&policy);
    visual_guide_odom_recheck_record_bypass(&policy);
    assert(!visual_guide_odom_recheck_should_bypass(&policy, 1, 3u));

    visual_guide_odom_recheck_record_visual_correction(&policy);
    assert(policy.consecutive_odom_segments == 0u);
    assert(visual_guide_odom_recheck_should_bypass(&policy, 1, 3u));
}

static void test_non_bypass_decisions_do_not_increment_the_streak()
{
    VisualGuideOdomRecheckPolicy policy = {0u};

    assert(visual_guide_odom_recheck_should_bypass(&policy, 1, 3u));
    assert(policy.consecutive_odom_segments == 0u);
}

static void test_lifecycle_reset_does_not_leak_a_previous_task()
{
    VisualGuideOdomRecheckPolicy policy = {0u};

    visual_guide_odom_recheck_record_bypass(&policy);
    visual_guide_odom_recheck_record_bypass(&policy);
    visual_guide_odom_recheck_reset(&policy);

    assert(policy.consecutive_odom_segments == 0u);
    assert(visual_guide_odom_recheck_should_bypass(&policy, 1, 3u));
}

static void test_diagonal_segment_blocks_the_next_odom_bypass()
{
    VisualGuideDiagonalRecheckPolicy policy = {0};

    assert(visual_guide_diagonal_recheck_should_bypass(&policy, 1));
    visual_guide_diagonal_recheck_record_segment(&policy);
    assert(!visual_guide_diagonal_recheck_should_bypass(&policy, 1));

    visual_guide_diagonal_recheck_reset(&policy);
    assert(visual_guide_diagonal_recheck_should_bypass(&policy, 1));
}

static void test_start_zone_alignment_is_one_shot_and_not_used_by_dry_run()
{
    StartZoneIntegerGridAlignPolicy policy = {0u};

    assert(!start_zone_integer_grid_align_policy_should_run(&policy, 1, 0));
    start_zone_integer_grid_align_policy_record_pending(&policy);
    assert(!start_zone_integer_grid_align_policy_should_run(&policy, 1, 1));
    assert(start_zone_integer_grid_align_policy_should_run(&policy, 1, 0));

    start_zone_integer_grid_align_policy_clear_pending(&policy);
    assert(!start_zone_integer_grid_align_policy_should_run(&policy, 1, 0));
    start_zone_integer_grid_align_policy_record_pending(&policy);
    assert(!start_zone_integer_grid_align_policy_should_run(&policy, 0, 0));
}

int main()
{
    test_disabled_policy_preserves_every_bypass();
    test_limit_allows_exactly_three_odom_segments();
    test_visual_correction_starts_a_new_odom_streak();
    test_non_bypass_decisions_do_not_increment_the_streak();
    test_lifecycle_reset_does_not_leak_a_previous_task();
    test_diagonal_segment_blocks_the_next_odom_bypass();
    test_start_zone_alignment_is_one_shot_and_not_used_by_dry_run();
    return 0;
}

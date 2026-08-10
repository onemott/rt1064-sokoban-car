#ifndef VISUAL_GUIDE_ODOM_RECHECK_POLICY_H
#define VISUAL_GUIDE_ODOM_RECHECK_POLICY_H

typedef struct {
    unsigned int consecutive_odom_segments;
} VisualGuideOdomRecheckPolicy;

static inline int visual_guide_odom_recheck_should_bypass(
    const VisualGuideOdomRecheckPolicy *policy,
    int enabled,
    unsigned int max_consecutive_odom_segments)
{
    if (!enabled) {
        return 1;
    }
    if (!policy || max_consecutive_odom_segments == 0u) {
        return 0;
    }
    return policy->consecutive_odom_segments < max_consecutive_odom_segments;
}

static inline void visual_guide_odom_recheck_record_bypass(
    VisualGuideOdomRecheckPolicy *policy)
{
    if (policy && policy->consecutive_odom_segments < ~0u) {
        policy->consecutive_odom_segments++;
    }
}

static inline void visual_guide_odom_recheck_reset(
    VisualGuideOdomRecheckPolicy *policy)
{
    if (policy) {
        policy->consecutive_odom_segments = 0u;
    }
}

static inline void visual_guide_odom_recheck_record_visual_correction(
    VisualGuideOdomRecheckPolicy *policy)
{
    visual_guide_odom_recheck_reset(policy);
}

#endif

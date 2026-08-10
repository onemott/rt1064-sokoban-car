/* Compile-gated state helper; it does not select maps, actions, or motion parameters. */
#ifndef VISUAL_GUIDE_DIAGONAL_RECHECK_POLICY_H
#define VISUAL_GUIDE_DIAGONAL_RECHECK_POLICY_H

typedef struct {
    unsigned int pending;
} VisualGuideDiagonalRecheckPolicy;

static inline int visual_guide_diagonal_recheck_should_bypass(
    const VisualGuideDiagonalRecheckPolicy *policy,
    int enabled)
{
    if (!enabled) {
        return 1;
    }
    return policy && policy->pending == 0u;
}

static inline void visual_guide_diagonal_recheck_record_segment(
    VisualGuideDiagonalRecheckPolicy *policy)
{
    if (policy) {
        policy->pending = 1u;
    }
}

static inline void visual_guide_diagonal_recheck_reset(
    VisualGuideDiagonalRecheckPolicy *policy)
{
    if (policy) {
        policy->pending = 0u;
    }
}

#endif

#ifndef START_ZONE_INTEGER_GRID_ALIGN_POLICY_H
#define START_ZONE_INTEGER_GRID_ALIGN_POLICY_H

typedef struct {
    unsigned int pending;
} StartZoneIntegerGridAlignPolicy;

static inline int start_zone_integer_grid_align_policy_should_run(
    const StartZoneIntegerGridAlignPolicy *policy,
    int enabled,
    int dry_run)
{
    return enabled && !dry_run && policy && policy->pending != 0u;
}

static inline void start_zone_integer_grid_align_policy_record_pending(
    StartZoneIntegerGridAlignPolicy *policy)
{
    if (policy) {
        policy->pending = 1u;
    }
}

static inline void start_zone_integer_grid_align_policy_clear_pending(
    StartZoneIntegerGridAlignPolicy *policy)
{
    if (policy) {
        policy->pending = 0u;
    }
}

#endif

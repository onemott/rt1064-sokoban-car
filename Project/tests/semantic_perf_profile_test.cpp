#include <stdint.h>
#include <stdio.h>

#include "../CODE/semantic_perf_profile.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

void test_records_count_total_max_and_work() {
    SemanticPerfProfile profile;
    profile.reset();

    profile.record(SEMANTIC_PERF_SUBTASK_FULL, 7u, 11u);
    profile.record(SEMANTIC_PERF_SUBTASK_FULL, 3u, 5u);

    const SemanticPerfSample& sample =
        profile.sample(SEMANTIC_PERF_SUBTASK_FULL);
    expect(sample.calls == 2u, "record must count calls");
    expect(sample.total_ms == 10u, "record must accumulate elapsed time");
    expect(sample.max_ms == 7u, "record must retain the maximum elapsed time");
    expect(sample.work_units == 16u, "record must accumulate search work");
}

void test_cache_hits_are_separate_and_reset_is_complete() {
    SemanticPerfProfile profile;
    profile.reset();
    profile.record_cache_hit(SEMANTIC_PERF_GOAL_DISTANCE);
    profile.record(SEMANTIC_PERF_GOAL_DISTANCE, 2u, 1u);

    expect(profile.sample(SEMANTIC_PERF_GOAL_DISTANCE).cache_hits == 1u,
           "cache hits must be attributed to the correct metric");
    expect(profile.sample(SEMANTIC_PERF_SUBTASK_FULL).cache_hits == 0u,
           "metrics must not share cache-hit state");

    profile.reset();
    for (int i = 0; i < SEMANTIC_PERF_METRIC_COUNT; ++i) {
        const SemanticPerfSample& sample =
            profile.sample(static_cast<SemanticPerfMetric>(i));
        expect(sample.calls == 0u && sample.total_ms == 0u &&
                   sample.max_ms == 0u && sample.total_cycles == 0u &&
                   sample.max_cycles == 0u && sample.work_units == 0u &&
                   sample.cache_hits == 0u,
               "reset must clear every metric field");
    }
}

void test_cycle_aggregation() {
    SemanticPerfProfile profile;
    profile.reset();
    profile.record_cycles(SEMANTIC_PERF_SUBTASK_PLAYER_FLOOD, 120u, 3u);
    profile.record_cycles(SEMANTIC_PERF_SUBTASK_PLAYER_FLOOD, 80u, 2u);
    const SemanticPerfSample& sample =
        profile.sample(SEMANTIC_PERF_SUBTASK_PLAYER_FLOOD);
    expect(sample.calls == 2u, "cycle samples must count calls");
    expect(sample.total_cycles == 200u, "cycle samples must accumulate");
    expect(sample.max_cycles == 120u, "cycle samples must retain the maximum");
    expect(sample.work_units == 5u, "cycle samples must accumulate work");
}

void test_tick_delta_handles_uint32_wraparound() {
    const uint32_t start = 0xfffffffcu;
    const uint32_t end = 3u;
    expect(semantic_perf_elapsed_ms(start, end) == 7u,
           "tick delta must remain valid across uint32 wraparound");
}

}  // namespace

int main() {
    test_records_count_total_max_and_work();
    test_cache_hits_are_separate_and_reset_is_complete();
    test_cycle_aggregation();
    test_tick_delta_handles_uint32_wraparound();
    if (failures != 0) {
        printf("semantic_perf_profile_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("semantic_perf_profile_test: PASS\n");
    return 0;
}

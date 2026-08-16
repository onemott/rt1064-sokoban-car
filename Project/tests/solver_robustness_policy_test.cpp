#include <stdio.h>

#include "../CODE/solver_robustness_policy.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

void test_map_shape_rejects_unsupported_dimensions() {
    expect(solver_map_shape_supported(12, 16, 12, 16),
           "the supported board shape is accepted");
    expect(!solver_map_shape_supported(13, 16, 12, 16),
           "an oversized row count is rejected before fixed-grid search");
    expect(!solver_map_shape_supported(12, 17, 12, 16),
           "an oversized column count is rejected before fixed-grid search");
    expect(!solver_map_shape_supported(0, 16, 12, 16),
           "an empty board is rejected");
}

void test_search_termination_distinguishes_resource_exhaustion() {
    expect(solver_search_termination(true, true) ==
               SolverSearchTermination::SOLVED,
           "a found goal remains successful even if the pool became full later");
    expect(solver_search_termination(false, true) ==
               SolverSearchTermination::RESOURCE_EXHAUSTED,
           "pool exhaustion is not reported as mathematical unreachability");
    expect(solver_search_termination(false, false) ==
               SolverSearchTermination::UNREACHABLE,
           "an exhausted open set without pool loss is unreachable");
}

void test_failed_attempts_preserve_resource_exhaustion() {
    expect(solver_merge_failed_search_exhaustion(false, true, false),
           "a later unreachable result does not erase earlier exhaustion");
    expect(solver_merge_failed_search_exhaustion(false, false, true),
           "the final failed attempt reports its own exhaustion");
    expect(!solver_merge_failed_search_exhaustion(true, true, true),
           "a successful selected result is never resource exhausted");
    expect(!solver_merge_failed_search_exhaustion(false, false, false),
           "fully explored failures remain mathematical unreachability");
}

void test_complete_matching_can_ignore_unselected_unknown_edges() {
    expect(!solver_matching_blocked_by_resource_limit(4, 4, true),
           "a complete executable matching does not depend on an unknown edge");
    expect(solver_matching_blocked_by_resource_limit(3, 4, true),
           "an incomplete matching with unknown edges is resource limited");
    expect(!solver_matching_blocked_by_resource_limit(3, 4, false),
           "an incomplete fully explored matrix is genuinely infeasible");
}

void test_transition_history_rejects_only_repeated_staging_edges() {
    ClassicTransitionHistory history;
    ClassicTransitionKey first = {101u, 3, 4, 5, 4, 6};
    ClassicTransitionKey second = {101u, 3, 5, 6, 5, 7};
    ClassicTransitionKey changed_state = {202u, 3, 4, 5, 4, 6};

    expect(history.remember(first), "a new staging transition is accepted");
    expect(history.remember(second), "a distinct staging transition is accepted");
    expect(!history.remember(first), "a repeated transition is rejected before cycling");
    expect(history.remember(changed_state),
           "the same edge remains legal after the surrounding state changes");
    history.clear();
    expect(history.remember(first), "real progress clears the staging history");
}

}  // namespace

int main() {
    test_map_shape_rejects_unsupported_dimensions();
    test_search_termination_distinguishes_resource_exhaustion();
    test_failed_attempts_preserve_resource_exhaustion();
    test_complete_matching_can_ignore_unselected_unknown_edges();
    test_transition_history_rejects_only_repeated_staging_edges();
    if (failures != 0) {
        printf("solver_robustness_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("solver_robustness_policy_test: PASS\n");
    return 0;
}

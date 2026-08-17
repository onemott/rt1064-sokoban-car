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
    expect(solver_matching_termination(4, 4, true) ==
               SolverSearchTermination::SOLVED,
           "a complete known matching is solved despite unrelated unknown edges");
    expect(solver_matching_termination(3, 4, true) ==
               SolverSearchTermination::RESOURCE_EXHAUSTED,
           "an incomplete matrix with unknown edges is not an infeasibility proof");
    expect(solver_matching_termination(3, 4, false) ==
               SolverSearchTermination::UNREACHABLE,
           "an incomplete fully explored matrix is unreachable");
}

void test_cost_result_preserves_unknown_status() {
    const SolverCostResult finite =
        solver_cost_result(17, true, false, 999999);
    const SolverCostResult exhausted =
        solver_cost_result(999999, false, true, 999999);
    const SolverCostResult unreachable =
        solver_cost_result(999999, false, false, 999999);

    expect(finite.cost == 17 &&
               finite.termination == SolverSearchTermination::SOLVED,
           "a finite route cost is explicitly solved");
    expect(exhausted.termination ==
               SolverSearchTermination::RESOURCE_EXHAUSTED,
           "a failed bounded search preserves unknown status");
    expect(unreachable.termination == SolverSearchTermination::UNREACHABLE,
           "a fully explored failed route is explicitly unreachable");
}

void test_unknown_edges_are_not_hard_unreachable() {
    expect(solver_edge_is_hard_unreachable(
               SolverSearchTermination::UNREACHABLE),
           "a fully explored failure is hard unreachable");
    expect(!solver_edge_is_hard_unreachable(
               SolverSearchTermination::RESOURCE_EXHAUSTED),
           "resource exhaustion cannot justify destructive recovery");
}

void test_two_chain_steps_require_distinct_resources() {
    expect(!solver_two_requirements_have_distinct_resources(0x1u, 0x1u),
           "one bomb cannot prove a two-wall chain");
    expect(solver_two_requirements_have_distinct_resources(0x3u, 0x1u),
           "the first wall may use a second bomb and preserve the sole second resource");
    expect(solver_two_requirements_have_distinct_resources(0x1u, 0x2u),
           "two disjoint bomb sources prove the two-wall chain");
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

void test_planning_state_history_distinguishes_novel_staging() {
    ClassicPlanningStateHistory history;
    expect(history.remember(0x100000001ULL),
           "the first planning state is novel");
    expect(history.remember(0x200000001ULL),
           "a new box configuration is planning progress");
    expect(!history.remember(0x100000001ULL),
           "a repeated planning state is a stall cycle");
    history.clear();
    expect(history.remember(0x100000001ULL),
           "delivery or bomb progress starts a fresh state epoch");

    for (int i = 0; i < ClassicPlanningStateHistory::CAPACITY; ++i) {
        expect(history.remember(0x300000000ULL + (uint64_t)i),
               "capacity fill accepts novel planning states");
    }
    expect(history.remember(0x900000001ULL),
           "a full history evicts old states instead of treating all novelty as a cycle");
}

}  // namespace

int main() {
    test_map_shape_rejects_unsupported_dimensions();
    test_search_termination_distinguishes_resource_exhaustion();
    test_failed_attempts_preserve_resource_exhaustion();
    test_complete_matching_can_ignore_unselected_unknown_edges();
    test_cost_result_preserves_unknown_status();
    test_unknown_edges_are_not_hard_unreachable();
    test_two_chain_steps_require_distinct_resources();
    test_transition_history_rejects_only_repeated_staging_edges();
    test_planning_state_history_distinguishes_novel_staging();
    if (failures != 0) {
        printf("solver_robustness_policy_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("solver_robustness_policy_test: PASS\n");
    return 0;
}

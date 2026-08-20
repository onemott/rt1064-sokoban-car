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

void test_map_text_validation_rejects_silent_truncation_inputs() {
    const SolverMapValidationResult valid = solver_validate_map_text(
        "#####\n#@$.#\n#####\n", 12, 16, 16, 16, 16);
    expect(valid.valid() && valid.rows == 3 && valid.cols == 5,
           "a rectangular map with one player is accepted");

    expect(solver_validate_map_text(
               "#####\n#@$.#\n####\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::RAGGED_ROWS,
           "ragged rows are rejected instead of padded into floor cells");
    expect(solver_validate_map_text(
               "#####\n#-$.#\n#####\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::PLAYER_COUNT,
           "a missing player cannot silently start at coordinate zero");
    expect(solver_validate_map_text(
               "#####\n#@@-#\n#####\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::PLAYER_COUNT,
           "multiple players are rejected instead of accepting the last one");
    expect(solver_validate_map_text(
               "######\n#@$$.#\n######\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::TOO_MANY_BOXES_FOR_TARGETS,
           "more boxes than targets is rejected before planning");
    expect(solver_validate_map_text(
               "######\n#@AA0#\n######\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::DUPLICATE_BOX_ID,
           "duplicate declared box identities cannot alias physical objects");
    expect(solver_validate_map_text(
               "######\n#@A00#\n######\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::DUPLICATE_TARGET_ID,
           "duplicate declared target identities are rejected");
    expect(solver_validate_map_text(
               "#######\n#@$$..#\n#######\n", 12, 16, 1, 16, 16).error ==
               SolverMapValidationError::BOX_CAPACITY,
           "object overflow is rejected instead of truncating the registry");
    expect(solver_anonymous_entity_id(0) == 'a' &&
               solver_anonymous_entity_id(15) == 'p',
           "anonymous objects receive unique IDs across all supported slots");

    expect(solver_validate_map_text(
               "#####\n#@K.#\n#####\n", 12, 16, 16, 16, 16).error ==
               SolverMapValidationError::UNKNOWN_SYMBOL,
           "unknown recognition symbols are rejected instead of becoming floor");
    expect(solver_map_char_supported('#') &&
               solver_map_char_supported('-') &&
               solver_map_char_supported(' ') &&
               !solver_map_char_supported('K') &&
               !solver_map_char_supported('\t'),
           "the parser and validator expose one explicit map alphabet");
}

void test_level_verify_uncover_step_uses_current_map_geometry() {
    int from_row = -2;
    int from_col = -2;
    int to_row = -2;
    int to_col = -2;

    expect(solver_level_verify_pick_uncover_step(
               "######\n#@-$$#\n##.--#\n######\n",
               12, 16, &from_row, &from_col, &to_row, &to_col) &&
               from_row == 1 && from_col == 1 &&
               to_row == 1 && to_col == 2,
           "a two-box one-dest map uncovers the first inner empty neighbor");

    expect(!solver_level_verify_pick_uncover_step(
               "######\n#@$.$#\n#$#-##\n######\n",
               12, 16, &from_row, &from_col, &to_row, &to_col),
           "a dest or box neighbor is not treated as an uncover cell");

    expect(!solver_level_verify_pick_uncover_step(
               "#####\n#@$.#\n#####\n",
               12, 16, &from_row, &from_col, &to_row, &to_col),
           "a balanced box-target map is not an uncover case");

    expect(!solver_level_verify_pick_uncover_step(
               "######\n#@@$.#\n#$-###\n######\n",
               12, 16, &from_row, &from_col, &to_row, &to_col),
           "multiple players stay rejected instead of picking an uncover step");
}

void test_subtask_cache_requires_complete_canonical_key() {
    const uint16_t obstacles_a[] = {0x0102u, 0x0304u};
    const uint16_t obstacles_b[] = {0x0102u, 0x0305u};
    const uint32_t targets_a[] = {0x01020304u, 0x05060708u};
    const uint32_t targets_b[] = {0x01020304u, 0x05060709u};

    expect(solver_exact_u16_sequence_equal(obstacles_a, 2,
                                           obstacles_a, 2),
           "identical canonical obstacle keys match");
    expect(!solver_exact_u16_sequence_equal(obstacles_a, 2,
                                            obstacles_b, 2),
           "a hash collision cannot hide different obstacle geometry");
    expect(!solver_exact_u16_sequence_equal(obstacles_a, 2,
                                            obstacles_a, 1),
           "a canonical key count is part of the cache identity");
    expect(solver_exact_u32_sequence_equal(targets_a, 2,
                                           targets_a, 2) &&
               !solver_exact_u32_sequence_equal(targets_a, 2,
                                                targets_b, 2),
           "target availability and type state are compared exactly");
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
    test_map_text_validation_rejects_silent_truncation_inputs();
    test_level_verify_uncover_step_uses_current_map_geometry();
    test_subtask_cache_requires_complete_canonical_key();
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

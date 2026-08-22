#include <stdio.h>

#include "../CODE/semantic_action_scheduler.h"
#include "../CODE/target_entry_policy.h"

namespace {

/** Minimal action kinds used to exercise common PUSH prefix discovery. */
enum class TestActionType {
    MOVE,
    PUSH
};

/** Grid coordinate carried by a synthetic candidate action. */
struct TestPoint {
    int x;
    int y;
};

/** Candidate action shape required by the generic prefix policy. */
struct TestAction {
    TestActionType type;
    TestPoint pos;
    TestPoint player_to;
};

/** One runtime-input policy row and its semantic invariant. */
struct PolicyCase {
    const char* name;
    int observation_distance;
    int push_distance;
    int required_bomb_distance;
    int optional_bomb_distance;
    int candidate_count;
    int successful_candidate_count;
    bool unknown_target_at_landing;
    SemanticActionKind expected;
};

int failures = 0;

/** Records a policy failure without aborting the remaining data rows. */
void expect_case(bool condition, const char* name) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", name);
    }
}

/** Builds a feasible rank unless the supplied distance is negative. */
SemanticActionRank make_rank(SemanticActionKind kind, int distance) {
    SemanticActionRank value;
    value.kind = kind;
    value.feasible = distance >= 0;
    value.total_vehicle_distance = distance;
    value.mixed_score = distance >= 0 ? distance * 3 : 0;
    value.turns = distance >= 0 ? distance % 3 : 0;
    return value;
}

/** Derives common-prefix consensus from two independently routed paths. */
bool common_push_consensus(const PolicyCase& policy_case) {
    const TestAction route_a[] = {
        {TestActionType::MOVE, {2, 1}, {2, 1}},
        {TestActionType::PUSH, {2, 3}, {2, 2}},
        {TestActionType::MOVE, {3, 2}, {3, 2}},
        {TestActionType::PUSH, {2, 4}, {2, 3}},
    };
    const TestAction route_b[] = {
        {TestActionType::MOVE, {1, 2}, {1, 2}},
        {TestActionType::PUSH, {2, 3}, {2, 2}},
        {TestActionType::MOVE, {1, 3}, {1, 3}},
        {TestActionType::PUSH, {3, 3}, {2, 3}},
    };
    int common_push_count = 0;
    int common_action_count = 0;
    const bool has_common_push = semantic_find_common_push_prefix(
        route_a,
        static_cast<int>(sizeof(route_a) / sizeof(route_a[0])),
        route_b,
        static_cast<int>(sizeof(route_b) / sizeof(route_b[0])),
        TestActionType::PUSH,
        &common_push_count,
        &common_action_count);
    return has_common_push && common_action_count > 0 &&
           semantic_uncertain_prefix_has_consensus(
               policy_case.candidate_count,
               policy_case.successful_candidate_count,
               common_push_count,
               1);
}

/** Applies the real target-entry rule to the common PUSH landing cell. */
bool common_push_landing_is_safe(const PolicyCase& policy_case) {
    TargetEntryBoxState box = {{2, 2}, 0, true, true};
    TargetEntryTargetState target = {
        {2, 3},
        TARGET_ENTRY_UNKNOWN_TYPE,
        policy_case.unknown_target_at_landing,
        false,
    };
    const TargetEntryPush push = {{2, 2}, {2, 3}};
    const bool valid = target_entry_validate_push_sequence(
        &box,
        1,
        &target,
        policy_case.unknown_target_at_landing ? 1 : 0,
        &push,
        1);
    return valid && box.active;
}

/** Exercises consensus, landing safety, and four-kind global precedence. */
void test_data_driven_phase1_policy() {
    const PolicyCase cases[] = {
        {"common PUSH candidate", 8, 6, -1, -1, 2, 2, false,
         SemanticActionKind::PUSH_BOX},
        {"complete candidate consensus", 8, 6, -1, -1, 3, 2, false,
         SemanticActionKind::OBSERVE},
        {"unknown target landing", 8, 6, -1, -1, 2, 2, true,
         SemanticActionKind::OBSERVE},
        {"shorter optional bomb", 8, 6, 5, 4, 2, 2, false,
         SemanticActionKind::BOMB_OPTIONAL},
        {"equal unrelated actions", 6, 6, 6, 6, 2, 2, false,
         SemanticActionKind::OBSERVE},
        {"current-cell observation", 0, 1, 1, 1, 2, 2, false,
         SemanticActionKind::OBSERVE},
    };

    for (int i = 0; i < static_cast<int>(sizeof(cases) / sizeof(cases[0])); ++i) {
        const PolicyCase& policy_case = cases[i];
        SemanticPhase1ActionSet actions;
        actions.observation = make_rank(
            SemanticActionKind::OBSERVE,
            policy_case.observation_distance);
        actions.push = make_rank(
            SemanticActionKind::PUSH_BOX,
            policy_case.push_distance);
        actions.bomb_required = make_rank(
            SemanticActionKind::BOMB_REQUIRED,
            policy_case.required_bomb_distance);
        actions.bomb_optional = make_rank(
            SemanticActionKind::BOMB_OPTIONAL,
            policy_case.optional_bomb_distance);
        actions.push_has_complete_consensus = common_push_consensus(policy_case);
        actions.push_landing_safe = common_push_landing_is_safe(policy_case);

        const SemanticActionRank selected = semantic_select_phase1_action(actions);
        expect_case(selected.kind == policy_case.expected, policy_case.name);
    }

    const SemanticActionRank startup_selected =
        semantic_select_phase1_observe_push(
            true,
            9,
            true,
            7,
            21,
            true,
            true);
    expect_case(startup_selected.kind == SemanticActionKind::PUSH_BOX,
                "startup Pre-ID includes the safe PUSH competitor");
}

/** Optional bombs enter Phase 1 only with a strict complete-route saving. */
void test_optional_bomb_complete_route_gate() {
    const int infinite_distance = 999999;

    SemanticActionRank shorter = semantic_make_optional_bomb_action_rank(
        true, 30, true, 3, 20, infinite_distance);
    expect_case(shorter.kind == SemanticActionKind::BOMB_OPTIONAL &&
                    shorter.feasible &&
                    shorter.total_vehicle_distance == 3,
                "shorter complete optional-bomb route is schedulable");

    SemanticActionRank equal = semantic_make_optional_bomb_action_rank(
        true, 30, true, 5, 25, infinite_distance);
    expect_case(!equal.feasible,
                "equal complete optional-bomb route is rejected");

    SemanticActionRank longer = semantic_make_optional_bomb_action_rank(
        true, 30, true, 7, 25, infinite_distance);
    expect_case(!longer.feasible,
                "longer complete optional-bomb route is rejected");

    SemanticActionRank incomplete_after =
        semantic_make_optional_bomb_action_rank(
            true, 30, false, 3, 20, infinite_distance);
    expect_case(!incomplete_after.feasible,
                "unproven post-bomb continuation is rejected");

    SemanticActionRank incomplete_baseline =
        semantic_make_optional_bomb_action_rank(
            false, 30, true, 3, 20, infinite_distance);
    expect_case(!incomplete_baseline.feasible,
                "unproven baseline cannot authorize an optional bomb");

    SemanticPhase1ActionSet actions;
    actions.observation = make_rank(SemanticActionKind::OBSERVE, 8);
    actions.bomb_optional = shorter;
    expect_case(semantic_select_phase1_action(actions).kind ==
                    SemanticActionKind::BOMB_OPTIONAL,
                "profitable optional bomb competes in the global action set");

    actions.observation = make_rank(SemanticActionKind::OBSERVE, 0);
    expect_case(semantic_select_phase1_action(actions).kind ==
                    SemanticActionKind::OBSERVE,
                "current-cell observation still precedes an unrelated bomb");
}

/** Complete suffix proof counts driven cells, not quarter-turn tie-breaks. */
void test_optional_bomb_suffix_uses_vehicle_distance_only() {
    const int infinite_distance = 999999;
    expect_case(semantic_observation_suffix_vehicle_total(
                    12, 7, infinite_distance) == 19,
                "observation suffix adds only the next driven distance");
    expect_case(semantic_observation_suffix_vehicle_total(
                    infinite_distance - 2,
                    3,
                    infinite_distance) == infinite_distance,
                "observation suffix vehicle distance saturates safely");
}

}  // namespace

/** Runs all data rows and returns a conventional host-test status. */
int main() {
    test_data_driven_phase1_policy();
    test_optional_bomb_complete_route_gate();
    test_optional_bomb_suffix_uses_vehicle_distance_only();
    if (failures != 0) {
        printf("semantic_phase1_policy_integration_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("semantic_phase1_policy_integration_test: PASS "
           "(6 policy cases + 1 startup regression)\n");
    return 0;
}

#include <stdio.h>

#include "../CODE/semantic_action_scheduler.h"

namespace {

int failures = 0;

void expect(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        printf("FAIL: %s\n", message);
    }
}

SemanticActionRank rank(SemanticActionKind kind,
                        int distance,
                        int mixed,
                        int turns,
                        int order) {
    SemanticActionRank value;
    value.kind = kind;
    value.feasible = true;
    value.total_vehicle_distance = distance;
    value.mixed_score = mixed;
    value.turns = turns;
    value.stable_primary = order;
    return value;
}

enum class PrefixActionType {
    MOVE,
    PUSH
};

struct PrefixPoint {
    int x;
    int y;
};

struct PrefixAction {
    PrefixActionType type;
    PrefixPoint pos;
    PrefixPoint player_to;
};

void test_total_distance_is_primary() {
    const SemanticActionRank shorter_optional = rank(
        SemanticActionKind::BOMB_OPTIONAL, 8, 900, 9, 9);
    const SemanticActionRank longer_required = rank(
        SemanticActionKind::BOMB_REQUIRED, 9, 0, 0, 0);
    expect(semantic_action_rank_better(shorter_optional, longer_required),
           "shorter complete car route beats a longer category label");
}

void test_progress_outcome_preserves_failure_and_allows_repetition() {
    expect(semantic_progress_action_taken(
               SemanticProgressOutcome::ACTION_TAKEN),
           "an executed scheduler action is reported explicitly");
    expect(!semantic_progress_action_taken(
               SemanticProgressOutcome::NONE),
           "no candidate is distinct from an executed action");
    expect(semantic_progress_execution_failed(
               SemanticProgressOutcome::EXECUTION_FAILED),
           "execution failure is distinct from a scheduler no-op");

    const SemanticActionRank push = rank(
        SemanticActionKind::PUSH_BOX, 4, 0, 0, 0);
    SemanticActionRank empty;
    expect(semantic_action_rank_better(push, empty) &&
           semantic_action_rank_better(push, empty),
           "the same shortest action kind may win consecutive decisions");
}

void test_known_pair_completion_uses_observation_tail_distance() {
    expect(semantic_complete_pair_precedes_prefix(
               true, 4, 2,
               true, 1, 8,
               1000),
           "a safe complete pair wins when action plus observation tail is shorter");
    expect(!semantic_complete_pair_precedes_prefix(
               true, 7, 5,
               true, 1, 2,
               1000),
           "a short prefix remains preferred when it leads into nearby recognition");
    expect(!semantic_complete_pair_precedes_prefix(
               false, 1, 1,
               true, 5, 5,
               1000),
           "an unsafe complete route cannot win on distance");
    expect(!semantic_complete_pair_precedes_prefix(
               true, 4, 2,
               true, 3, 3,
               1000),
           "an equal one-step cost keeps the conservative prefix");
}

void test_known_pair_selects_any_safe_push_checkpoint() {
    SemanticPushCheckpointRank first;
    first.feasible = true;
    first.action_distance = 1;
    first.observation_tail = 8;
    first.action_count = 2;

    SemanticPushCheckpointRank middle;
    middle.feasible = true;
    middle.action_distance = 3;
    middle.observation_tail = 2;
    middle.action_count = 5;

    SemanticPushCheckpointRank complete;
    complete.feasible = true;
    complete.completes_pair = true;
    complete.action_distance = 6;
    complete.observation_tail = 4;
    complete.action_count = 8;

    expect(semantic_push_checkpoint_better(middle, first, 999999),
           "a multi-segment checkpoint may beat the first push segment");
    expect(semantic_push_checkpoint_better(middle, complete, 999999),
           "a safe middle checkpoint may beat direct completion");

    complete.action_distance = 4;
    complete.observation_tail = 0;
    expect(semantic_push_checkpoint_better(complete, middle, 999999),
           "direct completion wins when its action plus recognition tail is shorter");

    complete.action_distance = 3;
    complete.observation_tail = 2;
    expect(!semantic_push_checkpoint_better(complete, middle, 999999),
           "an equal completion total keeps the earlier safe checkpoint");
}

void test_checkpoint_includes_remaining_vehicle_work() {
    SemanticPushCheckpointRank prefix;
    prefix.feasible = true;
    prefix.action_distance = 2;
    prefix.observation_tail = 1;
    prefix.remaining_vehicle_distance = 12;

    SemanticPushCheckpointRank complete;
    complete.feasible = true;
    complete.completes_pair = true;
    complete.action_distance = 7;
    complete.observation_tail = 0;
    complete.remaining_vehicle_distance = 2;

    expect(semantic_push_checkpoint_better(
               complete, prefix, 999999),
           "completion can win when its full remaining vehicle route is shorter");
}

void test_uncertain_prefix_only_competes_with_complete_checkpoints() {
    expect(!semantic_checkpoint_competes_with_uncertain_prefix(true, false),
           "an incomplete known checkpoint cannot displace an unknown prefix");
    expect(semantic_checkpoint_competes_with_uncertain_prefix(true, true),
           "a complete known checkpoint may compete with an unknown prefix");
    expect(semantic_checkpoint_competes_with_uncertain_prefix(false, false),
           "without an unknown prefix partial progress remains eligible");
}

void test_unrelated_action_kinds_use_neutral_tie_breaks() {
    const SemanticActionRank push = rank(
        SemanticActionKind::PUSH_BOX, 10, 30, 2, 4);
    const SemanticActionRank observe = rank(
        SemanticActionKind::OBSERVE, 10, 20, 2, 1);
    const SemanticActionRank bomb = rank(
        SemanticActionKind::BOMB_REQUIRED, 10, 25, 2, 0);
    expect(semantic_action_rank_better(observe, push),
           "a lower mixed score beats an unrelated action kind");
    expect(semantic_action_rank_better(bomb, push),
           "a solving-bomb label does not lose to an unrelated push");

    const SemanticActionRank cheaper_mixed_bomb = rank(
        SemanticActionKind::BOMB_REQUIRED, 10, 0, 0, 0);
    const SemanticActionRank expensive_mixed_push = rank(
        SemanticActionKind::PUSH_BOX, 10, 100, 9, 9);
    expect(semantic_action_rank_better(cheaper_mixed_bomb,
                                       expensive_mixed_push),
           "mixed score decides an unrelated equal-distance comparison");
    expect(!semantic_action_rank_better(expensive_mixed_push,
                                        cheaper_mixed_bomb),
           "action kind cannot reverse the neutral mixed-score result");

    SemanticActionRank lower_mixed = push;
    lower_mixed.mixed_score = 19;
    expect(semantic_action_rank_better(lower_mixed, push),
           "mixed score breaks equal distance");
    SemanticActionRank lower_turns = push;
    lower_turns.turns = 1;
    expect(semantic_action_rank_better(lower_turns, push),
           "turns break equal distance and mixed score");
    SemanticActionRank lower_order = push;
    lower_order.stable_primary = 3;
    expect(semantic_action_rank_better(lower_order, push),
           "stable order is the final deterministic tie break");
}

void test_bomb_priority_requires_a_matching_object_relationship() {
    const uint32_t affected = (1u << 2) | (1u << 5);
    expect(semantic_related_bomb_precedes_action(
               SemanticActionKind::BOMB_OPTIONAL, affected, 2),
           "an optimization bomb precedes the object it improves");
    expect(semantic_related_bomb_precedes_action(
               SemanticActionKind::BOMB_REQUIRED, affected, 5),
           "a solving bomb precedes the object it unlocks");
    expect(!semantic_related_bomb_precedes_action(
               SemanticActionKind::BOMB_REQUIRED, affected, 1),
           "a solving bomb has no forced priority over an unrelated object");
    expect(!semantic_related_bomb_precedes_action(
               SemanticActionKind::OBSERVE, affected, 2),
           "a non-bomb action cannot acquire bomb dependency priority");
}

void test_observation_bomb_relationship_uses_the_current_object() {
    expect(semantic_observation_bomb_is_related(
               SemanticActionKind::BOMB_OPTIONAL, true, 5, true, 3, 999999),
           "an optimization bomb is related when it shortens this observation");
    expect(!semantic_observation_bomb_is_related(
               SemanticActionKind::BOMB_OPTIONAL, true, 5, true, 5, 999999),
           "suffix-only savings cannot preempt an unchanged current observation");
    expect(semantic_observation_bomb_is_related(
               SemanticActionKind::BOMB_REQUIRED, false, 999999,
               true, 8, 999999),
           "a solving bomb is related when it unlocks this observation");
    expect(!semantic_observation_bomb_is_related(
               SemanticActionKind::BOMB_REQUIRED, false, 999999,
               false, 999999, 999999),
           "a solving-bomb label alone does not establish a dependency");
}

void test_observation_gate() {
    expect(!semantic_action_precedes_observation(
               SemanticActionKind::PUSH_BOX, 0, true, 0),
           "current observation cannot be displaced");
    expect(!semantic_action_precedes_observation(
               SemanticActionKind::PUSH_BOX, 5, true, 5),
           "an unrelated push cannot displace an equal-distance observation");
    expect(!semantic_action_precedes_observation(
               SemanticActionKind::BOMB_OPTIONAL, 5, true, 5),
           "optional bomb must be strictly shorter than observation");
    expect(semantic_action_precedes_observation(
               SemanticActionKind::BOMB_REQUIRED, 5, false, 0),
           "required bomb may unlock an unreachable observation");
}

void test_uncertain_prefix_requires_complete_consensus() {
    expect(semantic_uncertain_prefix_has_consensus(3, 3, 1, 1),
           "all possible targets may authorize a shared push prefix");
    expect(!semantic_uncertain_prefix_has_consensus(3, 2, 1, 1),
           "a failed target candidate cannot be ignored");
    expect(!semantic_uncertain_prefix_has_consensus(1, 1, 1, 1),
           "one target is not an ambiguity consensus");
    expect(!semantic_uncertain_prefix_has_consensus(3, 3, 0, 1),
           "agreement before the first push does not authorize movement");
}

void test_competing_action_gate() {
    expect(semantic_competing_action_distance_gate(8, true, 5) == 5,
           "a shorter push tightens the bomb distance gate");
    expect(semantic_competing_action_distance_gate(8, true, 8) == 8,
           "an equal push keeps the shared tie distance");
    expect(semantic_competing_action_distance_gate(8, false, 3) == 8,
           "an infeasible push cannot constrain other actions");
}

void test_observation_rank_uses_reachable_vehicle_distance() {
    const SemanticObservationRank reachable_farther_object =
        semantic_make_observation_rank(true, 4, 9, 1, 3);
    const SemanticObservationRank reachable_nearer_object =
        semantic_make_observation_rank(true, 7, 2, 0, 1);
    const SemanticObservationRank blocked_nearest_object =
        semantic_make_observation_rank(false, 999999, 1, 0, 0);

    expect(semantic_observation_rank_better(reachable_farther_object,
                                            reachable_nearer_object),
           "observation uses legal vehicle distance before object distance");
    expect(semantic_observation_rank_better(reachable_nearer_object,
                                            blocked_nearest_object),
           "a reachable observation beats a nearer blocked object");

    const SemanticObservationRank more_information =
        semantic_make_observation_rank(true, 4, 9, 2, 4);
    expect(semantic_observation_rank_better(more_information,
                                            reachable_farther_object),
           "information gain breaks equal observation distance");
}

void test_observation_rank_prefers_current_heading_at_same_position() {
    SemanticObservationRank facing_current_heading =
        semantic_make_observation_rank(true, 0, 1, 1, 8);
    SemanticObservationRank requires_turn =
        semantic_make_observation_rank(true, 0, 1, 1, 1);
    facing_current_heading.turn_quarters = 0;
    requires_turn.turn_quarters = 1;

    expect(semantic_observation_rank_better(facing_current_heading,
                                            requires_turn),
           "same-position observation keeps the current heading first");
    expect(!semantic_observation_rank_better(requires_turn,
                                             facing_current_heading),
           "stable object order cannot force an avoidable turn away");
}

void test_observation_rank_uses_turns_only_after_vehicle_distance() {
    SemanticObservationRank shorter_with_uturn =
        semantic_make_observation_rank(true, 4, 1, 1, 0);
    SemanticObservationRank one_step_farther_straight =
        semantic_make_observation_rank(true, 5, 1, 1, 1);
    shorter_with_uturn.turn_quarters = 2;
    one_step_farther_straight.turn_quarters = 0;

    expect(semantic_observation_rank_better(shorter_with_uturn,
                                            one_step_farther_straight),
           "shorter vehicle travel wins even when it needs more rotation");
    expect(!semantic_observation_rank_better(one_step_farther_straight,
                                             shorter_with_uturn),
           "fewer turns cannot justify extra vehicle distance");
}

void test_observation_station_uses_vehicle_distance_before_turns() {
    expect(semantic_observation_station_better(
               1, 2,
               2, 0),
           "a one-grid station beats a straighter two-grid station");
    expect(!semantic_observation_station_better(
               2, 0,
               1, 2),
           "station turns only break equal-distance ties");
    expect(semantic_observation_station_better(
               2, 1,
               2, 2),
           "equal-distance observation stations prefer fewer turns");
}

void test_observation_vehicle_cost_excludes_turns() {
    expect(semantic_observation_vehicle_cost(2, 999999) == 2,
           "vehicle cost counts only traveled grid distance");
    expect(semantic_observation_vehicle_cost(999999, 999999) == 999999,
           "unreachable observation distance remains infinite");
}

void test_motion_direction_metric_ignores_segment_length() {
    int previous_direction = -1;
    expect(semantic_record_motion_direction(5, &previous_direction) == 0,
           "the first physical direction does not count as a turn");
    expect(semantic_record_motion_direction(5, &previous_direction) == 0,
           "same-direction segments of different lengths stay one direction");
    expect(semantic_record_motion_direction(7, &previous_direction) == 1,
           "a real direction change contributes one turn");
}

void test_observation_turn_heading_commit_semantics() {
    SemanticHeading committed = SemanticHeading::DOWN;
    /* A combined move may finish the physical turn before this call, so
     * rotated=false still commits the heading that was actually reached. */
    expect(semantic_commit_heading_after_turn(
               SemanticHeading::UP,
               SemanticHeading::LEFT,
               false,
               &committed),
           "already-facing target (no physical turn) is accepted");
    expect(committed == SemanticHeading::LEFT,
           "already-facing target commits the observed heading");

    expect(semantic_commit_heading_after_turn(
               SemanticHeading::UP,
               SemanticHeading::RIGHT,
               true,
               &committed),
           "a successful physical turn is accepted");
    expect(committed == SemanticHeading::RIGHT,
           "a successful physical turn commits the target heading");

    expect(!semantic_commit_heading_after_turn(
               SemanticHeading::UP,
               SemanticHeading::LEFT,
               true,
               NULL),
           "null output pointer is rejected");
}

void test_map_player_marker_is_separate_from_replay_heading() {
    expect(semantic_map_char_is_player('@'),
           "map input recognizes @ as the car");
    expect(!semantic_map_char_is_player('^') &&
           !semantic_map_char_is_player('|') &&
           !semantic_map_char_is_player('v') &&
           !semantic_map_char_is_player('<') &&
           !semantic_map_char_is_player('>'),
           "replay heading glyphs remain invalid as map car markers");
    expect(semantic_heading_char(SemanticHeading::UP) == '^' &&
           semantic_heading_char(SemanticHeading::DOWN) == 'v' &&
           semantic_heading_char(SemanticHeading::LEFT) == '<' &&
           semantic_heading_char(SemanticHeading::RIGHT) == '>',
           "replay renders all four requested heading glyphs");
    expect(semantic_heading_turn_quarters(SemanticHeading::UP,
                                          SemanticHeading::RIGHT) == 1 &&
           semantic_heading_turn_quarters(SemanticHeading::UP,
                                          SemanticHeading::DOWN) == 2,
           "observation planning counts quarter turns");
}

void test_bomb_role_uses_complete_feasibility_and_gain() {
    expect(semantic_classify_bomb_action(false, true, false, 0, 6) ==
               SemanticActionKind::BOMB_REQUIRED,
           "a blast that restores a complete solution is required");
    expect(semantic_classify_bomb_action(false, false, true, 0, 6) ==
               SemanticActionKind::BOMB_REQUIRED,
           "a proven multi-bomb chain step is required");
    expect(semantic_classify_bomb_action(true, true, false, 6, 6) ==
               SemanticActionKind::BOMB_OPTIONAL,
           "a feasible blast meeting net gain is optional");
    expect(semantic_classify_bomb_action(true, true, false, 5, 6) ==
               SemanticActionKind::NONE,
           "an optional blast below net gain is rejected");
    expect(semantic_classify_bomb_action(true, false, false, 100, 6) ==
               SemanticActionKind::NONE,
           "a blast without a complete suffix is rejected");
}

void test_heuristic_cost_is_not_a_complete_solution_proof() {
    const int inf = 999999;
    const SemanticCostProof truncated = semantic_sequence_cost_proof(
        4, 3, 42, inf);
    expect(truncated == SemanticCostProof::HEURISTIC,
           "a finite truncated search remains a heuristic estimate");
    expect(!semantic_cost_proves_complete_solution(truncated),
           "a heuristic estimate cannot authorize a complete bomb suffix");

    const SemanticCostProof complete = semantic_sequence_cost_proof(
        4, 4, 42, inf);
    expect(complete == SemanticCostProof::COMPLETE,
           "a finite full-depth sequence is a complete solution proof");
    expect(semantic_cost_proves_complete_solution(complete),
           "only complete sequence search proves the suffix");

    expect(semantic_sequence_cost_proof(4, 4, inf, inf) ==
               SemanticCostProof::NONE,
           "an infinite sequence cost is not a solution proof");
}

void test_optional_bomb_preserves_required_resources() {
    expect(!semantic_bomb_resource_allowed(
               SemanticActionKind::BOMB_OPTIONAL, true),
           "an optional blast cannot consume a required bomb");
    expect(semantic_bomb_resource_allowed(
               SemanticActionKind::BOMB_OPTIONAL, true, true),
           "candidate-specific complete feasibility may release a reserved bomb");
    expect(!semantic_bomb_resource_allowed(
               SemanticActionKind::BOMB_OPTIONAL, true, false),
           "a reserved bomb stays protected without a complete suffix proof");
    expect(semantic_bomb_resource_allowed(
               SemanticActionKind::BOMB_OPTIONAL, false),
           "an optional blast may use a nonessential bomb");
    expect(semantic_bomb_resource_allowed(
               SemanticActionKind::BOMB_REQUIRED, true),
           "a required blast may consume its required bomb");
}

void test_chain_bomb_requires_new_reachability() {
    expect(semantic_chain_bomb_unlocks_reachability(false, true),
           "a wall is required when removing it creates reachability");
    expect(!semantic_chain_bomb_unlocks_reachability(true, true),
           "a wall is not required when the box was already reachable");
    expect(!semantic_chain_bomb_unlocks_reachability(false, false),
           "a wall is not useful when removing it stays unreachable");
}

void test_preid_cardinality_ignores_consumed_targets() {
    expect(semantic_preid_remaining_cardinality_matches(2, 3, 1),
           "completed pairs do not block matching for the remaining boxes");
    expect(!semantic_preid_remaining_cardinality_matches(2, 3, 0),
           "unconsumed surplus targets still reject a complete matching proof");
    expect(!semantic_preid_remaining_cardinality_matches(2, 3, 4),
           "invalid consumed-target counts cannot prove feasibility");
    expect(!semantic_preid_remaining_cardinality_matches(0, 1, 0),
           "an empty box side cannot hide an unconsumed target");
    expect(semantic_preid_remaining_cardinality_matches(0, 1, 1),
           "an empty remaining problem is a valid completed matching");
}

void test_single_remaining_pair_closure_requires_balanced_known_types() {
    const int balanced_boxes[10] = {1, 0, 1, 0, 0, 0, 0, 0, 0, 0};
    const int balanced_targets[10] = {1, 0, 1, 0, 0, 0, 0, 0, 0, 0};
    expect(semantic_single_pair_closure_slot(
               3, 3, 1, 1, balanced_boxes, balanced_targets) == 1,
           "one remaining box and target close with a deterministic unused type");

    const int conflicting_targets[10] = {0, 1, 1, 0, 0, 0, 0, 0, 0, 0};
    expect(semantic_single_pair_closure_slot(
               3, 3, 1, 1, balanced_boxes, conflicting_targets) < 0,
           "known type conflicts cannot be hidden by last-pair closure");
    expect(semantic_single_pair_closure_slot(
               3, 4, 1, 1, balanced_boxes, balanced_targets) < 0,
           "unequal remaining cardinality cannot close");
    expect(semantic_single_pair_closure_slot(
               3, 3, 2, 1, balanced_boxes, balanced_targets) < 0,
           "closure requires exactly one unverified object on each side");

    const int stale_counts[10] = {1, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    expect(semantic_single_pair_closure_slot(
               3, 3, 1, 1, stale_counts, stale_counts) < 0,
           "incomplete verified counts cannot authorize closure");

    const int all_slots_occupied[10] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    expect(semantic_single_pair_closure_slot(
               11, 11, 1, 1, all_slots_occupied, all_slots_occupied) < 0,
           "closure cannot alias into an occupied type and cross-match pairs");
}

void test_vehicle_total_and_gain_saturate() {
    expect(semantic_vehicle_total(4, 7, 999999) == 11,
           "vehicle total adds immediate and suffix distance");
    expect(semantic_vehicle_total(999998, 5, 999999) == 999999,
           "vehicle total saturates at the planner infinity");
    expect(semantic_vehicle_net_gain(30, 6, 18, 999999) == 6,
           "net gain compares complete no-blast and blast suffixes");
}

void test_observation_bomb_unblock_replans_from_any_progress() {
    const int inf = 999999;
    expect(semantic_observation_bomb_candidate_admissible(
               false, 1, false, inf, inf),
           "a required unblock may expose any pending observation before replanning");
    expect(!semantic_observation_bomb_candidate_admissible(
               false, 0, false, inf, inf),
           "a required unblock must expose at least one pending observation");
    expect(!semantic_observation_bomb_candidate_admissible(
               true, 2, false, inf, inf),
           "cost reduction must still improve the selected reachable observation");
    expect(!semantic_observation_bomb_candidate_admissible(
               true, 2, true, inf, inf),
           "an infinite selected-target suffix is not a cost reduction");
    expect(semantic_observation_bomb_candidate_admissible(
               true, 2, true, 7, inf),
           "a finite selected-target suffix remains eligible for cost comparison");
}

void test_required_bomb_can_preempt_adjacent_observation() {
    expect(semantic_required_bomb_preempts_adjacent_observation(
               SemanticBombDependencyEvidence::REQUIRED, true),
           "a proven committed-pair dependency can preempt a nearby observation");
    expect(!semantic_required_bomb_preempts_adjacent_observation(
               SemanticBombDependencyEvidence::NONE, true),
           "an incomplete global matching alone cannot manufacture a required dependency");
    expect(!semantic_required_bomb_preempts_adjacent_observation(
               SemanticBombDependencyEvidence::UNKNOWN, true),
           "an exhausted reachability probe cannot manufacture a required dependency");
    expect(!semantic_required_bomb_preempts_adjacent_observation(
               SemanticBombDependencyEvidence::REQUIRED, false),
           "without a pending adjacent observation there is nothing to preempt");
    expect(semantic_preid_cost_gate_for_dependency(
               SemanticBombDependencyEvidence::REQUIRED,
               7,
               999999) == 999999,
           "required bomb dependency removes the observation-distance gate");
    expect(semantic_preid_cost_gate_for_dependency(
               SemanticBombDependencyEvidence::NONE,
               7,
               999999) == 7,
           "optional pre-ID work still respects the observation-distance gate");
    expect(semantic_preid_cost_gate_for_dependency(
               SemanticBombDependencyEvidence::UNKNOWN,
               7,
               999999) == 7,
           "unknown dependency evidence keeps the non-destructive distance gate");
}

void test_required_bomb_needs_committed_pair_and_proven_wall_chain() {
    expect(semantic_mapping_pair_is_committed(
               true, false, false, false, 2, 2),
           "a topology-forced pair is committed without camera IDs");
    expect(semantic_mapping_pair_is_committed(
               false, true, true, true, 1, 1),
           "a unique verified semantic pair is committed");
    expect(!semantic_mapping_pair_is_committed(
               false, true, true, true, 2, 2),
           "a Hungarian choice among duplicate semantic IDs is not committed");
    expect(!semantic_mapping_pair_is_committed(
               false, true, false, false, 1, 1),
           "one-sided recognition cannot commit a semantic pair");
    expect(!semantic_mapping_pair_is_committed(
               false, true, true, false, 1, 1),
           "unique but mismatched camera IDs cannot commit a pair");

    expect(semantic_mapping_bomb_dependency_evidence(
               true, false, false) ==
               SemanticBombDependencyEvidence::NONE,
           "a reachable committed pair needs no bomb");
    expect(semantic_mapping_bomb_dependency_evidence(
               false, true, false) ==
               SemanticBombDependencyEvidence::REQUIRED,
           "an unreachable committed pair with a proven wall chain requires a bomb");
    expect(semantic_mapping_bomb_dependency_evidence(
               false, false, false) ==
               SemanticBombDependencyEvidence::UNKNOWN,
           "an unreachable pair without a proven wall chain may be box-blocked");
    expect(semantic_mapping_bomb_dependency_evidence(
               false, true, true) ==
               SemanticBombDependencyEvidence::UNKNOWN,
           "resource exhaustion cannot prove a destructive dependency");
}

void test_common_push_prefix_ignores_intervening_moves() {
    const PrefixAction reference[] = {
        {PrefixActionType::MOVE, {3, 3}, {3, 3}},
        {PrefixActionType::PUSH, {4, 6}, {4, 5}},
        {PrefixActionType::MOVE, {5, 5}, {5, 5}},
        {PrefixActionType::MOVE, {5, 6}, {5, 6}},
        {PrefixActionType::PUSH, {6, 6}, {5, 6}},
        {PrefixActionType::MOVE, {6, 7}, {6, 7}},
        {PrefixActionType::PUSH, {6, 8}, {6, 7}},
    };
    const PrefixAction candidate[] = {
        {PrefixActionType::MOVE, {2, 5}, {2, 5}},
        {PrefixActionType::PUSH, {4, 6}, {4, 5}},
        {PrefixActionType::MOVE, {4, 7}, {4, 7}},
        {PrefixActionType::PUSH, {6, 6}, {5, 6}},
        {PrefixActionType::PUSH, {7, 6}, {6, 6}},
    };

    int pushes = 0;
    int actions = 0;
    expect(semantic_find_common_push_prefix(
               reference,
               (int)(sizeof(reference) / sizeof(reference[0])),
               candidate,
               (int)(sizeof(candidate) / sizeof(candidate[0])),
               PrefixActionType::PUSH,
               &pushes,
               &actions),
           "matching pushes remain common across different move routes");
    expect(pushes == 2,
           "common prefix ends before the first differing push");
    expect(actions == 5,
           "reference prefix includes moves through the last common push");

    const PrefixAction different[] = {
        {PrefixActionType::PUSH, {4, 7}, {4, 6}},
    };
    expect(!semantic_find_common_push_prefix(
               reference,
               (int)(sizeof(reference) / sizeof(reference[0])),
               different,
               1,
               PrefixActionType::PUSH,
               &pushes,
               &actions),
           "a different first push has no executable common prefix");
}

}  // namespace

int main() {
    test_total_distance_is_primary();
    test_progress_outcome_preserves_failure_and_allows_repetition();
    test_known_pair_completion_uses_observation_tail_distance();
    test_known_pair_selects_any_safe_push_checkpoint();
    test_checkpoint_includes_remaining_vehicle_work();
    test_uncertain_prefix_only_competes_with_complete_checkpoints();
    test_unrelated_action_kinds_use_neutral_tie_breaks();
    test_bomb_priority_requires_a_matching_object_relationship();
    test_observation_bomb_relationship_uses_the_current_object();
    test_observation_gate();
    test_uncertain_prefix_requires_complete_consensus();
    test_competing_action_gate();
    test_observation_rank_uses_reachable_vehicle_distance();
    test_observation_rank_prefers_current_heading_at_same_position();
    test_observation_rank_uses_turns_only_after_vehicle_distance();
    test_observation_station_uses_vehicle_distance_before_turns();
    test_observation_vehicle_cost_excludes_turns();
    test_motion_direction_metric_ignores_segment_length();
    test_observation_turn_heading_commit_semantics();
    test_map_player_marker_is_separate_from_replay_heading();
    test_bomb_role_uses_complete_feasibility_and_gain();
    test_heuristic_cost_is_not_a_complete_solution_proof();
    test_optional_bomb_preserves_required_resources();
    test_chain_bomb_requires_new_reachability();
    test_preid_cardinality_ignores_consumed_targets();
    test_single_remaining_pair_closure_requires_balanced_known_types();
    test_vehicle_total_and_gain_saturate();
    test_observation_bomb_unblock_replans_from_any_progress();
    test_required_bomb_can_preempt_adjacent_observation();
    test_required_bomb_needs_committed_pair_and_proven_wall_chain();
    test_common_push_prefix_ignores_intervening_moves();
    if (failures != 0) {
        printf("semantic_action_scheduler_test: FAIL (%d)\n", failures);
        return 1;
    }
    printf("semantic_action_scheduler_test: PASS\n");
    return 0;
}
